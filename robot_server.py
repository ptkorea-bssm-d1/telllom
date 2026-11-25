#!/usr/bin/env python3
"""원격 조종 서버. 로봇에 실은 노트북에서 실행한다 (Windows / Linux / macOS, ROS 없음).

아두이노(robot_base.ino)와 LiDAR(RPLIDAR C1)를 USB 로 열고, 같은 와이파이의 브라우저(Mac·휴대폰)가
http://<노트북 IP>:8000 으로 접속해 web/index.html 로 조종·LiDAR 확인을 한다.  문서: docs/06-teleop-with-lidar.md 0-2절

설치:  pip install pyserial
실행:  python3 robot_server.py                                    # 포트 자동 탐색
       python3 robot_server.py --port COM3 --lidar COM4             # Windows
       python3 robot_server.py --port /dev/ttyACM0 --lidar /dev/ttyUSB0   # Linux
       python3 robot_server.py --no-lidar

안전 (정지 3겹):
  1. 조종하는 브라우저의 명령이 CMD_TIMEOUT(0.5 s) 동안 안 오면 (와이파이 끊김, 브라우저 닫힘) 이 서버가 정지 명령을 보낸다.
     그 뒤에는 0 명령을 받기 전까지 출발하지 않는다 (늦게 도착한 옛 명령으로 갑자기 출발 방지)
  2. 이 서버가 죽거나 USB 가 빠지면 펌웨어가 500 ms 뒤 정지한다 (CMD_TIMEOUT_MS)
  3. 조종은 한 브라우저만 한다 ("조종하기" 를 누른 브라우저). 다른 브라우저는 보기만 한다
같은 와이파이에 있는 누구나 이 주소로 접속할 수 있다. 사람이 많은 곳에서는 노트북 핫스팟 등 따로 쓰는 망을 권장.
"""
import argparse
import json
import math
import os
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit('pyserial 이 없습니다: pip install pyserial')

from rplidar_c1 import VID_ARDUINO, VID_CP210X, LidarC1, LidarError, find_serial_ports

HERE = os.path.dirname(os.path.abspath(__file__))
PAGE = os.path.join(HERE, 'web', 'index.html')

BAUD = 115200
MAX_LIN, MAX_ANG = 0.3, 1.0     # web/index.html, teleop.py, robot.yaml 과 같게 (docs/05 FR-4)
CMD_TIMEOUT = 0.5               # s. 조종 브라우저 명령이 끊기면 정지
CONTROL_RELEASE_S = 5.0         # s. 이만큼 끊기면 조종권도 풀린다 (닫힌 탭이 조종권을 계속 갖지 않게)
SEND_PERIOD = 0.05              # s. 아두이노로 20 Hz 송신 (펌웨어 타임아웃 500 ms)
RESET_WAIT_S = 2.0              # 포트를 열면 Uno 가 리셋된다


# 펌웨어 고장 줄 (robot_base.ino). 모터는 아두이노 리셋까지 멈춰 있다 → 원인을 고치고 다시 업로드
FAULTS = {
    'E DIR L': '왼쪽 바퀴가 명령 반대로 폭주 (모터선·엔코더 극성 불일치). docs/02 7절 표대로 L_*_INVERT 수정 후 업로드',
    'E DIR R': '오른쪽 바퀴가 명령 반대로 폭주 (모터선·엔코더 극성 불일치). docs/02 7절 표대로 R_*_INVERT 수정 후 업로드',
}


def log(msg):
    print(time.strftime('%H:%M:%S'), msg, flush=True)


def clamp(x, lim):
    return max(-lim, min(lim, x))


def pick(cands, what, flag):
    """후보가 하나면 그것. 없거나 여럿이면 (None, 안내문)."""
    if len(cands) == 1:
        return cands[0], ''
    if not cands:
        others = [p.device for p in list_ports.comports()        # 자동 탐색이 모르는 USB 포트 (FTDI 보드 등)
                  if p.vid and p.vid != VID_CP210X and p.vid not in VID_ARDUINO]
        return None, f'{what} 포트 없음 (USB 확인)' + (f'. 보이는 USB 포트: {", ".join(others)} → {flag} 로 지정'
                                                     if others else '')
    return None, f'{what} 후보 여러 개: {", ".join(cands)} → {flag} 로 지정'


class Robot:
    """스레드끼리 나눠 쓰는 상태 (조종권, 명령, 아두이노·LiDAR 상태)."""

    def __init__(self):
        self.lock = threading.Lock()
        self.running = True
        self.controller = None
        self.v = self.w = 0.0
        self.t_cmd = 0.0
        self.halted = False         # 명령 끊김으로 정지한 뒤, 0 명령을 받기 전까지 출발하지 않는다
        self.ard_ok = False
        self.ard_port = None
        self.ard_msg = '시작 중'
        self.ard_epoch = 0          # 다시 연결할 때마다 +1 (Uno 리셋으로 카운트가 0 부터 다시 시작)
        self.counts = None
        self.t_counts = 0.0
        self.last_line = ''
        self.fault = None           # 펌웨어 "E ..." (방향 불일치로 모터 정지). 아두이노 리셋(다시 연결) 때 지움
        self.lidar = None
        self.lidar_port = None
        self.lidar_msg = '시작 중'
        self.clients = 0

    # ---- 조종 ----
    def take(self, cid):
        with self.lock:
            if self.controller != cid:
                log(f'조종권 → {cid}')
                self.controller = cid
                self.v = self.w = 0.0
            self.halted = False
            self.t_cmd = time.monotonic()

    def command(self, cid, v, w):
        """(조종권 있음, 정지 유지 중). 끊김 뒤 늦게 도착한 옛 명령으로 갑자기 출발하지 않게,
        끊김으로 정지했으면 0 명령을 한 번 받아야 다시 움직인다."""
        with self.lock:
            if cid != self.controller:
                return False, False
            self.t_cmd = time.monotonic()
            if self.halted and (v or w):
                self.v = self.w = 0.0
                return True, True
            self.halted = False
            self.v, self.w = clamp(v, MAX_LIN), clamp(w, MAX_ANG)
            return True, False

    def current(self):
        """아두이노로 보낼 (v, w). 명령이 끊기면 0 (안전 1)."""
        with self.lock:
            age = time.monotonic() - self.t_cmd
            if age > CMD_TIMEOUT and (self.v or self.w):
                log(f'조종 명령이 {age:.1f} s 끊김 → 정지 (0 명령을 받을 때까지 출발 안 함)')
                self.v = self.w = 0.0
                self.halted = True
            if self.controller and age > CONTROL_RELEASE_S:
                log('조종 브라우저 응답 없음 → 조종권 해제')
                self.controller = None
            return self.v, self.w

    def status(self):
        v, w = self.current()
        now = time.monotonic()
        with self.lock:
            lid = self.lidar
            st = {
                'controller': self.controller, 'cmd': [round(v, 3), round(w, 3)], 'clients': self.clients,
                'ard': {'ok': self.ard_ok, 'port': self.ard_port, 'msg': self.ard_msg, 'epoch': self.ard_epoch,
                        'counts': self.counts, 'last': self.last_line, 'fault': self.fault,
                        'age': round(now - self.t_counts, 2) if self.counts is not None else None},
                'lidar': {'ok': lid is not None, 'port': self.lidar_port, 'msg': self.lidar_msg},
            }
        if lid is not None:
            _, age, hz, n = lid.latest()
            st['lidar'].update(hz=round(hz, 1), points=n, health=lid.health[0] if lid.health else None,
                               age=None if age is None else round(age, 2))
        return st


# ---------------- 아두이노 ----------------
def arduino_loop(robot, port_arg):
    while robot.running:
        port, msg = (port_arg, '') if port_arg else pick(find_serial_ports()[0], '아두이노', '--port')
        if not port:
            with robot.lock:
                robot.ard_msg = msg
            time.sleep(1.0)
            continue
        try:
            ser = serial.Serial(port, BAUD, timeout=0)
        except (serial.SerialException, OSError) as e:
            with robot.lock:
                robot.ard_ok, robot.ard_msg = False, f'열기 실패 {port}: {e}'
            time.sleep(1.0)
            continue
        with robot.lock:
            robot.ard_ok, robot.ard_port, robot.ard_msg = True, port, '리셋 대기'
            robot.ard_epoch += 1
            robot.counts = None
            robot.fault = None
        log(f'아두이노 연결: {port}')
        ready_at = time.monotonic() + RESET_WAIT_S
        buf, t_send = b'', 0.0
        try:
            while robot.running:
                now = time.monotonic()
                buf += ser.read(4096)
                *lines, buf = buf.split(b'\n')
                for raw in lines:
                    line = raw.decode(errors='ignore').strip()
                    parts = line.split()
                    if line.startswith('E') and line != robot.fault:
                        log(f'펌웨어 고장: {line} → {FAULTS.get(line, "모터 정지")}')
                    with robot.lock:
                        robot.last_line = line[:40]
                        if line.startswith('E'):
                            robot.fault = line[:40]
                        elif len(parts) == 3 and parts[0] == 'O':
                            try:
                                robot.counts = [int(parts[1]), int(parts[2])]
                                robot.t_counts = now
                                robot.ard_msg = '연결됨'
                            except ValueError:
                                pass
                if len(buf) > 4096:
                    buf = b''
                if now >= ready_at and now - t_send >= SEND_PERIOD:
                    v, w = robot.current()
                    ser.write(f'V {v:.3f} {w:.3f}\n'.encode())
                    t_send = now
                time.sleep(0.01)
        except (serial.SerialException, OSError) as e:
            log(f'아두이노 연결 끊김: {e}')
        finally:
            try:
                ser.write(b'V 0 0\n')
                ser.flush()
            except Exception:
                pass
            try:
                ser.close()
            except Exception:
                pass
            with robot.lock:
                robot.ard_ok, robot.ard_msg = False, '끊김, 다시 연결 시도'
        time.sleep(1.0)


# ---------------- LiDAR ----------------
def lidar_loop(robot, port_arg):
    while robot.running:
        if port_arg:
            port, msg = port_arg, ''
        else:
            with robot.lock:
                ard = robot.ard_port
            port, msg = pick([c for c in find_serial_ports()[1] if c != ard], 'LiDAR', '--lidar')
        if not port:
            with robot.lock:
                robot.lidar_msg = msg
            time.sleep(2.0)
            continue
        lid = LidarC1(port)
        try:
            lid.start()
        except LidarError as e:
            with robot.lock:
                robot.lidar_msg = str(e)
            time.sleep(2.0)
            continue
        with robot.lock:
            robot.lidar, robot.lidar_port, robot.lidar_msg = lid, port, '수신 중'
        log(f'LiDAR 연결: {port} (상태 {lid.health[0] if lid.health else "응답 없음"})')
        while robot.running and not lid.error:
            time.sleep(0.2)
        if lid.error:
            log(lid.error)
        with robot.lock:
            robot.lidar = None
            robot.lidar_msg = lid.error or '종료'
        lid.close()
        time.sleep(1.0)


# ---------------- HTTP ----------------
class Handler(BaseHTTPRequestHandler):
    robot = None
    server_version = 'promoter'

    def log_message(self, fmt, *args):      # /api/cmd 가 초당 10번이라 요청 기록은 끈다
        pass

    def _json(self, code, obj):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = self.path.split('?')[0]
        if path in ('/', '/index.html'):
            try:
                with open(PAGE, 'rb') as f:
                    body = f.read()
            except OSError as e:
                return self._json(500, {'error': f'{PAGE}: {e}'})
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)
        elif path == '/api/hello':
            self._json(200, {'server': 'promoter_robot', 'max_lin': MAX_LIN, 'max_ang': MAX_ANG,
                             'cmd_timeout': CMD_TIMEOUT})
        elif path == '/api/events':
            self._events()
        else:
            self._json(404, {'error': 'not found'})

    def do_POST(self):
        path = self.path.split('?')[0]
        try:
            n = int(self.headers.get('Content-Length', 0))
            data = json.loads(self.rfile.read(n) or b'{}')
            cid = str(data.get('id', ''))[:64]
        except (ValueError, AttributeError):
            return self._json(400, {'error': 'bad json'})
        if not cid:
            return self._json(400, {'error': 'id 필요'})
        robot = self.robot
        if path == '/api/take':
            robot.take(cid)
            return self._json(200, {'ok': True, 'controller': cid})
        if path == '/api/cmd':
            try:
                v, w = float(data['v']), float(data['w'])
            except (KeyError, TypeError, ValueError):
                return self._json(400, {'error': 'v, w 필요'})
            if not (math.isfinite(v) and math.isfinite(w)):
                return self._json(400, {'error': 'v, w 가 숫자가 아님'})
            ok, halted = robot.command(cid, v, w)
            return self._json(200, {'ok': ok, 'halted': halted, 'controller': robot.controller})
        self._json(404, {'error': 'not found'})

    def _send_event(self, name, obj):
        self.wfile.write(f'event: {name}\ndata: {json.dumps(obj, separators=(",", ":"))}\n\n'.encode())

    def _events(self):
        """Server-Sent Events: 'scan' (새 바퀴마다), 'status' (10 Hz)."""
        robot = self.robot
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream')
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        with robot.lock:
            robot.clients += 1
        last_seq, t_status = None, 0.0
        try:
            self.wfile.write(b'retry: 1000\n\n')
            while robot.running:
                lid = robot.lidar
                if lid is not None:
                    seq, pts = lid.points()
                    if pts and seq != last_seq:
                        last_seq = seq
                        flat = []
                        for a, d in pts:           # 각도 0.01°, 거리 mm 정수로 줄여 보낸다
                            flat.append(round(a * 100))
                            flat.append(round(d * 1000))
                        self._send_event('scan', flat)
                now = time.monotonic()
                if now - t_status >= 0.1:
                    t_status = now
                    self._send_event('status', robot.status())
                time.sleep(0.02)
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
            pass
        finally:
            with robot.lock:
                robot.clients -= 1


def local_ips():
    ips = set()
    try:   # 패킷은 보내지 않고, 기본 경로의 내 IP 만 얻는다
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(('10.254.254.254', 1))
        ips.add(s.getsockname()[0])
        s.close()
    except OSError:
        pass
    try:
        ips.update(i for i in socket.gethostbyname_ex(socket.gethostname())[2] if not i.startswith('127.'))
    except OSError:
        pass
    return sorted(ips)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--port', help='아두이노 포트 (없으면 자동 탐색)')
    ap.add_argument('--lidar', help='LiDAR 포트 (없으면 자동 탐색)')
    ap.add_argument('--no-lidar', action='store_true')
    ap.add_argument('--host', default='0.0.0.0', help='접속 받을 주소 (기본: 모든 네트워크)')
    ap.add_argument('--http-port', type=int, default=8000)
    args = ap.parse_args(argv)

    robot = Robot()
    Handler.robot = robot
    threads = [threading.Thread(target=arduino_loop, args=(robot, args.port), daemon=True)]
    if not args.no_lidar:
        threads.append(threading.Thread(target=lidar_loop, args=(robot, args.lidar), daemon=True))
    for t in threads:
        t.start()

    try:
        httpd = ThreadingHTTPServer((args.host, args.http_port), Handler)
    except OSError as e:
        robot.running = False
        sys.exit(f'웹 서버를 열 수 없음 (포트 {args.http_port}): {e}. --http-port 로 다른 번호를 쓰세요')
    httpd.daemon_threads = True
    log('조종 페이지 주소 (같은 와이파이의 Mac·휴대폰 브라우저에서):')
    for ip in local_ips() or ['<이 노트북 IP>']:
        log(f'   http://{ip}:{args.http_port}')
    log(f'   http://localhost:{args.http_port}  (이 노트북에서)')
    log('Ctrl+C 로 종료 (정지 명령을 보내고 끝냄)')
    try:
        httpd.serve_forever(poll_interval=0.2)
    except KeyboardInterrupt:
        pass
    finally:
        robot.running = False
        for t in threads:
            t.join(timeout=2.0)
        httpd.server_close()
        log('정지 후 종료')
    return 0


if __name__ == '__main__':
    sys.exit(main())
