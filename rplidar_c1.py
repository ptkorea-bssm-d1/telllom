#!/usr/bin/env python3
"""RPLIDAR C1 을 ROS 없이 읽는 최소 드라이버 (pyserial 만 사용). teleop.py 가 import 한다.

문서: docs/03-lidar.md, docs/06-teleop-with-lidar.md
SLAMTEC 공통 시리얼 프로토콜의 기본 명령만 쓴다 (미검증: C1 실물로 실행해 보지 않았다).
  STOP 0xA5 0x25 / GET_HEALTH 0xA5 0x52 / SCAN 0xA5 0x20
  SCAN 응답 머리말: A5 5A 05 00 00 40 81, 그 뒤 측정점이 5바이트씩 계속 온다
    [0] 품질<<2 | !S<<1 | S      S=1 이면 새 바퀴 시작
    [1] 각도_q6 하위7비트<<1 | C  C 는 항상 1 (검사 비트)
    [2] 각도_q6 상위8비트         각도[도] = 각도_q6 / 64, 위에서 볼 때 시계 방향
    [3..4] 거리_q2 (리틀엔디언)   거리[mm] = 거리_q2 / 4, 0 이면 측정 실패

단독 실행 (LiDAR 만 확인):
  python3 rplidar_c1.py                          # 포트 자동 탐색, 0.5 s 마다 방향별 거리 출력
  python3 rplidar_c1.py /dev/cu.usbserial-0001
  python3 rplidar_c1.py --fake                   # 가짜 LiDAR (부품 없이 시험). 출력된 포트를 다른 터미널에서 사용
"""
import argparse
import math
import os
import sys
import threading
import time

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # teleop.py 와 같은 안내
    sys.exit('pyserial 이 없습니다: pip3 install pyserial')

BAUD = 460800                      # C1 (docs/03-lidar.md 1절)
MIN_RANGE_M = 0.05                 # C1 최소 측정 거리. 몸체(기둥)가 잡히면 teleop.py 의 LIDAR_MIN_RANGE 를 올린다

CMD_STOP, CMD_SCAN, CMD_GET_HEALTH = 0x25, 0x20, 0x52
SCAN_DESCRIPTOR = bytes([0xA5, 0x5A, 0x05, 0x00, 0x00, 0x40, 0x81])
HEALTH_DESCRIPTOR = bytes([0xA5, 0x5A, 0x03, 0x00, 0x00, 0x00, 0x06])
HEALTH_TEXT = {0: '정상', 1: '경고', 2: '오류'}

# 방향 구역 (로봇 기준, 반시계 +, 0° = 앞). 앞 ±30° 는 STATUS.md 의 "LiDAR 50 cm 정지" 구역과 같게.
SECTORS = (('front', -30, 30), ('left', 30, 150), ('back', 150, 210), ('right', 210, 330))

# USB 장치 제조사 ID (포트 자동 탐색용)
VID_CP210X = 0x10C4                       # Silicon Labs CP210x: C1 USB 어댑터 (가정 [?])
VID_ARDUINO = (0x2341, 0x2A03, 0x1A86)    # Arduino 정품 2종 + CH340 호환보드


class LidarError(Exception):
    pass


# ---------------- 패킷 ----------------
def decode_node(b):
    """5바이트 측정점 -> (새바퀴시작, 품질, 각도[도], 거리[m]). 검사 비트가 틀리면 None."""
    s = b[0] & 1
    if s == (b[0] >> 1) & 1 or not b[1] & 1:
        return None
    angle = ((b[1] >> 1) | (b[2] << 7)) / 64.0
    dist = (b[3] | (b[4] << 8)) / 4000.0
    return bool(s), b[0] >> 2, angle, dist


def encode_node(start, quality, angle_deg, dist_m):
    """decode_node 의 반대 (가짜 LiDAR·테스트용)."""
    a = int(round(angle_deg * 64)) & 0x7FFF
    d = max(0, min(0xFFFF, int(round(dist_m * 4000))))
    s = 1 if start else 0
    return bytes([((quality & 0x3F) << 2) | ((1 - s) << 1) | s,
                  ((a & 0x7F) << 1) | 1, a >> 7, d & 0xFF, d >> 8])


class ScanParser:
    """바이트 흐름 -> 한 바퀴씩 [(각도[도], 거리[m]), ...]. 깨진 바이트는 1바이트씩 밀어서 다시 맞춘다."""

    MAX_POINTS = 3000          # 시작 표시가 안 오면 여기서 끊는다

    def __init__(self):
        self.buf = b''
        self.synced = False    # SCAN 머리말을 봤는지
        self.points = None     # 첫 '새 바퀴' 표시 전 조각은 버린다
        self.bad_bytes = 0

    def feed(self, data):
        self.buf += data
        scans = []
        if not self.synced:
            i = self.buf.find(SCAN_DESCRIPTOR)
            if i < 0:
                self.buf = self.buf[-(len(SCAN_DESCRIPTOR) - 1):]
                return scans
            self.buf = self.buf[i + len(SCAN_DESCRIPTOR):]
            self.synced = True
        buf, i, n = self.buf, 0, len(self.buf)
        while n - i >= 5:
            node = decode_node(buf[i:i + 5])
            if node is None:
                i += 1
                self.bad_bytes += 1
                continue
            i += 5
            start, quality, angle, dist = node
            if start:
                if self.points:
                    scans.append(self.points)
                self.points = []
            if self.points is None:
                continue
            if dist > 0 and quality > 0:
                self.points.append((angle, dist))
            if len(self.points) > self.MAX_POINTS:
                scans.append(self.points)
                self.points = []
        self.buf = buf[i:]
        return scans


def summarize(points, yaw_deg=0.0, min_range=MIN_RANGE_M):
    """한 바퀴 -> 구역별 최소 거리와 가장 가까운 점.

    yaw_deg: LiDAR 의 0° 가 로봇 기준 몇 도(반시계 +)를 향하는지 (urdf laser_yaw 와 같은 뜻).
    반환: {'front': m|None, 'left':..., 'back':..., 'right':..., 'nearest': (m, 로봇기준각도) | None}
    """
    out = {name: None for name, _, _ in SECTORS}
    nearest = None
    for angle, dist in points:
        if dist < min_range:
            continue
        a = (yaw_deg - angle) % 360.0          # LiDAR 는 시계 방향 -> 로봇 기준 반시계
        for name, lo, hi in SECTORS:
            if lo <= a < hi or lo <= a - 360.0 < hi:
                if out[name] is None or dist < out[name]:
                    out[name] = dist
                break
        if nearest is None or dist < nearest[0]:
            nearest = (dist, a - 360.0 if a > 180.0 else a)
    out['nearest'] = nearest
    return out


# ---------------- 포트 ----------------
def _dedupe(ports):
    """같은 USB 장치가 드라이버 두 개로 두 번 보이면 하나만 남긴다.
    예) macOS 에서 CP2102N 이 /dev/cu.usbserial-1120 (기본 드라이버) 와 /dev/cu.SLAB_USBtoUART (SiLabs 드라이버)
    로 동시에 보임 (2026-11-25 실물 확인: 시리얼 번호·USB 위치가 같음). 장치별 이름이 붙는 usbserial-* 을 고른다."""
    groups = {}
    for p in ports:
        key = (p.vid, p.pid, p.serial_number, p.location) if (p.serial_number or p.location) else p.device
        groups.setdefault(key, []).append(p)
    rank = lambda p: (0 if 'usbserial-' in p.device else 1, p.device)
    return [min(g, key=rank) for g in groups.values()]


def find_serial_ports():
    """(아두이노 후보, LiDAR 후보). 블루투스 등 USB 가 아닌 포트는 뺀다."""
    arduino, lidar = [], []
    for p in sorted(_dedupe(list_ports.comports()), key=lambda p: p.device):
        dev = p.device
        if p.vid == VID_CP210X or (p.vid not in VID_ARDUINO and any(
                k in dev for k in ('usbserial', 'SLAB_USBtoUART', 'ttyUSB'))):
            lidar.append(dev)
        elif p.vid in VID_ARDUINO or any(k in dev for k in ('usbmodem', 'ttyACM', 'wchusbserial')):
            arduino.append(dev)
    return arduino, lidar


def open_serial(port, baud, timeout):
    """실제 USB 포트는 그대로 연다. 가상 포트(pty, 가짜 장치)는 macOS 에서 460800 같은
    특수 속도를 거부(ENOTTY)하므로 115200 으로 다시 연다 (pty 는 속도와 무관하게 동작)."""
    try:
        return serial.Serial(port, baud, timeout=timeout)
    except OSError as e:
        if getattr(e, 'errno', None) != 25 or baud == 115200:
            raise
    return serial.Serial(port, 115200, timeout=timeout)


# ---------------- 드라이버 ----------------
class LidarC1:
    """백그라운드 스레드로 계속 읽고, 마지막 한 바퀴 요약을 latest() 로 준다."""

    def __init__(self, port, baud=BAUD, yaw_deg=0.0, min_range=MIN_RANGE_M):
        self.port, self.baud = port, baud
        self.yaw_deg, self.min_range = yaw_deg, min_range
        self.ser = None
        self.health = None
        self.error = None
        self._lock = threading.Lock()
        self._summary = None
        self._points = 0
        self._pts = None           # 마지막 한 바퀴 [(각도, 거리), ...] (robot_server.py 가 브라우저로 보냄)
        self._seq = 0
        self._t_scan = None
        self._hz = 0.0
        self._running = False
        self._thread = None

    def _send(self, cmd):
        self.ser.write(bytes([0xA5, cmd]))
        self.ser.flush()

    def start(self, wait_s=5.0):
        """열기 -> 정지 -> 상태 확인 -> 스캔 시작. 첫 바퀴가 wait_s 안에 안 오면 LidarError.
        실물 C1: 연결부터 첫 바퀴까지 약 2.4 s (모터 회전 시작 시간, 2026-11-25 측정)."""
        try:
            self.ser = open_serial(self.port, self.baud, timeout=0.05)
        except (serial.SerialException, OSError) as e:
            raise LidarError(f'LiDAR 포트를 열 수 없음: {self.port} ({e})') from None
        try:
            self.ser.dtr = False     # A1 계열은 DTR LOW = 모터 ON. C1 은 영향 없음 (SDK 동작과 같게)
        except OSError:
            pass                     # 가상 포트는 모뎀 선 제어가 없다
        try:
            self._send(CMD_STOP)     # 이전 실행에서 스캔 중이었으면 멈춘다
            time.sleep(0.05)
            self.ser.reset_input_buffer()
            self.health = self._read_health()
            self._send(CMD_SCAN)
        except (serial.SerialException, OSError) as e:
            self.close()
            raise LidarError(f'LiDAR 통신 실패: {e}') from None
        self._running = True
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()
        t_end = time.monotonic() + wait_s
        while time.monotonic() < t_end:
            if self.error:
                break
            if self._t_scan is not None:
                return self
            time.sleep(0.05)
        msg = self.error or (f'LiDAR 데이터가 {wait_s:.0f} s 동안 안 옴 '
                             f'(전원 5 V, 포트, 속도 {self.baud} 확인)')
        self.close()
        raise LidarError(msg)

    def _read_health(self):
        """(상태 문자열, 오류코드) 또는 None(응답 없음). 응답이 없어도 스캔은 시도한다."""
        self._send(CMD_GET_HEALTH)
        data, t_end = b'', time.monotonic() + 0.5
        while time.monotonic() < t_end:
            data += self.ser.read(64)
            i = data.find(HEALTH_DESCRIPTOR)
            if i >= 0 and len(data) >= i + len(HEALTH_DESCRIPTOR) + 3:
                body = data[i + len(HEALTH_DESCRIPTOR):]
                return HEALTH_TEXT.get(body[0], f'알 수 없음({body[0]})'), body[1] | (body[2] << 8)
        return None

    def _run(self):
        parser = ScanParser()
        while self._running:
            try:
                data = self.ser.read(max(1, self.ser.in_waiting))
            except (serial.SerialException, OSError, TypeError, AttributeError) as e:
                if self._running:
                    self.error = f'LiDAR 연결 끊김: {e}'
                return
            for pts in parser.feed(data):
                summary = summarize(pts, self.yaw_deg, self.min_range)
                now = time.monotonic()
                with self._lock:
                    if self._t_scan is not None:
                        dt = now - self._t_scan
                        if dt > 0:
                            self._hz = 1.0 / dt if self._hz == 0 else 0.8 * self._hz + 0.2 / dt
                    self._t_scan = now
                    self._summary = summary
                    self._points = len(pts)
                    self._pts = pts
                    self._seq += 1

    def latest(self):
        """(요약 dict | None, 마지막 바퀴 이후 경과 s | None, 회전수 Hz, 한 바퀴 점 개수)"""
        with self._lock:
            age = None if self._t_scan is None else time.monotonic() - self._t_scan
            return self._summary, age, self._hz, self._points

    def points(self):
        """(번호, 마지막 한 바퀴 [(각도[도], 거리[m]), ...] | None). 번호가 바뀌면 새 바퀴."""
        with self._lock:
            return self._seq, self._pts

    def close(self):
        self._running = False
        if self._thread is not None and self._thread is not threading.current_thread():
            self._thread.join(timeout=0.5)
        if self.ser is not None:
            try:
                self._send(CMD_STOP)
            except Exception:
                pass
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None


def format_m(d):
    return ' -- ' if d is None else f'{d:4.2f}'


# ---------------- 가짜 LiDAR ----------------
def run_fake(points_per_rev=500, hz=10.0, front_obstacle=0.8):
    """가상 포트에서 C1 흉내. 로봇이 4 m x 3 m 방 가운데 근처에 있고, 앞 front_obstacle m 에 상자가 있다."""
    import pty
    import select
    import tty
    master, slave = pty.openpty()
    tty.setraw(slave)
    print(f'fake lidar on {os.ttyname(slave)}  (Ctrl+C 로 종료)', flush=True)

    def distance(robot_deg):
        th = math.radians(robot_deg)
        c, s = math.cos(th), math.sin(th)
        px, py, hx, hy = 0.3, -0.2, 2.0, 1.5               # 로봇 위치, 방 반폭
        tx = ((hx - px) / c) if c > 1e-9 else ((-hx - px) / c) if c < -1e-9 else 1e9
        ty = ((hy - py) / s) if s > 1e-9 else ((-hy - py) / s) if s < -1e-9 else 1e9
        d = min(tx, ty)
        if abs(robot_deg) < 8 and front_obstacle:           # 앞 상자 (폭 약 ±8°)
            d = min(d, front_obstacle)
        return d

    scanning, cmd_buf, k = False, b'', 0
    step = 360.0 / points_per_rev
    period = 1.0 / (points_per_rev * hz)                     # 점 하나 간격
    last = time.monotonic()
    try:
        while True:
            r, _, _ = select.select([master], [], [], 0.01)
            if r:
                try:
                    cmd_buf += os.read(master, 64)
                except OSError:
                    cmd_buf = b''
                while len(cmd_buf) >= 2:
                    if cmd_buf[0] != 0xA5:
                        cmd_buf = cmd_buf[1:]
                        continue
                    cmd, cmd_buf = cmd_buf[1], cmd_buf[2:]
                    if cmd == CMD_STOP:
                        scanning = False
                    elif cmd == CMD_GET_HEALTH:
                        os.write(master, HEALTH_DESCRIPTOR + bytes([0, 0, 0]))
                    elif cmd == CMD_SCAN:
                        os.write(master, SCAN_DESCRIPTOR)
                        scanning, k, last = True, 0, time.monotonic()
            if not scanning:
                continue
            now = time.monotonic()
            n = int((now - last) / period)
            if n <= 0:
                continue
            last += n * period
            out = bytearray()
            for _ in range(n):
                lidar_deg = (k % points_per_rev) * step
                d = 0.0 if k % 97 == 0 else distance(-lidar_deg if lidar_deg <= 180 else 360 - lidar_deg)
                out += encode_node(k % points_per_rev == 0, 0 if d == 0 else 47, lidar_deg, d)
                k += 1
            try:
                os.write(master, bytes(out))
            except OSError:
                pass
    except KeyboardInterrupt:
        pass
    return 0


# ---------------- 단독 실행 ----------------
def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('port', nargs='?', help='LiDAR 포트 (없으면 자동 탐색)')
    ap.add_argument('--baud', type=int, default=BAUD)
    ap.add_argument('--yaw', type=float, default=0.0, help='LiDAR 0° 가 로봇 기준 몇 도인지 (반시계 +)')
    ap.add_argument('--fake', action='store_true', help='가짜 LiDAR 실행')
    args = ap.parse_args(argv)
    if args.fake:
        return run_fake()

    port = args.port
    if not port:
        _, cands = find_serial_ports()
        if len(cands) != 1:
            print('LiDAR 포트를 직접 지정하세요. 후보: ' + (', '.join(cands) or '없음 (USB 연결 확인)'))
            return 1
        port = cands[0]
    lidar = LidarC1(port, args.baud, yaw_deg=args.yaw)
    try:
        lidar.start()
    except LidarError as e:
        print(e)
        return 1
    print(f'{port} 연결, 상태: {lidar.health[0] if lidar.health else "응답 없음"}  (Ctrl+C 로 종료)')
    try:
        while not lidar.error:
            s, age, hz, n = lidar.latest()
            if s:
                near = s['nearest']
                near_txt = '--' if near is None else f'{near[0]:.2f} m @ {near[1]:+4.0f}°'
                print(f'앞 {format_m(s["front"])}  좌 {format_m(s["left"])}  우 {format_m(s["right"])}  '
                      f'뒤 {format_m(s["back"])} m | 최근접 {near_txt} | {hz:4.1f} Hz {n} 점 | {age:.2f} s 전')
            time.sleep(0.5)
        print(lidar.error)
    except KeyboardInterrupt:
        pass
    finally:
        lidar.close()
    return 0


if __name__ == '__main__':
    sys.exit(main())
