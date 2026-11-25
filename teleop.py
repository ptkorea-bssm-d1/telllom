#!/usr/bin/env python3
"""키보드 텔레옵 + LiDAR 거리 표시 (macOS / Linux, ROS 없이)

요구사항: docs/05-teleop-requirements.md / 실행 절차: docs/06-teleop-with-lidar.md 3-0절
아두이노 포트(robot_base.ino)와 LiDAR 포트(RPLIDAR C1, rplidar_c1.py)를 이 프로그램이 둘 다 직접 연다.
그래서 ROS 의 serial_bridge / sllidar_node 와 동시에 실행하면 안 된다.

설치:  pip3 install pyserial
실행:  python3 teleop.py                       # 포트 자동 탐색 (아두이노 + LiDAR)
       python3 teleop.py --port /dev/cu.usbmodem1101 --lidar /dev/cu.usbserial-0001
       python3 teleop.py --no-lidar            # 모터만
       python3 teleop.py --keytest             # T-2: 키 반복 지연·간격 측정 (보드 필요 없음)
       python3 teleop.py --log run.csv         # CSV 기록 (FR-12)

키 (영문 입력 상태에서, Caps Lock 무관):
  w 전진 / x 후진 / a 좌회전 / d 우회전   누르고 있는 동안만 움직인다 (떼면 정지)
  1 / 2 / 3   속도 단계 0.1 / 0.2 / 0.3 m/s (시작은 1단)
  s 또는 space 즉시 정지 / z 거리·각도 0 으로 / q 종료
"""
import argparse
import codecs
import csv
import math
import os
import select
import sys
import termios
import time
import tty

try:
    import serial
except ImportError:
    sys.exit('pyserial 이 없습니다: pip3 install pyserial')

from rplidar_c1 import LidarC1, LidarError, find_serial_ports, format_m

BAUD = 115200

# ---- 로봇 치수: robot_base.ino, ros2_ws/.../config/robot.yaml, urdf/robot.urdf.xacro 와 같은 값 ----
WHEEL_RADIUS = 0.075                 # m (지름 15 cm)
TRACK_WIDTH = 0.30                   # m  [?] 실측 후 4곳 같이 수정
ENC_CPR, GEAR_RATIO = 38.0, 24.0     # 바퀴 1회전 912 카운트  [?] 펄스 19 미확인
M_PER_COUNT = 2 * math.pi * WHEEL_RADIUS / (ENC_CPR * GEAR_RATIO)   # 약 5.167e-4 m

# ---- 속도 제한 (FR-4). serial_bridge 의 max_linear / max_angular 와 같게 ----
MAX_LIN, MAX_ANG = 0.3, 1.0
SPEED_LEVELS = {'1': 0.1, '2': 0.2, '3': 0.3}   # m/s. 각속도는 같은 비율 (1단 0.33, 3단 1.0 rad/s)
START_LEVEL = '1'                               # SR-1: 첫 명령은 0.1 m/s

# ---- 누르는 동안만 이동 (FR-2). --keytest 결과로 조정 ----
FIRST_HOLD_S = 0.5      # 처음 누른 뒤 키 반복이 시작될 때까지 기다리는 시간 (OS "반복 지연"보다 커야 함)
REPEAT_HOLD_S = 0.25    # 키 반복 중 입력이 이만큼 끊기면 뗀 것으로 본다
SEND_PERIOD = 0.05      # 20 Hz 송신 (FR-5, 펌웨어 타임아웃 500 ms)
RESET_WAIT_S = 2.0      # 포트를 열면 Uno 가 리셋된다. 그동안 명령을 보내지 않는다 (FR-11)
ENC_STALE_S = 1.0       # 이 시간 동안 "O" 가 없으면 경고

# ---- LiDAR (표시만, 정지에는 쓰지 않음) ----
LIDAR_YAW_DEG = 0.0     # C1 의 0° 가 로봇 기준 몇 도(반시계 +)인지. urdf laser_yaw(라디안)와 같은 뜻
LIDAR_MIN_RANGE = 0.05  # m. 몸체·기둥이 가깝게 잡히면 올린다
LIDAR_STALE_S = 0.5

MOTION_KEYS = {'w': (1, 0), 'x': (-1, 0), 'a': (0, 1), 'd': (0, -1)}


class Fatal(Exception):
    """한 줄 메시지로 끝내는 오류 (FR-9)."""


def clamp(x, lim):
    return max(-lim, min(lim, x))


class Drive:
    """키 입력 -> (v, w). 시각을 인자로 받아서 테스트할 수 있게 했다."""

    def __init__(self, first_hold=FIRST_HOLD_S, repeat_hold=REPEAT_HOLD_S):
        self.first_hold, self.repeat_hold = first_hold, repeat_hold
        self.level = START_LEVEL
        self.key = None
        self.t_key = 0.0
        self.repeating = False

    def _hold(self):
        return self.repeat_hold if self.repeating else self.first_hold

    def press(self, k, now):
        # 같은 키가 끊기지 않고 다시 오면 OS 키 반복 = 아직 누르고 있음
        self.repeating = k == self.key and now - self.t_key <= self._hold()
        self.key, self.t_key = k, now

    def stop(self):
        self.key, self.repeating = None, False

    def speeds(self):
        lin = SPEED_LEVELS[self.level]
        return lin, MAX_ANG * lin / MAX_LIN

    def command(self, now):
        if self.key is not None and now - self.t_key > self._hold():
            self.stop()
        if self.key is None:
            return 0.0, 0.0
        lin, ang = self.speeds()
        sv, sw = MOTION_KEYS[self.key]
        return clamp(sv * lin, MAX_LIN), clamp(sw * ang, MAX_ANG)


class Odometer:
    """누적 카운트 -> 기준점 이후 이동 거리[m]·회전각[도] (FR-6, FR-7).

    첫 "O" 값(Uno 리셋 직후)을 기준점으로 쓴다. 회전각은 360° 를 넘어도 계속 쌓인다 (T-5 용).
    """

    def __init__(self):
        self.ref = None
        self.last = None

    def update(self, left, right):
        if self.ref is None:
            self.ref = (left, right)
        self.last = (left, right)

    def reset(self):
        self.ref = self.last

    def deltas(self):
        if self.last is None:
            return 0, 0
        return self.last[0] - self.ref[0], self.last[1] - self.ref[1]

    def distance_m(self):
        dl, dr = self.deltas()
        return (dl + dr) / 2.0 * M_PER_COUNT

    def angle_deg(self):
        dl, dr = self.deltas()
        return math.degrees((dr - dl) * M_PER_COUNT / TRACK_WIDTH)


def parse_counts(line):
    """'O 12 -34' -> (12, -34). 형식이 틀리면 None."""
    parts = line.split()
    if len(parts) != 3 or parts[0] != 'O':
        return None
    try:
        return int(parts[1]), int(parts[2])
    except ValueError:
        return None


def resolve_ports(args):
    """FR-8: 인자가 없으면 찾는다. 후보가 2개 이상이면 잘못 고르지 않게 목록을 보여 주고 끝낸다."""
    ard_cands, lidar_cands = find_serial_ports()
    port = args.port
    if not port:
        if len(ard_cands) != 1:
            raise Fatal('아두이노 포트를 --port 로 지정하세요. 후보: '
                        + (', '.join(ard_cands) or '없음 (USB 연결 확인, ls /dev/cu.usb*)'))
        port = ard_cands[0]
    lidar = None
    if not args.no_lidar:
        lidar = args.lidar
        if not lidar:
            cands = [c for c in lidar_cands if c != port]
            if len(cands) > 1:
                raise Fatal('LiDAR 포트를 --lidar 로 지정하세요. 후보: ' + ', '.join(cands))
            if cands:
                lidar = cands[0]
            else:
                print('LiDAR 포트를 찾지 못함 → 모터만 사용 (--lidar 로 지정 가능)')
    return port, lidar


def run(args):
    if not sys.stdin.isatty():
        raise Fatal('터미널에서 직접 실행하세요 (키 입력을 받아야 함)')
    port, lidar_port = resolve_ports(args)
    try:
        ser = serial.Serial(port, BAUD, timeout=0)
    except (serial.SerialException, OSError) as e:
        raise Fatal(f'아두이노 포트를 열 수 없음: {port} ({e})') from None
    t_open = time.monotonic()
    print(f'아두이노 {port} 연결, 리셋 대기 {RESET_WAIT_S:.0f} s ...')

    fd = sys.stdin.fileno()
    old_term = termios.tcgetattr(fd)
    lidar = log_file = None
    drawn = 0
    try:
        if lidar_port:
            lidar = LidarC1(lidar_port, yaw_deg=args.lidar_yaw, min_range=LIDAR_MIN_RANGE)
            try:
                lidar.start()
                health = lidar.health[0] if lidar.health else '응답 없음'
                print(f'LiDAR {lidar_port} 연결 (상태: {health})')
            except LidarError as e:
                print(f'{e} → LiDAR 없이 계속')
                lidar = None
        wait = RESET_WAIT_S - (time.monotonic() - t_open)
        if wait > 0:
            time.sleep(wait)
        ser.reset_input_buffer()

        log = None
        if args.log:
            log_file = open(args.log, 'w', newline='')
            log = csv.writer(log_file)
            log.writerow(['t_s', 'v', 'w', 'L', 'R', 'dist_m', 'angle_deg',
                          'front_m', 'left_m', 'right_m', 'back_m'])

        print('※ 영문 입력 상태인지 확인하세요 (한글이면 키가 안 먹음)')
        print('w/x 전진·후진  a/d 좌·우 회전  (누르는 동안만)  |  1/2/3 속도  s·space 정지  z 거리 0  q 종료')
        sys.stdout.write('\x1b[?25l')          # 커서 숨김
        tty.setcbreak(fd)

        drive = Drive(first_hold=args.hold, repeat_hold=args.repeat_hold)
        odo = Odometer()
        decoder = codecs.getincrementaldecoder('utf-8')('ignore')
        buf = b''
        last_sent, t_send, t_draw, t_enc = None, 0.0, 0.0, None
        t_start = time.monotonic()
        ime_warn_until = 0.0

        def send(v, w):
            try:
                ser.write(f'V {v:.3f} {w:.3f}\n'.encode())
            except (serial.SerialException, OSError) as e:
                raise Fatal(f'아두이노 연결 끊김 (쓰기): {e}') from None

        while True:
            ready = select.select([fd], [], [], 0.02)[0]
            now = time.monotonic()
            if ready:
                for ch in decoder.decode(os.read(fd, 1024)):
                    c = ch.lower()
                    if c in MOTION_KEYS:
                        drive.press(c, now)
                    elif c in SPEED_LEVELS:
                        drive.level = c
                    elif c in ('s', ' '):
                        drive.stop()
                    elif c == 'z':
                        odo.reset()
                    elif c == 'q':
                        return
                    elif ord(ch) > 127:
                        ime_warn_until = now + 3.0

            v, w = drive.command(now)
            # 바뀌면 바로(정지 키 포함, FR-3), 아니면 20 Hz 로 반복 (FR-5)
            if (v, w) != last_sent or now - t_send >= SEND_PERIOD:
                send(v, w)
                last_sent, t_send = (v, w), now

            try:
                buf += ser.read(4096)
            except (serial.SerialException, OSError) as e:
                raise Fatal(f'아두이노 연결 끊김 (읽기): {e}') from None
            *lines, buf = buf.split(b'\n')
            for raw in lines:
                counts = parse_counts(raw.decode(errors='ignore'))
                if counts is not None:
                    odo.update(*counts)
                    t_enc = now
            if len(buf) > 4096:
                buf = b''

            if now - t_draw < 0.1:
                continue
            t_draw = now

            lin, ang = drive.speeds()
            dl, dr = odo.deltas()
            rows = [f' 속도 {drive.level}단 ({lin:.1f} m/s, {ang:.2f} rad/s) | 명령 v {v:+.2f} m/s  w {w:+.2f} rad/s']
            if t_enc is None:
                rows.append(' 엔코더 응답 없음 (펌웨어 업로드·포트 확인)')
            else:
                rows.append(f' 엔코더 L {dl:+6d} R {dr:+6d} | 거리 {odo.distance_m():+.3f} m  '
                            f'회전 {odo.angle_deg():+7.1f}°')
            summary = None
            warns = []
            if lidar is None:
                rows.append(' LiDAR 사용 안 함')
            else:
                summary, age, hz, npts = lidar.latest()
                if lidar.error:
                    rows.append(f' {lidar.error}')
                elif summary is None or age > LIDAR_STALE_S:
                    rows.append(' LiDAR 데이터 끊김')
                    summary = None
                else:
                    near = summary['nearest']
                    near_txt = '--' if near is None else f'{near[0]:.2f} m @ {near[1]:+4.0f}°'
                    rows.append(f' LiDAR 앞 {format_m(summary["front"])} 좌 {format_m(summary["left"])} '
                                f'우 {format_m(summary["right"])} 뒤 {format_m(summary["back"])} m | '
                                f'최근접 {near_txt} | {hz:4.1f} Hz')
            if now < ime_warn_until:
                warns.append('한글 입력 감지 → 영문으로 바꾸세요')
            if t_enc is not None and now - t_enc > ENC_STALE_S:
                warns.append(f'엔코더 데이터 {now - t_enc:.1f} s 끊김')
            rows.append(' ⚠ ' + ' / '.join(warns) if warns else '')

            out = f'\x1b[{drawn}F' if drawn else ''
            sys.stdout.write(out + ''.join('\x1b[2K' + r + '\n' for r in rows))
            sys.stdout.flush()
            drawn = len(rows)

            if log is not None:
                ll, rr = odo.last if odo.last else ('', '')
                s = summary or {}
                log.writerow([f'{now - t_start:.2f}', f'{v:.3f}', f'{w:.3f}', ll, rr,
                              f'{odo.distance_m():.4f}', f'{odo.angle_deg():.2f}',
                              *[('' if s.get(k) is None else f'{s[k]:.3f}')
                                for k in ('front', 'left', 'right', 'back')]])
    finally:
        # FR-10: 어떤 경로로 끝나든 정지 -> 터미널 복구
        try:
            ser.write(b'V 0 0\n')
            ser.flush()
        except Exception:
            pass
        termios.tcsetattr(fd, termios.TCSADRAIN, old_term)
        sys.stdout.write('\x1b[?25h')
        sys.stdout.flush()
        if lidar is not None:
            lidar.close()
        try:
            ser.close()
        except Exception:
            pass
        if log_file is not None:
            log_file.close()
        print('정지 후 종료')


def keytest():
    """T-2: 키를 누르고 있을 때 첫 반복 지연과 반복 간격을 잰다."""
    if not sys.stdin.isatty():
        raise Fatal('터미널에서 직접 실행하세요')
    print('w 를 2~3 초 누르고 있다가 떼세요. 3번 정도 반복한 뒤 q.')
    fd = sys.stdin.fileno()
    old_term = termios.tcgetattr(fd)
    firsts, repeats, prev = [], [], None
    tty.setcbreak(fd)
    try:
        burst_i = 0
        while True:
            if not select.select([fd], [], [], 0.5)[0]:
                continue
            now = time.monotonic()
            for ch in os.read(fd, 1024).decode(errors='ignore'):
                if ch.lower() == 'q':
                    return _keytest_report(firsts, repeats)
                if ch.lower() != 'w':
                    continue
                if prev is None or now - prev > 1.0:
                    burst_i = 0
                    print('\n누름', end='', flush=True)
                else:
                    burst_i += 1
                    (firsts if burst_i == 1 else repeats).append(now - prev)
                    print(f' {1000 * (now - prev):.0f}', end='', flush=True)
                prev = now
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, old_term)


def _keytest_report(firsts, repeats):
    print()
    if not firsts or not repeats:
        print('측정값이 부족합니다. w 를 더 길게 누르세요.')
        return
    first = max(firsts)
    rep = sorted(repeats)[len(repeats) // 2]
    hold = first + 0.1
    rhold = max(0.15, 3 * rep)
    print(f'첫 반복 지연 최대 {first * 1000:.0f} ms, 반복 간격 중앙값 {rep * 1000:.0f} ms')
    print(f'권장: --hold {hold:.2f} --repeat-hold {rhold:.2f}  (현재 기본 {FIRST_HOLD_S} / {REPEAT_HOLD_S})')
    if hold > 0.5:
        print('주의: 첫 지연이 길어 짧게 눌렀다 뗄 때 0.5 s 안에 안 멈춥니다 (T-3). '
              'macOS 설정 > 키보드 > "반복 지연 시간"을 짧게 하세요.')


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('port_pos', nargs='?', metavar='PORT', help='아두이노 포트 (--port 와 같음, 예전 사용법 호환)')
    ap.add_argument('--port', help='아두이노 포트 (없으면 자동 탐색)')
    ap.add_argument('--lidar', help='LiDAR 포트 (없으면 자동 탐색)')
    ap.add_argument('--no-lidar', action='store_true', help='LiDAR 를 쓰지 않음')
    ap.add_argument('--lidar-yaw', type=float, default=LIDAR_YAW_DEG,
                    help='LiDAR 0° 가 로봇 기준 몇 도인지 (반시계 +, 기본 %(default)s)')
    ap.add_argument('--hold', type=float, default=FIRST_HOLD_S, help='처음 누른 뒤 유지 시간 s (기본 %(default)s)')
    ap.add_argument('--repeat-hold', type=float, default=REPEAT_HOLD_S,
                    help='키 반복이 끊겼다고 볼 시간 s (기본 %(default)s)')
    ap.add_argument('--log', help='CSV 기록 파일')
    ap.add_argument('--keytest', action='store_true', help='T-2 키 반복 측정만 하고 끝냄')
    args = ap.parse_args(argv)
    args.port = args.port or args.port_pos
    try:
        if args.keytest:
            keytest()
        else:
            run(args)
    except Fatal as e:
        print(f'\n오류: {e}')
        return 1
    except KeyboardInterrupt:
        pass
    return 0


if __name__ == '__main__':
    sys.exit(main())
