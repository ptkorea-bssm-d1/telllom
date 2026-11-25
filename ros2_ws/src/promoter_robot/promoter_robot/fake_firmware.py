"""가짜 펌웨어: 부품 없이 serial_bridge / teleop.py 를 시험하기 위한 Arduino 흉내.

가상 시리얼 포트(pty)를 열고 robot_base.ino 와 같은 규약으로 동작한다.
  - "V v w" 를 받으면 바퀴가 명령 속도로 즉시 돈다고 보고 카운트를 적분
  - 500 ms 동안 명령이 없으면 정지
  - 100 ms 마다 "O L R" 송신
ROS 가 필요 없다 (pyserial 도 필요 없음, Linux/macOS).

실행:
  python3 fake_firmware.py            # 출력되는 /dev/pts/N (macOS: /dev/ttysNNN) 을 포트로 사용
  ros2 run promoter_robot fake_firmware --link /tmp/fake_robot
"""
import argparse
import math
import os
import pty
import select
import sys
import time
import tty

GEAR_RATIO, WHEEL_RADIUS, TRACK_WIDTH, ENC_CPR = 24.0, 0.075, 0.30, 38.0
CMD_TIMEOUT, PRINT_PERIOD = 0.5, 0.1


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--link', help='pty 경로를 가리키는 심볼릭 링크를 만든다 (예: /tmp/fake_robot)')
    ap.add_argument('--slip', type=float, default=1.0, help='실제 이동 비율 (1.0 = 명령대로)')
    ap.add_argument('--verbose', action='store_true')
    args = ap.parse_args(argv)

    master, slave = pty.openpty()
    tty.setraw(slave)
    path = os.ttyname(slave)
    if args.link:
        if os.path.islink(args.link):
            os.remove(args.link)
        os.symlink(path, args.link)
        print(f'fake firmware on {path} (link: {args.link})', flush=True)
    else:
        print(f'fake firmware on {path}', flush=True)

    k = GEAR_RATIO * ENC_CPR / (2.0 * math.pi * WHEEL_RADIUS)  # count/m
    cnt_l = cnt_r = 0.0
    v = w = 0.0
    last_cmd = 0.0
    last_t = last_print = time.monotonic()
    buf = b''
    try:
        while True:
            r, _, _ = select.select([master], [], [], 0.01)
            if r:
                try:
                    buf += os.read(master, 1024)
                except OSError:
                    buf = b''
                *lines, buf = buf.split(b'\n')
                for line in lines:
                    parts = line.decode(errors='ignore').split()
                    if len(parts) == 3 and parts[0] == 'V':
                        try:
                            v, w = float(parts[1]), float(parts[2])
                            last_cmd = time.monotonic()
                            if args.verbose:
                                print(f'cmd v={v:+.3f} w={w:+.3f}', flush=True)
                        except ValueError:
                            pass
            now = time.monotonic()
            if now - last_cmd > CMD_TIMEOUT:
                v = w = 0.0
            dt = now - last_t
            last_t = now
            cnt_l += (v - w * TRACK_WIDTH / 2.0) * k * dt * args.slip
            cnt_r += (v + w * TRACK_WIDTH / 2.0) * k * dt * args.slip
            if now - last_print >= PRINT_PERIOD:
                last_print = now
                try:
                    os.write(master, f'O {int(cnt_l)} {int(cnt_r)}\r\n'.encode())
                except OSError:
                    pass
    except KeyboardInterrupt:
        pass
    finally:
        if args.link and os.path.islink(args.link):
            os.remove(args.link)
    return 0


if __name__ == '__main__':
    sys.exit(main())
