"""teleop.py / rplidar_c1.py 계산 검증 (보드·LiDAR 없이). 숫자는 docs/02-firmware.md 4절, 05 7절.

  pip3 install pyserial pytest && python3 -m pytest tests -q
"""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

import rplidar_c1 as L  # noqa: E402
import teleop as T  # noqa: E402


# ---------------- LiDAR 패킷 ----------------
def test_node_roundtrip():
    b = L.encode_node(True, 47, 123.4375, 1.234)
    start, q, a, d = L.decode_node(b)
    assert (start, q) == (True, 47)
    assert a == pytest.approx(123.4375)
    assert d == pytest.approx(1.234, abs=0.00025)


def test_node_check_bits():
    b = bytearray(L.encode_node(False, 10, 10.0, 1.0))
    b[0] |= 0b11                      # S 와 !S 가 같으면 무효
    assert L.decode_node(bytes(b)) is None
    b = bytearray(L.encode_node(False, 10, 10.0, 1.0))
    b[1] &= 0xFE                      # C 비트 0 이면 무효
    assert L.decode_node(bytes(b)) is None


def _rev(n=360, d=1.0, start_angle=0.0):
    return b''.join(L.encode_node(i == 0, 30, start_angle + i * 360.0 / n, d) for i in range(n))


def test_parser_needs_descriptor_and_resyncs():
    p = L.ScanParser()
    assert p.feed(_rev()) == []                       # 머리말 전 데이터는 무시
    stream = b'\x00\x13garbage' + L.SCAN_DESCRIPTOR + _rev()[5 * 100:] + _rev() + b'\x07\x07' + _rev() + _rev()[:5]
    scans = []
    for i in range(0, len(stream), 37):              # 조각내서 넣어도 같아야 함
        scans += p.feed(stream[i:i + 37])
    assert len(scans) == 2                            # 첫 조각(시작 표시 없음)은 버림
    assert all(len(s) == 360 for s in scans)          # 쓰레기 2바이트 뒤에도 다시 맞춤
    assert p.bad_bytes > 0


def test_parser_skips_invalid_points():
    p = L.ScanParser()
    data = L.SCAN_DESCRIPTOR + L.encode_node(True, 30, 0, 1.0) + L.encode_node(False, 0, 1, 0.0) \
        + L.encode_node(False, 30, 2, 0.0) + L.encode_node(False, 30, 3, 2.0) + L.encode_node(True, 30, 0, 1.0)
    (scan,) = p.feed(data)
    assert [a for a, _ in scan] == [0, 3]


def test_summarize_directions():
    # LiDAR 각도는 시계 방향. 0°=앞, 90°(시계)=오른쪽, 270°(시계)=왼쪽
    pts = [(0.0, 1.0), (90.0, 2.0), (180.0, 3.0), (270.0, 0.5), (20.0, 0.03)]
    s = L.summarize(pts, yaw_deg=0.0, min_range=0.05)
    assert s['front'] == 1.0 and s['right'] == 2.0 and s['back'] == 3.0 and s['left'] == 0.5
    assert s['nearest'][0] == 0.5 and s['nearest'][1] == pytest.approx(90.0)   # 왼쪽 = 로봇 기준 +90°


def test_summarize_yaw_offset():
    # LiDAR 0° 가 로봇 왼쪽(+90°)을 보도록 달았으면, LiDAR 90°(시계) 가 로봇 앞
    s = L.summarize([(90.0, 1.5)], yaw_deg=90.0)
    assert s['front'] == 1.5 and s['nearest'][1] == pytest.approx(0.0)


def test_summarize_front_sector_edges():
    s = L.summarize([(29.0, 1.0), (331.0, 1.1)])      # 로봇 기준 -29°, +29° → 둘 다 앞
    assert s['front'] == 1.0 and s['left'] is None and s['right'] is None


def test_find_ports_dedupes_same_device(monkeypatch):
    """macOS: CP2102N 하나가 usbserial-1120 과 SLAB_USBtoUART 두 이름으로 보임 (실물 확인)."""
    class P:
        def __init__(self, device, vid=None, pid=None, serial_number=None, location=None):
            self.device, self.vid, self.pid = device, vid, pid
            self.serial_number, self.location = serial_number, location
    sn = 'baf2e6b99e5df0118db953401045c30f'
    ports = [P('/dev/cu.SLAB_USBtoUART', 0x10C4, 0xEA60, sn, '1-1.2'),
             P('/dev/cu.usbserial-1120', 0x10C4, 0xEA60, sn, '1-1.2'),
             P('/dev/cu.usbmodem1101', 0x2341, 0x0043, '7563', '1-1.1'),
             P('/dev/cu.Bluetooth-Incoming-Port')]
    monkeypatch.setattr(L.list_ports, 'comports', lambda: ports)
    assert L.find_serial_ports() == (['/dev/cu.usbmodem1101'], ['/dev/cu.usbserial-1120'])


# ---------------- 텔레옵 ----------------
def test_geometry_matches_firmware_doc():
    assert 1 / T.M_PER_COUNT == pytest.approx(1935, rel=1e-3)          # 1 m ≈ 1935 count


def test_odometer_numbers_from_docs():
    o = T.Odometer()
    o.update(100, 100)                     # 기준점
    o.update(100 + 1935, 100 + 1935)
    assert o.distance_m() == pytest.approx(1.0, rel=1e-3)
    assert o.angle_deg() == pytest.approx(0.0)
    o.reset()
    o.update(100 + 1935 - 456, 100 + 1935 + 456)                         # 제자리 좌회전 90°
    assert o.angle_deg() == pytest.approx(90.0, abs=0.2)
    assert o.distance_m() == pytest.approx(0.0)
    o.reset()
    o.update(100 + 1935 - 456 + 912, 100 + 1935 + 456)                    # 왼쪽 바퀴만 1회전
    assert o.distance_m() == pytest.approx(0.471 / 2, rel=1e-2)


def test_odometer_counts_past_360():
    o = T.Odometer()
    o.update(0, 0)
    o.update(-1824, 1824)                  # ±912 = 180° → ±1824 = 360°
    assert o.angle_deg() == pytest.approx(360.0, abs=0.5)


def test_drive_hold_and_release():
    d = T.Drive(first_hold=0.5, repeat_hold=0.25)
    assert d.command(0.0) == (0.0, 0.0)
    d.press('w', 0.0)
    assert d.command(0.0) == (pytest.approx(0.1), 0.0)                  # 1단 0.1 m/s (SR-1)
    assert d.command(0.45) != (0.0, 0.0)                                 # 반복 시작 전엔 0.5 s 유지
    for t in (0.4, 0.43, 0.46, 0.49):                                    # OS 키 반복
        d.press('w', t)
    assert d.command(0.70) != (0.0, 0.0)
    assert d.command(0.75) == (0.0, 0.0)                                  # 뗀 뒤 0.25 s 에 정지 (T-3 ≤ 0.5 s)


def test_drive_tap_stops_within_half_second():
    d = T.Drive()
    d.press('a', 1.0)
    assert d.command(1.0)[1] > 0                                         # a = 좌회전 (w +)
    assert d.command(1.0 + T.FIRST_HOLD_S + 0.01) == (0.0, 0.0)
    assert T.FIRST_HOLD_S <= 0.5


def test_drive_stop_key_and_limits():
    d = T.Drive()
    d.level = '3'
    d.press('x', 0.0)
    assert d.command(0.0) == (pytest.approx(-0.3), 0.0)
    d.press('d', 0.01)
    v, w = d.command(0.01)
    assert v == 0.0 and w == pytest.approx(-T.MAX_ANG)
    d.stop()
    assert d.command(0.02) == (0.0, 0.0)
    for lvl in T.SPEED_LEVELS:                                           # FR-4: 어떤 단계도 상한 이하
        d.level = lvl
        lin, ang = d.speeds()
        assert lin <= T.MAX_LIN and ang <= T.MAX_ANG
        # 바퀴 한쪽 최대 속도 (제자리 회전) ≤ 선속도 상한
        assert ang * T.TRACK_WIDTH / 2 <= T.MAX_LIN


def test_parse_counts():
    assert T.parse_counts('O 12 -34\r') == (12, -34)
    assert T.parse_counts('O 1') is None
    assert T.parse_counts('X 1 2') is None


def test_constants_match_other_files():
    """TRACK_WIDTH 등 4곳(펌웨어·robot.yaml·urdf·teleop)이 같은지 (docs/05 6절)."""
    root = os.path.join(os.path.dirname(__file__), '..')
    ino = open(os.path.join(root, 'robot_base', 'robot_base.ino')).read()
    pkg = os.path.join(root, 'ros2_ws', 'src', 'promoter_robot')
    yaml_txt = open(os.path.join(pkg, 'config', 'robot.yaml')).read()
    urdf = open(os.path.join(pkg, 'urdf', 'robot.urdf.xacro')).read()

    import re

    def num(pattern, text):
        m = re.search(pattern, text)
        assert m, pattern
        return float(m.group(1))

    assert num(r'TRACK_WIDTH\s*=\s*([\d.]+)', ino) == T.TRACK_WIDTH
    assert num(r'WHEEL_RADIUS\s*=\s*([\d.]+)', ino) == T.WHEEL_RADIUS
    assert num(r'ENC_CPR\s*=\s*([\d.]+)', ino) == T.ENC_CPR
    assert num(r'GEAR_RATIO\s*=\s*([\d.]+)', ino) == T.GEAR_RATIO
    assert num(r'track_width:\s*([\d.]+)', yaml_txt) == T.TRACK_WIDTH
    assert num(r'wheel_radius:\s*([\d.]+)', yaml_txt) == T.WHEEL_RADIUS
    assert num(r'max_linear:\s*([\d.]+)', yaml_txt) == T.MAX_LIN
    assert num(r'max_angular:\s*([\d.]+)', yaml_txt) == T.MAX_ANG
    assert num(r'name="track_width"\s+value="([\d.]+)"', urdf) == T.TRACK_WIDTH
    assert num(r'name="wheel_radius"\s+value="([\d.]+)"', urdf) == T.WHEEL_RADIUS
    assert math.radians(T.LIDAR_YAW_DEG) == num(r'name="laser_yaw"\s+value="([-\d.]+)"', urdf)
