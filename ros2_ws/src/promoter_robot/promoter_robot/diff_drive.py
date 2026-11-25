"""ROS 없이 테스트할 수 있는 순수 계산 부분: 시리얼 규약 + 차동구동 오도메트리.

규약 (docs/02-firmware.md 2절)
  PC -> 보드: "V <v m/s> <w rad/s>\\n"
  보드 -> PC: "O <왼쪽 누적카운트> <오른쪽 누적카운트>\\n"  (모터축 기준, 100 ms 마다)
"""
import math
from dataclasses import dataclass
from typing import Optional, Tuple


def format_cmd(v: float, w: float) -> bytes:
    return f'V {v:.3f} {w:.3f}\n'.encode()


def parse_counts(line: str) -> Optional[Tuple[int, int]]:
    """'O 12 -34' -> (12, -34). 형식이 틀리면 None."""
    parts = line.strip().split()
    if len(parts) != 3 or parts[0] != 'O':
        return None
    try:
        return int(parts[1]), int(parts[2])
    except ValueError:
        return None


def int32_diff(new: int, old: int) -> int:
    """Arduino long(32bit) 누적값의 차이. 오버플로가 나도 올바른 차이를 준다."""
    d = (new - old) & 0xFFFFFFFF
    return d - (1 << 32) if d >= (1 << 31) else d


@dataclass
class DriveGeometry:
    wheel_radius: float = 0.075   # m
    track_width: float = 0.30     # m  [?] 실측 필요
    gear_ratio: float = 24.0
    enc_cpr: float = 38.0         # 모터축 1회전 카운트 [?] 펄스 수 미확인

    @property
    def counts_per_wheel_rev(self) -> float:
        return self.enc_cpr * self.gear_ratio            # 912

    @property
    def meters_per_count(self) -> float:
        return 2.0 * math.pi * self.wheel_radius / self.counts_per_wheel_rev  # 약 5.167e-4

    def wheel_angle(self, counts: int) -> float:
        """누적 카운트 -> 바퀴 회전각 [rad] (joint_states 용)."""
        return counts / self.counts_per_wheel_rev * 2.0 * math.pi


class DiffDriveOdometry:
    """누적 카운트를 받아 (x, y, yaw)와 속도를 적분한다.

    첫 카운트는 기준점으로만 쓴다 (Uno 는 포트를 열 때 리셋돼 0부터 다시 센다).
    """

    def __init__(self, geom: DriveGeometry):
        self.geom = geom
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.w = 0.0
        self._prev: Optional[Tuple[int, int]] = None
        self._prev_t: Optional[float] = None

    def reset_reference(self):
        """시리얼을 다시 열었을 때 호출. 위치는 유지하고 기준 카운트만 버린다."""
        self._prev = None
        self._prev_t = None
        self.v = self.w = 0.0

    def update(self, left: int, right: int, t: float) -> bool:
        """누적 카운트 갱신. 위치가 갱신되면 True (첫 호출은 기준점만 잡고 False)."""
        if self._prev is None:
            self._prev = (left, right)
            self._prev_t = t
            return False

        dl_c = int32_diff(left, self._prev[0])
        dr_c = int32_diff(right, self._prev[1])
        dt = t - self._prev_t
        self._prev = (left, right)
        self._prev_t = t

        m = self.geom.meters_per_count
        dl = dl_c * m
        dr = dr_c * m
        ds = (dl + dr) / 2.0
        dth = (dr - dl) / self.geom.track_width

        # 중점 적분 (호의 중간 방향으로 전진)
        mid = self.yaw + dth / 2.0
        self.x += ds * math.cos(mid)
        self.y += ds * math.sin(mid)
        self.yaw = math.atan2(math.sin(self.yaw + dth), math.cos(self.yaw + dth))

        if dt > 1e-6:
            self.v = ds / dt
            self.w = dth / dt
        return True


def yaw_to_quaternion(yaw: float) -> Tuple[float, float, float, float]:
    """(x, y, z, w)"""
    return 0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0)


def quaternion_to_yaw(x: float, y: float, z: float, w: float) -> float:
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
