"""ROS 없이 돌아가는 계산 검증. docs/02-firmware.md 4절의 숫자 예시와 맞춰 본다.

  cd ros2_ws/src/promoter_robot && python3 -m pytest test
"""
import math

import pytest

from promoter_robot.diff_drive import (
    DiffDriveOdometry,
    DriveGeometry,
    format_cmd,
    int32_diff,
    parse_counts,
    quaternion_to_yaw,
    yaw_to_quaternion,
)
from promoter_robot.param_patch import patch_params


def test_geometry_matches_doc():
    g = DriveGeometry()
    assert g.counts_per_wheel_rev == pytest.approx(912)
    assert g.meters_per_count == pytest.approx(5.167e-4, rel=1e-3)
    # k = 1935 count/m (문서 4절)
    assert 1.0 / g.meters_per_count == pytest.approx(1935, rel=1e-3)


def test_protocol():
    assert format_cmd(0.2, 0.5) == b'V 0.200 0.500\n'
    assert format_cmd(-0.1, 0) == b'V -0.100 0.000\n'
    assert parse_counts('O 12 -34\r') == (12, -34)
    assert parse_counts('O 1') is None
    assert parse_counts('X 1 2') is None
    assert parse_counts('O a b') is None
    assert parse_counts('') is None


def test_int32_wrap():
    assert int32_diff(5, 3) == 2
    assert int32_diff(-2147483648, 2147483647) == 1      # 오버플로
    assert int32_diff(2147483647, -2147483648) == -1


def test_first_sample_is_reference():
    o = DiffDriveOdometry(DriveGeometry())
    assert o.update(5000, -3000, 0.0) is False            # 리셋 전 값이 남아 있어도 기준점만 잡음
    assert (o.x, o.y, o.yaw) == (0, 0, 0)


def test_straight_one_wheel_rev():
    o = DiffDriveOdometry(DriveGeometry())
    o.update(0, 0, 0.0)
    o.update(912, 912, 1.0)
    assert o.x == pytest.approx(2 * math.pi * 0.075)     # 0.471 m
    assert o.y == pytest.approx(0)
    assert o.yaw == pytest.approx(0)
    assert o.v == pytest.approx(0.471, rel=1e-3)


def test_rotate_90deg_doc_example():
    # 문서 4절: dL = -456, dR = +456 -> 1.571 rad
    o = DiffDriveOdometry(DriveGeometry())
    o.update(0, 0, 0.0)
    o.update(-456, 456, 1.0)
    assert o.yaw == pytest.approx(math.pi / 2, rel=1e-3)
    assert o.x == pytest.approx(0, abs=1e-9)
    assert o.w == pytest.approx(math.pi / 2, rel=1e-3)


def test_arc_integration_matches_exact_circle():
    # 반지름 1 m 원을 따라 반 바퀴: 끝점은 (0, 2)
    g = DriveGeometry()
    o = DiffDriveOdometry(g)
    R, T = 1.0, g.track_width
    arc_l, arc_r = math.pi * (R - T / 2), math.pi * (R + T / 2)
    n = 200
    o.update(0, 0, 0.0)
    for i in range(1, n + 1):
        o.update(round(arc_l / g.meters_per_count * i / n), round(arc_r / g.meters_per_count * i / n), i * 0.05)
    assert o.x == pytest.approx(0, abs=0.01)
    assert o.y == pytest.approx(2.0, abs=0.01)
    assert abs(o.yaw) == pytest.approx(math.pi, abs=0.01)


def test_quaternion_roundtrip():
    for deg in (0, 45, 90, -135, 179):
        q = yaw_to_quaternion(math.radians(deg))
        assert math.degrees(quaternion_to_yaw(*q)) == pytest.approx(deg)
    assert yaw_to_quaternion(math.pi / 2)[2:] == pytest.approx((0.7071, 0.7071), rel=1e-3)


def test_param_patch_only_existing_keys():
    base = {
        'controller_server': {'ros__parameters': {'FollowPath': {'max_vel_x': 0.26, 'plugin': 'dwb'}}},
        'local_costmap': {'local_costmap': {'ros__parameters': {'robot_radius': 0.22}}},
        'velocity_smoother': {'ros__parameters': {'max_velocity': [0.26, 0.0, 1.0]}},
        'bt_navigator': {'ros__parameters': {'enable_stamped_cmd_vel': True}},
    }
    overrides = {
        'controller_server': {'max_vel_x': 0.3, 'vx_max': 0.3},     # vx_max 는 없으니 추가 안 됨
        'local_costmap': {'robot_radius': 0.25},
        'velocity_smoother': {'max_velocity': [0.3, 0.0, 1.0]},
        'not_a_node': {'x': 1},
        '*': {'enable_stamped_cmd_vel': False},
    }
    out, changes = patch_params(base, overrides)
    fp = out['controller_server']['ros__parameters']['FollowPath']
    assert fp == {'max_vel_x': 0.3, 'plugin': 'dwb'}
    assert out['local_costmap']['local_costmap']['ros__parameters']['robot_radius'] == 0.25
    assert out['velocity_smoother']['ros__parameters']['max_velocity'] == [0.3, 0.0, 1.0]
    assert out['bt_navigator']['ros__parameters']['enable_stamped_cmd_vel'] is False
    assert 'not_a_node' not in out
    assert len(changes) == 4
    assert base['local_costmap']['local_costmap']['ros__parameters']['robot_radius'] == 0.22  # 원본 불변
