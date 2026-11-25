"""현재 로봇 위치(map 기준)를 부스 좌표로 저장한다 (docs/04-autonomy.md 4절).

현장에서: 텔레옵으로 로봇을 부스 앞에 세우고 방향을 맞춘 뒤
  ros2 run promoter_robot save_booth 3 --file ~/booths.yaml
-> ~/booths.yaml 의 booths.3 에 x, y, yaw_deg 가 기록된다 (있으면 덮어씀).
AMCL(또는 SLAM)이 돌고 있어 map -> base_footprint TF 가 있어야 한다.
"""
import argparse
import math
import os
import sys

import yaml

from promoter_robot.diff_drive import quaternion_to_yaw


def _strip_ros_args(argv):
    """'--ros-args ... [--]' 구간을 뺀 인자 (rclpy 가 없어도 동작)."""
    try:
        from rclpy.utilities import remove_ros_args
        return remove_ros_args(args=argv)
    except ImportError:
        if '--ros-args' not in argv:
            return argv
        i = argv.index('--ros-args')
        rest = argv[i + 1:]
        return argv[:i] + (rest[rest.index('--') + 1:] if '--' in rest else [])


def main(argv=None):
    ap = argparse.ArgumentParser(description='현재 위치를 부스 좌표로 저장')
    ap.add_argument('name', help='부스 이름 (예: 1, A)')
    ap.add_argument('--file', default='~/booths.yaml', help='저장할 yaml (기본 ~/booths.yaml)')
    ap.add_argument('--map-frame', default='map')
    ap.add_argument('--base-frame', default='base_footprint')
    full = list(sys.argv if argv is None else ['prog'] + list(argv))
    args = ap.parse_args(_strip_ros_args(full)[1:])

    import rclpy
    from rclpy.duration import Duration
    from rclpy.node import Node
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener

    rclpy.init(args=full)
    node = Node('save_booth')
    buf = Buffer()
    _listener = TransformListener(buf, node)  # noqa: F841  참조를 유지해야 구독이 살아 있음
    try:
        deadline = node.get_clock().now() + Duration(seconds=5.0)
        tf = None
        while rclpy.ok() and node.get_clock().now() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if buf.can_transform(args.map_frame, args.base_frame, Time()):
                tf = buf.lookup_transform(args.map_frame, args.base_frame, Time())
                break
        if tf is None:
            print(f'{args.map_frame} -> {args.base_frame} TF 를 5초 안에 못 받음 (AMCL/SLAM 실행 중인지 확인)')
            return 1
        t, q = tf.transform.translation, tf.transform.rotation
        yaw = math.degrees(quaternion_to_yaw(q.x, q.y, q.z, q.w))

        path = os.path.expanduser(args.file)
        data = {}
        if os.path.exists(path):
            with open(path) as f:
                data = yaml.safe_load(f) or {}
        data.setdefault('booths', {})
        data['booths'] = data['booths'] or {}
        data['booths'][args.name] = {'x': round(t.x, 3), 'y': round(t.y, 3), 'yaw_deg': round(yaw, 1)}
        with open(path, 'w') as f:
            yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
        print(f'saved booth {args.name}: x={t.x:.3f} y={t.y:.3f} yaw={yaw:.1f}deg -> {path}')
        return 0
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
