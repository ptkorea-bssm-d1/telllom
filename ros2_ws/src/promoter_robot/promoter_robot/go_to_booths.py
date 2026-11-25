"""부스 좌표 목록을 순서대로 Nav2 에 보내는 스크립트 (docs/04-autonomy.md 3절 7단계, 5절).

막히거나(Nav2 실패) 제한 시간을 넘기면 그 자리에서 멈추고 종료한다 ("막히면 실패 처리 후 정지").

실행 예:
  ros2 run promoter_robot go_to_booths A B              # A -> B 순서로
  ros2 run promoter_robot go_to_booths --all            # 파일 순서대로 전부
  ros2 run promoter_robot go_to_booths --init 0 0 0 A   # 시작 위치를 지정하고 A 로
  ros2 run promoter_robot go_to_booths --booths ~/booths.yaml --list
"""
import argparse
import math
import os
import sys
import time

import yaml


def default_booths_file():
    try:
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('promoter_robot'), 'config', 'booths.yaml')
    except Exception:
        return 'booths.yaml'


def load_booths(path):
    """booths.yaml -> {이름: (x, y, yaw_deg)} (파일 순서 유지)"""
    with open(os.path.expanduser(path)) as f:
        data = yaml.safe_load(f) or {}
    booths = {}
    for name, v in (data.get('booths') or {}).items():
        booths[str(name)] = (float(v['x']), float(v['y']), float(v.get('yaw_deg', 0.0)))
    return booths


def make_pose(nav, x, y, yaw_deg):
    from geometry_msgs.msg import PoseStamped
    yaw = math.radians(yaw_deg)
    p = PoseStamped()
    p.header.frame_id = 'map'
    p.header.stamp = nav.get_clock().now().to_msg()
    p.pose.position.x = x
    p.pose.position.y = y
    p.pose.orientation.z = math.sin(yaw / 2.0)
    p.pose.orientation.w = math.cos(yaw / 2.0)
    return p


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
    ap = argparse.ArgumentParser(description='부스 순차 이동 (Nav2)')
    ap.add_argument('names', nargs='*', help='가야 할 부스 이름 (순서대로)')
    ap.add_argument('--all', action='store_true', help='파일에 있는 부스를 순서대로 전부')
    ap.add_argument('--booths', default=default_booths_file(), help='부스 좌표 yaml')
    ap.add_argument('--init', nargs=3, type=float, metavar=('X', 'Y', 'YAW_DEG'),
                    help='AMCL 초기 위치 지정 (안 주면 RViz 2D Pose Estimate 로 이미 맞췄다고 봄)')
    ap.add_argument('--timeout', type=float, default=120.0, help='부스 하나당 제한 시간 [s]')
    ap.add_argument('--wait', type=float, default=0.0, help='도착 후 다음 부스로 가기 전 대기 [s]')
    ap.add_argument('--list', action='store_true', help='부스 목록만 출력')
    full = list(sys.argv if argv is None else ['prog'] + list(argv))
    args = ap.parse_args(_strip_ros_args(full)[1:])

    booths = load_booths(args.booths)
    if args.list:
        for n, (x, y, yaw) in booths.items():
            print(f'{n}: x={x:.2f} y={y:.2f} yaw={yaw:.0f}deg')
        return 0
    names = list(booths) if args.all else args.names
    if not names:
        ap.error('부스 이름을 주거나 --all 을 쓰세요 (--list 로 목록 확인)')
    unknown = [n for n in names if n not in booths]
    if unknown:
        ap.error(f'{args.booths} 에 없는 부스: {unknown}')

    import rclpy
    from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

    rclpy.init(args=full)
    nav = BasicNavigator()
    try:
        if args.init:
            nav.setInitialPose(make_pose(nav, *args.init))
        nav.waitUntilNav2Active()   # 기본: amcl 이 활성화될 때까지 기다림

        for name in names:
            x, y, yaw = booths[name]
            nav.info(f'[{name}] 이동 시작 -> x={x:.2f} y={y:.2f} yaw={yaw:.0f}')
            nav.goToPose(make_pose(nav, x, y, yaw))
            start = time.monotonic()
            while not nav.isTaskComplete():
                fb = nav.getFeedback()
                if fb is not None and hasattr(fb, 'distance_remaining'):
                    print(f'\r  남은 거리 {fb.distance_remaining:5.2f} m', end='', flush=True)
                if time.monotonic() - start > args.timeout:
                    print()
                    nav.error(f'[{name}] {args.timeout:.0f}s 초과 -> 취소하고 정지')
                    nav.cancelTask()
                    break
                time.sleep(0.5)
            print()
            result = nav.getResult()
            if result != TaskResult.SUCCEEDED:
                nav.error(f'[{name}] 실패 ({result}) -> 정지하고 종료')
                return 1
            nav.info(f'[{name}] 도착')
            if args.wait > 0:
                time.sleep(args.wait)
        nav.info('모든 부스 완료')
        return 0
    except KeyboardInterrupt:
        nav.cancelTask()
        return 130
    finally:
        rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
