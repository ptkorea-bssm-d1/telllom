"""로봇 기본 구동: URDF(TF) + 시리얼 브리지(/cmd_vel <-> 보드, /odom) + LiDAR(/scan).

  ros2 launch promoter_robot bringup.launch.py                         # 실기
  ros2 launch promoter_robot bringup.launch.py port:=/dev/ttyACM1 lidar_port:=/dev/ttyUSB0
  ros2 launch promoter_robot bringup.launch.py fake:=true use_lidar:=false   # 부품 없이 (가짜 펌웨어)
"""
import os

from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, TimerAction
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

FAKE_LINK = '/tmp/promoter_fake_robot'


def _setup(context):
    pkg = get_package_share_directory('promoter_robot')
    fake = LaunchConfiguration('fake').perform(context).lower() == 'true'
    use_lidar = LaunchConfiguration('use_lidar').perform(context).lower() == 'true'
    port = LaunchConfiguration('port').perform(context)
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context).lower() == 'true'

    actions = []
    bridge_overrides = {'use_sim_time': use_sim_time}
    if fake:
        actions.append(ExecuteProcess(
            cmd=['ros2', 'run', 'promoter_robot', 'fake_firmware', '--link', FAKE_LINK],
            output='screen', name='fake_firmware'))
        bridge_overrides['port'] = FAKE_LINK
    elif port:
        bridge_overrides['port'] = port

    bridge = Node(
        package='promoter_robot', executable='serial_bridge', name='serial_bridge', output='screen',
        parameters=[os.path.join(pkg, 'config', 'robot.yaml'), bridge_overrides])
    # 가짜 펌웨어가 pty 를 만들 시간을 준다
    actions.append(TimerAction(period=1.0, actions=[bridge]) if fake else bridge)

    if use_lidar:
        try:
            get_package_share_directory('sllidar_ros2')
            actions.append(Node(
                package='sllidar_ros2', executable='sllidar_node', name='sllidar_node', output='screen',
                parameters=[{
                    'channel_type': 'serial',
                    'serial_port': LaunchConfiguration('lidar_port').perform(context),
                    'serial_baudrate': 460800,          # C1 (docs/03-lidar.md)
                    'frame_id': 'laser',                # urdf 의 laser 링크
                    'inverted': False,
                    'angle_compensate': True,
                    'scan_mode': 'Standard',            # [?] sllidar_c1_launch.py 와 비교 확인
                    'use_sim_time': use_sim_time,
                }]))
        except PackageNotFoundError:
            actions.append(LogInfo(msg='[promoter] sllidar_ros2 가 없어 LiDAR 를 띄우지 않음 '
                                       '(docs/03-lidar.md 2절대로 빌드하거나 use_lidar:=false)'))
    return actions


def generate_launch_description():
    pkg = get_package_share_directory('promoter_robot')
    xacro_file = os.path.join(pkg, 'urdf', 'robot.urdf.xacro')
    robot_description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='', description='보드 시리얼 포트 (빈 값이면 config/robot.yaml)'),
        DeclareLaunchArgument('lidar_port', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('use_lidar', default_value='true'),
        DeclareLaunchArgument('fake', default_value='false', description='가짜 펌웨어로 실행 (부품 없이 시험)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='screen',
             parameters=[{'robot_description': robot_description,
                          'use_sim_time': LaunchConfiguration('use_sim_time')}]),
        OpaqueFunction(function=_setup),
    ])
