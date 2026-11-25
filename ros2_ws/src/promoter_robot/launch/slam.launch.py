"""지도 작성 (SLAM Toolbox, online async). bringup.launch.py 가 따로 실행 중이어야 한다.

  ros2 launch promoter_robot slam.launch.py
  (텔레옵으로 체육관을 한 바퀴 돈 뒤)
  ros2 run nav2_map_server map_saver_cli -f ~/maps/gym     # gym.yaml + gym.pgm
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from promoter_robot.param_patch import patch_file


def _setup(context):
    slam_share = get_package_share_directory('slam_toolbox')
    base = os.path.join(slam_share, 'config', 'mapper_params_online_async.yaml')
    overrides = LaunchConfiguration('overrides').perform(context)
    params, changes = patch_file(base, overrides, prefix='promoter_slam_')
    msgs = [LogInfo(msg=f'[promoter] slam params: {params}')]
    msgs += [LogInfo(msg=f'[promoter]   {p}: {old} -> {new}') for p, old, new in changes]
    return msgs + [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_share, 'launch', 'online_async_launch.py')),
        launch_arguments={
            'slam_params_file': params,
            'use_sim_time': LaunchConfiguration('use_sim_time').perform(context),
        }.items())]


def generate_launch_description():
    pkg = get_package_share_directory('promoter_robot')
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('overrides', default_value=os.path.join(pkg, 'config', 'slam_overrides.yaml')),
        OpaqueFunction(function=_setup),
    ])
