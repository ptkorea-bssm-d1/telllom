"""저장 지도 + AMCL 위치 추정 + Nav2. bringup.launch.py 가 따로 실행 중이어야 한다.

  ros2 launch promoter_robot nav.launch.py map:=$HOME/maps/gym.yaml
  ros2 launch promoter_robot nav.launch.py map:=$HOME/maps/gym.yaml rviz:=true
그 다음 RViz 에서 "2D Pose Estimate" 로 시작 위치를 맞추고 "Nav2 Goal" 또는 go_to_booths.

Nav2 파라미터는 설치된 nav2_bringup 의 기본 파일 + config/nav2_overrides.yaml (param_patch.py).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

from promoter_robot.param_patch import patch_file


def _setup(context):
    nav2_share = get_package_share_directory('nav2_bringup')
    base = os.path.join(nav2_share, 'params', 'nav2_params.yaml')
    overrides = LaunchConfiguration('overrides').perform(context)
    params, changes = patch_file(base, overrides, prefix='promoter_nav2_')
    use_sim_time = LaunchConfiguration('use_sim_time').perform(context)

    actions = [LogInfo(msg=f'[promoter] nav2 params: {params}')]
    actions += [LogInfo(msg=f'[promoter]   {p}: {old} -> {new}') for p, old, new in changes]
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'map': LaunchConfiguration('map').perform(context),
            'params_file': params,
            'use_sim_time': use_sim_time,
            'slam': 'False',
            'autostart': 'True',
        }.items()))
    if LaunchConfiguration('rviz').perform(context).lower() == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2_share, 'launch', 'rviz_launch.py')),
            launch_arguments={'use_sim_time': use_sim_time}.items()))
    return actions


def generate_launch_description():
    pkg = get_package_share_directory('promoter_robot')
    return LaunchDescription([
        DeclareLaunchArgument('map', description='저장 지도 yaml (map_saver_cli 결과)'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('overrides', default_value=os.path.join(pkg, 'config', 'nav2_overrides.yaml')),
        OpaqueFunction(function=_setup),
    ])
