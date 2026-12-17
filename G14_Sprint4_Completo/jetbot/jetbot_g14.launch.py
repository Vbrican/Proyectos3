"""Arranca el driver del JetBot sin Nav2, en el namespace del G14."""
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import PushRosNamespace, SetRemap
from ament_index_python.packages import get_package_share_directory
from pathlib import Path


def generate_launch_description():
    launch_file = Path(get_package_share_directory('jetbot_pro_ros2')) / 'launch' / 'jetbot.py'
    return LaunchDescription([GroupAction([
        PushRosNamespace('robot14'),
        SetRemap(src='/cmd_vel', dst='/robot14/cmd_vel'),
        SetRemap(src='cmd_vel', dst='/robot14/cmd_vel'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_file))),
    ])])
