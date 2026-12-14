"""Launch the full stack. Same file for simulation and the real robot (your sim must publish
/scan, /imu/data and consume /cmd_vel). Teleop runs separately:
  ros2 run falak_teleop teleop_keyboard.

  ros2 launch falak_bringup bringup.launch.py use_sim_time:=true
  ros2 launch falak_bringup bringup.launch.py scoring:=false     # on hardware if you prefer
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('falak_bringup'), 'config', 'falak.yaml')
    desc = os.path.join(get_package_share_directory('falak_description'), 'launch', 'description.launch.py')
    sim = {'use_sim_time': LaunchConfiguration('use_sim_time')}

    def node(pkg, exe, **kw):
        return Node(package=pkg, executable=exe, output='screen', parameters=[cfg, sim], **kw)

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('scoring', default_value='true'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(desc)),
        node('falak_localization', 'lidar_imu_localizer'),
        Node(package='falak_scoring', executable='scoring_node', output='screen', parameters=[cfg, sim],
             condition=IfCondition(LaunchConfiguration('scoring'))),
    ])
