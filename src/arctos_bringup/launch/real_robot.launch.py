"""Bring up the real Arctos arm: ros2_control, MoveIt, RViz and the Alexa interface.

    ros2 launch arctos_bringup real_robot.launch.py [use_rviz:=true] [use_remote:=true]

Includes:
  - arctos_hardware_interface/controller.launch.py: controller manager with
    ActuatorSystem over CAN and real_controllers.yaml (tuned arm_controller gains)
  - arctos_moveit_config/move_group.launch.py and moveit_rviz.launch.py
  - arctos_remote/alexa.launch.py (task server and Alexa interface)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration


def include(package, launch_file, **kwargs):
    """Include a launch file from another package's launch directory."""
    return IncludeLaunchDescription(
        os.path.join(get_package_share_directory(package), 'launch', launch_file), **kwargs)


def generate_launch_description():
    """Declare the arguments and include the real-robot launch files."""
    is_sim = LaunchConfiguration('is_sim')
    return LaunchDescription([
        DeclareLaunchArgument('is_sim', default_value='false',
                              description='false: real hardware over CAN.'),
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Start RViz with the MoveIt MotionPlanning panel.'),
        DeclareLaunchArgument('use_remote', default_value='true',
                              description='Start the task server and Alexa interface.'),
        include('arctos_hardware_interface', 'controller.launch.py',
                launch_arguments={'is_sim': is_sim}.items()),
        include('arctos_moveit_config', 'move_group.launch.py'),
        include('arctos_moveit_config', 'moveit_rviz.launch.py',
                condition=IfCondition(LaunchConfiguration('use_rviz'))),
        include('arctos_remote', 'alexa.launch.py',
                condition=IfCondition(LaunchConfiguration('use_remote'))),
    ])
