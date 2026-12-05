"""Bring up the simulated Arctos arm: Gazebo Sim, ros2_control, MoveIt and RViz.

    ros2 launch arctos_bringup sim_robot.launch.py [use_rviz:=true] [headless:=false]

Includes:
  - arctos_description/gazebo.launch.py: Gazebo Sim, the robot with gz_ros2_control and
    the controllers from config/real_controllers.yaml
  - arctos_moveit_config/move_group.launch.py and moveit_rviz.launch.py, on sim time
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter


def include(package, launch_file, **kwargs):
    """Include a launch file from another package's launch directory."""
    return IncludeLaunchDescription(
        os.path.join(get_package_share_directory(package), 'launch', launch_file), **kwargs)


def generate_launch_description():
    """Declare the arguments and include Gazebo, MoveIt and RViz."""
    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='true',
                              description='Start RViz with the MoveIt MotionPlanning panel.'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true: Gazebo server only, no Gazebo GUI.'),
        include('arctos_description', 'gazebo.launch.py',
                launch_arguments={'headless': LaunchConfiguration('headless')}.items()),
        # move_group's launch has no use_sim_time argument; set it for everything in the group.
        GroupAction([
            SetParameter(name='use_sim_time', value=True),
            include('arctos_moveit_config', 'move_group.launch.py'),
            include('arctos_moveit_config', 'moveit_rviz.launch.py',
                    condition=IfCondition(LaunchConfiguration('use_rviz'))),
        ]),
    ])
