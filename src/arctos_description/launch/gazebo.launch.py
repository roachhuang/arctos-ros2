"""Run the Arctos arm in Gazebo Sim with its ros2_control controllers.

    ros2 launch arctos_description gazebo.launch.py [headless:=true] [world:=<file>]

Starts Gazebo Sim with the world, publishes the URDF (xacro is_sim:=true, so the arm and
gripper use gz_ros2_control/GazeboSimSystem), spawns the robot, bridges /clock, and once
the robot exists starts joint_state_broadcaster, arm_controller and gripper_controller
from arctos_bringup/config/real_controllers.yaml (the same controllers and gains as the
real arm). Everything runs on simulation time.
"""
import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler, SetEnvironmentVariable)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def spawner(controller):
    """Return a spawner node for one controller, on simulation time."""
    return Node(
        package='controller_manager',
        executable='spawner',
        arguments=[controller, '--controller-manager-timeout', '60'],
        parameters=[{'use_sim_time': True}],
        output='screen',
    )


def generate_launch_description():
    """Declare the arguments and start Gazebo, the robot and its controllers."""
    description_share = get_package_share_directory('arctos_description')
    bringup_share = get_package_share_directory('arctos_bringup')
    model = LaunchConfiguration('model')
    world = LaunchConfiguration('world')
    headless = LaunchConfiguration('headless')

    robot_description = ParameterValue(Command(['xacro ', model, ' is_sim:=true']), value_type=str)

    # Meshes are referenced as package://arctos_description/...; Gazebo resolves them from
    # the share directory's parent. The worlds folder holds the world files.
    resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=[os.path.join(bringup_share, 'worlds'), ':',
               str(Path(description_share).parent.resolve())],
    )

    gz_launch = PathJoinSubstitution([FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py'])
    gz_gui = IncludeLaunchDescription(gz_launch, condition=UnlessCondition(headless),
                                      launch_arguments={'gz_args': ['-r ', world]}.items())
    gz_server = IncludeLaunchDescription(gz_launch, condition=IfCondition(headless),
                                         launch_arguments={'gz_args': ['-r -s ', world]}.items())

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen',
    )

    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
        output='screen',
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'arctos', '-topic', 'robot_description', '-z', LaunchConfiguration('spawn_z')],
        output='screen',
    )

    # The gz_ros2_control plugin starts the controller manager when the robot is created.
    start_controllers = RegisterEventHandler(
        OnProcessExit(
            target_action=spawn_robot,
            on_exit=[spawner('joint_state_broadcaster'), spawner('arm_controller'),
                     spawner('gripper_controller')],
        )
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'model', default_value=os.path.join(description_share, 'urdf', 'arctos.urdf.xacro'),
            description='Robot xacro (is_sim:=true is passed to it).'),
        DeclareLaunchArgument(
            'world', default_value=os.path.join(bringup_share, 'worlds', 'empty_world.world'),
            description='Gazebo Sim world file.'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true: run the Gazebo server only, no GUI.'),
        # The base is fixed to world, so it never needs to touch the ground. Resting its
        # 50k-triangle collision mesh on the ground plane made Gazebo run at ~0.2-0.4x
        # real time; 1 cm clear runs at 1.0x.
        DeclareLaunchArgument('spawn_z', default_value='0.01',
                              description='Spawn height [m]. The base is fixed to world.'),
        resource_path,
        gz_gui,
        gz_server,
        robot_state_publisher,
        clock_bridge,
        spawn_robot,
        start_controllers,
    ])
