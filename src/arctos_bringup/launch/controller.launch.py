"""Start robot_state_publisher, the controller manager and the Arctos controllers.

    ros2 launch arctos_bringup controller.launch.py is_sim:=false

On real hardware (is_sim:=false) the controller manager loads the URDF's
actuator_pid_control/ActuatorSystem and config/real_controllers.yaml, then the spawners
start joint_state_broadcaster, arm_controller and gripper_controller. In simulation
(is_sim:=true) Gazebo provides the controller manager, so only the spawners run here.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch.actions import TimerAction
from launch_ros.parameter_descriptions import ParameterValue
from launch.conditions import UnlessCondition


def generate_launch_description():
    # Declare simulation argument
    is_sim_arg = DeclareLaunchArgument(
        "is_sim",
        default_value="true",
        description="Set to true if running in simulation",
    )
    # is_sim selects the URDF variant and sim time. The controller manager below only
    # runs on real hardware (in simulation Gazebo provides it), and loads
    # arctos_bringup's real_controllers.yaml, the single maintained controller config.
    is_sim = LaunchConfiguration("is_sim")
    yaml_path = os.path.join(
        get_package_share_directory("arctos_bringup"), "config", "real_controllers.yaml"
    )

    # Generate robot description using xacro
    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                os.path.join(
                    get_package_share_directory("arctos_description"),
                    "urdf",
                    "arctos.urdf.xacro",
                ),
                " is_sim:=",
                is_sim,  # Pass is_sim to xacro
            ]
        ),
        value_type=str,
    )

    # Robot State Publisher Node
    robot_state_publisher_node = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[
            {"robot_description": robot_description, 'use_sim_time': is_sim, "publish_frequency": 30.0}
        ],
        output="screen",
    )

    # Controller Manager Node - handled by Gazebo plugin in simulation
    controller_manager_node = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[
            {"robot_description": robot_description, "use_sim_time": is_sim},
            yaml_path,
        ],
        condition=UnlessCondition(is_sim),
        output="both",
    )

    # Spawn joint state broadcaster first
    spawn_joint_state_broadcaster = TimerAction(
        period=8.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "joint_state_broadcaster",
                    "--controller-manager-timeout",
                    "60",
                ],
                parameters=[{"use_sim_time": is_sim}],
                output="screen",
            ),
        ],
    )
    
    # Spawn arm controller after joint state broadcaster
    spawn_arm_controller = TimerAction(
        period=12.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "arm_controller",
                    "--controller-manager-timeout",
                    "60",
                ],
                parameters=[{"use_sim_time": is_sim}],
                output="screen",
            ),
        ],
    )
    
    # Spawn gripper controller last
    spawn_gripper_controller = TimerAction(
        period=16.0,
        actions=[
            Node(
                package="controller_manager",
                executable="spawner",
                arguments=[
                    "gripper_controller",
                    "--controller-manager-timeout",
                    "60",
                ],
                parameters=[{"use_sim_time": is_sim}],
                output="screen",
            ),
        ],
    )

    return LaunchDescription(
        [            
            is_sim_arg,
            robot_state_publisher_node,
            controller_manager_node,
            spawn_joint_state_broadcaster,
            spawn_arm_controller,
            spawn_gripper_controller,
        ]
    )
