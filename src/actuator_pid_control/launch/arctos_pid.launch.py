"""Tune the Arctos arm's joint PIDs one joint at a time.

Starts robot_state_publisher (Arctos kinematics), controller_manager with all six
MKS servos, the joint_state_broadcaster, and the PID controller of the selected
joint (or all six), a reference generator aimed at that joint (X for joint:=all), and
optionally PlotJuggler, rqt_reconfigure and RViz. Servos whose controller is not
running are held at zero speed.

Examples:
    # Simulated arm, tune the base joint with a 0.2 rad square wave
    ros2 launch actuator_pid_control arctos_pid.launch.py joint:=X reference:=square amplitude:=0.2

    # Real arm, shoulder joint, hold position only (no reference)
    ros2 launch actuator_pid_control arctos_pid.launch.py joint:=Y use_mock_hardware:=false

    # All six PIDs at once; tune joint after joint without relaunching
    ros2 launch actuator_pid_control arctos_pid.launch.py joint:=all use_mock_hardware:=false
    ros2 param set /reference_generator controller y_pid    # only while waveform is none
    ros2 param set /reference_generator joint Y_joint
"""

import os
import re
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

PKG = 'actuator_pid_control'
JOINTS = ['X', 'Y', 'Z', 'A', 'B', 'C']


def make_layout(share_dir, joints):
    """Write a PlotJuggler layout with one tab per joint and return its path.

    The single-joint template plotjuggler_position.xml is copied per joint, with
    its controller and joint names replaced.
    """
    with open(os.path.join(share_dir, 'config', 'plotjuggler_position.xml')) as f:
        template = f.read()
    tab = re.search(r'  <Tab .*?</Tab>\n', template, re.S).group(0)
    tabs, topics = '', ['/joint_states']
    for j in joints:
        controller = f'{j.lower()}_pid'
        tabs += (tab.replace('/position_pid/', f'/{controller}/')
                    .replace('tab_name="position_pid"', f'tab_name="{j}_joint"')
                    .replace('/joint1/', f'/{j}_joint/'))
        topics.append(f'/{controller}/controller_state')
    layout = template.replace(tab, tabs)
    layout = re.sub(r'<selected_topics value="[^"]*"/>',
                    f'<selected_topics value="{";".join(topics)}"/>', layout)
    path = os.path.join(tempfile.gettempdir(), f'arctos_pid_{"".join(joints)}.xml')
    with open(path, 'w') as f:
        f.write(layout)
    return path


def launch_setup(context):
    """Create the nodes for the selected joint(s) (resolved at launch time)."""
    choice = LaunchConfiguration('joint').perform(context).upper()
    if choice != 'ALL' and choice not in JOINTS:
        raise RuntimeError(f"joint must be one of {JOINTS} or 'all', got '{choice}'")
    joints = JOINTS if choice == 'ALL' else [choice]
    controllers = [f'{j.lower()}_pid' for j in joints]

    share = FindPackageShare(PKG)
    share_dir = share.perform(context)
    controllers_yaml = PathJoinSubstitution([share, 'config', 'arctos_pid.yaml'])
    robot_description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ', PathJoinSubstitution([share, 'urdf', 'arctos_pid.urdf.xacro']),
        ' use_mock_hardware:=', LaunchConfiguration('use_mock_hardware'),
        ' can_interface:=', LaunchConfiguration('can_interface'),
    ]), value_type=str)

    nodes = [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers_yaml], output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster', '--param-file', controllers_yaml]),
        Node(package='controller_manager', executable='spawner',
             arguments=controllers + ['--param-file', controllers_yaml]),
        Node(package='plotjuggler', executable='plotjuggler', condition=IfCondition(LaunchConfiguration('plot')),
             arguments=['--nosplash', '--layout', make_layout(share_dir, joints)]),
        Node(package='rqt_reconfigure', executable='rqt_reconfigure',
             condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz'))),
    ]
    # One generator, aimed at the first joint (X for joint:=all). With joint:=all, move it to
    # another joint at runtime: waveform none, then set its controller and joint parameters.
    nodes.append(Node(
        package=PKG, executable='reference_generator.py', output='screen',
        parameters=[{'controller': controllers[0],
                     'joint': f'{joints[0]}_joint',
                     'waveform': LaunchConfiguration('reference'),
                     'amplitude': ParameterValue(LaunchConfiguration('amplitude'), value_type=float),
                     'period': ParameterValue(LaunchConfiguration('period'), value_type=float)}]))
    return nodes


def generate_launch_description():
    """Declare launch arguments and defer node creation to launch_setup()."""
    args = [
        DeclareLaunchArgument('joint', default_value='X', description='X | Y | Z | A | B | C | all'),
        DeclareLaunchArgument('use_mock_hardware', default_value='true',
                              description='true = simulated arm, false = real MKS servos over CAN'),
        DeclareLaunchArgument('can_interface', default_value='can0'),
        DeclareLaunchArgument('reference', default_value='none',
                              description='none (hold position) | step | square | sine'),
        DeclareLaunchArgument('amplitude', default_value='0.1', description='Reference amplitude [rad]'),
        DeclareLaunchArgument('period', default_value='4.0', description='Reference period [s]'),
        DeclareLaunchArgument('plot', default_value='true', description='Start PlotJuggler'),
        DeclareLaunchArgument('gui', default_value='true', description='Start rqt_reconfigure'),
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=launch_setup)])
