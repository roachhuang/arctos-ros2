"""Bring up one actuator with a position PID or a cascaded position/velocity PID.

Starts robot_state_publisher, controller_manager (ros2_control_node), the
joint_state_broadcaster, the PID controller(s) for the chosen mode, and optionally
a reference generator, PlotJuggler (plots), rqt_reconfigure (gain GUI) and RViz.

Examples:
    # Tune without hardware (default): simulated motor, square-wave reference
    ros2 launch actuator_pid_control pid.launch.py

    # Cascaded loops on a real MKS SERVO42D/57D (CAN id 1 on can0, 13.5:1 gearbox)
    ros2 launch actuator_pid_control pid.launch.py mode:=cascade \
        use_mock_hardware:=false can_id:=1 gear_ratio:=13.5 use_reference:=false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

PKG = 'actuator_pid_control'

MODES = {
    'position': {'config': 'position_pid.yaml', 'controllers': ['position_pid'],
                 'layout': 'plotjuggler_position.xml'},
    'cascade': {'config': 'cascade_pid.yaml', 'controllers': ['velocity_pid', 'position_pid'],
                'layout': 'plotjuggler_cascade.xml'},
}


def launch_setup(context):
    """Create the nodes for the selected mode (resolved at launch time)."""
    mode = LaunchConfiguration('mode').perform(context)
    if mode not in MODES:
        raise RuntimeError(f"mode must be one of {list(MODES)}, got '{mode}'")
    sel = MODES[mode]
    share = FindPackageShare(PKG)
    controllers_yaml = PathJoinSubstitution([share, 'config', sel['config']])

    robot_description = ParameterValue(Command([
        FindExecutable(name='xacro'), ' ', PathJoinSubstitution([share, 'urdf', 'actuator.urdf.xacro']),
        ' use_mock_hardware:=', LaunchConfiguration('use_mock_hardware'),
        ' can_interface:=', LaunchConfiguration('can_interface'),
        ' can_id:=', LaunchConfiguration('can_id'),
        ' gear_ratio:=', LaunchConfiguration('gear_ratio'),
        ' max_velocity:=', LaunchConfiguration('max_velocity'),
        ' acceleration:=', LaunchConfiguration('acceleration'),
        ' invert_speed_direction:=', LaunchConfiguration('invert_speed_direction'),
    ]), value_type=str)

    return [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description}]),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[controllers_yaml], output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=['joint_state_broadcaster']),
        # Inner controller first: the outer one claims the inner's reference interface.
        Node(package='controller_manager', executable='spawner',
             arguments=sel['controllers'] + ['--param-file', controllers_yaml]),
        Node(package=PKG, executable='reference_generator.py', output='screen',
             condition=IfCondition(LaunchConfiguration('use_reference')),
             parameters=[{'controller': 'position_pid',
                          'waveform': LaunchConfiguration('reference'),
                          'amplitude': ParameterValue(LaunchConfiguration('amplitude'), value_type=float),
                          'period': ParameterValue(LaunchConfiguration('period'), value_type=float)}]),
        Node(package='plotjuggler', executable='plotjuggler', condition=IfCondition(LaunchConfiguration('plot')),
             arguments=['--nosplash', '--layout', PathJoinSubstitution([share, 'config', sel['layout']])]),
        Node(package='rqt_reconfigure', executable='rqt_reconfigure',
             condition=IfCondition(LaunchConfiguration('gui'))),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(LaunchConfiguration('rviz'))),
    ]


def generate_launch_description():
    """Declare launch arguments and defer node creation to launch_setup()."""
    args = [
        DeclareLaunchArgument('mode', default_value='position', description='position | cascade'),
        DeclareLaunchArgument('use_mock_hardware', default_value='true',
                              description='true = simulated servo, false = real MKS servo over CAN'),
        DeclareLaunchArgument('can_interface', default_value='can0'),
        DeclareLaunchArgument('can_id', default_value='1', description='Servo CAN id (1..2047)'),
        DeclareLaunchArgument('gear_ratio', default_value='1.0',
                              description='Motor revs per joint rev (negative flips direction)'),
        DeclareLaunchArgument('max_velocity', default_value='6.0', description='Joint speed limit [rad/s]'),
        DeclareLaunchArgument('acceleration', default_value='0',
                              description='MKS acc byte 0..255 (0 = no ramp)'),
        DeclareLaunchArgument('invert_speed_direction', default_value='false',
                              description='true if a positive speed command makes the encoder count down'),
        DeclareLaunchArgument('use_reference', default_value='true',
                              description='Start reference_generator.py'),
        DeclareLaunchArgument('reference', default_value='square',
                              description='none | step | square | sine'),
        DeclareLaunchArgument('amplitude', default_value='0.5', description='Reference amplitude [rad]'),
        DeclareLaunchArgument('period', default_value='2.0', description='Reference period [s]'),
        DeclareLaunchArgument('plot', default_value='true', description='Start PlotJuggler'),
        DeclareLaunchArgument('gui', default_value='true', description='Start rqt_reconfigure'),
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz'),
    ]
    return LaunchDescription(args + [OpaqueFunction(function=launch_setup)])
