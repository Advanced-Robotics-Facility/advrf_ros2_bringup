"""Operator interfaces: panel and joystick share the joint command interface."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from advrf_ros2_bringup.config.robot_config import load_robot
from advrf_ros2_bringup.utils.parameter_utils import node_parameters
from advrf_ros2_bringup.utils.topic_names import RobotTopics


def setup(context):
    """Start the panel and, when requested, the joystick control nodes."""
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    namespace = arg('namespace')
    topics = RobotTopics(namespace, arg('backend'))
    actions = []
    if arg('use_panel') == 'true':
        actions.append(ExecuteProcess(cmd=[
            'ros2', 'run', 'rqt_gui', 'rqt_gui', '--force-discover', '--standalone',
            'advrf_ros2_motors_controller.motor_panel.MotorPanel', '--args',
            '--parameter-node', topics.robot('joint_goal_manager_node'),
            '--namespace', namespace,
        ], output='screen'))
    if arg('use_joy') != 'true':
        return actions

    actions.extend(_joystick_nodes(arg, namespace, topics))
    return actions


def _joystick_nodes(arg, namespace, topics):
    """Configure joystick control using the robot's controller limits."""
    robot = load_robot(arg('robot_config'), namespace, arg('robot_description_file'), arg('control_mode'),
                       controller_config=arg('trajectory_controller_config'),
                       controllers_config=arg('controller_nodes_config'))
    config = arg('joint_control_config')
    # Accept both legacy and current node names; current parameters take precedence.
    manual = node_parameters(config, 'joint_control_node', namespace)
    manual.update(node_parameters(config, 'manual_joint_controller_node', namespace))
    joystick = node_parameters(config, 'joy_control_node', namespace)
    joystick.update(node_parameters(config, 'joystick_input_node', namespace))
    # Middleware has no bridge active state: require an explicit local enable.
    joystick['activation_mode'] = 'local' if arg('backend') == 'middleware' else 'bridge'
    limits = robot['limits']
    joints = manual.get('joints', limits['joints'])
    if (not isinstance(joints, list) or not joints or
            any(joint not in limits['joints'] for joint in joints) or
            len(set(joints)) != len(joints)):
        raise ValueError('joint_control_config: joints must be unique configured robot joints')
    # Preserve the configured joystick joint order when selecting limits.
    indices = [limits['joints'].index(joint) for joint in joints]
    manual.update(joints=joints,
                  lower_positions=[limits['position_lower'][i] for i in indices],
                  upper_positions=[limits['position_upper'][i] for i in indices])
    return [
        Node(package='joy', executable='joy_node', namespace=namespace, output='screen',
             parameters=[node_parameters(config, 'joy_node', namespace)]),
        Node(package='advrf_ros2_io', executable='joystick_input_node',
             namespace=namespace, output='screen',
             parameters=[joystick],
             remappings=[('ecat/set_active_tx', topics.set_active_tx),
                         ('ecat/active', topics.active)]),
        Node(package='advrf_ros2_io', executable='manual_joint_controller_node',
             namespace=namespace, output='screen', parameters=[manual],
             remappings=[
                 ('rx/joint_states', topics.joint_states),
                 ('joint_commands', topics.joint_commands),
                 ('selected_joint', topics.selected_joint),
             ]),
    ]


def generate_launch_description():
    return LaunchDescription([
        # Robot configuration.
        DeclareLaunchArgument(
            'robot_config',
            default_value='',
            description='YAML file with motor IDs, gain profiles and optional operating limits',
        ),
        DeclareLaunchArgument(
            'trajectory_controller_config',
            default_value='',
            description=(
                'YAML file defining the trajectory controller, action and optional '
                'joint list'
            ),
        ),
        DeclareLaunchArgument(
            'controller_nodes_config',
            default_value='',
            description='YAML file with ROS parameters for the controller nodes',
        ),
        DeclareLaunchArgument(
            'joint_control_config',
            default_value='',
            description='YAML file with joystick and manual joint control parameters',
        ),
        # Robot namespace.
        DeclareLaunchArgument(
            'namespace',
            default_value='/advrf/robot',
            description='Robot ROS namespace',
        ),
        # Robot configuration.
        DeclareLaunchArgument(
            'robot_description_file',
            default_value='',
            description='URDF or Xacro robot model file; empty disables the model',
        ),
        # Backend.
        DeclareLaunchArgument(
            'control_mode',
            default_value='',
            description='Motor control profile; empty uses the robot configuration default',
        ),
        DeclareLaunchArgument(
            'backend',
            default_value='external',
            choices=['external', 'bridge', 'middleware', 'gazebo'],
            description='Robot backend: external, bridge, middleware or gazebo',
        ),
        # Operator interfaces.
        DeclareLaunchArgument(
            'use_panel',
            default_value='true',
            choices=['true', 'false'],
            description='Launch the motor control panel',
        ),
        DeclareLaunchArgument(
            'use_joy',
            default_value='false',
            choices=['true', 'false'],
            description='Launch joystick and manual joint control nodes',
        ),
        OpaqueFunction(function=setup),
    ])
