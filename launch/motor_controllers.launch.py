"""Controller nodes and their public connections.

joint_commands / trajectory -> converter -> EtherCAT TX
EtherCAT RX -> trajectory controller and GoTo
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from advrf_ros2_bringup.config.robot_config import load_robot
from advrf_ros2_bringup.utils.topic_names import RobotTopics


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    namespace = arg('namespace')
    topics = RobotTopics(namespace, arg('backend'))
    robot = load_robot(
        arg('robot_config'), namespace, arg('robot_description_file'), arg('control_mode'),
        controller_config=arg('trajectory_controller_config'),
        controllers_config=arg('controller_nodes_config'),
    )

    # The same public connections are available to each controller node.
    remappings = [
        ('rx/joint_states', topics.joint_states),
        ('tx/motors', topics.motor_commands),
        ('joint_commands', topics.joint_commands),
        ('set_trajectory_enabled', topics.set_trajectory_enabled),
        ('go_to_joint_positions', topics.go_to_joint_positions),
        ('advrf_motors_controller/follow_joint_trajectory', topics.follow_joint_trajectory),
    ]

    actions = [
        # Joint commands -> EtherCAT motor commands.
        Node(
            package='advrf_ros2_motors_controller', executable='converter_tx_motor_node',
            namespace=namespace, output='screen', remappings=remappings,
            parameters=[robot['nodes']['joint_command_controller_node']],
        ),
        # Trajectories -> joint commands.
        Node(
            package='advrf_ros2_motors_controller', executable='joint_trajectory_controller_node',
            namespace=namespace, output='screen', remappings=remappings,
            parameters=[robot['nodes']['joint_trajectory_controller_node']],
        ),
        # Joint goals -> trajectory action.
        Node(
            package='advrf_ros2_motors_controller', executable='joint_goal_manager_node',
            namespace=namespace, output='screen', remappings=remappings,
            parameters=[robot['nodes']['joint_go_to_node']],
        ),
        # Expose the robot configuration to ROS clients.
        Node(
            package='advrf_ros2_bringup', executable='robot_config_node',
            namespace=namespace, output='screen', parameters=[{
                **robot['configuration_parameters'],
                'configuration_file': robot['configuration_file'],
                'robot_description': robot['description'],
            }],
        ),
    ]
    return actions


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
        OpaqueFunction(function=setup),
    ])
