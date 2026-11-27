"""Controller nodes and their public connections.

joint_commands / trajectory -> converter -> EtherCAT TX
EtherCAT RX -> trajectory controller and GoTo
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from advrf_ros2_bringup.robot_config import load_robot


def setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    namespace = arg('namespace')
    transport = namespace.rstrip('/') + '/ecat'
    robot = load_robot(arg('robot_config'), namespace, arg('robot_description_file'), arg('control_mode'),
                       controller_config=arg('controller_config'), controllers_config=arg('controllers_config'))
    gazebo_ecat = IfCondition(LaunchConfiguration('gazebo_ecat', default='false')).evaluate(context)
    if gazebo_ecat and robot['control_mode'] != 'impedance':
        raise ValueError('Gazebo EtherCAT simulation requires the impedance control profile')
    simulation = {'gazebo_ecat': gazebo_ecat}
    # All public connections are visible here; no node creation in a helper library.
    robot_prefix = namespace.rstrip('/')
    ecat_prefix = transport.rstrip('/')
    remappings = [
        ('rx/joint_states', ecat_prefix + '/rx/joint_states'),
        ('rx/motors', ecat_prefix + '/rx/motors'),
        ('tx/motors', ecat_prefix + '/tx/motors'),
        ('joint_commands', robot_prefix + '/controllers/joint_commands'),
        ('set_trajectory_enabled', robot_prefix + '/set_trajectory_enabled'),
        ('go_to_joint_positions', robot_prefix + '/go_to_joint_positions'),
        ('advrf_motors_controller/follow_joint_trajectory',
         robot_prefix + '/advrf_motors_controller/follow_joint_trajectory'),
    ]
    actions = [
        Node(package='advrf_ros2_motors_controller', executable='converter_tx_motor_node',
             namespace=namespace, output='screen', remappings=remappings,
             parameters=[robot['nodes']['joint_command_controller_node'], simulation]),
        Node(package='advrf_ros2_motors_controller', executable='joint_trajectory_controller_node',
             namespace=namespace, output='screen', remappings=remappings,
             parameters=[robot['nodes']['joint_trajectory_controller_node'], simulation]),
        Node(package='advrf_ros2_motors_controller', executable='joint_goal_manager_node',
             namespace=namespace, output='screen', remappings=remappings,
             parameters=[robot['nodes']['joint_go_to_node']]),
    ]
    actions.append(Node(package='advrf_ros2_bringup', executable='robot_config_node',
                        namespace=namespace, output='screen', parameters=[{
                            **robot['configuration_parameters'],
                            'configuration_file': robot['configuration_file'],
                            'robot_description': robot['description'],
                        }]))
    return actions


def generate_launch_description():
    defaults = {
        'robot_config': '', 'controller_config': '', 'controllers_config': '', 'namespace': '/advrf/robot',
        'robot_description_file': '', 'control_mode': '', 'gazebo_ecat': 'false',
    }
    descriptions = {
        'robot_config': 'Explicit YAML file path',
        'controller_config': 'Explicit YAML file path',
        'controllers_config': 'Explicit YAML file path',
        'namespace': 'Public robot namespace',
        'robot_description_file': 'URDF/Xacro file path; empty for no model',
        'control_mode': 'Motor profile name; empty uses the robot configuration',
        'gazebo_ecat': 'Use simulated EtherCAT gains and command handling',
    }
    return LaunchDescription([
        *[DeclareLaunchArgument(name, default_value=value, description=descriptions[name]) for name, value in defaults.items()],
        OpaqueFunction(function=setup),
    ])
