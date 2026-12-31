"""Common robot bringup: controllers, inputs, backend, then visualization.

Robot-specific launchers provide the paths to their own configuration files.
Each included launcher owns its nodes and their remappings.
"""
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import AndSubstitution, EqualsSubstitution, LaunchConfiguration
from advrf_ros2_bringup.backends.backend_robot_config import prepare_robot_config


def validate_options(context):
    """Reject motor startup unless the middleware backend manages it."""
    if (LaunchConfiguration('start_motors').perform(context) == 'true'
            and LaunchConfiguration('backend').perform(context) != 'middleware'):
        raise ValueError('start_motors:=true requires backend:=middleware')
    return []


def generate_launch_description():
    directory = Path(__file__).resolve().parent
    robot_arguments = (
        'robot_config', 'trajectory_controller_config', 'controller_nodes_config', 'namespace',
        'robot_description_file', 'control_mode',
    )

    def include(filename, names):
        """Forward only the arguments needed by a component launcher."""
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(directory / filename)),
            launch_arguments={name: LaunchConfiguration(name) for name in names}.items(),
        )

    return LaunchDescription([
        # Robot-specific configuration paths.
        DeclareLaunchArgument(
            'robot_config',
            description='YAML file with motor IDs, gain profiles and optional operating limits',
        ),
        DeclareLaunchArgument(
            'trajectory_controller_config',
            description=(
                'YAML file defining the trajectory controller, action and optional '
                'joint list'
            ),
        ),
        DeclareLaunchArgument(
            'controller_nodes_config',
            description='YAML file with ROS parameters for the controller nodes',
        ),
        DeclareLaunchArgument(
            'joint_control_config',
            default_value='',
            description='YAML file with joystick and manual joint control parameters',
        ),
        # Backend.
        DeclareLaunchArgument(
            'bridge_config',
            default_value=str(directory.parent / 'config/advrf_bridge.yaml'),
            description='YAML file with EtherCAT ROS bridge parameters',
        ),
        # Namespace and operator tools.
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
        # Backend and motor startup.
        DeclareLaunchArgument(
            'active_tx_on_first_msg',
            default_value='',
            choices=['', 'true', 'false'],
            description=(
                'Bridge transmission activation on first message; empty keeps the '
                'bridge configuration'
            ),
        ),
        DeclareLaunchArgument('gains_source', default_value='yaml', choices=['yaml', 'ros2', 'ec_cfg', 'sdo'],
                              description='Choose legacy YAML, ROS 2 YAML, EC_CFG profile, or middleware SDO gains'),
        DeclareLaunchArgument('sdo_timeout', default_value='3.0',
                              description='SDO service timeout in seconds'),
        DeclareLaunchArgument(
            'backend',
            default_value='external',
            choices=['external', 'bridge', 'middleware', 'gazebo'],
            description='Robot backend: external, bridge, middleware or gazebo',
        ),
        DeclareLaunchArgument(
            'start_bridge',
            default_value='true',
            choices=['true', 'false'],
            description='Launch the ROS EtherCAT bridge when using the bridge backend',
        ),
        DeclareLaunchArgument(
            'start_motors',
            default_value=EqualsSubstitution(LaunchConfiguration('backend'), 'middleware'),
            choices=['true', 'false'],
            description='Request motor startup through the middleware backend',
        ),
        # Visualization.
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            choices=['true', 'false'],
            description='Launch RViz for robot visualization',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value='',
            description='RViz configuration file; empty uses RViz defaults',
        ),
        # Validate before launching any nodes.
        OpaqueFunction(function=validate_options),
        OpaqueFunction(function=prepare_robot_config),
        # Robot control and operator interfaces.
        include('motor_controllers.launch.py', (*robot_arguments, 'backend')),
        include('operator_inputs.launch.py', (*robot_arguments, 'joint_control_config', 'backend', 'use_panel', 'use_joy')),
        # Select one backend explicitly; external and Gazebo start neither.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(directory / 'backend_bridge.launch.py')),
            condition=IfCondition(AndSubstitution(
                EqualsSubstitution(LaunchConfiguration('backend'), 'bridge'),
                EqualsSubstitution(LaunchConfiguration('start_bridge'), 'true'),
            )),
            launch_arguments={
                'bridge_config': LaunchConfiguration('bridge_config'),
                'namespace': LaunchConfiguration('namespace'),
                'active_tx_on_first_msg': LaunchConfiguration('active_tx_on_first_msg'),
                'control_mode': LaunchConfiguration('bridge_control_mode', default=LaunchConfiguration('control_mode')),
                'motor_start_config': LaunchConfiguration('bridge_motor_start_config', default=''),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(directory / 'backend_middleware.launch.py')),
            condition=IfCondition(EqualsSubstitution(LaunchConfiguration('backend'), 'middleware')),
            launch_arguments={name: LaunchConfiguration(name) for name in (
                'namespace', 'robot_config', 'robot_description_file', 'control_mode', 'start_motors',
            )}.items(),
        ),
        # Publish the robot model and optionally open RViz.
        include('robot_visualization.launch.py', (
            'namespace', 'robot_description_file', 'use_rviz', 'rviz_config', 'backend',
        )),
    ])
