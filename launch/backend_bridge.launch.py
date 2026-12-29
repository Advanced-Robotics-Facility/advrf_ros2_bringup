"""Start only the EtherCAT bridge; the master/backend is managed separately."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from advrf_ros2_bringup.backends.backend_bridge_config_override import prepare_motor_override
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from advrf_ros2_bringup.utils.parameter_utils import node_parameters
from advrf_ros2_bringup.utils.topic_names import RobotTopics


def _motor_profile(config, namespace, control_mode, motor_config):
    """Resolve an optional named profile or explicit motor configuration."""
    if control_mode and motor_config:
        raise ValueError('Choose control_mode or motor_start_config, not both')
    if not control_mode:
        return motor_config

    profiles = node_parameters(config, 'bridge_ecat_client_node', namespace).get(
        'motor_start_profiles', {}
    )
    if not isinstance(profiles, dict) or control_mode not in profiles:
        raise ValueError(f'No motor_start_profiles entry for control_mode {control_mode!r} in {config}')

    motor_config = profiles[control_mode]
    if not isinstance(motor_config, str) or not motor_config.strip():
        raise ValueError(f'Invalid motor profile path for control_mode {control_mode!r}')
    return motor_config


def _motor_override(context, motor_config):
    """Prepare a temporary EC_CFG and its shutdown cleanup, when requested."""
    if not motor_config:
        return {}, []

    ec_cfg = context.environment.get('EC_CFG', '')
    if not ec_cfg:
        raise ValueError('motor_start_config requires EC_CFG in the environment')
    directory, target = prepare_motor_override(ec_cfg, motor_config, context.environment)

    def release_directory(context):
        directory.cleanup()
        return []

    cleanup = RegisterEventHandler(OnShutdown(
        on_shutdown=[OpaqueFunction(function=release_directory)]
    ))
    return {'additional_env': {'EC_CFG': target}}, [cleanup]


def setup(context):
    """Configure the bridge and any temporary motor startup profile."""
    def argument(name, default=None):
        return LaunchConfiguration(name, default=default).perform(context)

    config = argument('bridge_config')
    namespace = RobotTopics(argument('namespace')).ecat_namespace
    parameters = [str(config)]
    automatic = argument('active_tx_on_first_msg', '')
    if automatic:
        if automatic not in ('true', 'false'):
            raise ValueError('active_tx_on_first_msg must be true or false')
        parameters.append({'active_tx_on_first_msg': automatic == 'true'})

    motor_config = _motor_profile(
        config, namespace, argument('control_mode', ''), argument('motor_start_config', '')
    )
    options, cleanup = _motor_override(context, motor_config)
    bridge = Node(
        package='advrf_ros2_ecat',
        executable='bridge_ecat_client_node',
        namespace=namespace,
        output='screen',
        parameters=parameters,
        **options,
    )
    return cleanup + [bridge]


def generate_launch_description():
    return LaunchDescription([
        # Backend.
        DeclareLaunchArgument(
            'bridge_config',
            description='YAML file with EtherCAT ROS bridge parameters',
        ),
        DeclareLaunchArgument(
            'active_tx_on_first_msg',
            default_value='',
            choices=['', 'true', 'false'],
            description=(
                'Bridge transmission activation on first message; empty keeps the '
                'bridge configuration'
            ),
        ),
        DeclareLaunchArgument(
            'control_mode',
            default_value='',
            description='Motor control profile; empty uses the robot configuration default',
        ),
        DeclareLaunchArgument(
            'motor_start_config',
            default_value='',
            description='Motor startup profile file; empty uses the selected bridge profile',
        ),
        # Robot namespace.
        DeclareLaunchArgument(
            'namespace',
            default_value='/advrf/robot',
            description='Robot ROS namespace',
        ),
        OpaqueFunction(function=setup),
    ])
