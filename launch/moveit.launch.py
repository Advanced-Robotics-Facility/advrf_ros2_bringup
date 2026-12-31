"""Shared MoveIt configuration and launch composition for ADVRF robots."""

import atexit
import os
import tempfile
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory, get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from advrf_ros2_bringup.backends.backend_robot_config import prepare_robot_config
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import EqualsSubstitution, LaunchConfiguration
from launch_ros.actions import Node, SetParameter
from advrf_ros2_bringup.utils.topic_names import RobotTopics, resolve_topic_name
from advrf_ros2_bringup.utils.yaml_utils import read_yaml
from advrf_ros2_bringup.utils.validation import number
from moveit_configs_utils import MoveItConfigsBuilder


def _required_file(context, argument: str) -> Path:
    value = LaunchConfiguration(argument).perform(context)
    path = Path(value).expanduser()
    if not value or not path.is_file():
        raise RuntimeError(
            f"{argument} does not name an existing file: '{value}'. "
            f"Pass {argument}:=<path> or fix the bringup configuration."
        )
    return path.resolve()


def _apply_planning_settings(robot, settings_file):
    """Apply operator planning defaults without changing robot joint limits."""
    if not settings_file:
        return
    settings = read_yaml(settings_file)
    keys = {'default_velocity_scaling_factor', 'default_acceleration_scaling_factor'}
    if set(settings) - keys:
        raise ValueError(f'{settings_file}: unknown MoveIt planning setting')
    for key, raw in settings.items():
        value = number(raw, key)
        if not 0 < value <= 1:
            raise ValueError(f'{key} must be in (0, 1]')
        robot['moveit_limits'][key] = value


def _build_moveit_config(robot, robot_name, robot_package, description_file, srdf_file,
                         kinematics_file, cartesian_limits_file, controllers_file):
    """Build MoveIt configuration from explicit robot resources and limits."""
    builder = (
        MoveItConfigsBuilder(
            robot_name, package_name=robot_package
        )
        .robot_description(file_path=str(description_file))
        .robot_description_semantic(file_path=str(srdf_file))
        .robot_description_kinematics(file_path=str(kinematics_file))
        .planning_pipelines()
        .planning_scene_monitor(
            publish_robot_description=True,
            publish_robot_description_semantic=True,
        )
        .pilz_cartesian_limits(file_path=str(cartesian_limits_file))
        .trajectory_execution(
            file_path=str(controllers_file), moveit_manage_controllers=False
        )
    )
    # MoveItConfigsBuilder reads its standard YAML once; this temporary adapter
    # is derived from config/robot_config.yaml and is never edited.
    with tempfile.TemporaryDirectory(prefix='advrf-moveit-') as directory:
        path = Path(directory) / 'joint_limits.yaml'
        path.write_text(yaml.safe_dump(robot['moveit_limits']))
        builder.joint_limits(file_path=str(path))
    return builder.to_moveit_configs()


def _trajectory_execution(robot, namespace):
    """Map the configured trajectory action into MoveIt's controller manager."""
    joint_parameters = robot['limits']
    joints = joint_parameters.get("joints", [])
    if not joints:
        raise RuntimeError("Central robot configuration has no controlled joints")

    action_name = robot['action_name']
    if not isinstance(action_name, str) or "/" not in action_name.strip("/"):
        raise RuntimeError(
            "trajectory action_name must contain a controller and action namespace"
        )
    full_action_name = (
        action_name
        if action_name.startswith("/")
        else f"{namespace}/{action_name}" if namespace else f"/{action_name}"
    )
    controller_name, action_namespace = full_action_name.rsplit("/", 1)
    return {
        "moveit_manage_controllers": False,
        "moveit_controller_manager": (
            "moveit_simple_controller_manager/MoveItSimpleControllerManager"
        ),
        "trajectory_execution": {
            "allowed_execution_duration_scaling": 1.2,
            "allowed_goal_duration_margin": 0.5,
            "allowed_start_tolerance": 0.01,
            "execution_duration_monitoring": True,
        },
        "moveit_simple_controller_manager": {
            "controller_names": [controller_name],
            controller_name: {
                "type": "FollowJointTrajectory",
                "action_ns": action_namespace,
                "default": True,
                "joints": joints,
            },
        },
    }


def _moveit_remappings(namespace, moveit_namespace, backend='external'):
    """Keep robot feedback and MoveIt interfaces in their intended namespaces."""
    feedback_topic = RobotTopics(namespace, backend).joint_states
    feedback_remappings = [('joint_states', feedback_topic), ('/joint_states', feedback_topic)]
    # Some MoveIt components use absolute names. Keep those inside the same scope.
    interfaces = (
        'planning_scene', 'monitored_planning_scene', 'planning_scene_world',
        'collision_object', 'attached_collision_object', 'display_planned_path',
        'display_contacts', 'trajectory_execution_event', 'move_action',
        'execute_trajectory', 'get_planning_scene', 'apply_planning_scene',
        'compute_ik', 'compute_fk', 'plan_kinematic_path', 'check_state_validity',
        'query_planner_interface', 'get_planner_params', 'set_planner_params',
        'clear_octomap', 'get_group_urdf', 'recognize_objects',
    )
    return feedback_remappings + [
        ('/' + name, resolve_topic_name(moveit_namespace, name)) for name in interfaces
    ] + [('tf', '/tf'), ('tf_static', '/tf_static')]


def _adapt_rviz(rviz_config, namespace, moveit_namespace):
    """Create a temporary RViz configuration for the selected namespaces."""
    # RViz stores the MoveGroup namespace in its display config, not a ROS parameter.
    # Adapt a private copy so custom robot namespaces work without editing the source.
    rviz_document = yaml.safe_load(rviz_config.read_text())
    for display in rviz_document.get('Visualization Manager', {}).get('Displays', []):
        if display.get('Class') == 'rviz_default_plugins/MarkerArray' and display.get('Name') == 'Selected Joint':
            display['Topic']['Value'] = RobotTopics(namespace).selected_joint_marker
        if display.get('Class') == 'moveit_rviz_plugin/MotionPlanning':
            display['Move Group Namespace'] = moveit_namespace
            display['Planning Scene Topic'] = resolve_topic_name(moveit_namespace, 'monitored_planning_scene')
            display.setdefault('Planned Path', {})['Trajectory Topic'] = resolve_topic_name(moveit_namespace, 'display_planned_path')
    rviz_directory = tempfile.TemporaryDirectory(prefix='advrf-moveit-rviz-')
    atexit.register(rviz_directory.cleanup)
    adapted_rviz = Path(rviz_directory.name) / 'moveit.rviz'
    adapted_rviz.write_text(yaml.safe_dump(rviz_document))

    return adapted_rviz


def _moveit_nodes(moveit_config, moveit_namespace, time_parameters,
                  moveit_remappings, adapted_rviz):
    """Create the MoveIt, robot-state and optional RViz nodes."""
    # Prefer the libraries shipped with this ROS installation over /usr/local.
    ros_lib = str(Path(get_package_prefix('moveit_ros_move_group')) / 'lib')
    moveit_environment = {'LD_LIBRARY_PATH': ros_lib + os.pathsep + os.environ.get('LD_LIBRARY_PATH', '')}
    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            namespace=moveit_namespace,
            output="screen",
            parameters=[moveit_config.robot_description, time_parameters],
            remappings=moveit_remappings,
        ),
        Node(
            package="moveit_ros_move_group",
            executable="move_group",
            namespace=moveit_namespace,
            additional_env=moveit_environment,
            output="screen",
            parameters=[moveit_config.to_dict(), time_parameters],
            remappings=moveit_remappings,
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            namespace=moveit_namespace,
            name="moveit_rviz",
            additional_env={**moveit_environment, "LC_ALL": "C.UTF-8"},
            output="screen",
            arguments=["-d", str(adapted_rviz)],
            parameters=[
                moveit_config.robot_description,
                moveit_config.robot_description_semantic,
                moveit_config.planning_pipelines,
                moveit_config.robot_description_kinematics,
                moveit_config.joint_limits,
                time_parameters,
            ],
            remappings=moveit_remappings,
            condition=IfCondition(LaunchConfiguration('use_rviz')),
        ),
    ]


def setup(context):
    """Assemble MoveIt, controllers and the selected backend for a robot."""
    from advrf_ros2_bringup.config.robot_config import load_robot

    def value(name):
        return LaunchConfiguration(name).perform(context)

    if context.launch_configurations.get('ec_middleware'):
        raise ValueError('ec_middleware is no longer supported; use backend:=middleware')
    robot_name = value('robot_name')
    robot_package = value('robot_package')
    gazebo_launch_file = value('gazebo_launch_file')
    backend = value('backend')
    if value('start_motors') == 'true' and backend != 'middleware':
        raise ValueError('start_motors:=true requires backend:=middleware')
    use_sim_time = backend == 'gazebo'
    time_parameters = {'use_sim_time': use_sim_time}
    robot = load_robot(
        value('robot_config'),
        value('namespace'),
        value('robot_description_file'),
        value('control_mode'),
        controller_config=value('trajectory_controller_config'),
        controllers_config=value('controller_nodes_config'),
    )
    _apply_planning_settings(robot, value('moveit_planning_config'))
    description_file = _required_file(context, "robot_description_file")
    srdf_file = _required_file(context, "robot_srdf_file")
    kinematics_file = _required_file(context, "kinematics_file")
    controllers_file = _required_file(context, "trajectory_controller_config")
    cartesian_limits_file = _required_file(context, "pilz_cartesian_limits_file")
    rviz_config = _required_file(context, "rviz_config")

    moveit_config = _build_moveit_config(
        robot, robot_name, robot_package, description_file, srdf_file,
        kinematics_file, cartesian_limits_file, controllers_file,
    )

    namespace = value('namespace')
    namespace = "/" + namespace.strip("/") if namespace.strip("/") else ""
    moveit_namespace = value('moveit_namespace')
    moveit_namespace = '/' + moveit_namespace.strip('/') if moveit_namespace.strip('/') else namespace + '/moveit'
    moveit_config.trajectory_execution = _trajectory_execution(robot, namespace)

    moveit_remappings = _moveit_remappings(namespace, moveit_namespace, backend)

    adapted_rviz = _adapt_rviz(rviz_config, namespace, moveit_namespace)

    # Simulation must be included before the ROS nodes to set simulated time.
    actions = []
    if use_sim_time:
        actions.extend([
            SetParameter(name='use_sim_time', value=True),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(gazebo_launch_file),
                launch_arguments={
                    'gui': value('gui'),
                    'model_file': str(description_file),
                    'gazebo_ecat_namespace': RobotTopics(namespace).ecat_namespace,
                    'active_tx_on_first_msg': value('active_tx_on_first_msg') or 'false',
                }.items(),
            ),
        ])

    # MoveIt and the robot controls use the same validated robot configuration.
    actions.extend(_moveit_nodes(
        moveit_config, moveit_namespace, time_parameters, moveit_remappings, adapted_rviz,
    ))
    actions.append(Node(
        package='advrf_ros2_io', executable='selected_joint_marker_node',
        namespace=namespace, output='screen',
        parameters=[{'robot_description': robot['description']}],
    ))
    launch_dir = Path(get_package_share_directory('advrf_ros2_bringup')) / 'launch'
    actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(launch_dir / 'motor_controllers.launch.py')),
        launch_arguments={
            'robot_config': value('robot_config'),
            'trajectory_controller_config': str(controllers_file),
            'controller_nodes_config': value('controller_nodes_config'),
            'namespace': namespace,
            'robot_description_file': str(description_file),
            'control_mode': value('control_mode'),
            'backend': backend,
        }.items()))
    # Start only the explicitly selected backend.
    if backend == 'bridge' and value('start_bridge') == 'true':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / 'backend_bridge.launch.py')),
            launch_arguments={
                'bridge_config': value('bridge_config'), 'namespace': namespace,
                'control_mode': context.launch_configurations.get('bridge_control_mode', value('control_mode')),
                'motor_start_config': context.launch_configurations.get('bridge_motor_start_config', ''),
                'active_tx_on_first_msg': value('active_tx_on_first_msg'),
            }.items(),
        ))
    elif backend == 'middleware':
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(launch_dir / 'backend_middleware.launch.py')),
            launch_arguments={
                'namespace': namespace, 'robot_config': value('robot_config'),
                'robot_description_file': str(description_file),
                'control_mode': value('control_mode'), 'start_motors': value('start_motors'),
            }.items(),
        ))
    return actions


REQUIRED_ARGUMENT_DESCRIPTIONS = {
    'robot_name': 'Robot name used by MoveIt',
    'robot_package': 'ROS package containing the robot MoveIt configuration',
    'robot_config': 'YAML file with motor IDs, gain profiles and optional operating limits',
    'controller_nodes_config': 'YAML file with ROS parameters for the controller nodes',
    'bridge_config': 'YAML file with EtherCAT ROS bridge parameters',
    'robot_description_file': 'URDF or Xacro robot model file; empty disables the model',
    'robot_srdf_file': 'SRDF file defining the MoveIt semantic robot model',
    'kinematics_file': 'YAML file defining MoveIt kinematics solvers',
    'trajectory_controller_config': 'YAML file defining the trajectory controller, action and optional joint list',
    'pilz_cartesian_limits_file': 'YAML file defining Pilz Cartesian planning limits',
    'rviz_config': 'RViz configuration file; empty uses RViz defaults',
}


def generate_launch_description():
    # Robot packages supply their configuration paths and Gazebo launcher.
    required = (
        'robot_name', 'robot_package', 'robot_config', 'controller_nodes_config',
        'bridge_config', 'robot_description_file', 'robot_srdf_file', 'kinematics_file',
        'trajectory_controller_config', 'pilz_cartesian_limits_file', 'rviz_config',
    )
    return LaunchDescription([
        *[DeclareLaunchArgument(name, description=REQUIRED_ARGUMENT_DESCRIPTIONS[name]) for name in required],
        # Simulation.
        DeclareLaunchArgument(
            'moveit_planning_config',
            default_value='',
            description='YAML file with default MoveIt velocity and acceleration scaling',
        ),
        DeclareLaunchArgument(
            'gazebo_launch_file',
            default_value='',
            description='Robot-specific Gazebo launcher; required for the gazebo backend',
        ),
        # Robot namespace.
        DeclareLaunchArgument(
            'namespace',
            default_value='/advrf/robot',
            description='Robot ROS namespace',
        ),
        # MoveIt.
        DeclareLaunchArgument(
            'moveit_namespace',
            default_value='',
            description='MoveIt ROS namespace; empty uses <namespace>/moveit',
        ),
        # Backend.
        DeclareLaunchArgument(
            'control_mode',
            default_value='',
            description='Motor control profile; empty uses the robot configuration default',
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
        DeclareLaunchArgument(
            'active_tx_on_first_msg',
            default_value='',
            choices=['', 'true', 'false'],
            description=(
                'Bridge transmission activation on first message; empty keeps the '
                'bridge configuration'
            ),
        ),
        # Simulation.
        DeclareLaunchArgument(
            'gui',
            default_value='true',
            choices=['true', 'false'],
            description='Show the Gazebo graphical interface',
        ),
        # Visualization.
        DeclareLaunchArgument(
            'use_rviz',
            default_value='true',
            choices=['true', 'false'],
            description='Launch RViz for robot visualization',
        ),
        OpaqueFunction(function=prepare_robot_config),
        OpaqueFunction(function=setup),
    ])
