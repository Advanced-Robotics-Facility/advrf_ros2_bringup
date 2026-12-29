"""Load robot configuration from explicit ROS resource paths."""
from pathlib import Path

from .robot_config_schema import MODES, adapt_central, load_central, select_motor_profile
from ..utils.parameter_utils import node_parameters_from_document
from ..utils.yaml_utils import read_yaml


# ROS names are relative to the selected namespace unless they start with / or ~.
COMMAND_CONTROLLER_CONFIG = 'joint_command_controller_node'
TRAJECTORY_CONTROLLER_CONFIG = 'joint_trajectory_controller_node'
GO_TO_CONFIG = 'joint_go_to_node'
DEFAULT_CONTROLLER_NAME = 'advrf_motors_controller'
DEFAULT_ACTION_NAMESPACE = 'follow_joint_trajectory'


def robot_description(path):
    if not path:
        return ''

    path = Path(path).expanduser().resolve(strict=True)

    if path.suffix == '.xacro':
        import xacro
        return xacro.process_file(str(path)).toxml()

    return path.read_text()


def load_robot(robot_config, namespace, urdf='', control_mode='', *,
               controller_config, controllers_config):
    configuration_file = Path(robot_config).expanduser().resolve(strict=True)
    central = load_central(configuration_file)
    document = read_yaml(controller_config)
    if 'controller' in document:
        controller = document['controller']
        name = controller.get('name', DEFAULT_CONTROLLER_NAME)
        document = {}
    elif 'moveit_simple_controller_manager' in document:
        manager = document['moveit_simple_controller_manager']
        names = manager['controller_names']
        if len(names) != 1:
            raise ValueError('ADVRF currently requires one shared FollowJointTrajectory controller')
        name = names[0]
        controller = manager[name]
    else:
        controller = {}
        name = DEFAULT_CONTROLLER_NAME
        document = {}

    if not isinstance(name, str) or not name.strip('/'):
        raise ValueError('Invalid trajectory controller name')

    # By default, the order in robot_config.yaml is the controller order.
    # An explicit list remains supported for controllers managing a subset.
    joints = controller.get('joints', list(central.get('motors', {})))

    if (controller.get('type', 'FollowJointTrajectory') != 'FollowJointTrajectory' or not isinstance(joints, list)
            or not joints or any(not isinstance(j, str) or not j for j in joints)
            or len(set(joints)) != len(joints)):
        raise ValueError(
            'Expected FollowJointTrajectory with unique nonempty joint names'
        )

    action = controller.get('action_ns', DEFAULT_ACTION_NAMESPACE)

    if not isinstance(action, str) or not action.strip('/'):
        raise ValueError('Invalid trajectory action namespace')

    prefix = namespace.rstrip('/')
    full_controller = name if name.startswith('/') else prefix + '/' + name
    full_action = full_controller.rstrip('/') + '/' + action.strip('/')

    description = robot_description(urdf)
    adapted = adapt_central(central, joints, description)
    limits = adapted['limits']
    mode, ids, command = select_motor_profile(adapted, control_mode, joints)

    settings = read_yaml(controllers_config)
    nodes = {
        node: node_parameters_from_document(settings, node, namespace)
        for node in (
            COMMAND_CONTROLLER_CONFIG,
            TRAJECTORY_CONTROLLER_CONFIG,
            GO_TO_CONFIG,
        )
    }

    for node, values in nodes.items():
        for key, expected in limits.items():
            if key in values and values[key] != expected:
                raise ValueError(
                    f'{node}: {key} must come from the shared joint limits'
                )

        values.update(limits)

        if 'action_name' in values and values['action_name'] != full_action:
            raise ValueError(f'{node}: action_name must match moveit_controllers.yaml')

    nodes[COMMAND_CONTROLLER_CONFIG].update(motor_ids=ids, joint_gains=command)
    # Converter currently receives the selected gains; drive mode is set by START.
    nodes[COMMAND_CONTROLLER_CONFIG]['control_mode'] = mode
    nodes[TRAJECTORY_CONTROLLER_CONFIG]['action_name'] = full_action
    nodes[GO_TO_CONFIG]['action_name'] = full_action

    adapted['parameters']['control_mode'] = mode

    return {
        'nodes': nodes,
        'limits': limits,
        'description': description,
        'moveit': document,
        'action_name': full_action,
        'control_mode': mode,
        'configuration_parameters': adapted['parameters'],
        'configuration_file': str(configuration_file),
        'moveit_limits': adapted['moveit_limits'],
    }
