"""Single motor definition, scalar ROS parameters and consumer adapters."""
import re
from ..utils.joint_limits import limits_from_entries
from ..utils.parameter_utils import flatten
from ..utils.validation import number
from ..utils.yaml_utils import read_yaml


# ROS names are relative to the selected namespace unless they start with / or ~.
CONFIG_NODE_YAML_KEY = '/**/robot_config_node'

MODES = {'position', 'velocity', 'impedance', 'torque', 'current'}
FLOAT_MAX = 3.402823466e38
GAIN_KEYS = tuple(f'gain_{i}' for i in range(5))


def load_central(path):
    document = read_yaml(path)

    try:
        return document[CONFIG_NODE_YAML_KEY]['ros__parameters']
    except KeyError as error:
        raise ValueError(f'{path}: expected /**/robot_config_node.ros__parameters') from error


def gain_range(profile, key):
    bounds = profile.get('gain_bounds', {}).get(key, {})

    if set(bounds) - {'min', 'max'}:
        raise ValueError(f'{key}: bounds support min and max only')

    lower = number(bounds.get('min', -FLOAT_MAX), f'{key} minimum')
    upper = number(bounds.get('max', FLOAT_MAX), f'{key} maximum')

    if not -FLOAT_MAX <= lower <= upper <= FLOAT_MAX:
        raise ValueError(f'{key}: invalid float32 gain bounds')

    return lower, upper


def adapt_central(document, joints=None, description=''):
    if set(document) - {'motors', 'planning', 'control_mode'}:
        raise ValueError(
            'Robot configuration supports motors, planning and control_mode only'
        )

    motors = document.get('motors')

    if not isinstance(motors, dict) or not motors:
        raise ValueError('Define at least one motor')

    joints = list(motors) if joints is None else joints

    if len(joints) != len(set(joints)) or any(j not in motors for j in joints):
        raise ValueError(
            'Controller joints must be unique and present in robot_config.yaml'
        )

    entries = {}
    mapping = {}
    profiles = {}

    for name, motor in motors.items():
        if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', name):
            raise ValueError(
                f'{name}: motor name must be usable as a ROS joint/parameter name'
            )

        if not isinstance(motor, dict) or not {'id', 'profiles'} <= set(motor) or set(motor) - {'id', 'limits', 'profiles'}:
            raise ValueError(f'{name}: expected id, profiles and optional limits')

        identifier = motor['id']

        if (
            type(identifier) is not int
            or not 0 <= identifier <= 2147483647
            or identifier in mapping
        ):
            raise ValueError(f'{name}: ID must be a unique nonnegative int32')

        mapping[identifier] = name

        # Optional YAML limits may be stricter than the URDF. Missing values
        # must be provided by the robot description.
        limits = motor.get('limits', {})
        names = {
            'position_lower': 'min_position',
            'position_upper': 'max_position',
            'max_velocity': 'max_velocity',
            'max_acceleration': 'max_acceleration',
        }
        if not isinstance(limits, dict) or set(limits) - set(names):
            raise ValueError(f'{name}: unknown operating limits')
        entries[name] = {destination: limits[source] for source, destination in names.items()
                         if source in limits}

        if not isinstance(motor['profiles'], dict) or not motor['profiles']:
            raise ValueError(f'{name}: define at least one gain profile')

        for mode, profile in motor['profiles'].items():
            if mode not in MODES or set(profile) - {'gain_bounds'} != set(GAIN_KEYS):
                raise ValueError(f'{name}/{mode}: expected gain_0 through gain_4')

            if set(profile.get('gain_bounds', {})) - set(GAIN_KEYS):
                raise ValueError(f'{name}/{mode}: unknown gain bound')

            values = []

            for key in GAIN_KEYS:
                value = number(profile[key], f'{name}/{mode}/{key}')
                lower, upper = gain_range(profile, key)

                if not lower <= value <= upper:
                    raise ValueError(
                        f'{name}/{mode}/{key}: gain outside configured bounds'
                    )

                values.append(value)

            if mode in ('position', 'velocity') and any(v != 0 for v in values[3:]):
                raise ValueError(
                    f'{name}/{mode}: native profile gain_3/gain_4 must be zero'
                )

            profiles.setdefault(mode, {})[name] = {'gains': values}

    mode = document.get('control_mode', 'position')

    if mode not in MODES or any(
        mode not in motor['profiles']
        for motor in motors.values()
    ):
        raise ValueError(f'Every motor must define the selected control_mode {mode}')
    # Validate even motors outside this controller, preserving one valid definition.

    all_limits = limits_from_entries(entries, list(motors), description)
    limits = all_limits if joints == list(motors) else limits_from_entries(entries, joints, description)

    # MoveIt receives explicit resolved limits, including URDF-derived values.
    entries = {
        name: {
            'has_position_limits': True,
            'min_position': all_limits['position_lower'][index],
            'max_position': all_limits['position_upper'][index],
            'has_velocity_limits': True,
            'max_velocity': all_limits['max_velocity'][index],
            'has_acceleration_limits': True,
            'max_acceleration': all_limits['max_acceleration'][index],
        }
        for index, name in enumerate(all_limits['joints'])
    }

    planning = document.get('planning', {})

    if set(planning) - {
        'default_velocity_scaling_factor',
        'default_acceleration_scaling_factor',
    }:
        raise ValueError('Unknown planning setting')

    planning = {
        key: number(planning.get(key, .1), key)
        for key in (
            'default_velocity_scaling_factor',
            'default_acceleration_scaling_factor',
        )
    }

    if any(not 0 < value <= 1 for value in planning.values()):
        raise ValueError('Planning scaling factors must be in (0, 1]')
    # Normalize numeric leaves to double except integer motor IDs.

    parameters = flatten(document)

    for key in parameters:
        if not key.endswith('.id') and key != 'control_mode':
            parameters[key] = number(parameters[key], key)

    return {
        'limits': limits,
        'hardware': {
            'joint_map': mapping,
            'profiles': profiles,
        },
        'parameters': parameters,
        'moveit_limits': {**planning, 'joint_limits': entries},
    }


def select_motor_profile(adapted, control_mode='', joints=None):
    """Return the validated mode, motor IDs and gains in joint order."""
    hardware = adapted['hardware']
    motors = hardware['joint_map']
    names = list(motors.values()) if joints is None else joints
    mode = control_mode or adapted['parameters'].get('control_mode', 'position')
    profiles = hardware['profiles']
    if mode not in MODES or mode not in profiles:
        raise ValueError(f'No configured profile for control mode {mode}')
    identifiers = {name: identifier for identifier, name in motors.items()}
    motor_ids = []
    gains = []
    for joint in names:
        if joint not in identifiers:
            raise ValueError(f'Missing hardware mapping: {joint}')
        profile = profiles[mode].get(joint)
        if profile is None:
            raise ValueError(f'No {mode!r} profile for motor {joint}')
        motor_ids.append(identifiers[joint])
        gains.extend(profile['gains'])
    return mode, motor_ids, gains
