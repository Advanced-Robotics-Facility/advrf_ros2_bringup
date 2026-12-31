"""Build robot and bridge startup configurations from explicit gain sources."""
from copy import deepcopy
from pathlib import Path

from launch.logging import get_logger

from ..backends.backend_bridge_config_override import resolve_path
from ..utils.yaml_utils import read_yaml
from .robot_config_schema import GAIN_KEYS, adapt_central

MODE_CODES = {
    'position': 0x3B,
    'velocity': 0x71,
    'impedance': 0xD4,
    'torque': 0xCC,
    'current': 0xDD,
}


def _find_motor_profile(directory, mode, motor_names):
    """Find the unique YAML whose configured motors all use the chosen mode."""
    if mode not in MODE_CODES:
        raise ValueError(f'Unsupported control mode: {mode}')
    names = set(motor_names or ())
    if not names:
        raise ValueError('Define at least one motor in robot_config')

    matches = []
    for candidate in sorted(directory.iterdir()):
        if not candidate.is_file() or candidate.suffix.lower() not in ('.yaml', '.yml'):
            continue
        data = read_yaml(candidate)
        if isinstance(data, dict) and all(
            isinstance(data.get(name), dict)
            and data[name].get('control_mode') == MODE_CODES[mode]
            for name in names
        ):
            matches.append(candidate)

    if not matches:
        raise ValueError(f'No EC_CFG motor profile for control mode {mode} in {directory}')
    if len(matches) > 1:
        raise ValueError(
            f'Multiple EC_CFG motor profiles for control mode {mode}: '
            + ', '.join(str(item) for item in matches)
        )
    return matches[0]


def load_ecat_profile(ec_cfg, environment, profile_override=None, mode=None, motor_names=None):
    """Read the ID map and select an EtherCAT motor profile.

    An explicit profile takes precedence. Otherwise, when a mode is given,
    search the directory containing the profile referenced by EC_CFG.
    """
    if not ec_cfg:
        raise ValueError('EC_CFG is required to resolve the EtherCAT motor profile')

    path = Path(ec_cfg).expanduser().resolve(strict=True)
    cfg = read_yaml(path)

    try:
        robot = cfg['robot']
        mapping_path = resolve_path(robot['robot_id_map_path'], path.parent, environment)
        control_path = resolve_path(robot['robot_control_path'], path.parent, environment)
        mapping = read_yaml(mapping_path)['joint_map']
        control = read_yaml(control_path)
        selected_profile = profile_override or control['motor']['config_path']
        profile_path = resolve_path(selected_profile, control_path.parent, environment)
        if mode is not None and profile_override is None:
            profile_path = _find_motor_profile(profile_path.parent, mode, motor_names)
            get_logger('robot_config_builder').info(f'EC_CFG motor profile for {mode}: {profile_path}')
        profile = read_yaml(profile_path)
    except (KeyError, TypeError) as error:
        raise ValueError('EC_CFG requires a robot ID map and motor profile') from error

    if not isinstance(mapping, dict) or not isinstance(profile, dict):
        raise ValueError('Invalid EtherCAT ID map or motor profile')

    return mapping, profile


def validate_joint_map(document, mapping):
    """Reject mismatched IDs or names rather than assigning a motor implicitly."""
    invalid_entry = any(
        type(identifier) is not int or identifier < 0 or not isinstance(name, str) or not name
        for identifier, name in mapping.items()
    )
    if invalid_entry or len(set(mapping.values())) != len(mapping):
        raise ValueError('EC_CFG joint map must have unique nonnegative IDs and joint names')

    motors = document.get('motors')
    if not isinstance(motors, dict) or not motors:
        raise ValueError('Define at least one motor in robot_config')

    for name, motor in motors.items():
        if not isinstance(motor, dict) or type(motor.get('id')) is not int:
            raise ValueError(f'{name}: missing motor ID')
        if mapping.get(motor['id']) != name:
            raise ValueError(f'{name}: robot_config and EC_CFG joint map disagree for ID {motor["id"]}')


def apply_ecat_gains(document, mapping, profile, mode, description):
    """Replace selected ROS gains with the configured EtherCAT motor profile."""
    if mode not in MODE_CODES:
        raise ValueError(f'Unsupported control mode: {mode}')

    validate_joint_map(document, mapping)
    result = deepcopy(document)
    for name, motor in result['motors'].items():
        item = profile.get(name)
        if not isinstance(item, dict) or item.get('control_mode') != MODE_CODES[mode]:
            raise ValueError(f'{name}: EC_CFG motor profile does not match control mode {mode}')
        gains = item.get('gains')
        if not isinstance(gains, list) or len(gains) != 5:
            raise ValueError(f'{name}: EC_CFG motor profile requires five gains')

        profiles = motor.get('profiles')
        if not isinstance(profiles, dict):
            raise ValueError(f'{name}: missing profiles')
        previous = profiles.get(mode, {})
        if not isinstance(previous, dict):
            raise ValueError(f'{name}: invalid {mode} profile')
        profiles[mode] = {
            **{k: previous[k] for k in ('gain_bounds',) if k in previous},
            **dict(zip(GAIN_KEYS, gains)),
        }

    result['control_mode'] = mode
    adapt_central(result, description=description)
    return result


def build_bridge_profile(document, mapping, original_profile, mode, description):
    """Clone the EtherCAT profile with exactly the validated selected ROS gains."""
    validate_joint_map(document, mapping)
    if mode not in MODE_CODES:
        raise ValueError(f'Unsupported control mode: {mode}')
    adapt_central(document, description=description)
    result = deepcopy(original_profile)
    configured = {
        name for name, value in result.items()
        if isinstance(value, dict) and 'control_mode' in value
    }
    if configured != set(document['motors']):
        raise ValueError('EC_CFG motor profile and robot_config must contain the same motors')

    for name, motor in document['motors'].items():
        current = result.get(name)
        if not isinstance(current, dict) or not isinstance(current.get('motor_type'), str):
            raise ValueError(f'{name}: EC_CFG profile must declare motor_type')
        selected = motor['profiles'].get(mode)
        if not isinstance(selected, dict) or any(key not in selected for key in GAIN_KEYS):
            raise ValueError(f'{name}: incomplete {mode} gains')
        current['control_mode'] = MODE_CODES[mode]
        current['gains'] = [selected[key] for key in GAIN_KEYS]

    return result
