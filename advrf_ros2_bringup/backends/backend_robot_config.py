"""Prepare one robot configuration and, when requested, bridge startup gains."""
from pathlib import Path
import tempfile

import yaml
from launch.actions import OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.logging import get_logger
from launch.substitutions import LaunchConfiguration

from ..config.robot_config import robot_description
from ..config.robot_config_builder import (
    apply_ecat_gains,
    build_bridge_profile,
    load_ecat_profile,
)
from ..config.robot_config_schema import (
    CONFIG_NODE_YAML_KEY,
    adapt_central,
    load_central,
    select_motor_profile,
)


def _launch_value(context, name):
    return LaunchConfiguration(name).perform(context)


def _write_robot_config(path, document):
    parameters = {CONFIG_NODE_YAML_KEY: {'ros__parameters': document}}
    path.write_text(yaml.safe_dump(parameters, sort_keys=False))


def _cleanup_action(directory):
    def cleanup(_context):
        directory.cleanup()
        return []
    return RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)]))


def _build_ec_cfg_config(context, document, mode, profile_override=None):
    mapping, profile = load_ecat_profile(
        context.environment.get('EC_CFG', ''),
        context.environment,
        profile_override,
        mode,
        document.get('motors'),
    )
    description = robot_description(_launch_value(context, 'robot_description_file'))
    result = apply_ecat_gains(document, mapping, profile, mode, description)
    return result, mapping, profile


def prepare_bridge_robot_config(context):
    """For explicit sources, synchronize the bridge START profile with ROS."""
    def value(key):
        return _launch_value(context, key)

    source = value('gains_source')
    path = value('robot_config')

    if source == 'yaml':  # Backward-compatible legacy behavior.
        return path, []

    if source not in ('ros2', 'ec_cfg'):
        raise ValueError(f'Unsupported bridge gains_source: {source}')
    if value('start_bridge') != 'true':
        raise ValueError('Explicit bridge gains_source requires start_bridge:=true to synchronize startup gains')

    document = load_central(path)
    mode = value('control_mode') or document.get('control_mode', 'position')

    if source == 'ec_cfg':
        document, mapping, original = _build_ec_cfg_config(context, document, mode)
    else:
        mapping, original = load_ecat_profile(
            context.environment.get('EC_CFG', ''), context.environment,
            mode=mode, motor_names=document.get('motors'),
        )
    description = robot_description(value('robot_description_file'))
    profile = build_bridge_profile(document, mapping, original, mode, description)

    for name in document['motors']:
        get_logger('robot_config_builder').info(
            f"{name}: mode={mode}, gains_source={source}, gains={profile[name]['gains']}"
        )

    directory = tempfile.TemporaryDirectory(prefix='advrf_robot_config_')
    try:
        root = Path(directory.name)
        resolved = root / 'robot_config.yaml'
        _write_robot_config(resolved, document)
        profile_path = root / 'motor_profile.yaml'
        profile_path.write_text(yaml.safe_dump(profile, sort_keys=False))
        # The bridge launcher receives the exact same gains and selected mode.
        context.launch_configurations['bridge_motor_start_config'] = str(profile_path)
        context.launch_configurations['bridge_control_mode'] = ''
    except BaseException:
        directory.cleanup()
        raise
    return str(resolved), [_cleanup_action(directory)]


def prepare_middleware_robot_config(context):
    """Use ROS YAML, EC_CFG profile, or middleware SDO gains."""
    def value(key):
        return _launch_value(context, key)

    source = value('gains_source')

    if source == 'yaml':
        return value('robot_config'), []

    if source == 'ros2':
        document = load_central(value('robot_config'))
        adapted = adapt_central(document, description=robot_description(value('robot_description_file')))
        mode, _ids, gains = select_motor_profile(adapted, value('control_mode'))
        for index, (motor_id, name) in enumerate(adapted['hardware']['joint_map'].items()):
            get_logger('robot_config_builder').info(
                f'{name} ({motor_id}): mode={mode}, gains_source=ros2, '
                f'gains={gains[5 * index:5 * index + 5]}'
            )
        return value('robot_config'), []

    if source == 'sdo':
        from .backend_middleware_replcmd import prepare_middleware_sdo_config
        return prepare_middleware_sdo_config(context)

    if source != 'ec_cfg':
        raise ValueError(f'Unsupported middleware gains_source: {source}')

    document = load_central(value('robot_config'))
    mode = value('control_mode') or document.get('control_mode', 'position')
    resolved, _, _ = _build_ec_cfg_config(context, document, mode)
    for name, motor in resolved['motors'].items():
        gains = [motor['profiles'][mode][f'gain_{i}'] for i in range(5)]
        get_logger('robot_config_builder').info(
            f"{name} ({motor['id']}): mode={mode}, gains_source=ec_cfg, gains={gains}"
        )

    directory = tempfile.TemporaryDirectory(prefix='advrf_robot_config_')
    try:
        path = Path(directory.name) / 'robot_config.yaml'
        _write_robot_config(path, resolved)
    except BaseException:
        directory.cleanup()
        raise
    return str(path), [_cleanup_action(directory)]


def prepare_robot_config(context):
    backend = LaunchConfiguration('backend').perform(context)
    source = LaunchConfiguration('gains_source').perform(context)

    if source == 'sdo' and backend != 'middleware':
        raise ValueError('gains_source:=sdo requires backend:=middleware')

    if backend == 'middleware':
        path, cleanup = prepare_middleware_robot_config(context)
    elif backend == 'bridge':
        path, cleanup = prepare_bridge_robot_config(context)
    elif backend in ('external', 'gazebo') and source in ('yaml', 'ros2'):
        path, cleanup = LaunchConfiguration('robot_config').perform(context), []
    else:
        raise ValueError(f'Unsupported gains_source {source!r} for backend {backend!r}')

    context.launch_configurations['robot_config'] = path
    return cleanup
