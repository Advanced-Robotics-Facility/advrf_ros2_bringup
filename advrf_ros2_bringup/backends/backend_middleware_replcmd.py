"""Motor START/STOP and gain SDO reads via the middleware ReplCmd service."""
from copy import deepcopy
import math
import os
import tempfile
import threading

import rclpy
import yaml
from advrf_ros2_interfaces.msg import CtrlCmd, Gains, ReplCmdContent
from advrf_ros2_interfaces.srv import ReplCmd
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger

from ..config.robot_config import robot_description
from ..config.robot_config_schema import (
    CONFIG_NODE_YAML_KEY,
    GAIN_KEYS,
    MODES as SUPPORTED_MODES,
    adapt_central,
    load_central,
    select_motor_profile,
)
from ..utils.validation import number

MODES = {
    'position': Gains.POSITION,
    'velocity': Gains.VELOCITY,
    'impedance': Gains.IMPEDANCE,
    'torque': Gains.TORQUE,
    'current': Gains.CURRENT,
}


def motor_configuration(path, selected_mode, description_file=''):
    """Prepare motor IDs and gains for a middleware START request."""
    adapted = adapt_central(load_central(path), description=robot_description(description_file))
    names = list(adapted['hardware']['joint_map'].values())
    mode, ids, gains = select_motor_profile(adapted, selected_mode, names)
    motors = [
        (name, motor_id, gains[5 * i:5 * (i + 1)])
        for i, (name, motor_id) in enumerate(zip(names, ids))
    ]
    return mode, motors


def command_request(motor_id, mode, start, gains=None):
    """Build a middleware START or STOP request for one motor."""
    request = ReplCmd.Request()
    request.request.type = ReplCmdContent.CTRL_CMD
    command = request.request.ctrl_cmd
    command.type = CtrlCmd.CTRL_CMD_START if start else CtrlCmd.CTRL_CMD_STOP
    command.board_id = motor_id

    if start:
        command.value = float(MODES[mode])
        if gains is None or len(gains) != 5:
            raise ValueError('Motor START requires five configured gains')
        command.gains.type = MODES[mode]
        # The master's REPL converts these named fields to gain slots 0..4.
        (
            command.gains.pos_kp,
            command.gains.pos_kd,
            command.gains.tor_kp,
            command.gains.tor_kd,
            command.gains.tor_ki,
        ) = (float(value) for value in gains)

    return request

def merge_motor_gains(document, mode, device_gains):
    """Return a copy with the selected profile completed from ID-keyed gains.

    YAML values take precedence, including an explicit zero. Device values are
    keyed by motor ID and then by gain_0 .. gain_4. A missing value fails closed.
    Other profiles are left unchanged and normal schema validation remains the
    caller's responsibility before the result is used for control.
    """
    if mode not in SUPPORTED_MODES:
        raise ValueError(f'Unsupported control mode: {mode}')

    result = deepcopy(document)
    motors = result.get('motors')
    if not isinstance(motors, dict) or not motors:
        raise ValueError('Define at least one motor')

    for name, motor in motors.items():
        if not isinstance(motor, dict) or type(motor.get('id')) is not int:
            raise ValueError(f'{name}: missing motor ID')
        profiles = motor.get('profiles')
        if not isinstance(profiles, dict) or not isinstance(profiles.get(mode), dict):
            raise ValueError(f'{name}: missing {mode} profile')

        profile = profiles[mode]
        observed = device_gains.get(motor['id'], {})
        if not isinstance(observed, dict):
            raise ValueError(f'{name}: invalid device gains')
        for key in GAIN_KEYS:
            if key not in profile:
                if key not in observed:
                    raise ValueError(f'{name}/{mode}/{key}: no YAML override or device value')
                profile[key] = observed[key]

    return result

# Each entry maps a ROS gain slot to an SDO name and its conversion scale.
_CENTAC_FIELDS = {
    'position': {
        'gain_0': ('gain_0', 1.),
        'gain_1': ('gain_1', 1.),
        'gain_4': ('gain_4', 1.),
    },
    'velocity': {
        'gain_0': ('gain_0', 1.),
        'gain_1': ('gain_1', 1.),
        'gain_4': ('gain_4', 1.),
    },
    'impedance': {
        'gain_0': ('gain_0', 1.),
        'gain_1': ('gain_1', 1.),
        'gain_2': ('gain_2', 10000.),
        'gain_3': ('gain_3', 10000.),
        'gain_4': ('gain_4', 10000.),
    },
    'torque': {
        'gain_0': ('p_gain_cc', 1.),
        'gain_1': ('i_gain_cc', 1.),
    },
    'current': {
        'gain_0': ('p_gain_cc', 1.),
        'gain_1': ('i_gain_cc', 1.),
    },
}


_SYNAPTICON_FIELDS = {
    'position': {
        'gain_0': ('Position_controller_2012.Position_loop_Kp', 1.),
        'gain_1': ('Position_controller_2012.Position_loop_Ki', 1.),
        'gain_2': ('Position_controller_2012.Position_loop_Kd', 1.),
    },
    'velocity': {
        'gain_0': ('Velocity_controller_2011.Controller_Kp', 1.),
        'gain_1': ('Velocity_controller_2011.Controller_Ki', 1.),
        'gain_2': ('Velocity_controller_2011.Controller_Kd', 1.),
    },
    'impedance': {
        'gain_0': ('Impedance_controller_2060.Stiffness', 1.),
        'gain_1': ('Impedance_controller_2060.Damping', 1.),
        'gain_2': ('Impedance_controller_2060.Joint_torque_controller_Kp', 1.),
        'gain_3': ('Impedance_controller_2060.Joint_torque_controller_Ki', 1.),
        'gain_4': ('Impedance_controller_2060.Joint_torque_controller_Kd', 1.),
    },
}

_MAPPINGS = {'centac': _CENTAC_FIELDS, 'synapticon': _SYNAPTICON_FIELDS}


def required_sdos(motor_type, mode):
    """Return the SDO names required for a supported motor type and mode."""
    if motor_type not in _MAPPINGS or mode not in _MAPPINGS[motor_type]:
        raise ValueError(f'Unsupported SDO gain mapping: {motor_type}/{mode}')
    return tuple(name for name, _ in _MAPPINGS[motor_type][mode].values())


def resolve_sdo_gains(motor_type, mode, values):
    """Convert SDO values to gain slots; unused slots default to zero."""
    required_sdos(motor_type, mode)
    if not isinstance(values, dict):
        raise ValueError('SDO values must be a mapping')
    result = {f'gain_{i}': 0. for i in range(5)}
    for key, (name, scale) in _MAPPINGS[motor_type][mode].items():
        if name not in values:
            raise ValueError(f'{motor_type}/{mode}: missing SDO {name}')
        result[key] = number(values[name], f'{motor_type}/{mode}/{name}') / scale
    return result


def identify_motor_type(names):
    """Recognize a supported SDO layout; reject incomplete or ambiguous layouts."""
    if not isinstance(names, list) or not all(isinstance(name, str) for name in names):
        raise ValueError('SDO discovery must return a list of names')
    available = set(names)
    signatures = {
        'centac': {f'gain_{i}' for i in range(5)},
        'synapticon': {f'Position_controller_2012.Position_loop_{suffix}'
                       for suffix in ('Kp', 'Ki', 'Kd')},
    }
    matches = [name for name, signature in signatures.items() if signature <= available]
    if len(matches) != 1:
        raise ValueError(f'Unsupported or ambiguous motor SDO layout: {matches}')
    return matches[0]


def _call(client, node, request, motor_id, timeout):
    import rclpy
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    if not future.done():
        client.remove_pending_request(future)
        raise TimeoutError(f'motor {motor_id}: SDO request timed out')
    response = future.result()
    if response is None or not response.success:
        raise RuntimeError(f'motor {motor_id}: SDO request failed: {response.msg if response else "no response"}')
    return yaml.safe_load(response.msg)


def read_motor_gains(client, node, motor_id, mode, timeout):
    """Discover the SDO layout and read the selected gain profile."""
    from advrf_ros2_interfaces.msg import ReplCmdContent, SlaveSdoInfo
    from advrf_ros2_interfaces.srv import ReplCmd

    request = ReplCmd.Request()
    request.request.type = ReplCmdContent.SLAVE_SDO_INFO
    request.request.slave_sdo_info.type = SlaveSdoInfo.SDO_NAME
    request.request.slave_sdo_info.board_id = motor_id
    available = _call(client, node, request, motor_id, timeout)
    motor_type = identify_motor_type(available)
    names = required_sdos(motor_type, mode)
    missing = set(names) - set(available)
    if missing:
        raise ValueError(f'motor {motor_id}: missing SDOs: {sorted(missing)}')
    request = ReplCmd.Request()
    request.request.type = ReplCmdContent.SLAVE_SDO_CMD
    request.request.slave_sdo_cmd.board_id = motor_id
    request.request.slave_sdo_cmd.rd_sdo = list(names)
    values = _call(client, node, request, motor_id, timeout)
    if not isinstance(values, dict):
        raise ValueError(f'motor {motor_id}: expected an SDO value map')
    parsed = {}
    for name in names:
        try:
            if isinstance(values[name], bool):
                raise ValueError('boolean is not a gain')
            value = float(values[name])
        except (KeyError, TypeError, ValueError) as error:
            raise ValueError(f'motor {motor_id}: invalid or missing SDO {name}') from error
        if not math.isfinite(value):
            raise ValueError(f'motor {motor_id}: invalid SDO {name}')
        parsed[name] = value
    node.get_logger().info(f'motor {motor_id}: recognized SDO layout {motor_type}')
    return resolve_sdo_gains(motor_type, mode, parsed)


class BackendMiddlewareMotorStartStop(Node):
    def __init__(self):
        super().__init__('backend_middleware_motor_start_stop')

        path = self.declare_parameter('robot_config', '').value
        selected = self.declare_parameter('control_mode', '').value
        description_file = self.declare_parameter('robot_description_file', '').value
        self.timeout = float(self.declare_parameter('service_timeout', 3.0).value)
        if not path or not 0 < self.timeout <= 60:
            raise ValueError('robot_config and a service_timeout in (0, 60] are required')

        self.mode, self.motors = motor_configuration(path, selected, description_file)
        group = ReentrantCallbackGroup()
        self.client = self.create_client(ReplCmd, 'replCmd', callback_group=group)
        self.lock = threading.Lock()
        self.start_service = self.create_service(
            Trigger, 'start_motors', self.start_motors, callback_group=group,
        )
        self.stop_service = self.create_service(
            Trigger, 'stop_motors', self.stop_motors, callback_group=group,
        )

        auto_start = self.declare_parameter('start_motors', False).value
        self.get_logger().info(
            f'START/STOP ready for {len(self.motors)} motors; '
            f'mode={self.mode}, using configured motor gains'
        )
        if auto_start:
            self.start_timer = self.create_timer(0.1, self.start_once, callback_group=group)

    def start_once(self):
        self.start_timer.cancel()
        self.get_logger().info('Automatic START requested; waiting for ReplCmd')
        response = self.run_commands(True, Trigger.Response())
        if response.success:
            self.get_logger().info('Automatic START: ' + response.message)
        else:
            self.get_logger().error('Automatic START failed: ' + response.message)

    def start_motors(self, request, response):
        return self.run_commands(True, response)

    def stop_motors(self, request, response):
        return self.run_commands(False, response)

    def run_commands(self, start, response):
        if not self.lock.acquire(blocking=False):
            response.success = False
            response.message = 'Another motor operation is in progress'
            return response
        try:
            if not self.client.wait_for_service(timeout_sec=self.timeout):
                response.success = False
                response.message = 'ReplCmd unavailable; no commands sent'
                return response
            results = []
            success = True
            for name, motor_id, gains in self.motors:
                done = threading.Event()
                future = self.client.call_async(command_request(motor_id, self.mode, start, gains))
                future.add_done_callback(lambda _: done.set())
                if not done.wait(self.timeout):
                    self.client.remove_pending_request(future)
                    results.append(f'{name} ({motor_id}): timeout; outcome unknown')
                    success = False
                    # Stop after an unknown result: service may still be processing.
                    break
                try:
                    result = future.result()
                    if result is None or not result.success:
                        results.append(f'{name} ({motor_id}): {result.msg if result else "no response"}')
                        success = False
                        if start:
                            break
                    else:
                        results.append(f'{name} ({motor_id}): acknowledged')
                except Exception as error:
                    results.append(f'{name} ({motor_id}): {error}; outcome unknown')
                    success = False
                    break
            response.success = success
            response.message = '; '.join(results)
            return response
        finally:
            self.lock.release()


def prepare_middleware_sdo_config(context):
    """Return the validated temporary configuration and its cleanup action."""
    from launch.actions import RegisterEventHandler
    from launch.event_handlers import OnShutdown
    from launch.actions import OpaqueFunction
    from launch.substitutions import LaunchConfiguration

    def value(key):
        return LaunchConfiguration(key).perform(context)

    document = load_central(value('robot_config'))
    motors = document.get('motors', {})
    if not isinstance(motors, dict) or not motors:
        raise ValueError('Define at least one motor in robot_config')
    mode = value('control_mode') or document.get('control_mode', 'position')
    timeout = float(value('sdo_timeout'))
    if not 0 < timeout <= 60:
        raise ValueError('sdo_timeout must be in (0, 60]')

    rclpy.init(args=[])
    node = rclpy.create_node('sdo_gains_resolver', namespace=value('namespace'))
    try:
        client = node.create_client(ReplCmd, 'replCmd')
        if not client.wait_for_service(timeout_sec=timeout):
            raise RuntimeError('replCmd unavailable; no controllers started')
        gains = {}
        for name, motor in motors.items():
            gains[motor['id']] = read_motor_gains(client, node, motor['id'], mode, timeout)
        resolved = merge_motor_gains(document, mode, gains)
        adapt_central(resolved, description=robot_description(value('robot_description_file')))
        for name, motor in resolved['motors'].items():
            node.get_logger().info(f"Resolved {name} ({motor['id']}) {mode}: {motor['profiles'][mode]}")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    fd, path = tempfile.mkstemp(prefix='robot_gains_', suffix='.yaml')
    try:
        with os.fdopen(fd, 'w', encoding='utf-8') as stream:
            yaml.safe_dump({CONFIG_NODE_YAML_KEY: {'ros__parameters': resolved}}, stream, sort_keys=False)
    except BaseException:
        os.unlink(path)
        raise

    def cleanup(_context):
        try:
            os.unlink(path)
        except FileNotFoundError:
            pass
        return []

    return path, [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)]))]

def main():
    rclpy.init()
    node = None
    executor = MultiThreadedExecutor(num_threads=3)
    try:
        node = BackendMiddlewareMotorStartStop()
        executor.add_node(node)
        executor.spin()
    finally:
        executor.shutdown()
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
