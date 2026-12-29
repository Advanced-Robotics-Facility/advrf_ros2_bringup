"""Explicit motor power commands for a DDS middleware ReplCmd server."""
import threading

import rclpy
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from std_srvs.srv import Trigger
from advrf_ros2_interfaces.msg import CtrlCmd, Gains, ReplCmdContent
from advrf_ros2_interfaces.srv import ReplCmd
from ..config.robot_config_schema import adapt_central, load_central, select_motor_profile
from ..config.robot_config import robot_description

MODES = {'position': Gains.POSITION, 'velocity': Gains.VELOCITY,
         'impedance': Gains.IMPEDANCE, 'torque': Gains.TORQUE, 'current': Gains.CURRENT}


def motor_configuration(path, selected_mode, description_file=''):
    adapted = adapt_central(load_central(path), description=robot_description(description_file))
    names = list(adapted['hardware']['joint_map'].values())
    mode, ids, gains = select_motor_profile(adapted, selected_mode, names)
    return mode, [(name, motor_id, gains[5 * i:5 * (i + 1)])
                  for i, (name, motor_id) in enumerate(zip(names, ids))]


def command_request(motor_id, mode, start, gains=None):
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
        (command.gains.pos_kp, command.gains.pos_kd, command.gains.tor_kp,
         command.gains.tor_kd, command.gains.tor_ki) = (float(value) for value in gains)
    return request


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
        self.start_service = self.create_service(Trigger, 'start_motors',
                                                  self.start_motors, callback_group=group)
        self.stop_service = self.create_service(Trigger, 'stop_motors',
                                                 self.stop_motors, callback_group=group)
        auto_start = self.declare_parameter('start_motors', False).value
        self.get_logger().info(f'START/STOP ready for {len(self.motors)} motors; '
                               f'mode={self.mode}, using configured motor gains')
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
