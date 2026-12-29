"""Names shared by the robot launchers.

All public robot and EtherCAT interface names are defined here.  The
launchers still show which node uses each interface in their remappings.
"""
from advrf_ros2_motors_controller.ros_names import resolve_namespace


def resolve_topic_name(namespace, relative_name):
    """Resolve a relative interface name under a robot or MoveIt namespace."""
    if not relative_name or relative_name.startswith('/'):
        raise ValueError('interface name must be non-empty and relative')
    return resolve_namespace(namespace).rstrip('/') + '/' + relative_name


class RobotTopics:
    """Public interface names for one robot namespace."""

    def __init__(self, namespace, backend='external'):
        self.namespace = resolve_namespace(namespace)
        self.backend = backend

    def robot(self, relative_name):
        return resolve_topic_name(self.namespace, relative_name)

    def ecat(self, relative_name):
        return resolve_topic_name(self.ecat_namespace, relative_name)

    @property
    def ecat_namespace(self):
        return self.namespace if self.backend == 'middleware' else self.robot('ecat')

    @property
    def joint_states(self):
        return self.ecat('rx/joint_states')

    @property
    def motor_states(self):
        return self.ecat('rx/motors')

    @property
    def motor_commands(self):
        return self.ecat('tx/motors')

    @property
    def joint_commands(self):
        return self.robot('controllers/joint_commands')

    @property
    def selected_joint(self):
        return self.robot('inputs/selected_joint')

    @property
    def selected_joint_marker(self):
        return self.robot('inputs/selected_joint_marker')

    @property
    def set_active_tx(self):
        return self.ecat('set_active_tx')

    @property
    def active(self):
        return self.ecat('active')

    @property
    def set_trajectory_enabled(self):
        return self.robot('set_trajectory_enabled')

    @property
    def go_to_joint_positions(self):
        return self.robot('go_to_joint_positions')

    @property
    def follow_joint_trajectory(self):
        return self.robot('advrf_motors_controller/follow_joint_trajectory')
