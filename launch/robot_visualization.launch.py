"""Robot state publisher and optional RViz; no controllers or hardware startup."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from advrf_ros2_bringup.config.robot_config import robot_description
from advrf_ros2_bringup.utils.topic_names import RobotTopics


def setup(context):
    def value(name):
        return LaunchConfiguration(name).perform(context)

    def enabled(name):
        return value(name).lower() == 'true'

    topics = RobotTopics(value('namespace'), value('backend'))
    namespace = topics.namespace
    description = robot_description(value('robot_description_file'))
    actions = []
    if description:
        actions.append(Node(package='robot_state_publisher', executable='robot_state_publisher',
                            namespace=namespace, output='screen',
                            parameters=[{'robot_description': description}],
                            remappings=[
                                ('joint_states', topics.joint_states),
                                ('robot_description', '/robot_description'),
                            ]))
    if enabled('use_rviz'):
        rviz = value('rviz_config')
        if not description:
            raise ValueError('RViz robot visualization requires robot_description_file')
        actions.append(Node(package='rviz2', executable='rviz2', output='screen',
                            arguments=['-d', rviz] if rviz else [],
                            remappings=[('inputs/selected_joint', topics.selected_joint)]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        # Robot namespace.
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
        # Visualization.
        DeclareLaunchArgument(
            'use_rviz',
            default_value='false',
            description='Launch RViz for robot visualization',
        ),
        DeclareLaunchArgument(
            'rviz_config',
            default_value='',
            description='RViz configuration file; empty uses RViz defaults',
        ),
        DeclareLaunchArgument(
            'backend',
            default_value='external',
            choices=['external', 'bridge', 'middleware', 'gazebo'],
            description='Robot backend: external, bridge, middleware or gazebo',
        ),
        OpaqueFunction(function=setup),
    ])
