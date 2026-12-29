"""Expose motor START/STOP through the EtherCAT middleware."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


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
            'robot_config',
            description='YAML file with motor IDs, gain profiles and optional operating limits',
        ),
        # Backend.
        DeclareLaunchArgument(
            'robot_description_file',
            default_value='',
            description='URDF or Xacro model with joint limits',
        ),
        DeclareLaunchArgument(
            'control_mode',
            default_value='',
            description='Motor control profile; empty uses the robot configuration default',
        ),
        DeclareLaunchArgument(
            'service_timeout',
            default_value='3.0',
            description='Maximum time in seconds to wait for the middleware service',
        ),
        DeclareLaunchArgument(
            'start_motors',
            default_value='false',
            choices=['true', 'false'],
            description='Request motor startup through the middleware backend',
        ),
        Node(
            package='advrf_ros2_bringup',
            executable='backend_middleware_motor_start_stop',
            namespace=LaunchConfiguration('namespace'),
            output='screen',
            parameters=[{
                'robot_config': ParameterValue(LaunchConfiguration('robot_config'), value_type=str),
                'robot_description_file': ParameterValue(LaunchConfiguration('robot_description_file'), value_type=str),
                'control_mode': ParameterValue(LaunchConfiguration('control_mode'), value_type=str),
                'service_timeout': ParameterValue(LaunchConfiguration('service_timeout'), value_type=float),
                'start_motors': ParameterValue(LaunchConfiguration('start_motors'), value_type=bool),
            }],
        ),
    ])
