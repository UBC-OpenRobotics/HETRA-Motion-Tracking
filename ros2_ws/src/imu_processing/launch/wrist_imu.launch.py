from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('serial_device', default_value='/dev/ttyUSB0'),
        DeclareLaunchArgument('baud', default_value='115200'),
        Node(
            package='micro_ros_agent',
            executable='micro_ros_agent',
            arguments=[
                'serial', '--dev', LaunchConfiguration('serial_device'),
                '-b', LaunchConfiguration('baud'),
            ],
            output='screen',
        ),
        Node(
            package='imu_processing',
            executable='imu_listener',
            output='screen',
        ),
        Node(
            package='imu_processing',
            executable='imu_bias_corrector',
            output='screen',
        ),
    ])
