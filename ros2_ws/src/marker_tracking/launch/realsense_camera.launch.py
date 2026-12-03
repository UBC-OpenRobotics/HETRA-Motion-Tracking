from pathlib import Path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    realsense_config = str(Path(__file__).resolve().parents[1] / 'config' / 'realsense_params.yaml')

    return LaunchDescription([
        DeclareLaunchArgument(
            'enable_camera',
            default_value='true',
            description='Launch RealSense camera driver',
        ),
        DeclareLaunchArgument(
            'camera_serial_no',
            default_value='',
            description='RealSense camera serial number',
        ),
        DeclareLaunchArgument('camera_namespace', default_value='camera'),
        DeclareLaunchArgument('camera_name', default_value='camera'),

        GroupAction(
            actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource([
                get_package_share_directory('realsense2_camera'), '/launch/rs_launch.py',
            ]))],
            forwarding=False,
            launch_configurations={
                'config_file': realsense_config,
                'serial_no': LaunchConfiguration('camera_serial_no'),
                'camera_namespace': LaunchConfiguration('camera_namespace'),
                'camera_name': LaunchConfiguration('camera_name'),
            },
            condition=IfCondition(LaunchConfiguration('enable_camera')),
        ),
    ])