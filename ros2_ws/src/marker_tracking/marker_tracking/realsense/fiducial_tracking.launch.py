"""Launch fiducial tracking with the settings in this RealSense directory."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    here = Path(__file__).resolve().parent
    shared_launch = here.parents[1] / 'launch' / 'fiducial_tracking.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument(
            'settings_file', default_value=str(here / 'tracking.yaml'),
            description='YAML file with tracking launch settings',
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(shared_launch)),
            launch_arguments={'settings_file': LaunchConfiguration('settings_file')}.items(),
        ),
    ])
