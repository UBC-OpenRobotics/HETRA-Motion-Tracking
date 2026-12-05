"""Launch detection, solvePnP, and world tracking for a running camera driver."""

import math
from pathlib import Path
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


SCRIPT_DIR = Path(__file__).resolve().parent


def start_pipeline(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    def config_path(name):
        path = Path(argument(name)).expanduser().resolve()
        if not path.is_file():
            raise FileNotFoundError(f'{name} does not point to a file: {path}')
        return str(path)

    def run_script(script, **parameters):
        cmd = [sys.executable, '-u', str(SCRIPT_DIR / script), '--ros-args']
        for name, value in parameters.items():
            cmd.extend(['-p', f'{name}:={value}'])
        return ExecuteProcess(cmd=cmd, output='screen')

    calibration = config_path('calib_file')
    marker_map = config_path('config_file')
    tracker_parameters = {'config_file': marker_map}
    if argument('imu_extrinsics_file'):
        tracker_parameters['imu_extrinsics_file'] = config_path('imu_extrinsics_file')
    marker_size = float(argument('marker_size_m'))
    if not math.isfinite(marker_size) or marker_size <= 0:
        raise ValueError('marker_size_m must be finite and positive')
    if argument('camera') == 'usb':
        detector = run_script(
            'aruco_usb_webcam_publisher.py', image_topic=argument('image_topic'))
    else:
        detector = run_script(
            'aruco_ros_publisher.py', camera_prefix=argument('camera_prefix'),
            subscribe_depth='false')

    return [
        detector,
        run_script('solvepnp_publisher.py', calib_file=calibration, marker_size_m=marker_size),
        run_script('fiducial_tracking_publisher.py', **tracker_parameters),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('camera', choices=['usb', 'realsense'],
                              description='Camera driver already publishing frames'),
        DeclareLaunchArgument('calib_file', description='Camera calibration JSON'),
        DeclareLaunchArgument('config_file', description='Fixed marker map YAML'),
        DeclareLaunchArgument('imu_extrinsics_file', default_value='',
                              description='Optional YAML containing T_camera_imu'),
        DeclareLaunchArgument('marker_size_m', default_value='0.05',
                              description='Measured marker side length in metres'),
        DeclareLaunchArgument('image_topic', default_value='/image_raw',
                              description='USB webcam image topic'),
        DeclareLaunchArgument('camera_prefix', default_value='/camera/camera',
                              description='RealSense camera topic prefix'),
        OpaqueFunction(function=start_pipeline),
    ])
