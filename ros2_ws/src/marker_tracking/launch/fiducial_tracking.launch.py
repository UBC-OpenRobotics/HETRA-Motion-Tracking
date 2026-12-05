"""Launch a camera driver and the fiducial tracking pipeline."""

import math
from pathlib import Path
import sys

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.actions import OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULTS = {
    'camera': 'realsense',
    'calib_file': './calib.example.json',
    'config_file': './config.example.yaml',
    'marker_size_m': None,
    'max_reprojection_error_px': 3.0,
    'start_driver': True,
    'camera_prefix': '/camera/camera',
    'camera_serial_no': '',
    'image_topic': '/image_raw',
    'video_device': '/dev/video0',
}


def start_pipeline(context):
    def argument(name):
        return LaunchConfiguration(name).perform(context)

    settings_path = Path(argument('settings_file')).expanduser().resolve()
    with settings_path.open(encoding='utf-8') as settings_file:
        settings = yaml.safe_load(settings_file)
    if not isinstance(settings, dict) or settings.keys() - DEFAULTS.keys():
        raise ValueError(f'{settings_path} must contain only the supported launch settings')

    def setting(name):
        return argument(name) or settings.get(name, DEFAULTS[name])

    def positive_float(name):
        value = setting(name)
        try:
            number = float(value)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f'{name} must be a finite, positive number') from exc
        if isinstance(value, bool) or not math.isfinite(number) or number <= 0:
            raise ValueError(f'{name} must be a finite, positive number')
        return number

    def config_path(name):
        base_dir = Path.cwd() if argument(name) else settings_path.parent
        path = (base_dir / Path(setting(name)).expanduser()).resolve()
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
    if setting('marker_size_m') is None:
        raise ValueError(f'Set marker_size_m in {settings_path} or pass marker_size_m:=<metres>')
    marker_size = positive_float('marker_size_m')
    max_reprojection_error = positive_float('max_reprojection_error_px')
    camera = setting('camera')
    if camera not in ('usb', 'realsense'):
        raise ValueError('camera must be usb or realsense')
    start_driver = str(setting('start_driver')).lower()
    if start_driver not in ('true', 'false'):
        raise ValueError('start_driver must be true or false')

    actions = []
    if camera == 'usb':
        image_topic = setting('image_topic')
        if start_driver == 'true':
            actions.append(Node(
                package='usb_cam', executable='usb_cam_node_exe', output='screen',
                parameters=[{'video_device': setting('video_device')}],
                remappings=[('image_raw', image_topic)],
            ))
        detector = run_script('aruco_usb_webcam_publisher.py', image_topic=image_topic)
    else:
        prefix = setting('camera_prefix').rstrip('/')
        namespace, _, camera_name = prefix.rpartition('/')
        if not prefix.startswith('/') or not camera_name:
            raise ValueError('camera_prefix must be an absolute topic prefix, e.g. /camera/camera')
        if start_driver == 'true':
            actions.append(IncludeLaunchDescription(
                PythonLaunchDescriptionSource(str(SCRIPT_DIR / 'realsense_camera.launch.py')),
                launch_arguments={
                    'camera_namespace': namespace or '/',
                    'camera_name': camera_name,
                    'camera_serial_no': str(setting('camera_serial_no')),
                }.items(),
            ))
        detector = run_script(
            'aruco_ros_publisher.py', camera_prefix=prefix, subscribe_depth='false')

    return actions + [
        detector,
        run_script(
            'solvepnp_publisher.py', calib_file=calibration, marker_size_m=marker_size,
            max_reprojection_error_px=max_reprojection_error,
        ),
        run_script('fiducial_tracking_publisher.py', config_file=marker_map),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('settings_file', default_value=str(SCRIPT_DIR / 'tracking.yaml'),
                              description='YAML file with tracking launch settings'),
        *(DeclareLaunchArgument(name, default_value='', description=f'Override {name} from YAML')
          for name in DEFAULTS),
        OpaqueFunction(function=start_pipeline),
    ])
