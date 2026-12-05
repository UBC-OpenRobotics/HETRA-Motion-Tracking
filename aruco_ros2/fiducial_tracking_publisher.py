#!/usr/bin/env python3
"""Estimate the camera-to-world relationship from fixed ArUco markers."""

import json
from pathlib import Path

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from solvepnp_core import finite_array


def load_yaml(path):
    try:
        import yaml
    except ImportError as exc:
        raise ValueError('Fiducial tracking requires PyYAML') from exc

    with Path(path).expanduser().open(encoding='utf-8') as config_file:
        try:
            return yaml.safe_load(config_file)
        except yaml.YAMLError as exc:
            raise ValueError(f'Invalid YAML config {path}: {exc}') from exc


def rigid_transform(value, name):
    matrix = finite_array(value, (4, 4), name)
    if not np.array_equal(matrix[3], [0, 0, 0, 1]):
        raise ValueError(f'{name} last row must be [0, 0, 0, 1]')
    rotation = matrix[:3, :3]
    if (not np.allclose(rotation.T @ rotation, np.eye(3), atol=1e-6, rtol=0)
            or not np.isclose(np.linalg.det(rotation), 1, atol=1e-6, rtol=0)):
        raise ValueError(f'{name} must contain a proper rotation matrix')
    return matrix


def load_camera_imu(path):
    """Load the transform that maps IMU coordinates to camera optical coordinates."""
    config = load_yaml(path)
    if not isinstance(config, dict) or 'T_camera_imu' not in config:
        raise ValueError(f'IMU extrinsics config {path} must define T_camera_imu')
    return rigid_transform(config['T_camera_imu'], 'T_camera_imu')


def load_marker_map(path):
    """Read world-from-marker poses and return marker-from-world poses by ID."""
    config = load_yaml(path)
    markers = config.get('markers') if isinstance(config, dict) else None
    if not isinstance(markers, dict) or not markers:
        raise ValueError('marker config must contain a nonempty markers mapping')

    marker_from_world = {}
    for marker_id, marker in markers.items():
        if type(marker_id) is not int or marker_id < 0:
            raise ValueError('marker config IDs must be nonnegative integers')
        if not isinstance(marker, dict) or 'T_world_marker' not in marker:
            raise ValueError(f'marker {marker_id} must define T_world_marker')

        matrix = rigid_transform(marker['T_world_marker'], f'marker {marker_id} T_world_marker')
        marker_from_world[marker_id] = np.linalg.inv(matrix)

    return marker_from_world


def estimate_world_transforms(frame, marker_from_world, camera_from_imu=None):
    """Compose camera and optional IMU poses from each observed mapped marker."""
    markers = frame.get('markers') if isinstance(frame, dict) else None
    if not isinstance(markers, list):
        raise ValueError('transform frame must contain a markers list')
    timestamp = frame.get('ros_timestamp_ns')
    if type(timestamp) is not int or timestamp < 0:
        raise ValueError('ros_timestamp_ns must be a nonnegative integer')

    estimates = []
    for marker in markers:
        marker_id = marker.get('id') if isinstance(marker, dict) else None
        if type(marker_id) is not int or marker_id < 0:
            raise ValueError('marker transform must contain a nonnegative integer ID')
        if marker_id not in marker_from_world:
            continue
        camera_from_marker = rigid_transform(marker.get('T_camera_marker'), 'T_camera_marker')
        camera_from_world = camera_from_marker @ marker_from_world[marker_id]
        estimate = {
            'id': marker_id,
            'ros_timestamp_ns': timestamp,
            'T_camera_world': camera_from_world.tolist(),
        }
        if camera_from_imu is not None:
            estimate['T_world_imu'] = (np.linalg.inv(camera_from_world) @ camera_from_imu).tolist()
        estimates.append(estimate)
    return {**frame, 'markers': estimates}


class FiducialTrackingPublisher(Node):
    def __init__(self):
        super().__init__('fiducial_tracking_publisher')
        self.declare_parameter('config_file', str(Path(__file__).with_name('config.yaml')))
        self.declare_parameter('imu_extrinsics_file', '')
        self.declare_parameter('transforms_topic', '/aruco/transforms')
        self.declare_parameter('world_transforms_topic', '/aruco/world_transforms')

        input_topic = self.get_parameter('transforms_topic').value
        output_topic = self.get_parameter('world_transforms_topic').value
        if self.resolve_topic_name(input_topic) == self.resolve_topic_name(output_topic):
            raise ValueError('transforms_topic and world_transforms_topic must be different')
        config_path = self.get_parameter('config_file').value
        self.marker_from_world = load_marker_map(config_path)
        extrinsics_path = self.get_parameter('imu_extrinsics_file').value
        self.camera_from_imu = load_camera_imu(extrinsics_path) if extrinsics_path else None
        self.publisher = self.create_publisher(String, output_topic, 10)
        self.subscription = self.create_subscription(String, input_topic, self.on_transforms, 10)
        self.get_logger().info(
            f'Loaded {len(self.marker_from_world)} world markers from {config_path}. '
            f'{input_topic} -> {output_topic}')

    def on_transforms(self, msg: String):
        try:
            output = estimate_world_transforms(
                json.loads(msg.data), self.marker_from_world, self.camera_from_imu)
            encoded = json.dumps(output, allow_nan=False)
        except (ValueError, TypeError, OverflowError) as exc:
            self.get_logger().warning(
                f'Ignoring invalid marker transforms: {exc}', throttle_duration_sec=5.0)
            return
        self.publisher.publish(String(data=encoded))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = FiducialTrackingPublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (OSError, ValueError) as exc:
        rclpy.logging.get_logger('fiducial_tracking_publisher').error(str(exc))
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
