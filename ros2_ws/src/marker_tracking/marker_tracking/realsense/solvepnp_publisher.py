#!/usr/bin/env python3
"""Subscribe to either ArUco detector and publish IDs, timestamps and 4x4 poses."""

import json
from pathlib import Path

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from std_msgs.msg import String

from solvepnp_core import load_calibration, transform_detections, validate_settings


class SolvePnPPublisher(Node):
    def __init__(self):
        super().__init__('solvepnp_publisher')
        self.declare_parameter('calib_file', str(Path(__file__).with_name('calib.json')))
        self.declare_parameter('detections_topic', '/aruco/detections')
        self.declare_parameter('transforms_topic', '/aruco/transforms')
        self.declare_parameter('marker_size_m', 0.05)
        self.declare_parameter('max_reprojection_error_px', 3.0)

        self.marker_size_m = self.get_parameter('marker_size_m').value
        self.max_error_px = self.get_parameter('max_reprojection_error_px').value
        validate_settings(self.marker_size_m, self.max_error_px)
        calibration_path = self.get_parameter('calib_file').value
        self.K, self.D = load_calibration(calibration_path)

        input_topic = self.get_parameter('detections_topic').value
        output_topic = self.get_parameter('transforms_topic').value
        if input_topic == output_topic:
            raise ValueError('detections_topic and transforms_topic must be different')
        self.publisher = self.create_publisher(String, output_topic, 10)
        self.subscription = self.create_subscription(
            String, input_topic, self.on_detections, 10)
        self.get_logger().info(
            f'Loaded {calibration_path}; marker size {self.marker_size_m:g} m; '
            f'{input_topic} -> {output_topic}')

    def on_detections(self, msg: String):
        try:
            output = transform_detections(
                json.loads(msg.data), self.K, self.D,
                self.marker_size_m, self.max_error_px)
            encoded = json.dumps(output, allow_nan=False)
        except (ValueError, TypeError, OverflowError) as exc:
            self.get_logger().warning(
                f'Ignoring invalid detections: {exc}', throttle_duration_sec=5.0)
            return
        self.publisher.publish(String(data=encoded))


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = SolvePnPPublisher()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except (OSError, ValueError) as exc:
        rclpy.logging.get_logger('solvepnp_publisher').error(str(exc))
        return 1
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
