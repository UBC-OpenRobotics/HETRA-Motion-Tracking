#!/usr/bin/env python3
"""Validate two fixed ArUco markers in a video using the ROS 2 SolvePnP node.

From the repository root in a sourced ROS 2 environment, run:
    python3 Validation/TrackingValidation.py --calib-file calib.json \
        --marker-ids 17 23 --marker-size-m 0.05

Use intrinsics for the decoded video and the black-square side length shared by
both markers. The report includes marker 1's pose in marker 2's frame and the
integral of elementwise matrix RMS deviation from the mean relative pose.
The rotation block and translation vector have separate RMS integrals and
per-component normal models fitted across all valid poses.
Integration uses video timestamps with an FPS fallback, and skips intervals
that touch a frame missing either pose.

The video_file and output_file paths are specified in configs.yaml.
Use --config to select another YAML file. Reading the config requires PyYAML.
"""

import argparse
import json
import math
from pathlib import Path
import sys
from time import monotonic
from uuid import uuid4

import cv2
import numpy as np


class RelativePoseStability:
    """Integrate RMS with the trapezoidal rule over adjacent valid frames."""

    def __init__(self, marker_ids):
        self.marker1, self.marker2 = marker_ids
        self.transforms = []
        self.intervals_s = []
        self.previous_stamp_ns = None

    def add(self, result):
        poses = {marker['id']: marker['T_camera_marker'] for marker in result['markers']}
        if self.marker1 not in poses or self.marker2 not in poses:
            self.previous_stamp_ns = None
            return

        # T_A_B maps B coordinates into A. The middle camera frames cancel.
        self.transforms.append(np.linalg.inv(poses[self.marker2]) @ poses[self.marker1])
        stamp_ns = result['ros_timestamp_ns']
        interval_s = 0.0
        if self.previous_stamp_ns is not None:
            interval_s = (stamp_ns - self.previous_stamp_ns) / 1e9
        self.intervals_s.append(interval_s)
        self.previous_stamp_ns = stamp_ns

    def report(self, frame_count, video_span_s):
        integrated_time_s = sum(self.intervals_s)
        reference = normal_model = translation_magnitude = None
        matrix_rms = rotation_rms = translation_rms = None
        if self.transforms:
            transforms = np.asarray(self.transforms)
            mean = transforms.mean(axis=0)
            reference = mean.tolist()
            squared_error = (transforms - mean) ** 2
            stddev = np.sqrt(squared_error.mean(axis=0))
            normal_model = {
                'rotation_matrix': {
                    'mean': mean[:3, :3].tolist(),
                    'stddev': stddev[:3, :3].tolist(),
                },
                'translation_vector': {
                    'mean': mean[:3, 3].tolist(),
                    'stddev': stddev[:3, 3].tolist(),
                },
            }
            magnitudes = np.linalg.norm(transforms[:, :3, 3], axis=1)
            translation_magnitude = {
                'mean_m': float(magnitudes.mean()),
                'stddev_m': float(magnitudes.std()),
                'rms_m': float(np.sqrt(np.mean(magnitudes ** 2))),
            }
            if integrated_time_s:
                rms = np.sqrt(np.column_stack([
                    squared_error.mean(axis=(1, 2)),
                    squared_error[:, :3, :3].mean(axis=(1, 2)),
                    squared_error[:, :3, 3].mean(axis=1),
                ]))
                intervals_s = np.asarray(self.intervals_s[1:])
                integrals = intervals_s @ (0.5 * (rms[:-1] + rms[1:]))
                matrix_rms, rotation_rms, translation_rms = integrals.tolist()

        return {
            'marker1_id': self.marker1,
            'marker2_id': self.marker2,
            'reference_T_marker2_marker1': reference,
            'normal_model': normal_model,
            'translation_magnitude': translation_magnitude,
            'frames_processed': frame_count,
            'frames_with_both_poses': len(self.transforms),
            'video_span_s': video_span_s,
            'integrated_time_s': integrated_time_s,
            'matrix_rms_time_integral': matrix_rms,
            'rotation_matrix_rms_time_integral': rotation_rms,
            'translation_vector_rms_time_integral': translation_rms,
        }


def make_detector(dictionary_name, marker_ids):
    aruco = cv2.aruco
    dictionary_id = getattr(aruco, dictionary_name, None)
    if not dictionary_name.startswith('DICT_') or not isinstance(dictionary_id, int):
        raise ValueError(f'Unknown ArUco dictionary {dictionary_name}')
    dictionary = aruco.getPredefinedDictionary(dictionary_id)
    if any(not 0 <= marker_id < len(dictionary.bytesList) for marker_id in marker_ids):
        raise ValueError(f'Marker IDs must be in the range of {dictionary_name}')

    if hasattr(aruco, 'ArucoDetector'):
        return aruco.ArucoDetector(dictionary, aruco.DetectorParameters()).detectMarkers
    parameters = aruco.DetectorParameters_create()

    def detect(gray):
        return aruco.detectMarkers(gray, dictionary, parameters=parameters)

    return detect


def replay(video, detect, exchange, stability):
    """Send one detection message per decoded frame and consume its pose response."""
    fps = video.get(cv2.CAP_PROP_FPS)
    first_stamp_ns = last_stamp_ns = None
    frame_count = 0
    while True:
        ok, frame = video.read()
        if not ok:
            break
        position_ms = video.get(cv2.CAP_PROP_POS_MSEC)
        stamp_ns = 0
        if math.isfinite(position_ms) and position_ms >= 0:
            stamp_ns = round(position_ms * 1e6)
        if last_stamp_ns is not None and stamp_ns <= last_stamp_ns:
            if not math.isfinite(fps) or fps <= 0:
                raise ValueError('Video has no increasing frame timestamps or usable FPS')
            stamp_ns = last_stamp_ns + max(1, round(1e9 / fps))
        if first_stamp_ns is None:
            first_stamp_ns = stamp_ns
        last_stamp_ns = stamp_ns
        frame_count += 1

        corners, ids, _ = detect(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY))
        markers = []
        if ids is not None:
            markers = [
                {'id': int(marker_id), 'corners': points.reshape(4, 2).tolist()}
                for marker_id, points in zip(ids.ravel(), corners)
            ]
        detections = {
            'ros_timestamp_ns': stamp_ns,
            'frame_id': 'recorded_camera_optical_frame',
            'markers': markers,
        }
        stability.add(exchange(detections))

    if first_stamp_ns is None:
        raise ValueError('Video contains no decodable frames')
    return stability.report(frame_count, (last_stamp_ns - first_stamp_ns) / 1e9)


def run_validation(args, video, detect):
    import rclpy
    from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
    from rclpy.node import Node
    from std_msgs.msg import String

    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'aruco_ros2'))
    from solvepnp_publisher import SolvePnPPublisher

    namespace = f'/tracking_validation_{uuid4().hex}'
    detections_topic = f'{namespace}/detections'
    transforms_topic = f'{namespace}/transforms'
    rclpy.init(args=[
        sys.argv[0], '--ros-args', '-r', f'__ns:={namespace}',
        '-p', f'detections_topic:={detections_topic}',
        '-p', f'transforms_topic:={transforms_topic}',
        '-p', f'calib_file:={json.dumps(str(args.calib_file.resolve()))}',
        '-p', f'marker_size_m:={args.marker_size_m}',
        '-p', f'max_reprojection_error_px:={args.max_reprojection_error_px}',
    ])
    executor = SingleThreadedExecutor()
    solver = validator = None
    try:
        solver = SolvePnPPublisher()
        validator = Node('tracking_validation')
        publisher = validator.create_publisher(String, detections_topic, 10)
        response = None

        def on_transforms(msg):
            nonlocal response
            response = json.loads(msg.data)

        validator.create_subscription(String, transforms_topic, on_transforms, 10)
        executor.add_node(solver)
        executor.add_node(validator)

        def spin_until(ready, error):
            deadline = monotonic() + 10.0
            while not ready():
                if not rclpy.ok():
                    raise ExternalShutdownException()
                remaining = deadline - monotonic()
                if remaining <= 0:
                    raise RuntimeError(error)
                executor.spin_once(timeout_sec=min(remaining, 0.1))

        spin_until(
            lambda: publisher.get_subscription_count() and validator.count_publishers(transforms_topic),
            'Timed out waiting for the SolvePnP ROS topics to connect',
        )

        def exchange(detections):
            # One frame in flight keeps offline replay from overrunning the ROS queues.
            nonlocal response
            response = None
            stamp_ns = detections['ros_timestamp_ns']
            publisher.publish(String(data=json.dumps(detections)))
            spin_until(
                lambda: response is not None and response['ros_timestamp_ns'] == stamp_ns,
                f'Timed out waiting for SolvePnP at video timestamp {stamp_ns} ns',
            )
            return response

        return replay(video, detect, exchange, RelativePoseStability(args.marker_ids))
    except ExternalShutdownException:
        raise KeyboardInterrupt from None
    finally:
        executor.shutdown()
        for node in (validator, solver):
            if node is not None:
                node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def load_config(config_path):
    import yaml

    try:
        config = yaml.safe_load(config_path.read_text(encoding='utf-8'))
    except yaml.YAMLError as exc:
        raise ValueError(f'Invalid YAML in {config_path}: {exc}') from exc

    if not isinstance(config, dict):
        raise ValueError(f'{config_path} must contain a YAML mapping')
    return config


def config_file_path(config, config_path, key):
    value = config.get(key)
    if not isinstance(value, str) or not value.strip():
        raise ValueError(f'{config_path} must specify {key} as a nonempty path')
    return (config_path.parent / Path(value).expanduser()).resolve()


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    parser.add_argument('video', type=Path, nargs='?', help='override the configured video_file')
    parser.add_argument('--calib-file', type=Path, required=True, help='SolvePnP calibration JSON')
    parser.add_argument('--marker-ids', type=int, nargs=2, required=True, metavar=('ID1', 'ID2'))
    parser.add_argument('--marker-size-m', type=float, required=True, help='black-square side in metres')
    parser.add_argument('--dictionary', default='DICT_6X6_250', help='OpenCV ArUco dictionary name')
    parser.add_argument('--max-reprojection-error-px', type=float, default=3.0)
    parser.add_argument(
        '--config', type=Path, default=Path(__file__).with_name('configs.yaml'),
        help='YAML with video_file and output_file paths (default: configs.yaml beside this script)',
    )
    args = parser.parse_args(argv)
    if args.marker_ids[0] == args.marker_ids[1]:
        parser.error('marker IDs must be distinct')
    if not args.calib_file.is_file():
        parser.error(f'File does not exist: {args.calib_file}')

    video = cv2.VideoCapture()
    try:
        config_path = args.config.expanduser().resolve()
        config = load_config(config_path)
        video_path = args.video
        if video_path is None:
            video_path = config_file_path(config, config_path, 'video_file')
        else:
            video_path = video_path.expanduser().resolve()
        output_path = config_file_path(config, config_path, 'output_file')
        if not video_path.is_file():
            raise ValueError(f'Video file does not exist: {video_path}')
        if output_path in (video_path, args.calib_file.resolve(), config_path):
            raise ValueError('output_file must differ from the input video, calibration and config')
        if not video.open(str(video_path)):
            raise ValueError(f'Could not open video {video_path}')
        if not hasattr(cv2, 'aruco'):
            raise ValueError('OpenCV with the ArUco module is required')
        detect = make_detector(args.dictionary, args.marker_ids)
        report = run_validation(args, video, detect)
        encoded = json.dumps(report, indent=2, allow_nan=False) + '\n'
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_text(encoded, encoding='utf-8')
    except KeyboardInterrupt:
        return 130
    except (ImportError, OSError, ValueError, RuntimeError, cv2.error) as exc:
        print(f'Tracking validation failed: {exc}', file=sys.stderr)
        return 1
    finally:
        video.release()

    print(encoded, end='')
    if report['matrix_rms_time_integral'] is None:
        print('No consecutive frames had valid poses for both markers.', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
