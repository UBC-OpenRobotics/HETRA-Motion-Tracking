# ROS 2 per-marker solvePnP publisher

`solvepnp_publisher.py` subscribes to the JSON corner detections from either
`aruco_ros_publisher.py` (RealSense) or `aruco_usb_webcam_publisher.py` (USB
webcam). Both publish the same `std_msgs/msg/String` format on
`/aruco/detections`. Each input frame produces one JSON message on
`/aruco/transforms` containing the marker IDs, source timestamps and 4x4
transformation matrices. No marker world positions are required.

```text
RealSense driver -> aruco_ros_publisher.py -----------+
                                                   +-> solvepnp_publisher.py -> /aruco/transforms
USB webcam driver -> aruco_usb_webcam_publisher.py --+
```

Choose one camera/detector for each solvePnP node. The node subscribes to the
detector's corner messages; it does not subscribe to raw images or run detection
again. Keep `solvepnp_publisher.py` and `solvepnp_core.py` in the same directory.

## Requirements

- A sourced ROS 2 environment with `rclpy` and `std_msgs`.
- NumPy and OpenCV with `solvePnPGeneric` and `SOLVEPNP_IPPE_SQUARE`.
- One of the existing detector pipelines running; its camera requirements are
  described in [README.md](README.md) and [README_usb_cam.md](README_usb_cam.md).
- A calibration for the selected camera stream and the measured marker size.

On Ubuntu/ROS 2 Humble, NumPy and OpenCV can be installed with:

```bash
sudo apt install python3-numpy python3-opencv
```

## calib.json format

The intrinsic matrix must be a **nested list of three rows**, with three numbers
in each row. Its layout is `[[fx, 0, cx], [0, fy, cy], [0, 0, 1]]`: `fx` and `fy`
are focal lengths in pixels; `cx` and `cy` are the principal point in pixels.
It is a matrix of numbers, not a flat nine-element list or a quoted string.

The recommended `calib.json` is a JSON object with a `camera_matrix` field and
an optional `dist_coeffs` field:

```json
{
  "camera_matrix": [
    [600.0, 0.0, 320.0],
    [0.0, 600.0, 240.0],
    [0.0, 0.0, 1.0]
  ],
  "dist_coeffs": [0.0, 0.0, 0.0, 0.0, 0.0]
}
```

The numbers above and in [calib.example.json](calib.example.json) are examples;
replace them with your camera's calibration. The usual five distortion values
are `[k1, k2, p1, p2, k3]`. OpenCV lists of length 4, 5, 8, 12 or 14 are supported.
These are pinhole-model coefficients, not OpenCV fisheye-model coefficients.

A file containing **only the nested matrix** is also accepted:

```json
[
  [600.0, 0.0, 320.0],
  [0.0, 600.0, 240.0],
  [0.0, 0.0, 1.0]
]
```

Omitting `dist_coeffs` assumes zero distortion. For raw camera images, supply
the calibrated distortion coefficients when available. For rectified images,
use the intrinsics for the rectified stream and zero distortion. Calibration
must match the camera, resolution, cropping and image processing used by the
detector. This node does not read `CameraInfo` or guess missing intrinsics.

By default, the node looks for `calib.json` beside `solvepnp_publisher.py`.
An explicit relative `calib_file` path is resolved from the working directory;
an absolute path is recommended. Missing or invalid calibration stops startup.

## Using this repository's Docker container

The current Compose configuration mounts `ros2_ws/src`, while these scripts
live in `aruco_ros2`. To make them available to a running `ros` container, copy
this directory, including your measured `calib.json`, from the repository root:

```bash
docker compose cp aruco_ros2/. ros:/tmp/aruco_ros2
docker compose exec ros bash
cd /tmp/aruco_ros2
```

Use `/tmp/aruco_ros2/calib.json` as the calibration path in that container.
Repeat the copy after changing the host files. Camera device access and the
camera drivers must already work in the container, as described in the detector
READMEs. For a native ROS installation, run directly from the repository's
`aruco_ros2` directory.

## Run with RealSense

Run these commands from `aruco_ros2`, in terminals using the same sourced ROS
environment. Start the RealSense driver as described in [README.md](README.md).

In one terminal, start the existing detector:

```bash
python3 aruco_ros_publisher.py --ros-args -p subscribe_depth:=false
```

In another terminal, start solvePnP with your RealSense **color** calibration:

```bash
python3 solvepnp_publisher.py --ros-args \
  -p calib_file:=/absolute/path/to/realsense/calib.json \
  -p marker_size_m:=0.05
```

The detector needs both color image and matching metadata messages, as before.

## Run with a USB webcam

Start the `usb_cam` driver as described in [README_usb_cam.md](README_usb_cam.md).
From `aruco_ros2`, run the detector:

```bash
python3 aruco_usb_webcam_publisher.py
```

Then run solvePnP with the **webcam's** calibration:

```bash
python3 solvepnp_publisher.py --ros-args \
  -p calib_file:=/absolute/path/to/webcam/calib.json \
  -p marker_size_m:=0.05
```

`marker_size_m` is the side length of the printed marker's black square in
metres, excluding its surrounding white margin. The example is 5 cm. All
markers handled by one instance are assumed to have that size.

Both detectors default to `/aruco/detections`; run one at a time on that topic.
For simultaneous cameras, give each detector a separate `detections_topic` and
run a separate solvePnP instance with matching calibration, input and output
topics. Do not mix cameras with different intrinsics on one input topic.

## Parameters

| Parameter | Default | Purpose |
|---|---|---|
| `calib_file` | `calib.json` beside the script | Intrinsics and optional distortion JSON |
| `detections_topic` | `/aruco/detections` | Input corner detections from either publisher |
| `transforms_topic` | `/aruco/transforms` | Output JSON transforms |
| `marker_size_m` | `0.05` | Physical black-square side length in metres |
| `max_reprojection_error_px` | `3.0` | Maximum RMS pixel error per marker |

For a detector publishing on a custom topic:

```bash
python3 solvepnp_publisher.py --ros-args \
  -p calib_file:=/absolute/path/to/calib.json \
  -p detections_topic:=/webcam/aruco/detections \
  -p transforms_topic:=/webcam/aruco/transforms \
  -p marker_size_m:=0.08
```

## Output format and transform direction

Inspect output with:

```bash
ros2 topic echo /aruco/transforms
```

The ROS message type is `std_msgs/msg/String`; parse `msg.data` as JSON. An
illustrative message for a front-facing marker is:

```json
{
  "ros_timestamp_ns": 1794600000123456789,
  "ros_timestamp_sec": 1794600000.1234567,
  "camera_timestamp_ms": null,
  "frame_id": "camera_color_optical_frame",
  "markers": [
    {
      "id": 17,
      "ros_timestamp_ns": 1794600000123456789,
      "T_camera_marker": [
        [1.0, 0.0, 0.0, 0.10],
        [0.0, -1.0, 0.0, 0.02],
        [0.0, 0.0, -1.0, 0.50],
        [0.0, 0.0, 0.0, 1.0]
      ]
    }
  ]
}
```

`T_camera_marker = [[R, t], [0, 1]]` is the **pose of the marker expressed in
the camera optical frame**. More precisely, it maps homogeneous marker-frame
points into camera-frame points:

```text
p_camera = T_camera_marker @ p_marker
```

The top-left 3x3 block is the rotation matrix; the last column's first three
values are the marker centre's x, y, z position in metres. The last row is
always `[0, 0, 0, 1]`. Camera axes are x right, y down, z forward. The marker
origin is its centre, with x right, y up, and z out of the printed face; its
corners are supplied in top-left, top-right, bottom-right, bottom-left order.
No world or forearm frame is involved.

If by "camera to marker" you mean a matrix that converts **camera-coordinate
points into marker-coordinate points**, use the inverse:

```python
T_marker_camera = np.linalg.inv(T_camera_marker)
p_marker = T_marker_camera @ p_camera
```

The integer `ros_timestamp_ns` is copied exactly from the detector's source
image timestamp, both at frame level and beside every marker ID. It is not
the time solvePnP finished. `ros_timestamp_sec` is a convenience floating-point
value; use the integer nanoseconds when exact timestamp matching matters.
`camera_timestamp_ms` preserves the RealSense metadata value when supplied,
and is `null` for USB webcam messages. It is a separate clock from the ROS
image timestamp. `frame_id` is copied from the input.

## Fit selection and errors

Each square is solved independently using `SOLVEPNP_IPPE_SQUARE`. The node
selects the valid candidate with the smallest reprojection error. Candidates
with nonfinite values or corners behind the camera are discarded. Fits above
`max_reprojection_error_px` and all occurrences of a duplicate marker ID in a
frame are omitted. A frame with no valid poses still produces `"markers": []`.
Planar pose ambiguity can remain, especially for distant, near-frontal markers.

Malformed JSON or invalid detection fields are logged and the frame is ignored.
No camera or marker transform from an earlier frame is reused.

## Track against a fixed marker map

With either camera's solvePnP pipeline running, start
`fiducial_tracking_publisher.py` in another sourced ROS 2 terminal. The tracker
reads `/aruco/transforms` and publishes JSON strings on `/aruco/world_transforms`.

Copy [config.example.yaml](config.example.yaml) to `config.yaml` and replace
the example IDs and poses with your fixed markers. Each `T_world_marker` is a
row-major 4x4 transform that maps marker coordinates into the shared world
frame. Set the translation in metres and use the marker axes described above.
PyYAML is required for this node (`sudo apt install python3-yaml` on Ubuntu).

To start the detector, solvePnP publisher, and tracker together, start your
[USB webcam driver](README_usb_cam.md#run) or [RealSense driver](README.md#run)
first. Then run the launch file from the repository root in a sourced ROS 2
terminal:

```bash
ros2 launch ./aruco_ros2/fiducial_tracking.launch.py camera:=usb \
  calib_file:=/absolute/path/to/calib.json config_file:=/absolute/path/to/config.yaml \
  marker_size_m:=0.05
```

Use `camera:=realsense` with the RealSense color calibration for that camera.
Set `image_topic` for a custom USB topic or `camera_prefix` for a custom
RealSense prefix. The launch publishes estimates on `/aruco/world_transforms`.

To start just the tracker with solvePnP already running, run from `aruco_ros2`:

```bash
python3 fiducial_tracking_publisher.py --ros-args -p config_file:=/absolute/path/to/config.yaml
ros2 topic echo /aruco/world_transforms
```

The default `config_file` is `config.yaml` beside the script. If you changed
the solvePnP output topic, pass the matching `transforms_topic` parameter to
the tracker. Use `world_transforms_topic` to override the tracker's output.

For each visible marker in the map, the tracker publishes its ID, the source
timestamp and `T_camera_world = T_camera_marker @ inverse(T_world_marker)`.
This maps world points into the camera optical frame. Invert it to express the
camera pose in the world frame. The output carries one estimate per mapped
marker, with an empty `markers` list for frames without a mapped pose.

## Estimate the IMU pose in the world frame

For a camera and IMU mounted rigidly together, copy
[`imu_extrinsics.example.yaml`](imu_extrinsics.example.yaml) and fill in your
measured `T_camera_imu`. This 4×4 rigid transform maps IMU coordinates into
the camera optical frame. Its rotation describes the IMU axes in that frame,
and its translation gives the IMU origin there in metres. If your calibration
gives `T_imu_camera`, invert it before saving it.

Pass `imu_extrinsics_file:=/absolute/path/to/imu_extrinsics.yaml` to the
launch file, or `--ros-args -p imu_extrinsics_file:=/absolute/path/to/imu_extrinsics.yaml`
when running the tracker directly. Each marker estimate on
`/aruco/world_transforms` then includes
`T_world_imu = inverse(T_camera_world) @ T_camera_imu` at the source image
timestamp. The last column gives the IMU position in world coordinates. This
estimate comes from the camera pose and the fixed mount calibration.

## Tests

The tests need NumPy, OpenCV, PyYAML and pytest, but no ROS:

```bash
python3 -m pytest -q aruco_ros2/tests
```

Run that command from the repository root. Physical camera operation and ROS
transport require the camera drivers and a running ROS environment.
