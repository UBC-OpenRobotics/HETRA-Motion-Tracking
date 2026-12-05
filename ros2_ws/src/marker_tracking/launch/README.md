# ROS 2 ArUco fiducial tracking

This pipeline detects ArUco markers from a USB webcam or RealSense camera,
estimates each marker's pose with solvePnP, and uses a map of fixed markers
to estimate the camera's pose relative to the world frame.

## Launch the tracking pipeline

1. Install and source the selected camera driver. For a USB webcam on Humble,
   install `ros-humble-usb-cam`. The launch starts the driver automatically.
2. Prepare a [calibration JSON](calib.example.json) for the camera stream and a
   [marker-map YAML](config.example.yaml) with your fixed marker IDs and their
   measured `T_world_marker` transforms. The files linked here contain example
   values. The tracker also requires PyYAML (`python3-yaml` on Ubuntu).
3. Edit [tracking.yaml](tracking.yaml) to select the camera and set the file
   paths. Set `marker_size_m` to the measured black-square side length in
   metres, excluding the white margin. The launch passes this size to SolvePnP
   for all markers. From this launch directory, run:

   ```bash
   ros2 launch ./fiducial_tracking.launch.py
   ```

If you built and sourced the `marker_tracking` package, you can also use
`ros2 launch marker_tracking fiducial_tracking.launch.py`.

Set `camera: usb` and adjust `video_device` and `image_topic` for a webcam.
For RealSense, use the color calibration and set `camera_prefix` to the
driver's namespace and camera name. Set `start_driver: false` if the driver
is already running. To use a separate settings file, pass
`settings_file:=/path/to/tracking.yaml`. Relative paths in that YAML resolve
from the YAML's directory. Command-line arguments override YAML values.

Set `max_reprojection_error_px` in [tracking.yaml](tracking.yaml) to control
SolvePnP's RMS reprojection error limit per marker. The default is `3.0`
pixels. A higher value accepts fits with larger pixel errors.

Check the result with `ros2 topic echo /aruco/world_transforms`. The topic
contains one timestamped `T_camera_world` estimate per visible mapped marker.
Each matrix maps world points into the camera optical frame. See the
[solvePnP and tracking guide](README_solvepnp.md) for the message format.

## RealSense detector setup

This project receives color images and frame metadata from a RealSense D435 in ROS 2 Humble, detects ArUco markers, and publishes the image timestamp, marker IDs, and four pixel-space corners for every detection.

## Files

- `realsense_frame_subscriber.py` — ROS 2 node class `CameraSubscriber`, subscribing to color/depth images and corresponding camera metadata, matching messages by their header timestamps.
- `aruco_ros_publisher.py` — subclass `ArucoPublisher`, using the subscriber's matched color frames to run OpenCV ArUco detection and publish results.

Both Python files must be in the **same directory**. Normally run **only** `aruco_ros_publisher.py`, which imports the subscriber class.

## Requirements

- ROS 2 Humble with `rclpy`, `sensor_msgs`, `std_msgs`, and `cv_bridge`
- RealSense ROS driver and `realsense2_camera_msgs` package
- Python 3, NumPy, and OpenCV with `cv2.aruco.ArucoDetector` (OpenCV 4.7+)
- A working RealSense D435 connection, with the RealSense ROS driver running and publishing image **and metadata** topics

A Docker GUI/X display is only needed when `show_preview` is enabled. Detection and publishing work headlessly.

## Run

In terminal 1 (launch RealSense, if your driver provides this launch file):

```bash
source /opt/ros/humble/setup.bash
ros2 launch realsense2_camera rs_launch.py
```

Check for the relevant topics:

```bash
ros2 topic list
```

By default, the code expects:

- `/camera/camera/color/image_raw`
- `/camera/camera/color/metadata`
- `/camera/camera/depth/image_rect_raw` and `/camera/camera/depth/metadata` (optional; enabled by default)

In terminal 2, from the folder containing the two Python files:

```bash
source /opt/ros/humble/setup.bash
python3 aruco_ros_publisher.py
```

In terminal 3, inspect the detections:

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /aruco/detections
```

To enable the OpenCV preview window (press `q` to exit):

```bash
python3 aruco_ros_publisher.py --ros-args -p show_preview:=true
```

To disable depth subscriptions when only using the color camera:

```bash
python3 aruco_ros_publisher.py --ros-args -p subscribe_depth:=false
```

If your camera is launched under a different prefix:

```bash
python3 aruco_ros_publisher.py --ros-args -p camera_prefix:=/camera/camera
```

## Published topic and message format

The detector publishes `std_msgs/msg/String` messages containing JSON on `/aruco/detections`. Each **matched color frame** produces one message, even when there are no markers (`"markers": []`). These values are illustrative:

```json
{
  "ros_timestamp_ns": 1794600000123456789,
  "ros_timestamp_sec": 1794600000.1234567,
  "camera_timestamp_ms": 123456.78,
  "frame_id": "camera_color_optical_frame",
  "markers": [
    {
      "id": 17,
      "corners": [[120.5, 80.2], [170.1, 81.3], [169.8, 131.4], [119.9, 130.7]]
    }
  ]
}
```

- `ros_timestamp_ns` is the source image header timestamp in **nanoseconds**, not the time detection finished.
- `ros_timestamp_sec` is the same header timestamp in seconds.
- `camera_timestamp_ms` is read from RealSense metadata (`frame_timestamp`), in **milliseconds**, and may be `null` if absent.
- `frame_id` is the image header's coordinate-frame identifier.
- `markers` is a list of detected marker objects, each containing an integer ID and four `[x, y]` pixel coordinates in **top-left, top-right, bottom-right, bottom-left** order.

The marker dictionary is `DICT_6X6_250`. The detector also logs the mean interval between image timestamps after every 100 intervals.

## Common issues

- **No detections published:** Verify that the camera driver is running and **both color image and color metadata** topics exist and publish messages. The subscriber waits for matching header timestamps before processing.
- **Wrong topic names:** Check `ros2 topic list` and override `camera_prefix` if appropriate.
- **`ModuleNotFoundError: realsense2_camera_msgs`:** Install/source the RealSense ROS message package in your ROS environment.
- **`cv2.aruco` missing or lacks `ArucoDetector`:** Use a compatible OpenCV build/version.
- **Camera not found in Docker:** USB passthrough/device access must work before the RealSense driver can publish images.
- **OpenCV preview won't open:** Leave `show_preview` off if the container has no graphical display.

## Notes

This detector publishes 2D marker corners. To turn them into timestamped 4x4
camera-relative transforms with marker IDs, run the downstream
[solvePnP publisher](README_solvepnp.md) with a calibration JSON and measured
marker size. The detector files were syntax-checked, but have not been verified
on a running D435 in this environment.
