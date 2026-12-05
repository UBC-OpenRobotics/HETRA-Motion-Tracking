# Tracking validation

Use [TrackingValidation.py](TrackingValidation.py) to measure how much the
estimated relative pose of two ArUco markers changes as the camera moves.
Record both markers while keeping them fixed relative to each other.

The script detects ArUco corners in each video frame and publishes them to a
SolvePnP ROS 2 node that it starts automatically. It subscribes to the solved
poses and processes each response before sending the next frame. A saved video
is the only camera input needed.

## Run

Use a sourced ROS 2 environment with `rclpy`, `std_msgs`, NumPy, PyYAML, and
OpenCV with ArUco detection and IPPE square pose estimation. You need the two
marker IDs, their shared black-square side length in metres, and a SolvePnP
calibration JSON matching the decoded video. See the
[calibration format](../aruco_ros2/README_solvepnp.md#calibjson-format).

Set video_file in [configs.yaml](configs.yaml) to your recording. Then run
from the repository root:

```bash
python3 Validation/TrackingValidation.py \
  --calib-file calib.json \
  --marker-ids 17 23 \
  --marker-size-m 0.05
```

Replace the example input paths, IDs, and marker size with your own. The
script defaults to `DICT_6X6_250` and a maximum reprojection error of
`3.0` pixels. Use `--dictionary` and `--max-reprojection-error-px` to
override those settings.

### Run in Docker

With the repository's `ros` Compose service running, copy the scripts and
inputs into the container. Run these commands from the repository root and
substitute your video and calibration paths:

```bash
docker compose exec ros mkdir -p /tmp/hetra-validation/Validation /tmp/hetra-validation/aruco_ros2
docker compose cp Validation/. ros:/tmp/hetra-validation/Validation/
docker compose cp aruco_ros2/. ros:/tmp/hetra-validation/aruco_ros2/
docker compose cp footage.mp4 ros:/tmp/hetra-validation/Validation/footage.mp4
docker compose cp calib.json ros:/tmp/hetra-validation/calib.json
docker compose exec -w /tmp/hetra-validation ros /entrypoint.sh \
  python3 Validation/TrackingValidation.py \
  --calib-file calib.json --marker-ids 17 23 --marker-size-m 0.05
```

Copy the report back to the host after the run:

```bash
docker compose cp ros:/tmp/hetra-validation/Validation/output/tracking_validation.json .
```

## Configure the video and report

The script reads [configs.yaml](configs.yaml) beside it by default.

```yaml
video_file: footage.mp4
output_file: output/tracking_validation.json
```

These paths read `Validation/footage.mp4` and save the report to
`Validation/output/tracking_validation.json`. Relative paths resolve from the
selected YAML file's directory. Use `--config path/to/other.yaml` to select
another config, or pass a video path as the positional argument to override
`video_file` for one run. The script also prints the report to the terminal,
creates missing output directories, and replaces an existing report at the
configured path.

## Interpret the report

For each frame with both solved poses, the validator computes
`T_marker2_marker1 = inverse(T_camera_marker2) @ T_camera_marker1`.
This expresses marker 1 in marker 2's coordinate frame. With the markers
fixed relative to each other, the ideal matrix stays constant as the camera
moves.

| JSON field | Meaning |
| --- | --- |
| `marker1_id`, `marker2_id` | Marker IDs in the order supplied to `--marker-ids`. |
| `reference_T_marker2_marker1` | The 4×4 relative transform from the first frame with both solved poses. |
| `frames_processed`, `frames_with_both_poses` | Decoded frames and frames that yielded both poses. |
| `video_span_s` | Time between the first and last decoded frames. |
| `integrated_time_s` | Total time across adjacent frames that both yielded both poses. |
| `matrix_rms_time_integral` | Integral of the elementwise RMS deviation of the 4×4 relative matrix from the reference. |

The script uses trapezoidal integration over video timestamps, with the
video's frame rate as a fallback. A frame missing either pose breaks the
integration interval. If no two adjacent frames have both poses, the script
writes a report with a `null` integral and exits with status 1.

Lower scores indicate less accumulated deviation from the reference. The
score depends on the integrated duration and combines rotation-matrix entries
with translations in metres. Check `integrated_time_s` when comparing runs.
