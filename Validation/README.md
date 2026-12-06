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

### Run from Windows

Start Docker Desktop and double-click `RunTrackingValidation.bat` in this
directory. PowerShell prompts for the calibration JSON, the two marker IDs,
and the marker size in metres. The launcher runs Tracking Validation in a
temporary ROS 2 Compose container. Place the video inside the repository and
use paths in `configs.yaml` relative to that file so the container can read the
video and save the report directly to the host.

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
| `reference_T_marker2_marker1` | Elementwise mean of the 4×4 relative transforms across all frames with both solved poses. |
| `normal_model` | Per-component normal fits for the nine rotation matrix entries and three translation components, each reported as `mean` and `stddev` arrays. |
| `translation_magnitude` | Mean, population standard deviation, and RMS in metres of the per-frame marker separation `sqrt(x² + y² + z²)`. |
| `frames_processed`, `frames_with_both_poses` | Decoded frames and frames that yielded both poses. |
| `video_span_s` | Time between the first and last decoded frames. |
| `integrated_time_s` | Total time across adjacent frames that both yielded both poses. |
| `matrix_rms_time_integral` | Integral of the elementwise RMS deviation of the 4×4 relative matrix from the reference. |
| `rotation_matrix_rms_time_integral` | Integral of the RMS deviation across the nine rotation matrix entries, in seconds. |
| `translation_vector_rms_time_integral` | Integral of the RMS deviation across the three translation vector components, in metre-seconds. |

The script uses trapezoidal integration over video timestamps, with the
video's frame rate as a fallback. A frame missing either pose breaks the
integration interval. If no two adjacent frames have both poses, the script
writes a report with `null` for all three integrals and exits with status 1.

Each valid frame contributes equally to the reference and normal fit. The fit
uses the population standard deviation. A zero standard deviation means the
component did not vary. The mean rotation block is an entrywise average and
can fall outside the set of rigid rotations. The model describes the spread
of individual entries.

Translation magnitude statistics use each frame's original relative
translation vector. The standard deviation measures how much marker separation
varies, and the RMS includes the separation itself.

Lower scores indicate less accumulated deviation from the mean. The
full-matrix score combines rotation matrix entries and translations in metres.
Check `integrated_time_s` when comparing runs.
