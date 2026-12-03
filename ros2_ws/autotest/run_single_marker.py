import json
import re
import sys
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).parent
INTRINSICS_DIR = ROOT / "intrinsics" / "realsense_d435"

# solvepnp_core.py currently lives in marker_tracking/launch/, which is not a Python package
# so add that folder to the import path. Remove this once it moves into marker_tracking/marker_tracking/.
sys.path.insert(0, str(ROOT.parent / "src" / "marker_tracking" / "launch"))
from solvepnp_core import solve_marker
from detection import detect_corners

MIN_DETECTION_RATE = 0.95


# Given width and height, load the intrinsics
def load_intrinsics(width, height):
    path = INTRINSICS_DIR / f"{width}x{height}.json"
    data = json.loads(path.read_text())
    K = np.array(data["camera_matrix"], dtype=np.float64)
    dist = np.array(data["dist_coeffs"], dtype=np.float64)
    return K, dist, (data["width"], data["height"])

# Find each video for every case step by step
def find_cases():
    for desc_path in sorted(ROOT.glob("single_marker/*/description.json")):
        desc = json.loads(desc_path.read_text())
        for video in sorted(desc_path.parent.glob("*.mkv")):
            match = re.search(r"_(\d+)x(\d+)_", video.name)
            width, height = int(match.group(1)), int(match.group(2))
            yield desc_path.parent.name, video, desc, width, height

def read_video_size(video):
    cap = cv2.VideoCapture(str(video))
    size = (int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
    cap.release()
    return size

def run_video(video, K, dist, desc):
    z_values, angle_values = [], []
    total_frames = detected_frames = 0
    video_capture = cv2.VideoCapture(str(video))
    while True:
        is_read, frame = video_capture.read()
        if not is_read:
            break
        total_frames += 1
        
        corners = detect_corners(frame, desc["marker_id"])
        if corners is None:
            continue
        detected_frames += 1
        estimated_matrix = solve_marker(corners, K, dist, desc["marker_length_m"])
        if estimated_matrix is None:
            continue
        
        z_values.append(estimated_matrix[2, 3])
        angle_values.append(np.degrees(np.arctan2(estimated_matrix[1, 0],
                                                  estimated_matrix[0, 0])))
    video_capture.release()
    return total_frames, detected_frames, z_values, angle_values

def angle_difference_deg(a, b):
    """a - b, wrapped into [-180, 180) so that 179 and -179 are 2 degrees apart."""
    return (a - b + 180) % 360 - 180

def check_video(total_frames, detected_frames, z_values, angle_values, desc):
    """Compare one video's results with its description. Returns failure messages (empty = pass)."""
    failures = []
    
    detection_rate = detected_frames / total_frames if total_frames else 0.0
    pose_rate = len(z_values) / total_frames if total_frames else 0.0
    if detection_rate < MIN_DETECTION_RATE:
        failures.append(f"marker detected in only {detection_rate:.0%} of frames "
                        f"(need  {MIN_DETECTION_RATE:.0%})")
    elif pose_rate < MIN_DETECTION_RATE:
        failures.append(f"marker detected in {detection_rate:.0%} of frames, but solve_marker "
                        f"returned a pose for only {pose_rate:.0%} (need {MIN_DETECTION_RATE:.0%})")
    if not z_values:
        return failures + ["no poses at all"]
    
    expected_z = desc["z_from_front_glass_m"] + desc["optical_center_offset_m"]
    z_error = float(np.median(z_values)) - expected_z
    if abs(z_error) > desc["tolerance_m"]:
        failures.append(f"z off by {z_error * 100:+.1f} cm (limit ± {desc['tolerance_m'] * 100:.1f} cm)")

    expected_angle = desc["rotation_about_camera_z_deg"]
    angle_error = float(np.median([angle_difference_deg(a, expected_angle) for a in angle_values]))
    if abs(angle_error) > desc["angle_tolerance_deg"]:
        failures.append(f"angle off by {angle_error:+.1f} deg (limit ± {desc['angle_tolerance_deg']} deg)")

    return failures

if __name__ == "__main__":
    failed = 0
    for case_name, video, desc, width, height in find_cases():
        K, dist, intrinsic_size = load_intrinsics(width, height)
        video_size = read_video_size(video)
        if video_size != intrinsic_size:
            print(f"FAIL {case_name:22} {width}x{height:<5} video is {video_size}, "
                  f"intrinsics are {intrinsic_size}")
            failed += 1
            continue
        
        total_frames, detected_frames, z_values, angle_values = run_video(video, K, dist, desc)
        failures = check_video(total_frames, detected_frames, z_values, angle_values, desc)
        expected_z = desc["z_from_front_glass_m"] + desc["optical_center_offset_m"]
        median_z = np.median(z_values) * 100 if z_values else float("nan")
        median_angle = np.median(angle_values) if angle_values else float("nan")
        print(f"{'PASS' if not failures else 'FAIL'} {case_name:22} {width}x{height:<5} "
              f"detected {detected_frames:3}/{total_frames} posed {len(z_values):3} "
              f"z {median_z:5.1f} cm (expected {expected_z * 100:.1f}) "
              f"angle {median_angle:6.1f} deg (expected {desc['rotation_about_camera_z_deg']})")
        for message in failures:
            print(f"    - {message}")
        failed += bool(failures)
    
    print(f"\n{failed} video(s) failed" if failed else "\n All videos passed")
    sys.exit(1 if failed else 0)
