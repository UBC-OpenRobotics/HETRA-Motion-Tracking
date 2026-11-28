import json
import re
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).parent
INTRINSICS_DIR = ROOT / "intrinsics" / "realsense_d435"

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

if __name__ == "__main__":
    for case_name, video, desc, width, height in find_cases():
        K, dist, (intrinsics_width, intrinsics_height) = load_intrinsics(width, height)

        cap = cv2.VideoCapture(str(video))
        video_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        video_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        cap.release()

        is_success = (video_width, video_height) == (intrinsics_width, intrinsics_height)
        print(f"{'OK ' if is_success else 'FAIL'} {case_name:22} {video.name:45} "
              f"video {video_width}x{video_height} intrinsics {intrinsics_width}x{intrinsics_height} "
              f"fx={K[0, 0]:.1f}")