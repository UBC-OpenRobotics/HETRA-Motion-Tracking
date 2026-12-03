"""pytest version of run_single_marker.py: one test per video."""
import pytest

from run_single_marker import (check_video, find_cases, load_intrinsics,
                               read_video_size, run_video)

CASES = list(find_cases())


@pytest.mark.parametrize(
  "case_name, video, desc, width, height", CASES,
  ids=[f"{case[0]}-{case[3]}x{case[4]}" for case in CASES],
)
def test_single_marker(case_name, video, desc, width, height):
    K, dist, intrinsics_size = load_intrinsics(width, height)
    assert read_video_size(video) == intrinsics_size, "video size does not match the intrinsics"

    total_frames, detected_frames, z_values, angle_values = run_video(video, K, dist, desc)
    failures = check_video(total_frames, detected_frames, z_values, angle_values, desc)
    assert not failures, "; ".join(failures)