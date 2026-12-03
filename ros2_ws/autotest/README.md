# Auto tests

Checks the team's `solve_marker` against recorded videos with measured distances and angles.

## Setup (once)
```
python -m pip install opencv-contrib-python pytest
```

## Run
From the repo root:
```
python ros2_ws/autotest/run_single_marker.py
```
or with pytest (one test per video):
```
python -m pytest ros2_ws/autotest -v
```

## Adding a test clip
Put the videos (`id0_<W>x<H>_<name>.mkv`) and a `description.json` in a new folder under `single_marker/`. Folders without `description.json` are skipped.