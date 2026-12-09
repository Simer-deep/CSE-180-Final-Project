# CSE 180 — Warehouse Search

The robot searches the warehouse using MRTP Navigator, YOLOv8n and its RGB-D camera. Detected people are projected into the map frame with TF2. The search visits 18 waypoints, scans at each stop, and returns to its starting pose.

## Setup

Requires ROS 2 Jazzy, the course MRTP workspace, and the Python dependencies listed in `dependencies.txt`. The detector also needs `yolov8n.pt`.

If the project is a separate workspace, source MRTP before building it. In the course Docker container, work from `/MRTP/MRTP`.

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select detector search
source install/setup.bash
```

## Run

From the course workspace, start Gazebo, Nav2 and RViz in the first terminal:

```bash
source install/setup.bash
ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True
```

For the practice world, copy `pilot_world.sdf` into the workspace next to `build`, `install` and `log`, then run:

```bash
ros2 launch gazeboenvs tb4_warehouse.launch.py world:="$PWD/pilot_world.sdf" use_rviz:=True
```

On demo day, use `demo_world.sdf` in the same way:

```bash
ros2 launch gazeboenvs tb4_warehouse.launch.py world:="$PWD/demo_world.sdf" use_rviz:=True
```

Changing worlds does not require rebuilding. Stop the old simulator before launching a different world.

In a second terminal, source ROS, MRTP (if separate) and the project workspace. Activate the detector's Python environment if one is used. On WSL, if ROS uses the system Python executable, also run `export PYTHONPATH="$VIRTUAL_ENV/lib/python3.12/site-packages:${PYTHONPATH:-}"` after activating the environment. From the project workspace run:

```bash
ros2 launch search warehouse.launch.py model:="$PWD/models/yolov8n.pt" run_search:=true
```

Use an absolute model path if the weights are stored elsewhere. The launch starts the Python detector and C++ search node with simulation time enabled. The search waits for synchronized camera and detector messages before moving. When the search exits, the launch stops the detector automatically; Gazebo and RViz remain open.

## RViz

Use `map` as the fixed frame.

| Display | Topic |
| --- | --- |
| Image | `/person_detector/image` |
| MarkerArray | `/person_tracks` |
| MarkerArray | `/search_markers` |

The terminal prints each confirmed person's map coordinates and observation count, waypoint and rotation totals, and any movement failures at the end.

## Parameters

- YOLO confidence: 0.5
- Detector rate: up to 4 Hz (on slower machines, use `max_rate:=2.0 confirmation_observations:=3`)
- Duplicate distance: 0.6 m from the current map track center
- Confirmation: 5 distinct image observations by default (configurable; minimum 2)
- Scan: two 180-degree turns per waypoint, with no added pauses
- Navigation timeout: 600 seconds

The search does not assume a particular number of people or read their positions from the world file. For more time to detect partially hidden people, optionally add `scan_steps:=6 scan_pause:=0.75` to the launch command. This adds at least 81 seconds of pauses across the 18 waypoints.

## Testing

Check the route without moving:

```bash
ros2 run search warehouse_route --ros-args -p use_sim_time:=true -p dry_run:=true
```

For a short navigation test, add `max_waypoints:=1` to the full project launch.

To test detection alone, use `run_search:=false` in the project launch. Stop that launch before running the full search so only one tracker is active.

## Submission

From the project workspace, with the detector environment active, run:

```bash
bash scripts/prepare_submission.sh /absolute/path/to/yolov8n.pt
```

This copies the weights to `models/yolov8n.pt` and records Python and apt packages in `installed_dependencies.txt`. Include both files, `dependencies.txt`, your workspace source, and the separate report in the submission ZIP. Upload the ZIP to Canvas before the demo (at least one day ahead if possible). Do not submit a Docker image.

Build and test the practice world before the demo. Bring the laptop with the code already built and arrive at least 10 minutes before your slot.
