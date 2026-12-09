# CSE 180 — Warehouse Search

The robot searches the warehouse using MRTP Navigator, YOLOv8n and its RGB-D camera. Detected people are projected into the map frame with TF2. The search visits 18 waypoints, scans at each stop, and returns to its starting pose.

## Setup

Use Ubuntu 24.04 (native Linux or WSL2), ROS 2 Jazzy, Gazebo Harmonic, and the course-provided MRTP workspace. Build MRTP first according to the course instructions. The examples below assume MRTP is installed at `~/MRTP/MRTP/install/setup.bash`; substitute your own path if different. All commands below run in Bash, not Windows PowerShell.

Clone into a separate workspace:

```bash
git clone https://github.com/Simer-deep/CSE-180-Final-Project.git
cd CSE-180-Final-Project
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
```

Install missing ROS and system dependencies using the package manifests. If rosdep is initialized and updated:

```bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy --skip-keys navigation -y
sudo apt install python3-venv python3-pip
```

If installing the dependencies manually instead, use:

```bash
sudo apt install \
  ros-jazzy-rclcpp ros-jazzy-rclcpp-action ros-jazzy-rclpy \
  ros-jazzy-geometry-msgs ros-jazzy-nav-msgs ros-jazzy-nav2-msgs \
  ros-jazzy-sensor-msgs ros-jazzy-vision-msgs ros-jazzy-visualization-msgs \
  ros-jazzy-tf2 ros-jazzy-tf2-ros ros-jazzy-tf2-geometry-msgs \
  ros-jazzy-cv-bridge ros-jazzy-launch-ros python3-opencv \
  python3-numpy python3-pip python3-venv
```

Build with the ROS system interpreter before activating a virtual environment:

```bash
colcon build --packages-select detector search --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
```

Create the detector environment once:

```bash
/usr/bin/python3 -m venv --system-site-packages "$HOME/robot-venv"
source "$HOME/robot-venv/bin/activate"
python -m pip install -r requirements.txt
export PYTHONPATH="$VIRTUAL_ENV/lib/python3.12/site-packages:${PYTHONPATH:-}"
/usr/bin/python3 -c 'import rclpy, cv2, numpy, torch, torchvision; from cv_bridge import CvBridge; from ultralytics import YOLO; YOLO("models/yolov8n.pt"); print("Detector imports and model load passed")'
```

The requirements file records the eight package versions used in our local runs, including CPU PyTorch wheels and NumPy 1.26 for ROS cv_bridge compatibility. It is not a complete transitive dependency lock. If the exact CPU wheels are unavailable from the package indexes, obtain the tested Python 3.12 Linux wheels from the team and install using `python -m pip install --find-links /path/to/wheels -r requirements.txt`. Fresh-machine installation still needs verification. The actual YOLOv8n weights are included in the repository at `models/yolov8n.pt`; no separate model download is needed.

## Run

In the first Bash terminal, from the project directory:

```bash
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True
```

For WSL graphics issues, prefix the launch command with `QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1`. The default launch loads the warehouse map automatically.

For a course-provided practice world, copy `pilot_world.sdf` to the project root and use this launch instead:

```bash
ros2 launch gazeboenvs tb4_warehouse.launch.py world:="$PWD/pilot_world.sdf" use_rviz:=True
```

For the Lab-04L demo world included in this repository, use:

```bash
ros2 launch gazeboenvs tb4_warehouse.launch.py world:="$PWD/demo_world_Lab-04L.sdf" use_rviz:=True
```

Stop the old simulator before launching a different world. Changing worlds does not require rebuilding.

Once Gazebo and Nav2 are ready, open a second Bash terminal in the project directory:

```bash
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
source install/setup.bash
source "$HOME/robot-venv/bin/activate"
export PYTHONPATH="$VIRTUAL_ENV/lib/python3.12/site-packages:${PYTHONPATH:-}"
ros2 launch search warehouse.launch.py model:="$PWD/models/yolov8n.pt" run_search:=true
```

The launch starts the Python detector and C++ search node with simulation time enabled. The search waits for synchronized camera and detector messages before moving. When the search exits, the launch stops the detector automatically; Gazebo and RViz remain open.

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

To optionally record the tested environment, run from the project workspace with the detector environment active:

```bash
bash scripts/prepare_submission.sh "$PWD/models/yolov8n.pt"
```

This optional script verifies or copies the model weights and records the local Python and apt package inventory in `installed_dependencies.txt`. The generated inventory is not needed to run the project and is not tracked in Git. Submit the complete workspace with the source packages, model weights, `requirements.txt`, setup instructions, and the final report. Include the course packages if submitting a combined workspace. Do not submit a Docker image.

Build and test the practice world before the demo. Bring the laptop with the code already built and arrive at least 10 minutes before your slot.
