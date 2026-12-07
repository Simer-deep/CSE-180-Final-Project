# CSE 180 Final Project

ROS 2 Jazzy warehouse robot project with two  parts: a person detector and mapper, plus a waypoint navigation mission.

## What each part does

**Detection**
- Python YOLOv8 nano detector: reads the robot's RGB camera and publishes only person bounding boxes on `/person_detections`.
- C++ depth mapper: matches the RGB timestamp to a nearby depth image, reads the middle of the detected person, uses the camera intrinsics to calculate a 3D point, and converts it to the warehouse map frame with TF2.
- Merges detections within 0.6 m, counts observations, and publishes map tracks on `/person_tracks`.

**Navigation**
- C++ search node reads `/map` and finds the robot start pose from TF2.
- Visits warehouse waypoints using MRTP's `Navigator`, spins at stops, and attempts to return home.
- Publishes the home position, waypoints, and confirmed person tracks on `/search_markers`.
- Prints each confirmed person's map coordinates and observation count at the end.

The search node ignores person tracks with only one observation. There is no hardcoded number of people.

## Camera topics

The TurtleBot4 Gazebo simulation uses:

| Topic | Message |
| --- | --- |
| `/rgbd_camera/image` | `sensor_msgs/msg/Image` |
| `/rgbd_camera/depth_image` | `sensor_msgs/msg/Image` |
| `/rgbd_camera/camera_info` | `sensor_msgs/msg/CameraInfo` |
| `/person_detections` | `vision_msgs/msg/Detection2DArray` |
| `/person_tracks` | `visualization_msgs/msg/MarkerArray` |
| `/search_markers` | `visualization_msgs/msg/MarkerArray` |
| `/person_detector/image` | annotated `sensor_msgs/msg/Image` |

The RGB-D camera is configured as 320 × 240 pixels at 10 Hz. Detection defaults to 2 frames per second to keep inference manageable.

## Install

ROS 2 Jazzy and the MRTP workspace must already be installed and built.

The C++ depth tracker needs the ROS packages `vision_msgs`, `sensor_msgs`, `tf2_geometry_msgs`, and `visualization_msgs`. The detector needs `python3-opencv`, `cv_bridge`, and a Python environment that can import `ultralytics`.

Check for the Python model package:

```bash
python3 -c "from ultralytics import YOLO; import cv2; import rclpy; from cv_bridge import CvBridge; print('Detector dependencies OK')"
```

If `ultralytics` is missing, install it in a Python environment that can also see the ROS Jazzy Python packages. On Ubuntu 24.04 this usually means a virtual environment with `--system-site-packages`. Then activate that environment before launching ROS:

```bash
python3 -m venv --system-site-packages ~/robot-venv
source ~/robot-venv/bin/activate
python3 -m pip install ultralytics
```

**Important:** `yolov8n.pt` is pretrained model data, not part of this repository. The first YOLO run tries to download it from the internet. If WSL networking is unavailable, download that model file through a working connection and pass its full path as the `model` launch argument. Without installed Python dependencies and model weights, the detector cannot start.

## Build

From `C:\Users\PC\CSE-180-Final-Project` in Windows, the corresponding WSL directory is `/mnt/c/Users/PC/CSE-180-Final-Project`.

```bash
cd /mnt/c/Users/PC/CSE-180-Final-Project
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
colcon build --packages-select detector search --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

If Python was installed in a separate virtual environment, activate it before running the launch command.

## Run the demo in stages

**Terminal 1:** run the warehouse and Nav2:

```bash
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True
```

The software rendering setting was needed for RViz and Gazebo to open correctly in the development WSL setup.

**Terminal 2:** start just Detection's detector and mapper, without moving the robot:

```bash
cd /mnt/c/Users/PC/CSE-180-Final-Project
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
source install/setup.bash
ros2 launch search warehouse.launch.py
```

Watch the detector output for detected people and the mapper for confirmed tracks. In RViz add a **MarkerArray** display for `/person_tracks`. You can view the annotated RGB feed using the **Image** display on `/person_detector/image`.

**After verifying Detection independently**, stop the second terminal with Ctrl+C, then run both parts together:

```bash
ros2 launch search warehouse.launch.py run_search:=true
```

In RViz add another **MarkerArray** display for `/search_markers` to see the start marker, waypoint route, and confirmed people.

For a navigation-only test without the detector:

```bash
ros2 launch search route.launch.py
```

For the shortest movement test:

```bash
ros2 run search warehouse_route --ros-args -p use_sim_time:=true -p max_waypoints:=2
```

For a no-motion waypoint check:

```bash
ros2 run search warehouse_route --ros-args -p use_sim_time:=true -p dry_run:=true
```

## How detections connect to the navigation node

The detector keeps the original camera image header and timestamp for each detection. The mapper finds a depth image within 0.15 seconds of that timestamp, reads the camera calibration, computes

```
camera_x = (pixel_x - cx) * depth / fx
camera_y = (pixel_y - cy) * depth / fy
camera_z = depth
```

and uses the camera's optical TF frame to transform the point to `map` at the image timestamp.

The mapper publishes a MarkerArray on `/person_tracks`. Each track has a stable ID, namespace `person_track`, `map` coordinates in its pose, and the observation count stored in `marker.text`. Navigation's existing `warehouse_route` reads that exact interface.

## Parameters

Detector: `model`, `confidence`, `max_rate`, `image_size`, `show_image`, `image_topic`, `detections_topic`.

Mapper: `depth_topic`, `camera_info_topic`, `detections_topic`, `min_depth`, `max_depth`, `depth_tolerance`, `merge_distance`.

Search: `max_waypoints` (0 means all), `dry_run`, `spin_at_waypoints`, `navigation_timeout`, `spin_timeout`, `waypoints` (x/y pairs in map coordinates).

The default navigation waypoints are preliminary and should be validated in Gazebo. The waypoint occupancy check skips unsafe coordinates, but actual Nav2 path planning can still fail or be blocked by people and shelves.

## Verification before submission

- Check that the RGB image, depth image, camera information, and optical-frame TF publish correctly.
- Confirm `/person_detections` contains person boxes and original RGB timestamps.
- Verify person positions in RViz against Gazebo ground truth and measure distance error.
- Test multiple people, repeated sightings, occluded people, false positives, and an intentionally missed location.
- Confirm two observations are needed for confirmed tracks and that one person is not counted twice.
- Demonstrate navigation, rotations, and return home.
- Capture an annotated route image and document one failure/limitation for the shared report.

**Current validation:** Navigation's search package compiled and successfully navigated two waypoints with zero reported navigation failures. Detection's new detector and C++ mapper have been committed but still need dependency installation, a build, and a live RGB-D test. Do not claim the entire perception pipeline is verified until those tests pass.
