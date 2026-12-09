# CSE 180 Final Project — TurtleBot4 Warehouse Person Search

ROS 2 Jazzy project for autonomous warehouse exploration, RGB person detection, RGB-D localization in the map frame, duplicate tracking, visualization, and return-to-start navigation.

**Status:** The default warehouse simulation completed a full 18-waypoint autonomous run with 36 successful half-turns, two confirmed people, and zero navigation failures. This verifies the default-world integration test, **not** all assignment requirements or performance on unseen person placements. See [Remaining assignment checks](#remaining-assignment-checks).

## Packages and architecture

```text
src/
  detector/
    detector/rgb_detector.py       Python / YOLO RGB person detection
    package.xml, setup.py
  search/
    src/depth_tracker.cpp         C++ RGB-D / TF2 map localization and person tracks
    src/warehouse_route.cpp       C++ waypoint traversal, scanning and results
    launch/warehouse.launch.py    Detector + tracker; optional route
    launch/route.launch.py        Route only
    CMakeLists.txt, package.xml
```

- **`rgb_detector` (Python, the only Python processing node):** subscribes to the RGB image, runs pretrained Ultralytics YOLOv8n with COCO class 0 (`person`), and publishes `vision_msgs/msg/Detection2DArray` on `/person_detections`. It copies the RGB image header to the array and individual detections. Optional annotated images appear on `/person_detector/image`.
- **`depth_tracker` (C++):** subscribes to detections, depth images and `camera_info`; pairs RGB detections with nearby depth images (within 0.15 s); takes a median of valid central bounding-box pixels; projects to a camera-frame point; and transforms it into `map` using TF2 at the RGB image timestamp. Tracks and observation counts publish on `/person_tracks`.
- **`warehouse_route` (C++):** reads the occupancy map, records the robot's starting map pose, follows predefined waypoints, executes two 180-degree `Spin` actions at each successful stop, receives the confirmed tracks, publishes `/search_markers`, returns to the starting pose, and prints the final person locations and observation counts.

**Important difference from the assignment specification:** the brief describes one C++ `search` node owning the depth subscriptions and using MRTP's `Navigator`. This implementation splits the work across two C++ executables in the `search` package and calls Nav2 `NavigateToPose` and `Spin` action servers directly with `rclcpp_action`. The behavior was integration-tested, but this structural difference should be discussed with the instructor if the exact API/architecture is required.

## ROS interfaces

| Topic | Message type | Purpose |
| --- | --- | --- |
| `/rgbd_camera/image` | `sensor_msgs/msg/Image` | Robot RGB camera |
| `/rgbd_camera/depth_image` | `sensor_msgs/msg/Image` | Aligned depth input |
| `/rgbd_camera/camera_info` | `sensor_msgs/msg/CameraInfo` | Pinhole intrinsics |
| `/person_detections` | `vision_msgs/msg/Detection2DArray` | Person bounding boxes, scores and RGB timestamps |
| `/person_tracks` | `visualization_msgs/msg/MarkerArray` | Estimated people in `map`, observation count in `marker.text` |
| `/search_markers` | `visualization_msgs/msg/MarkerArray` | Start pose, waypoints, discovered people |
| `/person_detector/image` | `sensor_msgs/msg/Image` | Annotated RGB image, when enabled |
| `/map` | `nav_msgs/msg/OccupancyGrid` | Occupancy grid for waypoint safety checking |

The simulation camera is configured for **320 × 240 pixels at approximately 10 Hz**. The detector intentionally processes at most **2 frames/s**. Actual image encodings, optical frame IDs, and missing-depth conventions must be confirmed from the running simulation rather than inferred from the implementation.

### Assignment step 3 — inspect and record actual sensor properties

With the warehouse running, use these commands and record their actual outputs in the required report:

```bash
ros2 topic info /rgbd_camera/image
ros2 topic info /rgbd_camera/depth_image
ros2 topic info /rgbd_camera/camera_info

ros2 topic echo /rgbd_camera/image --once --field encoding
ros2 topic echo /rgbd_camera/depth_image --once --field encoding
ros2 topic echo /rgbd_camera/image --once --field header.frame_id
ros2 topic echo /rgbd_camera/depth_image --once --field header.frame_id
ros2 topic echo /rgbd_camera/camera_info --once --field k

ros2 action list -t
ros2 run tf2_ros tf2_echo base_link <camera_optical_frame>
```

Replace `<camera_optical_frame>` with the actual frame ID reported on the camera topic; it is a placeholder, not a literal frame name. Inspect `width`, `height`, `step`, and `is_bigendian` in image message metadata as needed. For the depth image, inspect representative pixel values (including out-of-range pixels) to establish the simulator's actual invalid-depth representation.

For the camera intrinsics matrix `K`, `fx = k[0]`, `fy = k[4]`, `cx = k[2]`, and `cy = k[5]`. Given pixel `(u,v)` and depth `d` in meters, the pinhole projection used is:

```text
X = (u - cx) * d / fx
Y = (v - cy) * d / fy
Z = d
```

ROS optical-frame conventions are **+x right, +y down, +z forward**, unlike the usual robot base frame (+x forward, +y left, +z up). This is why the camera optical-frame transform is necessary. The TF2 lookup uses the **image's timestamp**, not the current robot pose, so detections remain correctly located while the robot is turning or driving.

The tracker code handles `32FC1` depths in meters and `16UC1` depths in millimeters; it discards non-finite and out-of-range samples and accepts depths between 0.4 m and 8.0 m by default. Supporting both encodings does not prove which one the current Gazebo camera publishes.

## Search plan and default waypoints

The warehouse map contains long aisles, shelving that can block the RGB camera, and open ends/cross aisles. The route samples multiple regions of the map and performs a full 360-degree scan at each stop (two 180-degree Nav2 `Spin` actions). Viewpoints `(-12,13)` and `(5,-1)` were added after camera testing showed they could see the two people in the default world. The 70-degree camera field of view means one robot heading cannot cover an entire aisle; spinning helps, but shelves, occlusion, and detector range still create blind spots.

Waypoints are stored as map-frame `(x,y)` pairs in `src/search/src/warehouse_route.cpp`:

| # | x | y | # | x | y |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 1 | 0 | -18 | 10 | 0 | 7 |
| 2 | 0 | -7 | 11 | 9 | 12 |
| 3 | -6 | -4 | 12 | 12 | 20 |
| 4 | -6 | -16 | 13 | 12 | 12 |
| 5 | -12 | -19 | 14 | 9 | -4 |
| 6 | -12 | -7 | 15 | 5 | -1 |
| 7 | -6 | 3 | 16 | 9 | -16 |
| 8 | -12 | 13 | 17 | 13 | -19 |
| 9 | 0 | 20 | 18 | 13 | -7 |

A waypoint is rejected when it or any checked map cell within approximately 0.35 m is occupied/unknown. This only checks the endpoint; it does **not** establish that the entire route is safe or visible. The default 18 locations all passed the occupancy check in the tested world. Use RViz `/search_markers` to show all waypoints on the map and capture a screenshot for the report. Do not assume these points guarantee 100% visibility in the instructor's altered world.

## Parameters and detection policy

| Component | Parameter | Tested/default value |
| --- | --- | --- |
| Detector | `model` | `yolov8n.pt` pretrained |
| Detector | `confidence` | **0.5** |
| Detector | `max_rate` | **2.0 Hz** |
| Detector | `image_size` | 640 YOLO inference size |
| Tracker | `depth_tolerance` | 0.15 s |
| Tracker | `min_depth`, `max_depth` | 0.4 m, 8.0 m |
| Tracker | `merge_distance` | **0.9 m currently** |
| Route | `navigation_timeout` | **600 s** |
| Route | `spin_timeout` | 45 s |
| Route | `spin_at_waypoints` | `true` |
| Route | `max_waypoints` | 0 (all) |
| Route | `waypoints` | Optional flat array `[x1,y1,x2,y2,...]` |

YOLO filters to the `person` class at confidence **0.5**, which helps avoid low-confidence false positives while retaining detections of the two default models in the successful run. This threshold was tested in the default warehouse, **not** optimized on a quantitative precision/recall dataset.

**Assignment mismatch to resolve:** the assignment specifies a spatial merge threshold of **M = 0.6 m**. To work around one observed split track approximately 0.68 m from the original, the currently tested code sets `merge_distance = 0.9` m in both the C++ tracker and the launch file. That may incorrectly merge two distinct people less than 0.9 m apart. The current logic uses nearest-neighbor matching with a running-average position and confirms a track after **at least two observations**. It is not an identity-aware multi-target tracker. Before submission, either implement more robust duplicate handling while honoring the prescribed 0.6 m threshold, or get instructor approval for the changed threshold; retest afterward.

### Detection range observations

Confirmed detections occurred at approximately **4 m** from the standing person's known model origin (robot viewpoint near `(5,-1)`, person model near `(1,-1)`) and approximately **2 m** from the second person's nominal model position (viewpoint near `(-12,13)`). These are successful examples, **not a systematic measurement of the maximum reliable detection distance**. The assignment also asks for a teleop approach experiment and recorded reliable range; that test is still outstanding.

## Prerequisites and build

- Ubuntu 24.04 / ROS 2 **Jazzy** with the MRTP workspace built; Gazebo warehouse launch from `gazeboenvs`.
- ROS dependencies declared in the `search` and `detector` package manifests, including Nav2 actions, `vision_msgs`, `tf2_ros`, `cv_bridge`, and OpenCV.
- Python detector dependencies: `ultralytics`, its supported PyTorch runtime, and a Python environment that can import ROS Jazzy modules.
- Pretrained `yolov8n.pt` weights, which are **not tracked in this repository**. Provide a valid local path when offline.

Example detector environment (if not already created):

```bash
python3 -m venv --system-site-packages ~/robot-venv
source ~/robot-venv/bin/activate
python3 -m pip install ultralytics
python3 -c "from ultralytics import YOLO; import cv2; import rclpy; from cv_bridge import CvBridge; print('Detector dependencies OK')"
```

The tested machine used a separate ROS-compatible virtual environment and a locally downloaded weights file at `/mnt/d/robot-wheels/yolov8n.pt`. This is **machine-specific**. Other machines must change the path and may need to resolve PyTorch/NumPy compatibility.

Build from an **Ubuntu WSL terminal**, not Windows PowerShell:

```bash
cd /mnt/c/Users/PC/CSE-180-Final-Project
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
colcon build --packages-select detector search --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

The `/mnt/c/Users/PC/...` directory is the tested Windows-to-WSL mount, not a portable path. Use the directory containing this repository on your machine.

## Running the complete demo

**Terminal 1 — Gazebo + Nav2 + RViz (WSL Ubuntu):**

```bash
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True
```

The required assignment command without optional RViz is `ros2 launch gazeboenvs tb4_warehouse.launch.py`. On the tested WSL graphics setup, the following alternate launch was necessary:

```bash
QT_QPA_PLATFORM=xcb LIBGL_ALWAYS_SOFTWARE=1 ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True
```

**Do not launch a second Nav2 bringup on top of this:** `tb4_warehouse.launch.py` normally starts Nav2. Two active Nav2 stacks previously caused duplicated nodes and goal failures.

**Terminal 2 — detector + depth tracker, no automatic motion:**

```bash
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
source /mnt/c/Users/PC/CSE-180-Final-Project/install/setup.bash
source ~/robot-venv/bin/activate
PYTHONPATH="$HOME/robot-venv/lib/python3.12/site-packages:${PYTHONPATH:-}" \
  ros2 launch search warehouse.launch.py \
  model:=/mnt/d/robot-wheels/yolov8n.pt run_search:=false
```

The `PYTHONPATH` override was part of the tested WSL environment; adjust or omit it if unnecessary on another machine. With online weights resolution, `model:=yolov8n.pt` is an alternative.

**Terminal 3 — autonomous search:**

```bash
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
source /mnt/c/Users/PC/CSE-180-Final-Project/install/setup.bash
ros2 run search warehouse_route --ros-args \
  -p use_sim_time:=true -p navigation_timeout:=600 -p spin_at_waypoints:=true
```

This follows 18 waypoints, spins twice at each successful waypoint, returns to the **pose where this route started** (not necessarily the robot's original Gazebo spawn), and prints the final confirmed tracks. All project nodes use simulation time.

**Alternative single project launch:** after starting only the Gazebo/Nav2 terminal, run `ros2 launch search warehouse.launch.py model:=/path/to/yolov8n.pt run_search:=true` from an appropriately sourced/activated WSL terminal. It starts detector, tracker, and route together. **Do not also start Terminal 2 or Terminal 3 in that mode**; it would duplicate project nodes.

**RViz displays:** add `Image` for `/person_detector/image`; add `MarkerArray` for `/person_tracks` and `/search_markers`. Use the `map` fixed frame.

Useful isolated checks:

```bash
# Does not move the robot:
ros2 run search warehouse_route --ros-args -p use_sim_time:=true -p dry_run:=true

# Short navigation test:
ros2 run search warehouse_route --ros-args -p use_sim_time:=true -p max_waypoints:=2
```

## Verified default-world results

The latest full autonomous run (default warehouse world) started near `(4.89,-0.99)` and ended with:

```text
Ready with 18 waypoints
Waypoint 18/18: (13.00, -7.00)
Return home: succeeded (result 4, elapsed 25.3 s)
Person 1: x=1.23, y=-0.89, observations=91
Person 2: x=-11.83, y=15.20, observations=36
Search finished. Confirmed people: 2. Navigation failures: 0
```

| Person | Default Gazebo model origin (x,y) | Estimated (x,y) | Euclidean error |
| --- | --- | --- | --- |
| Standing | (1.00, -1.00) | (1.23, -0.89) | **0.255 m** |
| Walking | (-12.00, 15.00) | (-11.83, 15.20) | **0.262 m** |

Both are inside the assignment's approximate **0.5 m** tolerance relative to the model origins. Note that depth estimates often correspond to a visible body surface rather than the exact model origin.

In that run: **18/18 navigation goals**, **36/36 Spin goals**, **return home succeeded**, **2 confirmed tracks**, **0 navigation failures**, and approximately **16 minutes 21 seconds** total between route startup and the final summary. These are results of one successful default-world run, not a statistical reliability study.

### Observed failure and cause

Before increasing the navigation timeout, the search node canceled a long goal after **120 s** and also timed out returning home. The later integration test measured those same types of trips at **138.0 s** outbound and **133.4 s** returning, and they succeeded with a **600 s** limit. This demonstrates that the original timeout could terminate otherwise feasible routes. Another failure was a duplicate detection around `(0.82,-0.36)` with four observations near the standing person's earlier track: a nearest-neighbor spatial association limitation, currently mitigated by the wider merge radius.

## Remaining assignment checks

These are **not completed by a successful default-world run**:

1. **Unknown-person generalization:** Add several people using Gazebo Fuel models, including one partly hidden by shelving and one in a weakly covered region; measure false positives, misses and localization accuracy. The instructor will grade unknown numbers/positions.
2. **Specified merge rule:** The assignment explicitly states **M = 0.6 m**. Current code uses 0.9 m. Restore/validate compliance or obtain permission for the alternative, particularly for nearby separate people.
3. **Requested code structure:** Verify with the instructor whether the C++ split tracker/search design and direct Nav2 actions are acceptable substitutes for one C++ search node using MRTP `Navigator`.
4. **Detector range measurement:** Perform and document the teleop distance/reliability test rather than claiming a 2–4 m anecdotal observation is a measured maximum.
5. **Step 3 inspection notes:** Record actual RGB and depth encodings, frame IDs, invalid-depth representation, camera intrinsics, TF2 axes, Nav2 action list, and MRTP `Navigator` API methods from the installed simulator/workspace.
6. **Report and submission:** Produce a **maximum 2-page report** covering step 3, waypoint selection with a screenshot of all markers over the map, model/threshold/measured range, the ground-truth comparison table above, and at least one observed failure with cause. Package the requested **workspace ZIP** and rehearse the lab demonstration.

### Concepts to explain at the demo

- **Optical vs robot axes:** camera optical x points right, y points down, z points forward; robot base x is forward, y left, z up.
- **Image-time TF2:** using a transform from a later robot pose can misplace a person observed while the robot is turning.
- **Two people close together:** proximity-only merging may incorrectly combine them; increasing the threshold worsens that risk. Conversely, a threshold too small can produce duplicate tracks when a single person's estimates vary across viewpoints.
- **What is and is not hardcoded:** the **search waypoints** are predefined; YOLO does not know how many people exist or their coordinates. The default-world positions in this README are only for evaluation, not runtime detection.

The README documents the tested system and outstanding rubric items; it is **not** a substitute for the separate two-page report.
