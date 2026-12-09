# CSE 180 Final Project — TurtleBot4 Warehouse Person Search

ROS 2 Jazzy project for autonomous warehouse exploration, RGB person detection, RGB-D localization in the map frame, duplicate tracking, visualization, and return-to-start navigation.

**Status:** The MRTP/integrated-node version completed all 18 waypoints, 36 spins, and return home with zero navigation failures. Both actual people were localized within 0.5 m, but the run also reported a two-observation duplicate or false track. The latest source increases the default confirmation requirement to three independent image observations, retaining M=0.6 m. **The new confirmation policy still needs a rebuild and live retest before merging.** See [Remaining assignment checks](#remaining-assignment-checks).

## Packages and architecture

```text
src/
  detector/
    detector/rgb_detector.py       Python / YOLO RGB person detection
    package.xml, setup.py
  search/
    src/person_localizer.hpp      Shared C++ RGB-D / TF2 tracking code
    src/depth_tracker.cpp         Optional standalone localizer for debugging
    src/warehouse_route.cpp       Integrated C++ search node and MRTP navigation
    launch/warehouse.launch.py    Detector + tracker; optional route
    launch/route.launch.py        Route only
    CMakeLists.txt, package.xml
```

- **`rgb_detector` (Python, the only Python processing node):** subscribes to the RGB image, runs pretrained Ultralytics YOLOv8n with COCO class 0 (`person`), and publishes `vision_msgs/msg/Detection2DArray` on `/person_detections`. It copies the RGB image header to the array and individual detections. Optional annotated images appear on `/person_detector/image`.
- **`warehouse_route` (C++):** owns the detection, depth, and camera-info subscriptions through `PersonLocalizer`. It uses RGB/depth timestamp matching, central-box median depth, camera intrinsics, and timestamped TF2 to maintain map-coordinate tracks on `/person_tracks`. It also traverses waypoints, scans, publishes `/search_markers`, returns home, and prints confirmed results.
- **MRTP `Navigator`:** normally sends `GoToPose` and `Spin`, then checks `IsTaskComplete` and `GetResult`, with `CancelTask` for timeouts. A direct Nav2 action fallback remains only if the professor's wrapper reports an unaccepted goal during its acceptance/execution state transition. No MRTP source is modified.
- **`depth_tracker` (optional):** separate C++ diagnostic executable sharing the same localization class. It runs only in detection-only mode, not alongside the integrated search node.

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

The C++ localizer handles `32FC1` depths in meters and `16UC1` depths in millimeters; it discards non-finite and out-of-range samples and accepts depths between 0.4 m and 8.0 m by default. Supporting both encodings does not prove which one the current Gazebo camera publishes.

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
| Tracker | `merge_distance` | **0.6 m (assignment value)** |
| Tracker | `confirmation_observations` | 3 distinct image observations (minimum 2) |
| Route | `navigation_timeout` | **600 s** |
| Route | `spin_timeout` | 45 s |
| Route | `spin_at_waypoints` | `true` |
| Route | `max_waypoints` | 0 (all) |
| Route | `waypoints` | Optional flat array `[x1,y1,x2,y2,...]` |

YOLO filters to the `person` class at confidence **0.5**, which helps avoid low-confidence false positives while retaining detections of the two default models in the successful run. This threshold was tested in the default warehouse, **not** optimized on a quantitative precision/recall dataset.

**Duplicate matching (M = 0.6 m):** Restored the assignment's threshold. Each track keeps a bounded history of recent map observations, which can associate an observation within 0.6 m of a recent sighting even when the long-term center has shifted. A track cannot consume two detections from the same image. At least three distinct image observations are required by default to confirm a person (configurable through `confirmation_observations`, with a minimum of two). This rejects isolated and brief two-frame localization artifacts, but can also miss a real person visible for fewer than three detections. This is still proximity tracking: two very close people can be confused, and large location errors can split one person. **The revised behavior needs simulation testing.**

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

**Terminal 2 — complete autonomous search (recommended):**

```bash
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
source /mnt/c/Users/PC/CSE-180-Final-Project/install/setup.bash
source ~/robot-venv/bin/activate
PYTHONPATH="$HOME/robot-venv/lib/python3.12/site-packages:${PYTHONPATH:-}" \
  ros2 launch search warehouse.launch.py \
  model:=/mnt/d/robot-wheels/yolov8n.pt run_search:=true
```

This starts one Python detector plus **one integrated C++ search executable**. It uses MRTP `Navigator`, subscribes to depth and calibration itself, searches the 18 waypoints, performs 360-degree scans, and returns to the pose where the run started.

The Python path and pretrained model location above are specific to the tested WSL machine. Substitute a valid file location on other systems.

**Camera-only debugging:** use the same launch command but set `run_search:=false`. This runs `rgb_detector` and the standalone `depth_tracker` but does not move the robot.

**Navigation-only debugging:** run `ros2 launch search route.launch.py` when Gazebo/Nav2 are up. It uses integrated C++ tracking but needs a separately running detector to actually find people. Avoid running this and the full project launch at the same time.

**Important:** Do not launch a standalone `depth_tracker` and an integrated `warehouse_route` concurrently: they both publish `/person_tracks`. To deliberately use an external depth tracker, run the route with `-p integrated_tracking:=false` instead.

**RViz displays:** add `Image` for `/person_detector/image`; add `MarkerArray` for `/person_tracks` and `/search_markers`. Use the `map` fixed frame.

Useful isolated checks:

```bash
# With YOLO running and no standalone depth tracker, check integrated
# RGB-D localization for 8 seconds without moving the robot:
ros2 run search warehouse_route --ros-args -p use_sim_time:=true -p perception_check_seconds:=8

# Does not move the robot:
ros2 run search warehouse_route --ros-args -p use_sim_time:=true -p dry_run:=true

# Short navigation test:
ros2 run search warehouse_route --ros-args -p use_sim_time:=true -p max_waypoints:=2
```

## Baseline default-world results (before this refactor)

The successful full autonomous run on the previous direct-action version started near `(4.89,-0.99)` and ended with:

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

In that **baseline** run: **18/18 navigation goals**, **36/36 Spin goals**, **return home succeeded**, **2 confirmed tracks**, **0 navigation failures**, and approximately **16 minutes 21 seconds** total. The subsequent integrated MRTP run is recorded below.

## Integrated MRTP full-mission validation (before confirmation-policy update)

The 18-waypoint mission took approximately 15 minutes 44 seconds. All 18 `Navigate` and 36 `Spin` actions succeeded using the professor's MRTP `Navigator`; return home also succeeded, with zero navigation failures. No direct Nav2 fallback was needed. The integrated sensor pipeline recovered from an initial startup TF warning and produced these final tracks:

| Reported track | Estimated (x,y), m | Observations | Interpretation |
| --- | --- | ---: | --- |
| 1 | (1.29, -0.85) | 94 | Standing person; 0.326 m error |
| 3 | (1.32, 0.01) | 2 | Likely duplicate or false localization |
| 4 | (-11.84, 15.15) | 36 | Second person; 0.219 m error |

The suspect track lies about 0.86 m from track 1, outside the assignment's 0.6 m merge radius. The revised confirmation rule would exclude this weak track based on the recorded observation counts without changing the radius or assuming a fixed number of people. This is a retrospective check, not a new simulation result. Confirm the new rule in a live run, including occluded people.

### Observed failure and cause

During the first integrated MRTP test, the robot navigated to the second person's viewpoint, spun twice, and returned home successfully, but the localizer repeatedly reported unmatched RGB/depth timestamps and confirmed zero people. The likely cause was sensor callback starvation during blocking Navigator polling. The revised localizer runs its mutually exclusive sensor callbacks in a dedicated executor within the same C++ search node, caches up to 120 depth frames, waits briefly for matching depth and image-time TF, and drops unsynchronized observations rather than substituting a latest transform. The subsequent stationary check and full mission confirmed that the synchronization fix worked after startup.

Before increasing the navigation timeout, the search node canceled a long goal after **120 s** and also timed out returning home. The later integration test measured those same types of trips at **138.0 s** outbound and **133.4 s** returning, and they succeeded with a **600 s** limit. This demonstrates that the original timeout could terminate otherwise feasible routes. Another failure was a duplicate detection around `(0.82,-0.36)` with four observations near the standing person's earlier track: a nearest-neighbor spatial association limitation, addressed in this revision using recent-sighting association while restoring the 0.6 m rule; the change still needs a live retest.

## Remaining assignment checks

These are **not completed by a successful default-world run**:

1. **Unknown-person generalization:** Add several people using Gazebo Fuel models, including one partly hidden by shelving and one in a weakly covered region; measure false positives, misses and localization accuracy. The instructor will grade unknown numbers/positions.
2. **Retest the confirmation update:** Rebuild and verify that the default full mission reports exactly two people with accurate locations and zero navigation failures. Test weakly visible, occluded, and closely spaced people to quantify the tradeoff of requiring three observations.
3. **MRTP fallback:** All goals in the integrated full mission succeeded using the professor's `Navigator`; the fallback was not exercised in that run.
4. **Detector range measurement:** Perform and document the teleop distance/reliability test rather than claiming a 2–4 m anecdotal observation is a measured maximum.
5. **Step 3 inspection notes:** Record actual RGB and depth encodings, frame IDs, invalid-depth representation, camera intrinsics, TF2 axes, Nav2 action list, and MRTP `Navigator` API methods from the installed simulator/workspace.
6. **Report and submission:** Produce a **maximum 2-page report** covering step 3, waypoint selection with a screenshot of all markers over the map, model/threshold/measured range, the ground-truth comparison table above, and at least one observed failure with cause. Package the requested **workspace ZIP** and rehearse the lab demonstration.

### Concepts to explain at the demo

- **Optical vs robot axes:** camera optical x points right, y points down, z points forward; robot base x is forward, y left, z up.
- **Image-time TF2:** using a transform from a later robot pose can misplace a person observed while the robot is turning.
- **Two people close together:** the 0.6 m proximity rule can incorrectly merge nearby people when observations are ambiguous; simultaneous distinct boxes cannot match the same track in one image, but this does not guarantee stable identity. Conversely, a small threshold can split one person across viewpoints.
- **What is and is not hardcoded:** the **search waypoints** are predefined; YOLO does not know how many people exist or their coordinates. The default-world positions in this README are only for evaluation, not runtime detection.

The README documents the baseline test and outstanding rubric items; it is **not** a substitute for the separate two-page report.
