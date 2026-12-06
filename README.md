# CSE 180 Final Project

ROS 2 Jazzy warehouse person-search project.

## Responsibilities

- **Person A:** Python person detector and C++ position estimation/tracking. Their code will publish confirmed map-frame person tracks.
- **Person B:** C++ navigation mission, waypoint coverage, rotations, return home, RViz markers, and run/build setup.

The `search` node is Person B's code. The tracking interface below is provisional until Person A's mapper is ready.

## Build

Open WSL in the project folder:

```bash
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
colcon build --packages-select search --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

Build the detector package too when Person A has added its code.

## Run

Terminal 1 (warehouse simulation):

```bash
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True
```

The `LIBGL_ALWAYS_SOFTWARE=1` setting worked around RViz/Gazebo window problems on the development machine.

Terminal 2 (source this workspace as well):

```bash
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
source install/setup.bash
ros2 launch search search.launch.py
```

The robot uses TF2 (`map` to `base_link`) to save its real starting pose, then checks the `/map` occupancy grid before visiting waypoints. Each waypoint is sent through MRTP's C++ `Navigator` and Nav2. At successful stops, it tries two 180-degree spins for a full view. Failed goals are logged; the mission attempts to return home at the end.

## Demo and route tests

Check the configured waypoint coordinates without moving:

```bash
ros2 run search search_node --ros-args -p use_sim_time:=true -p dry_run:=true
```

Try only the first two allowed waypoints and then return home:

```bash
ros2 run search search_node --ros-args -p use_sim_time:=true -p max_waypoints:=2
```

Run the complete route:

```bash
ros2 launch search search.launch.py
```

The `waypoints` ROS parameter is a flat double array `[x1, y1, x2, y2, ...]` in map coordinates. The default route is a preliminary warehouse coverage route and **must** be validated by driving it in simulation, especially after modifications to the world. The map check rejects points within roughly 0.35 meters of mapped obstacles. Nav2 may still reject or fail to reach some waypoints.

Parameters: `max_waypoints` (0 means all), `dry_run`, `spin_at_waypoints`, `navigation_timeout` (seconds), `spin_timeout` (seconds), and `waypoints`.

## RViz

Add a **MarkerArray** display in RViz and set its topic to `/search_markers`. The node publishes a green start marker, blue pending waypoints, green visited waypoints, and red markers for confirmed people (once connected).

## Interface to Person A

Person A's detector output is a `vision_msgs/msg/Detection2DArray` containing the RGB image timestamp. Their separate C++ mapper handles depth projection, time-aligned TF2, 0.6-meter association, and rejecting one-time detections.

For now, Person B's search node accepts an optional `visualization_msgs/msg/MarkerArray` on `/person_tracks`:

- Each track marker has `ns: person_track`, a stable integer `id`, and `header.frame_id: map`.
- `pose.position.x` and `pose.position.y` are the estimated person coordinates in meters.
- `text` contains the decimal observation count (for example, `"3"`).
- `DELETE` removes a track; `DELETEALL` clears all tracks.
- Tracks with fewer than two observations are not displayed or printed.

**This interface is a proposed handoff, not a confirmed Person A API.** Adapt the `track_sub` callback when Person A commits their actual mapper. The final demo still needs the real detector, mapper, and integration testing; the navigation code alone cannot find people.

## Acceptance and remaining tests

- Build and check route in dry-run mode.
- Visit a few waypoints, spin, and return home.
- Validate a full route with the warehouse shelves and camera field of view.
- Integrate and visualize Person A's tracks.
- Check detection of unknown person counts, occlusion, duplicates, and map-coordinate error versus Gazebo ground truth.
- Record navigation failures and capture the annotated RViz route for the shared report.
