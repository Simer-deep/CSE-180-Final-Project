# CSE 180 Final Project

ROS 2 Jazzy workspace for the warehouse person-search project.

## Packages

- `search`: C++ warehouse navigation and person tracking.
- `detector`: Python person detection, maintained by Person A.

## Build

From the project folder in WSL:

```bash
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
colcon build --packages-select search detector --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

## First search-node test

Start the simulation in one terminal:

```bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True
```

In another WSL terminal, source ROS, MRTP, and the project workspace, then run:

```bash
ros2 run search search_node --ros-args -p use_sim_time:=true
```

The node reads `/map` and gets the robot starting position from the TF2 transform between `map` and `base_link`. It prints the map size and starting coordinates. If the map or transform is unavailable after 20 seconds, it prints an error and exits.

This is a setup test, not the complete search mission. Next comes waypoint navigation using the MRTP C++ `Navigator`, followed by integration with Person A's detector.
