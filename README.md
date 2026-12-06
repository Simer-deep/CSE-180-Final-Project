# CSE 180 Final Project

ROS 2 Jazzy workspace for the warehouse person-search project.

## Packages

- `search`: C++ warehouse navigation, person location and tracking.
- `detector`: Python person detection. This is Person A's package.

## Build

From the project folder in WSL:

```bash
source /opt/ros/jazzy/setup.bash
source ~/MRTP/MRTP/install/setup.bash
colcon build --packages-select search detector --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3
source install/setup.bash
```

The MRTP workspace is a separate dependency and should not be copied into this repository.

## First search-node test

Start the warehouse simulation in one terminal:

```bash
ros2 launch gazeboenvs tb4_warehouse.launch.py use_rviz:=True
```

In another WSL terminal, source the same ROS and MRTP workspaces, then source this project and run:

```bash
ros2 run search search_node --ros-args -p use_sim_time:=true
```

The node prints the warehouse map size and the robot's starting position. It reads `/map` and accepts a map-frame pose from `/amcl` or `/amcl_pose`. If either is unavailable, it reports the missing data after 20 seconds and exits.

This is the first setup check, not the complete search mission. The next step is waypoint navigation using MRTP's C++ `Navigator`. Person A's detector and mapper will be integrated after their topic interface is ready.
