# TRIAURA · Smart Warehouse Robot

**ROS 2 Jazzy | Future Engineers**

## Team members

- Anas Musleh - 202411055
- Baraa Albzour - 202411378
- Mohammad Ghannam - 202411464

## Project goal

TRIAURA is an autonomous mobile robot designed to navigate indoor environments using ROS 2 Jazzy.

The main goal of the first prototype is to autonomously explore an unknown room, map its surroundings, detect the exit door, plan a collision-free path, and safely exit the room without any human intervention.

The robot uses a 2D LiDAR for mapping and obstacle detection, a Raspberry Pi Camera for visual door detection, wheel encoders for odometry, and a 3-axis gyroscope to improve orientation estimation.

## What is in this repository

| Folder | Contents |
|---|---|
| [`triaura_ws`](triaura_ws/README.md) | ROS 2 workspace: robot model, Gazebo room, control node and doorway node |
| [`TRIAURA_CAD`](TRIAURA_CAD/README.md) | Mechanical design: Fusion 360 scripts, print files, drawings and parts list |

**Status:** the robot finds a doorway with its LiDAR and drives through it in the Gazebo simulation. Mapping, camera door detection and the real hardware drivers are not done yet. The mechanical design is preliminary and not ready to print.

## Build and run

On Ubuntu 24.04 with ROS 2 Jazzy, from the root of this repository:

```bash
cd triaura_ws
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
ros2 launch triaura_bringup simulation.launch.py mode:=doorway
```

The robot waits until it is enabled. In a second terminal, from `triaura_ws`:

```bash
source install/setup.bash
ros2 service call /triaura/enable std_srvs/srv/SetBool "{data: true}"
```
