# TRIAURA ROS 2 workspace

ROS 2 Jazzy, Gazebo Harmonic, Ubuntu 24.04.

**Status:** built and run in the `Ubuntu_ROS2` VirtualBox VM on 29 December 2026: unit tests, sensors,
transforms, automatic driving, manual driving with collision stop, doorway crossing in both directions, the enable service and
`display.launch.py`. The simulation ran at about a third of real speed there. Not used on the real robot.

| Package | Contents |
|---|---|
| `triaura_description` | Robot model from the CAD parameters (copy of `TRIAURA_CAD/triaura_description`) |
| `triaura_gazebo` | Two rooms with a doorway, simulated LiDAR, camera, IMU and drive, ROS bridge |
| `triaura_control` | Control node: obstacle avoidance, safe manual driving, enable service |
| `triaura_navigation` | Doorway node: finds a doorway with the LiDAR and drives through it |
| `triaura_bringup` | Launch files and RViz settings |

If the CAD changes, run `TRIAURA_CAD/tools/export_all.py`, copy `triaura_description` here again,
and update the outline values in `triaura_control/config/control.yaml`.

## Build

Put this folder in your Ubuntu home folder as `~/triaura_ws`. Then:

```bash
source /opt/ros/jazzy/setup.bash
cd ~/triaura_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

`rosdep` may ask for your Ubuntu password. If it has never been used, first run
`sudo rosdep init` and `rosdep update`.

## Run

Robot model only, with wheel sliders:

```bash
ros2 launch triaura_bringup display.launch.py
```

Full simulation. The robot waits until it is enabled:

```bash
ros2 launch triaura_bringup simulation.launch.py
```

In a second terminal (source `install/setup.bash` there too), start or stop it:

```bash
ros2 service call /triaura/enable std_srvs/srv/SetBool "{data: true}"
ros2 service call /triaura/enable std_srvs/srv/SetBool "{data: false}"
```

Find the doorway and drive through it once. Enable it as above; disable and enable again for
another crossing:

```bash
ros2 launch triaura_bringup simulation.launch.py mode:=doorway
```

Keyboard driving with collision protection:

```bash
ros2 launch triaura_bringup simulation.launch.py mode:=manual start_enabled:=true
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_request
```

Launch options: `gui`, `rviz`, `camera`, `software_rendering` (each `true` or `false`).
In a slow virtual machine, try `camera:=false`.

`software_rendering` is on by default. With VirtualBox's 3D graphics, every LiDAR range came back as
0.15 m and the robot refused to move. On a computer with a real graphics card,
`software_rendering:=false` should run faster; check that `/scan` shows the walls.

## Topics and service

| Name | Type | Direction |
|---|---|---|
| `/scan` | `sensor_msgs/LaserScan` | LiDAR to control node |
| `/cmd_vel_request` | `geometry_msgs/Twist` | Keyboard or doorway node to control node |
| `/cmd_vel` | `geometry_msgs/Twist` | Control node to wheels |
| `/triaura/state` | `std_msgs/String` | `DISABLED`, `NO_SCAN`, `DRIVE`, `TURN`, `BACK_OFF`, `MANUAL`, `MANUAL_IDLE` |
| `/doorway/state` | `std_msgs/String` | `WAITING`, `SEARCH`, `APPROACH`, `ALIGN`, `CROSS`, `DONE` |
| `/doorway/pose`, `/doorway/marker` | `PoseStamped`, `Marker` | Doorway position, green bar in RViz |
| `/triaura/enable` | `std_srvs/SetBool` | Service: start or stop the robot |
| `/odom`, `/tf`, `/joint_states` | odometry, transforms, wheel angles | From simulation |
| `/imu/data_raw` | `sensor_msgs/Imu` | From simulation |
| `/camera/image_raw`, `/camera/camera_info` | camera | From simulation |

## Limits

- A doorway means an opening 0.6 to 1.1 m wide in a straight wall, with at least 0.2 m of wall
  visible on each side (settings in `triaura_navigation/config/doorway.yaml`). Two obstacles in line
  with a similar gap could look the same. The camera is not used yet.
- The doorway node relies on wheel odometry, not on a map. SLAM and Nav2 are not written yet.
- `auto` mode only avoids obstacles; it passes the doorway by chance.
- The doorway node uses the robot outline in `control_logic.py`. If the chassis changes, update it
  there as well as in `control.yaml`.
- The control node uses only the LiDAR. It cannot see anything below about 163 mm.
- No hardware drivers yet. The code has not been used on the real robot and is not an emergency stop.
- Sensor values are assumptions (RPLIDAR A1 class, Camera Module 2 view angle, noise levels), and
  the room dimensions are test values, not the official field.
- `license` and `maintainer` in each `package.xml` still need your team's choice.

## Tests

```bash
colcon test --packages-select triaura_control triaura_navigation && colcon test-result --verbose
```
