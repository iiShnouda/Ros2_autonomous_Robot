# my_robot

Autonomous differential drive robot — ROS2 Humble + Ignition Fortress.

---

```
Copyright (c) 2024 [Your Name]

Permission is hereby granted, free of charge, to any person obtaining a copy
of this software to use, copy, modify, merge, publish, distribute, sublicense,
and/or sell copies of the Software, provided the above copyright notice appears
in all copies.
```

It is the most permissive common open-source license. Most ROS packages use it.

---

## Project overview

The robot spawns in a three-zone race track world. It builds a map using SLAM, then navigates autonomously through all three zones in a loop:

```
Easy zone → passage A → Mid zone → passage B → Hard zone → passage C → Easy zone
```

---

## Architecture

```
Ignition Gazebo simulation
  ├── DiffDrive plugin     receives /cmd_vel
  ├── JointState plugin    publishes raw wheel angles
  ├── IMU plugin           publishes /imu/data_raw
  └── LiDAR plugin         publishes /scan

ros_gz_bridge — translates Ignition topics to ROS2 topics

differential_drive_odometry node (C++)
  ├── reads   /joint_states
  ├── adds    Gaussian noise (simulates encoder error)
  ├── computes kinematics: v = (vR+vL)/2,  ω = (vR-vL)/d
  ├── integrates: x += v·cos(θ)·dt,  y += v·sin(θ)·dt,  θ += ω·dt
  ├── publishes /odom
  └── broadcasts TF  odom → base_footprint

robot_localization EKF
  ├── fuses /odom + /imu/data_raw
  └── publishes /odometry/filtered

slam_toolbox     — builds /map from /scan
Nav2             — AMCL localises, NavFn plans path, MPPI follows it
```

---

## Package layout

```
my_robot/
├── CMakeLists.txt              — how to compile the C++ nodes
├── package.xml                 — package name, version, dependencies
│
├── include/my_robot/           — C++ header files (.hpp)
│   ├── differential_drive.hpp  — class declaration for odometry node
│   └── a_star_planner.hpp      — class declaration for A* demo node
│
├── src/                        — C++ source files (.cpp)
│   ├── differential_drive.cpp  — odometry implementation
│   └── a_star_planner.cpp      — A* path planner implementation
│
├── launch/                     — Python launch files
│   ├── simulation.launch.py    — starts Gazebo + robot + bridge + odometry + EKF
│   ├── slam.launch.py          — starts SLAM toolbox + RViz
│   ├── autonomous_slam.launch.py — starts SLAM + autonomous explorer
│   ├── navigation.launch.py    — starts Nav2 (needs a saved map)
│   ├── a_star_demo.launch.py   — runs the custom A* planner node
│   └── autonomous_explorer.py  — Python node: drives robot to explore
│
├── config/
│   ├── ekf.yaml                — EKF sensor fusion parameters
│   ├── slam.yaml               — SLAM Toolbox parameters
│   ├── nav2_params.yaml        — full Nav2 stack configuration
│   └── gz_bridge.yaml          — Ignition ↔ ROS2 topic name mappings
│
├── description/
│   └── robot.urdf.xacro        — robot model (geometry, sensors, physics)
│
├── worlds/
│   └── race_track.sdf          — 3-zone simulation world
│
└── maps/                       — you generate these with map_saver_cli
    ├── map.pgm
    └── map.yaml
```

---

## Installation

```bash
sudo apt update && sudo apt install -y \
  ros-humble-desktop \
  ros-humble-ros-gz \
  ros-humble-navigation2 \
  ros-humble-nav2-bringup \
  ros-humble-slam-toolbox \
  ros-humble-robot-localization \
  ros-humble-teleop-twist-keyboard \
  ros-humble-tf2-geometry-msgs
```

---

## Build

```bash
cd ~/ros2_ws
colcon build --packages-select my_robot
source install/setup.bash
```

---

## Usage

### Step 1 — Start the simulation

```bash
# Terminal 1 — keep this running the whole time
source ~/ros2_ws/install/setup.bash
ros2 launch my_robot simulation.launch.py
```

Wait until Gazebo opens and you see the robot in the Easy zone (near the green pillar).
The odometry node starts automatically after 5 seconds.

---

### Step 2A — Build the map: Autonomous exploration

The robot drives itself and avoids obstacles.

```bash
# Terminal 2
source ~/ros2_ws/install/setup.bash
ros2 launch my_robot autonomous_slam.launch.py
```

RViz opens and shows the map being built in real time. When the map looks complete:

```
Press Ctrl+C in Terminal 2
```

The robot stops immediately and the map is saved to `maps/map.pgm` and `maps/map.yaml`.

---

### Step 2B — Build the map: Manual keyboard control

You drive the robot yourself, giving you full control over which areas get mapped.

```bash
# Terminal 2 — start SLAM and RViz
source ~/ros2_ws/install/setup.bash
ros2 launch my_robot slam.launch.py
```

```bash
# Terminal 3 — keyboard control
source ~/ros2_ws/install/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Keyboard controls:
```
  u   i   o       i = forward          q / z = increase / decrease max speed
  j   k   l       j = turn left        w / x = increase / decrease linear speed
  m   ,   .       l = turn right       e / c = increase / decrease angular speed
                  k = stop
                  , = backward
```

Drive the robot through all three zones — Easy, Mid, and Hard — to ensure complete map coverage. Check RViz to see unmapped grey areas and drive into them.

---

### Step 3 — Save the map manually

When you are satisfied with the coverage shown in RViz:

```bash
# Terminal 3 (or any new terminal)
source ~/ros2_ws/install/setup.bash
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/src/my_robot/maps/map
```

This creates:
- `maps/map.pgm` — grayscale image: white = free space, black = obstacle, grey = unknown
- `maps/map.yaml` — metadata: resolution (0.05 m per pixel), origin coordinates

Rebuild after saving:
```bash
cd ~/ros2_ws
colcon build --packages-select my_robot
source install/setup.bash
```

---

### Step 4 — Navigate autonomously

Stop SLAM (Ctrl+C in Terminal 2), then:

```bash
# Terminal 2
source ~/ros2_ws/install/setup.bash
ros2 launch my_robot navigation.launch.py
```

In the RViz window:

1. Click **"2D Pose Estimate"** → click on the map where the robot currently is → drag in the direction it is facing
2. Click **"2D Goal Pose"** → click anywhere on white (free) space

The robot plans a path and drives there automatically.

**To navigate the full race track circuit:**
- Set a goal in the Mid zone (right side) → robot passes through passage A (yellow markers)
- Set a goal in the Hard zone (bottom) → robot passes through passage B (red markers)
- Set a goal back in the Easy zone → robot passes through passage C (green markers)

---

### Step 5 (optional) — View A* path

```bash
# Terminal 3
source ~/ros2_ws/install/setup.bash
ros2 launch my_robot a_star_demo.launch.py
```

In RViz: **Add → By topic → /a_star_path** to see the custom C++ A* planner draw the computed path as a line on the map each time you set a goal.

---

## Key concepts

### Differential drive kinematics

```python
v_L  = delta_left  * wheel_radius      # left  wheel linear displacement (m)
v_R  = delta_right * wheel_radius      # right wheel linear displacement (m)

v    = (v_R + v_L) / 2                 # robot linear  displacement (m)
dth  = (v_R - v_L) / wheel_separation  # robot angular displacement (rad)

x    += v   * cos(theta) * dt
y    += v   * sin(theta) * dt
theta += dth
```

`wheel_radius = 0.06 m`,  `wheel_separation = 0.31 m`

### TF tree

```
map
 └── odom                    ← published by AMCL (localisation correction)
      └── base_footprint     ← published by differential_drive.cpp
           └── base_link
                ├── lidar_link
                ├── imu_link
                ├── camera_link
                ├── left_wheel_link
                ├── right_wheel_link
                ├── front_caster_link
                └── rear_caster_link
```

### LaserScan index formula

```
scan: min_angle = -PI, 360 samples, 1 degree per sample
index = (angle_in_degrees + 180) % 360

Front = 180    Back = 0    Left = 270    Right = 90
```

### A* algorithm

```
f(n) = g(n) + h(n)
  g = cost from start to n (steps taken)
  h = Euclidean distance from n to goal (heuristic)

1. Push start into a min-heap priority queue with g=0
2. Pop the node with the lowest f
3. If it is the goal → follow parent pointers to reconstruct the path
4. For each of its 8 neighbours:
     new_g = current.g + step_cost  (1.0 straight, 1.414 diagonal)
     if new_g < known_g[neighbour]: update g, set parent, push to queue
5. Queue empty with no goal reached → no path exists
```
