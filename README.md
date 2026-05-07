# puzzlebot-ekf-navigation

EKF-based localization and autonomous pick-and-place navigation for a PuzzleBot differential-drive robot (ROS2).

This package implements an Extended Kalman Filter (EKF) that fuses wheel odometry and ArUco marker observations to estimate the robot's pose. A reactive state-machine node uses that pose to navigate to pick and place targets while avoiding obstacles with a Bug0 wall-following algorithm.

---

## Hardware

- PuzzleBot (Jetson Lidar Edition) — wheel radius 0.0505 m, wheelbase 0.183 m
- 2D LiDAR (1080 rays)
- RGB camera with ArUco detection
- Servo gripper
- Wheel encoders (right/left)

---

## Dependencies

- ROS2 (tested on Humble)
- [`aruco_opencv_msgs`](https://github.com/fictionlab/aruco_opencv) — custom ArUco detection messages
- [`puzzlebot_description`](https://github.com/manchot-robotics/puzzlebot_description) — robot URDF (required by the launch file)
- Python: `numpy`, `tf_transformations`

Install ROS2 dependencies:

```bash
rosdep install --from-paths src --ignore-src -r -y
```

---

## Installation

Clone this repository into your ROS2 workspace `src/` folder and build:

```bash
cd ~/ros2_ws/src
git clone <repo-url> final_challenge
cd ~/ros2_ws
colcon build --packages-select final_challenge
source install/setup.bash
```

> The package name used by ROS2 is `final_challenge` (defined in `package.xml`).

---

## Configuration

### ArUco landmark map

Edit the `known_markers` dictionary in [final_challenge/ekf_pasos.py](final_challenge/ekf_pasos.py) to match the physical positions (in meters, world frame) of the fixed ArUco markers on your track:

```python
self.known_markers = {
    1: (-1.5,  0.15),
    2: ( 1.3, -0.15),
    3: ( 0.0, -1.03),
    4: ( 0.0,  1.03),
    5: (-1.5, -0.15),
}
```

> ArUco ID 0 is reserved for the pick-and-place object — do not add it to the map.

### Pick and place targets

Edit [target_points/targets.json](target_points/targets.json):

```json
{
  "targets": [
    {"x": 1.0, "y": 0.0},
    {"x": -1.0, "y": 0.0}
  ]
}
```

The first entry is the **pick** point; the second is the **place** point.

> **Note:** the path to this file is currently hardcoded in `pick_place3.py`. Update it to match your workspace path before running.

---

## Nodes

### `ekf` — Extended Kalman Filter localization

| Direction | Topic | Type | Description |
|-----------|-------|------|-------------|
| Subscribes | `/VelocityEncR` | `std_msgs/Float32` | Right wheel angular velocity (rad/s) |
| Subscribes | `/VelocityEncL` | `std_msgs/Float32` | Left wheel angular velocity (rad/s) |
| Subscribes | `/aruco_detections` | `aruco_opencv_msgs/ArucoDetection` | ArUco marker observations |
| Publishes | `odom` | `nav_msgs/Odometry` | Filtered pose estimate with covariance |
| Publishes | `/innovation` | `std_msgs/Float32` | Residual magnitude after each update step |
| Broadcasts | `odom` → `base_footprint` | TF transform | |

Prediction runs at 20 Hz. Update runs on each ArUco detection within 2.5 m.

### `pickplace3` — Reactive navigation & pick-and-place state machine

| Direction | Topic | Type | Description |
|-----------|-------|------|-------------|
| Subscribes | `odom` | `nav_msgs/Odometry` | Current robot pose |
| Subscribes | `/scan` | `sensor_msgs/LaserScan` | LiDAR for obstacle detection |
| Subscribes | `/aruco_detections` | `aruco_opencv_msgs/ArucoDetection` | Object alignment (ID 0) |
| Publishes | `/cmd_vel` | `geometry_msgs/Twist` | Velocity commands |
| Publishes | `/ServoAngle` | `std_msgs/Float32` | Gripper servo angle (90° = down, -90° = up) |
| Publishes | `state` | `std_msgs/String` | Current state name |
| Publishes | `/next_point` | `std_msgs/Bool` | Next target trigger |

States: `go_to_point` → `go_to_angle` → `aruco_align` → `aruco_push` → `stop` → `home`. Transitions to `follow_wall` on obstacle detection.

### `camera_check` — Camera noise calibration

Samples ArUco detections for 3 × 5 seconds and computes the variance and standard deviation of distance and angle measurements. Use the output to set the `R` matrix in `ekf_pasos.py`.

### `motor_check` — Motor noise analysis

Commands the robot through 11 velocity setpoints (0.025 – 0.5 m/s) and logs encoder feedback to measure velocity error. Use the output to tune the `L` matrix in `ekf_pasos.py`.

---

## Running

Launch the EKF node with `robot_state_publisher` and RViz:

```bash
ros2 launch final_challenge ekf_only.launch.py
```

Run the pick-and-place navigator separately:

```bash
ros2 run final_challenge pickplace3
```

Run calibration tools (robot must be stationary in front of an ArUco):

```bash
ros2 run final_challenge camera_check
ros2 run final_challenge motor_check
```

---

## Authors

Julián Camargo Patiño & Emilio Hernández Rodríguez  
Tecnológico de Monterrey, Campus Estado de México
