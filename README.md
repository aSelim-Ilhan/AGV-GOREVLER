**English** | [Türkçe](README.tr.md)

# FAAL — AGV Task Algorithms

**Sanayide Dijital 2026 Competition**  
**Team:** FAAL | **Developer:** Ahmet Selim İlhan  
**Platform:** ROS2 Humble · Ubuntu 22.04 · STM32F407

> For the core navigation and odometry stack, see: [faal-robot-base](https://github.com/aSelim-Ilhan/faal-robot-base)

---

## Contents

- [About the Project](#about-the-project)
- [System Architecture](#system-architecture)
- [Task 1 — Obstacle Avoidance](#task-1--obstacle-avoidance)
- [Task 2 — Straight Driving and Mapping](#task-2--straight-driving-and-mapping)
- [Installation and Running](#installation-and-running)
- [Project Structure](#project-structure)

---

## About the Project

This repository contains the autonomous control algorithms for the FAAL vehicle's competition tasks. Each task is written as an independent ROS2 node.

**Underlying stack:**
- **STM32F407** → publishes wheel speed data over Micro-ROS
- **RPLIDAR S2 M1** → obstacle detection in the surroundings
- **mps_to_odom.py** → computes odometry from raw wheel speeds
- **ROS2 Navigation2 / SLAM Toolbox** → navigation and mapping

---

## System Architecture

```
STM32F407 (Micro-ROS)
  └─► /faal/mps_info  (right/left wheel m/s)
           │
           ▼
     mps_to_odom.py
           │
           └─► /wheel_odom  (position + yaw angle)

RPLIDAR S2 M1
  └─► /scan  (360° range data)

           │                    │
           ▼                    ▼
    ┌──────────────────────────────────────────┐
    │                Task Node                 │
    │        (Gorev-1.py / Gorev-2.py)         │
    │                                          │
    │  /scan       → is there an obstacle?     │
    │  /wheel_odom → how far have I turned?    │
    └──────────────┬───────────────────────────┘
                   │
                   └─► /faal/cmd_vel  (velocity command → STM32)
```

---

## Task 1 — Obstacle Avoidance

### Demo

![Task 1 Demo](videos/gorev1.gif)

[Watch on YouTube](https://youtu.be/zSRH-MrxQ3o)

### How It Works

The vehicle drives straight; when it detects an obstacle ahead, it turns exactly **90 degrees** using wheel odometry as the reference and gets around the obstacle.

```
┌──────────────────────────────────────────────────────┐
│                    STATE MACHINE                     │
│                                                      │
│   FORWARD ──(obstacle < threshold)──► STOP           │
│      ▲                                 │             │
│      │                                 ▼             │
│   FORWARD ◄──(90° completed)──── TURNING             │
│                                                      │
│   Speed: 0.2 m/s forward                             │
│   Turning: yaw tracking from the wheel difference    │
│   Obstacle threshold: 0.5 m (front 20° LIDAR slice)  │
└──────────────────────────────────────────────────────┘
```

**Algorithm Diagram:**

<img width="2904" height="4665" alt="Robot Obstacle Avoidance-2025-12-14-183225" src="https://github.com/user-attachments/assets/c4106c57-22d7-4b6a-8c5e-2aee2c075f01" />

### Technical Details

| Parameter | Value |
|-----------|-------|
| Forward speed | 0.2 m/s |
| Turn target | 90° |
| Obstacle threshold | 0.5 m |
| Control rate | 10 Hz |
| Yaw source | `/wheel_odom` (wheel odometry) |
| LIDAR slice | Front ±10° (center 20 readings) |

---

## Task 2 — Straight Driving and Mapping

### Demo

![Task 2 Demo](videos/gorev2.gif)

[Watch on YouTube](https://youtu.be/oVreA34wx6E)

### How It Works

The vehicle drives straight at a constant speed for 20 seconds. When the drive is finished, it calls the SLAM Toolbox service to save the current map to disk.

```
Start
  │
  ├─► Drive straight for 20 seconds at 0.2 m/s
  │
  ├─► SLAM Toolbox → call the /slam_toolbox/serialize_map service
  │
  └─► Map saved to the ~/haritalar/ directory, stop
```

**Algorithm Diagram:**

<img width="2438" height="1760" alt="mermaid-diagram-2025-12-15-173746" src="https://github.com/user-attachments/assets/fd58723d-3692-48df-b648-249b14cc2337" />

### Technical Details

| Parameter | Value |
|-----------|-------|
| Forward speed | 0.2 m/s |
| Drive duration | 20 seconds |
| Map format | SLAM Toolbox serialize |
| Save directory | `~/haritalar/` |
| Control rate | 10 Hz |

### Saved Maps

The `haritalar/` ("maps") folder contains sample maps produced during the competition:

| File | Contents |
|-------|--------|
| `my_map.pgm / .yaml` | Raw grayscale map |
| `ros2_map_colored.png` | Colorized visualization |
| `ros2_map_visualization.png` | RViz view |

---

## Installation and Running

### Dependencies

```bash
sudo apt install \
  ros-humble-rplidar-ros \
  ros-humble-micro-ros-agent \
  ros-humble-slam-toolbox \
  ros-humble-nav-msgs \
  ros-humble-geometry-msgs
```

### Build

```bash
cd ~/agv_ws
colcon build
source install/setup.bash
```

### Run Order

```bash
# 1. Micro-ROS Agent (STM32 connection)
ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyACM1

# 2. RPLIDAR
ros2 run rplidar_ros rplidar_node --ros-args \
  -p serial_port:=/dev/ttyUSB0 \
  -p serial_baudrate:=1000000 \
  -p frame_id:=laser_link

# 3. Wheel odometry
ros2 run obstacle_avoider mps_to_odom

# 4a. Task 1 — Obstacle avoidance
ros2 run obstacle_avoider gorev1

# 4b. Task 2 — Straight driving + mapping (run with SLAM running)
ros2 run obstacle_avoider gorev2
```

---

## Project Structure

```
AGV-GOREVLER/
├── obstacle_avoider/
│   ├── Gorev-1.py        # Obstacle avoidance algorithm (wheel odom + LIDAR)
│   ├── Gorev-2.py        # Straight driving + SLAM map saving
│   └── mps_to_odom.py    # STM32 wheel speed → /wheel_odom converter
├── haritalar/            # Maps
│   ├── my_map.pgm / .yaml
│   ├── ros2_map_colored.png
│   └── ros2_map_visualization.png
├── videos/
│   ├── gorev1.gif / .mp4
│   └── gorev2.gif / .mp4
├── package.xml
├── setup.py
└── README.md
```

---

## Links

- **faal-robot-base** (navigation stack): [github.com/aSelim-Ilhan/faal-robot-base](https://github.com/aSelim-Ilhan/faal-robot-base)
- ROS2 Humble: https://docs.ros.org/en/humble/
- SLAM Toolbox: https://github.com/SteveMacenski/slam_toolbox
- Micro-ROS: https://micro.ros.org/

---

**Developer:** Ahmet Selim İlhan — **Team:** FAAL — **Competition:** Sanayide Dijital 2026
