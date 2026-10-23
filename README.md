# GFA26SE22-HSMIBot

GFA26SE22-HSMIBot is a Raspberry Pi 5 based mobile robot project using
ROS 2, an RRC Lite controller, encoder DC motors, and mecanum wheels.

The project is being developed as a customizable robotics platform for
manual control, sensor integration, mapping, navigation, computer vision,
and autonomous operation.

> Current status: Under active development.

## System Architecture

```text
Raspberry Pi 5
│
├── Raspberry Pi OS 64-bit
│
└── Docker
    └── Ubuntu 22.04 LTS ARM64
        └── ROS 2 Humble
            │
            ├── HSMIBot ROS workspace
            │
            └── RRC Lite
                ├── Motor 1 + Encoder
                ├── Motor 2 + Encoder
                ├── Motor 3 + Encoder
                └── Motor 4 + Encoder
Hardware

Current hardware includes:

Raspberry Pi 5
RRC Lite robot controller
4 × SK51D DC encoder motors
4 × 80 mm mecanum wheels
LiDAR
Camera
Arduino Mega
Additional environmental and distance sensors

Hardware configuration may change as development progresses.

Software

The current software environment is:

Raspberry Pi OS 64-bit on Raspberry Pi 5
Docker Engine
Ubuntu 22.04 LTS ARM64 inside Docker
ROS 2 Humble
Python 3
ROS 2 packages for motor control, odometry, peripherals, SLAM and navigation
Project Goals

The project is being developed incrementally with the following goals:

RRC Lite communication
Four-wheel encoder motor control
Manual mecanum keyboard control
Mecanum chassis calibration
IMU and odometry integration
LiDAR integration
SLAM mapping
Camera and computer vision
ROS 2 Nav2 autonomous navigation
Additional sensor and AI capabilities
ROS 2 Workspace

The ROS workspace is located at:

GFA26SE22-HSMIBot/
└── ros2_ws/
    └── src/
        ├── app/
        ├── bringup/
        ├── calibration/
        ├── driver/
        ├── example/
        ├── interfaces/
        ├── large_models/
        ├── large_models_msgs/
        ├── multi/
        ├── navigation/
        ├── peripherals/
        ├── simulations/
        ├── slam/
        ├── sources/
        └── yolov5_ros2/

Docker Environment

The project uses Docker to keep the ROS environment isolated from the
Raspberry Pi OS host.

Current target environment:

Host:
Raspberry Pi OS 64-bit

Container:
Ubuntu 22.04 LTS ARM64
ROS 2 Humble

ROS workspace inside the container:

/home/ubuntu/ros2_ws

The workspace is bind-mounted from the project directory on the
Raspberry Pi.

FULL's selected static Nav2 map is `map_classroom_3_20261023.yaml`, with its
relative PGM in `ros2_ws/src/slam/maps/`. The single registry is
`ros2_ws/src/navigation/config/active-map.json`, shared by `robot-map`, the FULL
plan/status output and `hsmibot_registered_map.launch.py`. `robot-up` still returns
BLOCKED/2 as an offline plan; MINIMAL excludes Nav2 and map loading. See the
[map handover and controlled verification commands](ops/FULL_BRINGUP_MAP_HANDOVER.md).
