# GFA26SE22-HSMIBot

GFA26SE22-HSMIBot là dự án robot di động sử dụng Raspberry Pi 5,
ROS 2, bộ điều khiển RRC Lite, động cơ DC encoder và bánh mecanum.

Dự án được xây dựng theo hướng một nền tảng robot có khả năng mở rộng,
từ điều khiển thủ công đến SLAM, định vị, điều hướng tự động,
computer vision và AI.

> Trạng thái: Đang phát triển.

## Kiến trúc hệ thống

```text
Raspberry Pi 5
│
├── Raspberry Pi OS 64-bit
│
└── Docker
    └── Ubuntu 22.04 LTS ARM64
        └── ROS 2 Humble
            │
            ├── HSMIBot ROS Workspace
            │
            └── RRC Lite
                ├── Motor 1 + Encoder
                ├── Motor 2 + Encoder
                ├── Motor 3 + Encoder
                └── Motor 4 + Encoder

Phần cứng

Cấu hình hiện tại bao gồm:

Raspberry Pi 5
RRC Lite Controller
4 động cơ DC encoder SK51D
4 bánh mecanum 80 mm
LiDAR
Camera
Arduino Mega
Các cảm biến khoảng cách và môi trường khác

Cấu hình phần cứng có thể tiếp tục thay đổi trong quá trình phát triển.

Phần mềm

Môi trường hiện tại:

Raspberry Pi OS 64-bit
Docker Engine
Ubuntu 22.04 LTS ARM64 chạy trong Docker
ROS 2 Humble
Python 3
Các ROS 2 package cho motor, odometry, sensor, SLAM và navigation
Mục tiêu phát triển

Dự án được triển khai theo từng giai đoạn:

Giao tiếp với RRC Lite
Điều khiển bốn động cơ encoder
Điều khiển mecanum thủ công bằng bàn phím
Hiệu chỉnh chassis mecanum
IMU và odometry
Tích hợp LiDAR
SLAM
Camera và computer vision
Điều hướng tự động bằng ROS 2 Nav2
Tích hợp cảm biến và AI
Cấu trúc ROS 2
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
