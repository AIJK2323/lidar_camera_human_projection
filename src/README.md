# LiDAR-Camera Human Projection

Real-time 3D human perception using LiDAR-camera fusion with ROS 2, Seyond Robin W LiDAR, Intel RealSense D455, and MediaPipe pose estimation.

This project combines 3D LiDAR point clouds and RGB camera data to detect humans and project LiDAR points into the camera coordinate frame for human-specific perception.

## Hardware

- **LiDAR:** Seyond Robin W
- **Camera:** Intel RealSense D455
- **Platform:** ROS 2 Jazzy / Ubuntu 24.04

## Additional Hardware

**Power Supply:** 12V Lithium Ion Battery
**Power Conversion:** 12V 3A (MAX) DC-DC Power Converter (MIN Input 9V, MAX Input 36V)
**Power Connectors** F2 Female Port Nylon Connectors 16-22 AWG and 4 Pin Molex Connector

## Software Requirements

- Ubuntu 24.04
- ROS 2 Jazzy
- Python 3.12
- OpenCV
- MediaPipe
- NumPy

---

# Installation

## 1. Create ROS 2 Workspace

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws
```

---

## 2. Install Intel RealSense ROS 2 Driver

Follow the instruction steps to install the RealSense Ros2 Drivers:

https://github.com/realsenseai/realsense-ros.git


## 3. Install Seyond Robin W LiDAR Driver

Follow the instruction steps to install the Seyond LiDAR ROS2 Drivers:

https://github.com/Seyond-Inc/seyond_ros_driver.git


# MediaPipe Environment Setup

The MediaPipe pose estimation node uses a separate Python virtual environment.

Create the environment:

```bash
cd ~

python3 -m venv mediapipe_env
```

Activate:

```bash
source ~/mediapipe_env/bin/activate
```

Install required packages:

```bash

pip install protobuf==4.25.3

pip install numpy==1.26.4

pip install opencv-python==4.11.0.86

pip install mediapipe==0.10.21

```

Verify installation:

```bash
python3 -m pip show mediapipe protobuf numpy opencv-python
```

Expected versions:

```
MediaPipe      0.10.21
NumPy          1.26.4
protobuf       4.25.3
OpenCV         4.11.0
```

---

# Build the ROS 2 Workspace

Source ROS 2:

```bash

source /opt/ros/jazzy/setup.bash

```

---

Build:

```bash
cd ~/ros2_ws

colcon build --symlink-install

```

---

Source workspace:

```bash

source install/setup.bash

```

---

# Running the System

## Start RealSense D455 Camera

```bash

ros2 launch realsense2_camera rs_launch.py

```

---

## Start Seyond Robin W LiDAR

Launch the Seyond driver:

```bash

ros2 launch seyond_ros_driver <launch_file>

```

---

## Launch the Static Frames

Run this command to start the static frames (the Camera is mounted 6 inches left of the Lidar)

```bash

ros2 run tf2_ros static_transform_publisher 0 0.1524 0 0 0 0 seyond camera_link

```

---

## Start Human Projection Node

Activate MediaPipe environment:

```bash
source ~/mediapipe_env/bin/activate
```
---


Run this command to get skeleton cloudpoints:

```bash

ros2 launch lidar_camera_bringup human_skeleton.launch.py

```

---

If you want skeleton cloudpoint logger

```bash
ros2 launch lidar_camera_bringup skeleton_point_logger.launch.py
```

## ROS2 Topics

Check the ros2 topics:

```bash

ros2 topic list

```

---


The expected ros2 topic list should look like: 

```bash

/camera/camera/color/camera_info
/camera/camera/color/image_raw
/camera/camera/color/image_raw/compressed
/camera/camera/color/image_raw/compressedDepth
/camera/camera/color/image_raw/foxglove
/camera/camera/color/image_raw/theora
/camera/camera/color/image_raw/zstd
/camera/camera/color/metadata
/camera/camera/depth/camera_info
/camera/camera/depth/image_rect_raw
/camera/camera/depth/image_rect_raw/compressed
/camera/camera/depth/image_rect_raw/compressedDepth
/camera/camera/depth/image_rect_raw/foxglove
/camera/camera/depth/image_rect_raw/theora
/camera/camera/depth/image_rect_raw/zstd
/camera/camera/depth/metadata
/camera/camera/extrinsics/depth_to_color
/iv_points
/parameter_events
/person_mask
/pose_landmarks_2d
/pose_overlay
/rosout
/skeleton_3d
/tf
/tf_static

```

---

## Recording Rosbags:

```bash

ros2 bag record /pose_overlay /skeleton_3d /tf_static -o Only_Human_Points

```

---

Playing Rosbags

```bash

ros2 bag play ~/<your recording workspace>/Only_Human_Points

```

---

# ROS 2 Topics

## Subscribed Topics

| Topic | Message Type | Description |
|---|---|---|
| `/iv_points` | `sensor_msgs/PointCloud2` | Seyond Robin W LiDAR point cloud |
| `/camera/camera/color/image_raw` | `sensor_msgs/Image` | RealSense RGB image |
| `/camera/camera/color/camera_info` | `sensor_msgs/CameraInfo` | Camera calibration |

## Published Topics

| Topic | Message Type | Description |
|---|---|---|
| `/pose_landmarks_2d` | `Float32MultiArray` | MediaPipe human pose landmarks |
| `/human_points` | `PointCloud2` | LiDAR points belonging to detected humans |
| `/skeleton_3d` | `PointCloud2` | LiDAR points belonging to detected humans' skeleton |

---

# Coordinate Frames

The system requires a calibrated transform between the LiDAR and camera.

Current setup:

- Camera is mounted approximately **0.1524 m (6 inches) left of the LiDAR**.
- Static TF must be published between the LiDAR frame and camera optical frame.

---

# Project Structure

```
lidar_camera_human_projection/
│
├── README.md
├── .gitignore
│
└── src/
    │
    ├── mediapipe_pose/                  
    │   ├── launch/
    │   │   └── mediapipe_pose.launch.py
    │   ├── mediapipe_pose/
    │   │   ├── __init__.py
    │   │   └── pose_node.py
    │   ├── resource/
    │   ├── test/
    │   ├── package.xml
    │   ├── setup.py
    │   └── setup.cfg
    │
    ├── lidar_camera_projection/         
    │   ├── launch/
    │   │   └── projection.launch.py
    │   ├── src/
    │   │   └── projection_node.cpp
    │   ├── CMakeLists.txt
    │   └── package.xml
    │
    └── lidar_camera_bringup/            
        ├── launch/
        │   └── human_perception.launch.py
        ├── CMakeLists.txt
        └── package.xml
```

---


