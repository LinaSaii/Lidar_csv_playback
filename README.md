# Lidar CSV Playback

[![C++](https://img.shields.io/badge/lang-C%2B%2B-blue)](https://isocpp.org/)
[![CMake](https://img.shields.io/badge/build-CMake-lightgrey)](https://cmake.org/)

Lidar_csv_playback is a lightweight, portable C++ tool for replaying LiDAR (3D point cloud) frames stored as CSV files. It is designed to make it easy to re-run recorded LiDAR data through processing pipelines, visualizers, or networked systems for testing, debugging, and benchmarking.

This repository focuses on a simple, dependable CSV-based format and a small, fast player built with modern C++ and CMake. The player can run from the command line and is suitable to embed as a library component in larger projects.

## Features
- Replay LiDAR frames stored in CSV files at a configurable rate.
- Support for timestamped and untimestamped CSV frames.
- Looping playback and single-pass modes.
- Realtime playback based on timestamps or fixed-rate playback.
- Simple, dependency-light C++ codebase with CMake build.
- Designed to be extended for output to ROS topics, network sockets, PCD/PCL, or custom pipelines.
- Includes Python utility (`split.py`) for preprocessing large CSV files into frame-based files.
## Table of Contents
- [Installation & Setup](#installation--setup)
- [Launch Methods](#launch-methods)
- [Important Setup Note](#important-setup-note)
- [Data Preprocessing Tool](#data-preprocessing-tool)
- [About the CSV format](#about-the-csv-format)
- [Foxglove Studio Layout](#foxglove-studio-layout)
- [Troubleshooting](#troubleshooting)

## Installation & Setup

### 1. Clone into a ROS 2 workspace:
```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
git clone https://github.com/Farness-App/Lidar_csv_playback.git
cd ~/ros2_ws
```
### 2. Build the CSV playback package:
```bash
source /opt/ros/humble/setup.bash  # Or your ROS2 distribution
colcon build --packages-select lidar_csv_playback
source install/setup.bash
```
### 3. Build the Doppler ICP Stitcher package:
```bash
# Assuming you have the Doppler ICP Stitcher in your workspace
source /opt/ros/humble/setup.bash
colcon build --packages-select doppler_icp_stitcher_open3d_pro2
source install/setup.bash
```
## Launch Methods
The Lidar CSV Playback system must be launched in a specific order with the Doppler ICP Stitcher:

### Launch Order (Mandatory):
#### 1. First: Start the Doppler ICP Stitcher
```bash
Terminal 1: Start the Doppler ICP Stitcher
ros2 run doppler_icp_stitcher_open3d_pro2 stitch_node
```
#### 2. Second: Start the Lidar CSV Playback
```bash
Terminal 2: Start the CSV publisher

# Method A: Direct ROS2 run command
ros2 run lidar_csv_playback lidar_csv_publisher

# Method B: Using launch file
ros2 launch lidar_csv_playback lidar_csv_playback.launch.py
```

### Important Setup Note
## Critical: 
The Lidar CSV Playback system must be launched after the Doppler ICP Stitcher is already running. The stitcher must be active first, as the playback system connects to it.

## CSV Path Configuration:
You need to configure the CSV folder path in one of the following locations before launching:

### Option 1: In the Launch File Parameters (Recommended)
Edit the config/param.yaml file to set your CSV folder path:
```bash
lidar_csv_publisher:
  ros__parameters:
    csv_folder: "/path/to/your/csv/files"  # ← UPDATE THIS PATH
    topic_name: "/frames"
    frame_id: "lidar"

lidar_subscriber:
  ros__parameters:
    topic_name: "/frames"
```
### Option2: Directly in the Source Code
Edit the source code (`lidar_csv_publisher.cpp`) and modify the default parameter:
```cpp
// In lidar_csv_publisher.cpp - line where default path is set
this->declare_parameter<std::string>("csv_folder", "/home/farness/Bureau/New_Datasets/new/Lidar/535");
```
Change it to your desired path:
```cpp
this->declare_parameter<std::string>("csv_folder", "/path/to/your/frames/folder");
```
### Note: After modifying the code, you must rebuild the package:

```bash
cd ~/ros2_ws
colcon build --packages-select lidar_csv_playback
source install/setup.bash
```
### System Requirements for Proper Operation:

1. Doppler ICP Stitcher must be launched and running first

2. Correct CSV folder path must be configured

3. CSV files must be in the correct format (see below)

4. Both packages must be built and sourced in the workspace

## Data Preprocessing Tool
#### split.py - CSV Frame Splitter
This repository includes a Python utility script split.py that helps preprocess large CSV files containing multiple LiDAR frames into individual frame files. 

#### Purpose:

- Split a single large CSV file containing multiple LiDAR frames into individual CSV files per frame

- Extract and organize relevant columns for playback

- Prepare data for the Lidar CSV Playback system

### Usage:

#### Update the input parameters in the script:
```bash
# === Parameters ===
input_file = "lidar_20251114_152042_0.csv"         # Input CSV file
output_folder = "/home/farness/Bureau/new_new_dataset/ness/Lidar/frames"  # Output folder
```

## About the CSV format
This project assumes a straightforward CSV format for each LiDAR "point" with one point per row. A frame is a contiguous block of rows that together represent one sweep/scan. Two common storage patterns are supported:

### 1) Single-file sequential frames:
- File contains multiple frames separated by a blank line or with an explicit frame index column.
- Each row has per-point information.

### 2) One-file-per-frame:
- Each file contains points for one frame (common for easier indexing).

Default/expected columns (order matters by default; configurable):
- timestamp (optional): Unix epoch time in seconds or milliseconds (see options)
- x: X coordinate (meters)
- y: Y coordinate (meters)
- z: Z coordinate (meters)
- intensity (optional): Reflectivity or intensity value
- 
## Foxglove Studio Layout

A pre-configured Foxglove Studio layout is included in this repository to help visualize the LiDAR data. You can find the layout file at:

- **File location**: `foxglove/devided_layout.json`
- **Purpose**: Pre-configured visualization layout for Foxglove Studio
- **Usage**: Import this layout into Foxglove Studio to quickly set up LiDAR point cloud visualization

### Prerequisites
- ROS2 Humble 
- colcon build tools
- A C++17-capable compiler

## Code style
- Modern C++ (C++17)
- CMake for build configuration


## License & credits : Farness-AI
