# perception

## Overview
LiDAR-based perception for truckbot. Provides a single node, `corner_detector`, which extracts stable landmark features from RPLidar scans for the localization particle filter.

## Features
- Shi-Tomasi / Harris corner detection on a rasterized occupancy image to extract stable landmark features
- Publishes detected features as `visualization_msgs/MarkerArray` for RViz visualization

## Dependencies
- ROS2
- ament_cmake
- rclcpp
- sensor_msgs
- visualization_msgs
- OpenCV (`libopencv-dev`, used by the corner detector)

## Building

```bash
cd ~/ros2_ws
colcon build --packages-select perception
```

## Usage

```bash
. install/setup.bash
ros2 run perception corner_detector
```

Or launch it with its config:

```bash
ros2 launch perception corner_detector.launch.py
```

## Nodes

### corner_detector
Rasterizes the LiDAR scan into an occupancy image, runs OpenCV's `goodFeaturesToTrack` (Shi-Tomasi by default, optionally Harris), and maps the detected corners back into the laser frame. Publishes each corner as a marker — these serve as stable landmark features for the localization particle filter.

- **Subscribed topics:**
  - `/scan` (`sensor_msgs/msg/LaserScan`): raw LiDAR scan from `rplidar_ros`
- **Published topics:**
  - `/cluster_markers` (`visualization_msgs/msg/MarkerArray`): one marker per detected corner (in the `laser` frame)
- **Parameters:**
  - `map_resolution` (double, default: `0.05`): occupancy image resolution in meters/pixel
  - `map_range` (double, default: `6.0`): half-extent of the occupancy image in meters
  - `max_corners` (int, default: `100`): maximum number of corners to detect
  - `quality_level` (double, default: `0.15`): minimum accepted corner quality (fraction of best corner)
  - `min_distance` (double, default: `0.3`): minimum pixel distance between detected corners
  - `block_size` (int, default: `3`): neighborhood size for corner computation
  - `use_harris_detector` (bool, default: `false`): use Harris instead of Shi-Tomasi
  - `harris_k` (double, default: `0.04`): Harris detector free parameter
  - `wall_thickness` (int, default: `2`): dilation thickness applied to rasterized scan returns
  - `min_corner_distance` (double, default: `0.5`): drop corners closer than this (meters) to the laser origin

## Source Structure
- `include/CornerDetector.h`: Shi-Tomasi / Harris corner detector wrapper
- `src/CornerDetector.cpp`: corner detection implementation
- `src/CornerDetectorMiddleware.cpp`: ROS2 node for corner detector
- `config/corner_detector.yaml`: default parameters for corner detector node
- `launch/corner_detector.launch.py`: launch file for corner detector node

## Maintainer
- emoryducote@gmail.com

## License
MIT
