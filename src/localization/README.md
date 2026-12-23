# localization

## Overview
State estimation for truckbot using two complementary approaches: an Extended Kalman Filter (EKF) for dead-reckoning odometry, and a particle filter for landmark-based SLAM using LiDAR cluster detections.

## Features
- EKF dead-reckoning fusing wheel-encoder linear velocity with IMU yaw rate, broadcasting `odom → base_link` TF and publishing `/ekf/odometry` with state covariance
- FastSLAM-style particle filter: builds and maintains a landmark map from LiDAR cluster detections while estimating robot pose
- Particle filter publishes all particle poses and the best-weight pose estimate for visualization in RViz
- Broadcasts a `map → odom` TF transform from the highest-weight particle

## Dependencies
- ROS2
- ament_cmake
- rclcpp
- nav_msgs
- geometry_msgs
- sensor_msgs
- visualization_msgs
- tf2_ros
- Eigen3
- fmt

## Building

```bash
cd ~/ros2_ws
colcon build --packages-select localization
```

## Usage

Run the EKF node:

```bash
. install/setup.bash
ros2 run localization ekf
```

Launch the particle filter with its config:

```bash
ros2 launch localization particle_filter.launch.py
```

Or launch the EKF and particle filter together:

```bash
ros2 launch localization localization.launch.py
```

## Nodes

### ekf
Dead-reckoning odometry filter. Integrates the wheel-encoder linear velocity from `/odom` with the IMU yaw rate (`w_t` from `/imu`) and broadcasts the `odom → base_link` TF transform.

- **Subscribed topics:**
  - `/odom` (`nav_msgs/msg/Odometry`): wheel encoder linear velocity from `control/encoder_driver`
  - `/imu` (`sensor_msgs/msg/Imu`): angular velocity (yaw rate) used as the filter's `w_t` input
- **Published topics:**
  - `/ekf/odometry` (`nav_msgs/msg/Odometry`): filtered pose and twist, including the 3×3 pose covariance mapped onto the 6×6 pose covariance for downstream consumers
  - `/health/heartbeat` (`truckbot_msgs/msg/Heartbeat`): node health status, published on a 1 Hz timer
- **TF broadcasts:**
  - `odom → base_link`: filtered pose from EKF state
- **Parameters:** (defaults below are the values in `config/ekf.yaml`, loaded by `launch/ekf.launch.py`)
  - `alpha_1` (double, default: `0.01`): process noise coefficient, v² term of the x-position noise
  - `alpha_2` (double, default: `0.01`): process noise coefficient, w² term of the x-position noise
  - `alpha_3` (double, default: `0.01`): process noise coefficient, v² term of the y-position noise
  - `alpha_4` (double, default: `0.01`): process noise coefficient, w² term of the y-position noise
- **Validity guards:** predict is skipped when `dt` is non-positive or exceeds `kMaxDt` (0.5 s, indicating a stale/duplicated message); the health heartbeat reports `FAILED` when the EKF state is non-finite.

### particle_filter
Landmark-based SLAM using a FastSLAM-style particle filter. Each particle maintains its own landmark map, updated from LiDAR cluster detections. Motion is driven by encoder odometry. The highest-weight particle's pose is published as the best estimate.

- **Subscribed topics:**
  - `/cluster_markers` (`visualization_msgs/msg/MarkerArray`): detected object clusters from `perception/feature_detection`
  - `/odom` (`geometry_msgs/msg/Twist`): wheel encoder velocity from `control/encoder_driver`
- **Published topics:**
  - `/heaviest_particle_pose` (`geometry_msgs/msg/PoseStamped`): pose of the highest-weight particle
  - `/all_particles_poses` (`geometry_msgs/msg/PoseArray`): poses of all particles (for RViz visualization)
  - `/heaviest_particle_landmarks` (`visualization_msgs/msg/MarkerArray`): landmark map of the highest-weight particle
- **TF broadcasts:**
  - `map → odom`: transform derived from the highest-weight particle's pose
- **Parameters:** (defaults below are the values in `config/particle_filter.yaml`)
  - `num_particles` (int, default: `50`): number of particles
  - `max_range` (double, default: `9.0`): maximum sensor range in meters — must cover most of a typical room
  - `max_angle` (double, default: `250.0`): maximum sensor field of view in degrees
  - `measurement_noise_range` (double, default: `0.1`): range measurement noise in meters
  - `measurement_noise_bearing` (double, default: `0.05`): bearing measurement noise in rad
  - `neff_threshold` (double, default: `0.5`): effective particle ratio threshold for resampling
  - `new_particle_threshold` (double, default: `0.01`): weight threshold below which new particles are added
  - `new_particle_increase` (int, default: `1`): number of new particles added per low-weight event
  - `association_gate_sigmas` (double, default: `3.0`): Mahalanobis data-association gate, in standard deviations (a detection beyond this gate starts a new landmark instead of updating an existing one)
  - `new_feature_weight` (double, default: `0.01`): likelihood assigned to a newly initialized landmark
  - `purge_range` (double, default: `4.5`): landmarks beyond this range (meters) from the particle are pruned from its map
  - `linear_velocity_alpha_1/2` (double): motion noise parameters for linear velocity
  - `angular_velocity_alpha_1/2` (double): motion noise parameters for angular velocity

## Testing

Unit tests are built when `BUILD_TESTING` is enabled (the colcon default):

```bash
colcon test --packages-select localization
colcon test-result --verbose
```

- `test_persistent_kd_tree`: validates the KD-tree used for landmark data association
- `test_particle_filter_simulator`: drives the particle filter through a simulated trajectory as a regression check

## Source Structure
- `include/EKF.h`: EKF class definition
- `src/EKF.cpp`: EKF implementation
- `src/EKFMiddleware.cpp`: ROS2 node for EKF
- `include/ParticleFilter.h`: particle filter class definition
- `include/Particle.h`: particle type (pose + landmark map + weight)
- `include/Landmark.h`: landmark type
- `include/LocalizationHelpers.h`: shared math utilities
- `include/PersistentKDTree.h`: KD-tree for efficient landmark association
- `src/ParticleFilter.cpp`: particle filter implementation
- `src/ParticleFilterMiddleware.cpp`: ROS2 node for particle filter
- `config/ekf.yaml`: EKF process-noise parameters
- `config/particle_filter.yaml`: particle filter parameters
- `launch/ekf.launch.py`: EKF-only launch file
- `launch/particle_filter.launch.py`: particle-filter-only launch file
- `launch/localization.launch.py`: launches the EKF and particle filter together
- `test/test_persistent_kd_tree.cpp`: gtest unit tests for the KD-tree landmark index
- `test/test_particle_filter_simulator.cpp`: offline simulator / regression test for the particle filter

## Maintainer
- emoryducote@gmail.com

## License
MIT
