# truckbot

An autonomous indoor ground vehicle that delivers drinks within an apartment. The robot navigates to users on command, uses a LiDAR for obstacle awareness, and raises a scissor lift to serve drinks at table height.

## Packages

| Package | Description |
|---|---|
| [`truckbot_bringup`](src/truckbot_bringup/) | Top-level launch file and static TF geometry |
| [`control`](src/control/) | Motor control and joystick teleoperation via GPIO |
| [`localization`](src/localization/) | EKF dead-reckoning odometry and a FastSLAM-style particle filter for landmark-based SLAM |
| [`navigation`](src/navigation/) | Path serving, spline generation, and pure pursuit path following |
| [`perception`](src/perception/) | Shi-Tomasi corner detection on LiDAR scans for landmark features |
| [`icm20948_driver`](src/icm20948_driver/) | ROS2 driver for the ICM-20948 IMU (accel/gyro/mag) |
| [`rplidar_ros`](src/rplidar_ros/) | Third-party ROS2 driver for RPLidar |

## Building

```bash
cd ~/ros2_ws
colcon build
```

To build a single package:

```bash
colcon build --packages-select <package_name>
```

## Formatting & Linting

One style for the whole repo (4 spaces, 100 columns, LF):

| Language | Formatter | Linter | Config |
|---|---|---|---|
| C++ | `clang-format` 23.1.8 | `cppcheck` | `.clang-format` |
| Python | `black` | `ruff` (`E,F,I,W,UP,B,SIM`) | `pyproject.toml` |

Install the Python tools without sudo via `uv`, and `cppcheck` via your
package manager (`sudo apt install cppcheck`):

```bash
uv tool install --force black ruff clang-format pre-commit
pre-commit install
```

Format everything (first-party code only; the third-party
`src/rplidar_ros/` submodule is excluded):

```bash
./scripts/format.sh
```

Verify — this is what pre-commit runs on commit:

```bash
./scripts/check_format.sh
```

## CI

[GitHub Actions](.github/workflows/ci.yml) runs on every push to `main`
and every pull request:

- **Format & lint** — `./scripts/check_format.sh` (black, ruff, clang-format, cppcheck)
- **Build & test** — `colcon build` + `colcon test` on ROS 2 Jazzy / Ubuntu 24.04,
  on both `amd64` and `arm64` runners (the ARM job also builds the
  `lgpio`-backed motor/encoder/IMU executables), with test results uploaded
  as an artifact on failure.

## Visualization & Tooling

The [`viz/`](viz/) directory holds offline visualization helpers:

- [`viz/truckbot.rviz`](viz/truckbot.rviz): RViz config for the full robot stack (TF tree, LiDAR, clusters, particles, landmarks)
- [`viz/plot_bag.py`](viz/plot_bag.py): generates a self-contained HTML report (trajectory, pose, velocities, IMU, encoders, LiDAR, and an animated landmark map) from a recorded rosbag2 `.mcap`. Runs without a ROS environment:

  ```bash
  python3 viz/plot_bag.py <bag_dir_or_mcap> -o report.html
  ```

  Requires Python packages `plotly`, `numpy`, and the mcap reader:

  ```bash
  pip install mcap mcap-ros2-support plotly numpy
  ```

## Requirements

- ROS2 Humble
- Eigen3
- lgpio
- OpenCV (perception corner detector)
- fmt

## License

MIT
