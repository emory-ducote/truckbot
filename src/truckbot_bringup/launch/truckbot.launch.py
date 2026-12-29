import math
import os
import subprocess
import sys
from datetime import datetime

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    ExecuteProcess,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit, OnProcessStart
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_bag_report(bag_dir, report_script):
    """Render the Plotly report for a finished bag, detached from launch.

    Launch refuses to start new ExecuteProcess actions once it is shutting
    down (Ctrl+C), so the report is spawned directly in its own session; it
    keeps running after launch exits and isn't caught by launch's SIGINT.
    """

    def _spawn(context):
        if not report_script or not os.path.isdir(bag_dir):
            return
        name = os.path.basename(bag_dir)
        # Intentionally not a context manager: the detached child inherits
        # this handle and keeps writing to it after launch exits.
        log = open(os.path.join(bag_dir, name + "_report.log"), "w")  # noqa: SIM115
        subprocess.Popen(
            [
                sys.executable,
                report_script,
                bag_dir,
                "--no-show",
                "-o",
                os.path.join(bag_dir, name + "_report.html"),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        print(
            f"[bag report] generating {name}_report.html in {bag_dir} " f"(log: {name}_report.log)"
        )

    return OpaqueFunction(function=_spawn)


def generate_launch_description():
    control_dir = get_package_share_directory("control")
    localization_dir = get_package_share_directory("localization")
    navigation_dir = get_package_share_directory("navigation")
    perception_dir = get_package_share_directory("perception")
    imu_dir = get_package_share_directory("icm20948_driver")
    health_dir = get_package_share_directory("health")
    dashboard_dir = get_package_share_directory("dashboard")
    missions_dir = get_package_share_directory("missions")
    rplidar_dir = get_package_share_directory("rplidar_ros")
    bringup_dir = get_package_share_directory("truckbot_bringup")

    with open(os.path.join(bringup_dir, "config", "recorder.yaml")) as f:
        recorder_cfg = yaml.safe_load(f)["recorder"]
    record_dir = os.path.expanduser(recorder_cfg["record_dir"])
    report_script = os.path.expanduser(recorder_cfg.get("report_script") or "")
    bag_dir = os.path.join(record_dir, "truckbot_" + datetime.now().strftime("%Y%m%d_%H%M%S"))

    bag_record = ExecuteProcess(cmd=["ros2", "bag", "record", "-a", "-o", bag_dir], output="screen")

    # Started before everything else so it is listening when the other nodes come up
    health_monitor = Node(
        package="health",
        executable="health_monitor",
        name="health_monitor",
        parameters=[os.path.join(health_dir, "config", "health_monitor.yaml")],
    )

    subsystems = [
        # --- Static transforms (robot geometry) ---
        Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            name="base_link_to_laser",
            arguments=["0.055", "0", "0.13", str(-math.pi / 2), "0", "0", "base_link", "laser"],
        ),
        # --- Subsystems ---
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(control_dir, "launch", "control.launch.py"))
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(localization_dir, "launch", "localization.launch.py")
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(navigation_dir, "launch", "navigation.launch.py")
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(perception_dir, "launch", "corner_detector.launch.py")
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(imu_dir, "launch", "imu.launch.py"))
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(rplidar_dir, "launch", "rplidar_a1_launch.py")
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(localization_dir, "launch", "occupancy_grid.launch.py")
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(dashboard_dir, "launch", "dashboard.launch.py")
            )
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(missions_dir, "launch", "mission_runner.launch.py")
            )
        ),
    ]

    return LaunchDescription(
        [
            # --- Health monitor and data recording first ---
            health_monitor,
            bag_record,
            RegisterEventHandler(
                OnProcessStart(
                    target_action=health_monitor,
                    on_start=subsystems,
                )
            ),
            RegisterEventHandler(
                OnProcessExit(
                    target_action=bag_record,
                    on_exit=[generate_bag_report(bag_dir, report_script)],
                )
            ),
        ]
    )
