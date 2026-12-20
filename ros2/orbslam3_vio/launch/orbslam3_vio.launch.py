#!/usr/bin/python3
# -- coding: utf-8 --**
"""Run ORB-SLAM3 (mono-inertial / VIO) on a FAST-LIVO2-Dataset rosbag2 sequence.

Examples
--------
# node only, play a bag yourself
ros2 launch orbslam3_vio orbslam3_vio.launch.py use_rviz:=True
ros2 bag play /home/ps/SLAM/FAST-LIVO2-dataset/CBD_Building_01

# node + playback in one command
ros2 launch orbslam3_vio orbslam3_vio.launch.py \
    bag_path:=/home/ps/SLAM/FAST-LIVO2-dataset/CBD_Building_01 use_rviz:=True
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    ExecuteProcess,
    RegisterEventHandler,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("orbslam3_vio")
    default_settings = os.path.join(pkg_share, "config", "CBD_Building_01_mono_inertial.yaml")
    rviz_cfg = os.path.join(pkg_share, "config", "orbslam3_vio.rviz")
    qos_override = os.path.join(pkg_share, "config", "rosbag_qos_override.yaml")

    settings_file = LaunchConfiguration("settings_file")
    image_topic = LaunchConfiguration("image_topic")
    imu_topic = LaunchConfiguration("imu_topic")
    image_scale = LaunchConfiguration("image_scale")
    img_time_offset = LaunchConfiguration("img_time_offset")
    sensor_mode = LaunchConfiguration("sensor_mode")
    use_viewer = LaunchConfiguration("use_viewer")
    use_rviz = LaunchConfiguration("use_rviz")
    use_imu_preinit = LaunchConfiguration("use_imu_preinit")
    lidar_only = LaunchConfiguration("lidar_only")
    bag_path = LaunchConfiguration("bag_path")
    bag_rate = LaunchConfiguration("bag_rate")
    output_dir = LaunchConfiguration("output_dir")
    use_lidar_overlay = LaunchConfiguration("use_lidar_overlay")
    lidar_topic = LaunchConfiguration("lidar_topic")
    lidar_sweep_span = LaunchConfiguration("lidar_sweep_span")
    lidar_stamp_is_end = LaunchConfiguration("lidar_stamp_is_end")
    use_lidar_deskew = LaunchConfiguration("use_lidar_deskew")
    deskew_init_time = LaunchConfiguration("deskew_init_time")
    deskew_vel_gain = LaunchConfiguration("deskew_vel_gain")
    deskew_invert = LaunchConfiguration("deskew_invert")
    deskew_stats = LaunchConfiguration("deskew_stats")
    lidar_max_depth = LaunchConfiguration("lidar_max_depth")
    lidar_point_radius = LaunchConfiguration("lidar_point_radius")
    save_overlay_every = LaunchConfiguration("save_overlay_every")

    declare_settings = DeclareLaunchArgument(
        "settings_file", default_value=default_settings,
        description="ORB-SLAM3 camera/IMU configuration yaml")
    declare_image = DeclareLaunchArgument(
        "image_topic", default_value="/left_camera/image")
    declare_imu = DeclareLaunchArgument("imu_topic", default_value="/livox/imu")
    declare_scale = DeclareLaunchArgument(
        "image_scale", default_value="0.5",
        description="resize factor applied to the incoming images")
    declare_sensor_mode = DeclareLaunchArgument(
        "sensor_mode", default_value="imu_monocular",
        description="imu_monocular (VIO) or monocular (ignore the IMU)")
    declare_img_offset = DeclareLaunchArgument(
        "img_time_offset", default_value="0.1",
        description="added to the camera stamp to align it with the IMU (dataset value)")
    declare_viewer = DeclareLaunchArgument(
        "use_viewer", default_value="True",
        description="open the ORB-SLAM3 Pangolin viewer (needs OpenGL)")
    declare_rviz = DeclareLaunchArgument(
        "use_rviz", default_value="False", description="open rviz2 to follow the map")
    declare_lidar_only = DeclareLaunchArgument(
        "lidar_only", default_value="False",
        description="DIAGNOSTIC: skip ORB-SLAM3 entirely and estimate the pose from "
                    "LiDAR scan-to-map ICP only (minimal LIO)")
    declare_bag = DeclareLaunchArgument(
        "bag_path", default_value="", description="rosbag2 directory to play")
    declare_rate = DeclareLaunchArgument("bag_rate", default_value="1.0")
    declare_lidar_overlay = DeclareLaunchArgument(
        "use_lidar_overlay", default_value="True",
        description="project the LiDAR scan into the image (/orbslam3/image_overlay)")
    declare_lidar_topic = DeclareLaunchArgument(
        "lidar_topic", default_value="/livox/lidar")
    declare_lidar_span = DeclareLaunchArgument(
        "lidar_sweep_span", default_value="0.1",
        description="duration of one LiDAR sweep [s] (point offset_time span)")
    declare_lidar_stamp_end = DeclareLaunchArgument(
        "lidar_stamp_is_end", default_value="True",
        description="True if header.stamp is the END of the sweep (this dataset)")
    declare_deskew = DeclareLaunchArgument(
        "use_lidar_deskew", default_value="True",
        description="motion-compensate (deskew) every LiDAR sweep with the IMU")
    declare_deskew_invert = DeclareLaunchArgument(
        "deskew_invert", default_value="False",
        description="control experiment: invert the per-point time (should be worse)")
    declare_deskew_stats = DeclareLaunchArgument(
        "deskew_stats", default_value="False",
        description="A/B score raw vs deskewed projection (debug, slower)")
    declare_deskew_init = DeclareLaunchArgument(
        "deskew_init_time", default_value="0.5",
        description="seconds of (assumed static) IMU used to init gravity/gyro bias")
    declare_deskew_vel_gain = DeclareLaunchArgument(
        "deskew_vel_gain", default_value="1.0",
        description="gain of the pose-derived deskew velocity: 1.0 = replace by the "
                    "windowed finite difference (measured best for the fused path), "
                    "0.1 = nudge towards it (worse: ~1 s lag under-compensates), "
                    "0.0 = pure IMU velocity")
    declare_lidar_max_depth = DeclareLaunchArgument(
        "lidar_max_depth", default_value="20.0",
        description="max depth drawn / colour-saturation distance [m]")
    declare_lidar_point_radius = DeclareLaunchArgument(
        "lidar_point_radius", default_value="1",
        description="drawn point half-size in pixels")
    declare_save_overlay = DeclareLaunchArgument(
        "save_overlay_every", default_value="0",
        description="write every Nth overlay to <output_dir>/overlay_XXXX.png (0 = off)")
    declare_output = DeclareLaunchArgument(
        "output_dir", default_value="/home/ps/SLAM/orb_deps/results",
        description="where the trajectories are written (use an absolute path: "
                    "rviz_gl_env.sh may override $HOME)")
    declare_preinit = DeclareLaunchArgument(
        "use_imu_preinit", default_value="True",
        description="measure gravity / gyro bias on a stationary window before VIO init")

    declare_delay = DeclareLaunchArgument(
        "shutdown_delay", default_value="25.0",
        description="seconds to wait after the bag ends before shutting down")

    node = Node(
        package="orbslam3_vio",
        executable="orbslam3_vio_node",
        name="orbslam3_vio",
        output="screen",
        parameters=[{
            "settings_file": settings_file,
            "image_topic": image_topic,
            "imu_topic": imu_topic,
            "image_scale": image_scale,
            "img_time_offset": img_time_offset,
            "sensor_mode": sensor_mode,
            "use_imu_preinit": use_imu_preinit,
            "lidar_only": lidar_only,
            "use_viewer": use_viewer,
            "save_trajectory": True,
            "output_dir": output_dir,
            "use_lidar_overlay": use_lidar_overlay,
            "lidar_topic": lidar_topic,
            "lidar_sweep_span": lidar_sweep_span,
            "lidar_stamp_is_end": lidar_stamp_is_end,
            "use_lidar_deskew": use_lidar_deskew,
            "deskew_init_time": deskew_init_time,
            "deskew_vel_gain": deskew_vel_gain,
            "deskew_invert": deskew_invert,
            "deskew_stats": deskew_stats,
            "lidar_max_depth": lidar_max_depth,
            "lidar_point_radius": lidar_point_radius,
            "save_overlay_every": save_overlay_every,
        }],
    )

    play_bag = ExecuteProcess(
        condition=IfCondition(PythonExpression(["'", bag_path, "' != ''"])),
        cmd=["ros2", "bag", "play", bag_path, "--rate", bag_rate,
             "--qos-profile-overrides", qos_override],
        output="screen",
    )

    rviz = Node(
        condition=IfCondition(use_rviz),
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", rviz_cfg],
        output="screen",
    )

    shutdown_when_bag_ends = RegisterEventHandler(
        OnProcessExit(
            target_action=play_bag,
            on_exit=[TimerAction(period=LaunchConfiguration("shutdown_delay"),
                                 actions=[EmitEvent(event=Shutdown(reason="bag finished"))])],
        )
    )

    return LaunchDescription([
        declare_settings, declare_image, declare_imu, declare_scale, declare_sensor_mode, declare_img_offset,
        declare_viewer, declare_rviz, declare_lidar_overlay, declare_lidar_topic,
        declare_lidar_span, declare_lidar_stamp_end, declare_deskew, declare_deskew_invert, declare_deskew_stats, declare_deskew_init,
        declare_deskew_vel_gain,
        declare_lidar_max_depth, declare_lidar_point_radius, declare_save_overlay,
        declare_bag, declare_rate, declare_output, declare_delay, declare_preinit,
        declare_lidar_only,
        node,
        TimerAction(period=3.0, actions=[play_bag]),
        rviz,
        shutdown_when_bag_ends,
    ])
