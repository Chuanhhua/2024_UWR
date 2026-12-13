"""Planar EKF on the real 7-sonar robot. Everything (topics, sonar layout,
noise, start pose, TF) comes from kalman_filter/config/ekf_planar/ekf_real_7sonar.yaml:

  ros2 launch kalman_filter ekf_planar_real.launch.py

pool_reference also starts: with three extra Ping1Ds published as
/sonar/sonar_ref_back/range, /sonar/sonar_ref_left/range and (pointing down, for z)
/sonar/sonar_ref_down/range (sensor_msgs/Range),
it publishes the measured position on /pose_ref and, as the ground truth the
analysis reads, on /pose_topic_gt (ref_publish_gt:=false turns that one off).

Start the sonar and IMU drivers separately. The EKF
publishes /ekf_planar/map_pose (pool frame, "map"), /ekf_planar/odom (the "odom" frame: where
the EKF started), /ekf_planar/sonar_diagnostics and TF map -> odom -> base_link.

Every launch is recorded: bag_recorder records the EKF output,
IMU, sonars, TF and /run_in_progress from launch into kf_runs/ekf_real_<date>/. Ctrl+C
closes the bag, so each launch is one bag. Mark each run in it with
pixi run mark-run (Ctrl+C ends the run).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory("kalman_filter"),
        "config",
        "ekf_planar",
        "ekf_real_7sonar.yaml",
    )

    ekf_planar_node = Node(
        package="kalman_filter",
        executable="ekf_planar_node",
        name="ekf_planar",
        output="screen",
        parameters=[params_file, {"use_sim_time": False}],
    )

    # position from the three extra Ping1Ds; takes init_psi and the pool size and depth from the same file
    reference = Node(
        package="kalman_filter",
        executable="pool_reference",
        output="screen",
        parameters=[params_file, {
            "use_sim_time": False,
            "publish_gt": ParameterValue(LaunchConfiguration("ref_publish_gt"), value_type=bool)}],
    )

    recorder = Node(
        package="kalman_filter",
        executable="bag_recorder",
        name="bag_recorder",
        output="screen",
        parameters=[
            {
                "prefix": "ekf_real",
                "topics": [
                    "/ekf_planar/map_pose",
                    "/ekf_planar/odom",
                    "/pose_ref",
                    "/pose_topic_gt",
                    "/ekf_planar/sonar_diagnostics",
                    "/ekf_planar/depth_diagnostics",
                    "/imu/data",
                    "/tf",
                    "/tf_static",
                    "/run_in_progress",
                ],
                "regex": "/sonar/.*",
            }
        ],
    )

    argument = DeclareLaunchArgument(
        "ref_publish_gt", default_value="true",
        description="true: publish the sonar reference on /pose_topic_gt as ground truth")
    return LaunchDescription([argument, ekf_planar_node, reference, recorder])
