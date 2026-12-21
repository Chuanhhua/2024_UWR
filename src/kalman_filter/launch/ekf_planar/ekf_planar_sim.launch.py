"""Planar EKF on the Gazebo sim (7-sonar robot), with uwr_gazebo sim.launch.py config:=gazebo_7sonar:

  ros2 launch kalman_filter ekf_planar_sim.launch.py
  ros2 launch kalman_filter ekf_planar_sim.launch.py use_no_sideslip:=true    # for a robot that only moves forward (zigzag_driver yaw:=true)
  ros2 launch kalman_filter ekf_planar_sim.launch.py use_sonar:=false         # IMU dead reckoning, a baseline

use_no_sideslip (default false): assume the robot does not move sideways.
use_sonar (default true): false ignores the horizontal sonars, so the filter only integrates the IMU.
gate_reset_count (default: the EKF yaml's): rejections in a row before recovery; 0 turns recovery off.
bag_dir (default kf_runs): folder the bag is recorded into.
reference (default true): false does not start pool_reference, for replaying a bag that has
  /pose_gt_sonar already (scripts/replay_ekf.py)
Ground truth: both are recorded, and the analysis scores against the one named by
truth_topic in the EKF yaml (default /pose_gt_sonar, as in the real pool):
  /pose_gt_sonar  the sonar ground truth: pool_reference, from the three extra Ping1Ds
                  and the reference IMU (an MTi, /imu_ref/data), independent of the EKF. It needs the heading within the reference
                  sonars' half beam width (12.5 deg) of 0 / 90 / 180 / 270, so use /pose_gt_sim for zigzag_driver yaw:=true.
  /pose_gt_sim    Gazebo's true pose (from uwr_gazebo sim.launch.py)

Every launch is recorded: bag_recorder records the EKF output
(pose in the map and odom frames), both ground truths,
IMU, sonars, TF, clock and /run_in_progress from launch into kf_runs/ekf_sim_<date>/. Ctrl+C
closes the bag, so each launch is one bag (runs restarted with reset-run share it).

Settings come from two files:
  kalman_filter/config/ekf_planar/ekf_sim_7sonar.yaml   the EKF: sonar topics and layout, sonar model
  uwr_gazebo/config/gazebo_7sonar.yaml                  the sim: start pose (spawn) and sonar_max_range,
                                                        so they are set in one place for both
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params_file = os.path.join(
        get_package_share_directory("kalman_filter"),
        "config",
        "ekf_planar",
        "ekf_sim_7sonar.yaml",
    )
    with open(
        os.path.join(
            get_package_share_directory("uwr_gazebo"), "config", "gazebo_7sonar.yaml"
        )
    ) as f:
        sim = yaml.safe_load(f)
    with open(params_file) as f:
        reset_count = yaml.safe_load(f)["/**"]["ros__parameters"]["gate_reset_count"]

    corner = float(sim["sonar_corner_angle"])
    # start pose, sonar range, beam width and the corner sonars' direction from the sim config (spawn is in the pool frame)
    from_sim = {
        "init_x": float(sim["spawn"]["x"]),
        "init_y": float(sim["spawn"]["y"]),
        "init_psi": float(sim["spawn"]["yaw"]),
        "max_range": float(sim["sonar_max_range"]),
        "beam_half_angle": float(sim["sonar_half_angle"]),
        # front, back, front left, front right, back left, back right (the order of range_topics)
        "sonar_alpha": [0.0, math.pi, corner, -corner, math.pi - corner, corner - math.pi],
        "use_sim_time": True,
    }
    use_no_sideslip = ParameterValue(LaunchConfiguration("use_no_sideslip"), value_type=bool)

    ekf_planar_node = Node(
        package="kalman_filter",
        executable="ekf_planar_node",
        name="ekf_planar",
        output="screen",
        parameters=[params_file, from_sim, {
            "use_no_sideslip": use_no_sideslip,
            "use_sonar": ParameterValue(LaunchConfiguration("use_sonar"), value_type=bool),
            "gate_reset_count": ParameterValue(LaunchConfiguration("gate_reset_count"), value_type=int)}],
    )
    # the sonar ground truth (/pose_gt_sonar), from the three extra Ping1Ds, independent of the EKF
    reference = Node(
        package="kalman_filter",
        executable="pool_reference",
        output="screen",
        parameters=[{"init_psi": from_sim["init_psi"], "use_sim_time": True,
                     "ref_beam_half_angle": float(sim["ref_sonar_half_angle"])}],
        condition=IfCondition(LaunchConfiguration("reference")),
    )
    recorder = Node(
        package="kalman_filter",
        executable="bag_recorder",
        name="bag_recorder",
        output="screen",
        parameters=[
            {
                "prefix": "ekf_sim",
                "out_dir": LaunchConfiguration("bag_dir"),
                "topics": [
                    "/ekf_planar/map_pose",
                    "/ekf_planar/odom",
                    "/ekf_planar/sonar_diagnostics",
                    "/ekf_planar/depth_diagnostics",
                    "/pose_gt_sonar",
                    "/pose_gt_sim",
                    "/imu/data",
                    "/imu_ref/data",
                    "/tf",
                    "/tf_static",
                    "/run_in_progress",
                    "/clock",
                ],
                "regex": "/sonar/.*",
                "use_sim_time": True,
            }
        ],
    )
    argument = DeclareLaunchArgument(
        "use_no_sideslip", default_value="false",
        description="true: apply the no-sideslip update; false: skip it, for a robot that strafes")
    sonar_argument = DeclareLaunchArgument(
        "use_sonar", default_value="true",
        description="false: ignore the horizontal sonars (IMU dead reckoning, a baseline)")
    reset_argument = DeclareLaunchArgument(
        "gate_reset_count", default_value=str(reset_count),
        description="rejected sonar readings in a row before the EKF recovers; 0: never")
    bag_argument = DeclareLaunchArgument(
        "bag_dir", default_value=os.path.join(os.environ.get("PIXI_PROJECT_ROOT", os.getcwd()), "kf_runs"),
        description="folder the bag is recorded into")
    reference_argument = DeclareLaunchArgument(
        "reference", default_value="true",
        description="false: do not start pool_reference (replaying a bag that has /pose_gt_sonar)")
    return LaunchDescription([argument, sonar_argument, reset_argument, bag_argument, reference_argument,
                              ekf_planar_node, reference, recorder])
