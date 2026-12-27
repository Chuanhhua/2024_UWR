"""Planar EKF on the Gazebo sim, with uwr_gazebo sim.launch.py config:=gazebo_<robot>:

  ros2 launch kalman_filter ekf_planar_sim.launch.py                          # 5-sonar robot (sim config:=gazebo_5sonar)
  ros2 launch kalman_filter ekf_planar_sim.launch.py robot:=7sonar            # 7-sonar robot (sim config:=gazebo_7sonar)
  ros2 launch kalman_filter ekf_planar_sim.launch.py use_no_sideslip:=true    # for a robot that only moves forward (zigzag_driver yaw:=true)
  ros2 launch kalman_filter ekf_planar_sim.launch.py use_sonar:=false         # IMU only, a baseline

robot (default 5sonar): which robot, 5sonar or 7sonar; picks the two settings files below.
use_no_sideslip (default false): assume the robot does not move sideways.
use_sonar (default true): false ignores the horizontal sonars, so the filter only integrates the IMU.
gate_reset_count (default: the EKF yaml's): rejections in a row before recovery; 0 turns recovery off.
sonar_heading (default: the EKF yaml's): false, the sonar updates leave heading and gyro bias alone.
bag_dir (default kf_runs): folder the bag is recorded into.
reference (default true): false does not start pool_reference, for replaying a bag that has
  /pose_gt_sonar already (scripts/replay_ekf.py)
Ground truth: both are recorded, and the analysis scores against the one named by
truth_topic in the EKF yaml (default /pose_gt_sonar, as in the real pool):
  /pose_gt_sonar  the sonar ground truth: pool_reference, from the three extra Ping1Ds and a heading.
                  7sonar: back and left Ping1Ds, heading from the reference IMU (an MTi, /imu_ref/data),
                  independent of the EKF. 5sonar: back and left Ping1Ds too, heading from the EKF's own
                  BNO086 (/imu/data), so score only position against it, heading against /pose_gt_sim
                  (set by the pool_reference section of ekf_sim_5sonar.yaml). It needs the heading within the reference
                  sonars' half beam width (12.5 deg) of 0 / 90 / 180 / 270, so use /pose_gt_sim for zigzag_driver yaw:=true.
  /pose_gt_sim    Gazebo's true pose (from uwr_gazebo sim.launch.py)

Every launch is recorded: bag_recorder records the EKF output
(pose in the map and odom frames), both ground truths,
IMU, sonars, TF, clock and /run_in_progress from launch into kf_runs/ekf_sim_<date>/. Ctrl+C
closes the bag, so each launch is one bag (runs restarted with reset-run share it).

Settings come from two files:
  kalman_filter/config/ekf_planar/ekf_sim_<robot>.yaml  the EKF: sonar topics and layout, sonar model;
                                                        an optional pool_reference: section sets pool_reference
  uwr_gazebo/config/gazebo_<robot>.yaml                 the sim: start pose (spawn), sonar_max_range and
                                                        sonar_half_angle (and the 7-sonar robot's
                                                        sonar_corner_angle), so they are set in one place for both
"""

import math
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


ROBOTS = ("5sonar", "7sonar")


def make_nodes(context):
    # The robot decides which files to read, so they are read here in Python.
    robot = LaunchConfiguration("robot").perform(context)
    if robot not in ROBOTS:
        raise ValueError(f"robot:={robot}: use one of {', '.join(ROBOTS)}")
    params_file = os.path.join(
        get_package_share_directory("kalman_filter"),
        "config",
        "ekf_planar",
        f"ekf_sim_{robot}.yaml",
    )
    with open(
        os.path.join(
            get_package_share_directory("uwr_gazebo"), "config", f"gazebo_{robot}.yaml"
        )
    ) as f:
        sim = yaml.safe_load(f)
    with open(params_file) as f:
        ekf_yaml = yaml.safe_load(f)

    # start pose, sonar range and beam width from the sim config (spawn is in the pool frame)
    from_sim = {
        "init_x": float(sim["spawn"]["x"]),
        "init_y": float(sim["spawn"]["y"]),
        "init_psi": float(sim["spawn"]["yaw"]),
        "max_range": float(sim["sonar_max_range"]),
        "beam_half_angle": float(sim["sonar_half_angle"]),
        "use_sim_time": True,
    }
    if "sonar_corner_angle" in sim:
        # 7-sonar robot: the corner sonars' direction too. Front, back, front left, front right,
        # back left, back right (the order of range_topics). Other robots set sonar_alpha in their EKF yaml.
        corner = float(sim["sonar_corner_angle"])
        from_sim["sonar_alpha"] = [0.0, math.pi, corner, -corner, math.pi - corner, corner - math.pi]
    use_no_sideslip = ParameterValue(LaunchConfiguration("use_no_sideslip"), value_type=bool)
    overrides = {
        "use_no_sideslip": use_no_sideslip,
        "use_sonar": ParameterValue(LaunchConfiguration("use_sonar"), value_type=bool)}
    reset_count = LaunchConfiguration("gate_reset_count").perform(context)
    if reset_count:                      # empty: keep the EKF yaml's
        overrides["gate_reset_count"] = int(reset_count)
    sonar_heading = LaunchConfiguration("sonar_heading").perform(context)
    if sonar_heading:                    # empty: keep the EKF yaml's
        overrides["sonar_heading"] = sonar_heading.lower() == "true"

    ekf_planar_node = Node(
        package="kalman_filter",
        executable="ekf_planar_node",
        name="ekf_planar",
        output="screen",
        parameters=[params_file, from_sim, overrides],
    )
    # the sonar ground truth (/pose_gt_sonar), from the three extra Ping1Ds; its sonars and heading
    # source from the EKF yaml's pool_reference: section, if it has one, else the node's defaults
    reference_params = (ekf_yaml.get("pool_reference") or {}).get("ros__parameters", {})
    reference = Node(
        package="kalman_filter",
        executable="pool_reference",
        output="screen",
        parameters=[{**reference_params,
                     "init_psi": from_sim["init_psi"], "use_sim_time": True,
                     "ref_beam_half_angle": float(sim["ref_sonar_half_angle"])}],
        condition=IfCondition(LaunchConfiguration("reference")),
    )
    return [ekf_planar_node, reference]


def generate_launch_description():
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
        description="false: ignore the horizontal sonars (IMU only, a baseline)")
    reset_argument = DeclareLaunchArgument(
        "gate_reset_count", default_value="",
        description="rejected sonar readings in a row before the EKF recovers; 0: never; empty: the EKF yaml's")
    heading_argument = DeclareLaunchArgument(
        "sonar_heading", default_value="",
        description="false: the sonar updates do not correct heading and gyro bias; empty: the EKF yaml's")
    robot_argument = DeclareLaunchArgument(
        "robot", default_value="5sonar",
        description="which robot: 5sonar or 7sonar (picks ekf_sim_<robot>.yaml and gazebo_<robot>.yaml)")
    bag_argument = DeclareLaunchArgument(
        "bag_dir", default_value=os.path.join(os.environ.get("PIXI_PROJECT_ROOT", os.getcwd()), "kf_runs"),
        description="folder the bag is recorded into")
    reference_argument = DeclareLaunchArgument(
        "reference", default_value="true",
        description="false: do not start pool_reference (replaying a bag that has /pose_gt_sonar)")
    return LaunchDescription([robot_argument, argument, sonar_argument, reset_argument, heading_argument, bag_argument,
                              reference_argument, OpaqueFunction(function=make_nodes), recorder])
