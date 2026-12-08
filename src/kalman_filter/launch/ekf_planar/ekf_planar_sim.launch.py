"""Planar EKF on the Gazebo sim (7-sonar robot), with uwr_gazebo sim.launch.py config:=gazebo_7sonar:

  ros2 launch kalman_filter ekf_planar_sim.launch.py
  ros2 launch kalman_filter ekf_planar_sim.launch.py use_sideslip:=true    # for a robot that only moves forward (zigzag_driver yaw:=true)

use_sideslip (default false): assume the robot does not move sideways.

Every launch is recorded: bag_recorder records the EKF output, ground truth,
IMU, sonars, the reference position (/pose_ref), TF and clock from launch into kf_runs/ekf_sim_<date>/. Ctrl+C
closes the bag, so each launch is one bag (runs restarted with reset-run share it).

Settings come from two files:
  kalman_filter/config/ekf_planar/ekf_sim_7sonar.yaml   the EKF: sonar topics and layout, sonar model
  uwr_gazebo/config/gazebo_7sonar.yaml                  the sim: start pose (spawn) and sonar_max_range,
                                                        so they are set in one place for both
"""

import os

import yaml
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
        "ekf_sim_7sonar.yaml",
    )
    with open(
        os.path.join(
            get_package_share_directory("uwr_gazebo"), "config", "gazebo_7sonar.yaml"
        )
    ) as f:
        sim = yaml.safe_load(f)

    # start pose and sonar range from the sim config (spawn is in the pool frame)
    from_sim = {
        "init_x": float(sim["spawn"]["x"]),
        "init_y": float(sim["spawn"]["y"]),
        "init_psi": float(sim["spawn"]["yaw"]),
        "max_range": float(sim["sonar_max_range"]),
        "use_sim_time": True,
    }
    use_sideslip = ParameterValue(LaunchConfiguration("use_sideslip"), value_type=bool)

    ekf_planar_node = Node(
        package="kalman_filter",
        executable="ekf_planar_node",
        name="ekf_planar",
        output="screen",
        parameters=[params_file, from_sim, {"use_sideslip": use_sideslip}],
    )
    # position from the two extra Ping1Ds, independent of the EKF
    reference = Node(
        package="kalman_filter",
        executable="pool_reference",
        output="screen",
        parameters=[{"init_psi": from_sim["init_psi"], "use_sim_time": True,
                     "ref_beam_half_angle": float(sim["ref_sonar_half_angle"])}],
    )
    recorder = Node(
        package="kalman_filter",
        executable="bag_recorder",
        name="bag_recorder",
        output="screen",
        parameters=[
            {
                "prefix": "ekf_sim",
                "topics": [
                    "/ekf_planar/odom",
                    "/ekf_planar/sonar_diagnostics",
                    "/pose_topic_gt",
                    "/pose_ref",
                    "/imu/data",
                    "/tf",
                    "/tf_static",
                    "/clock",
                ],
                "regex": "/sonar/.*",
                "use_sim_time": True,
            }
        ],
    )
    argument = DeclareLaunchArgument(
        "use_sideslip", default_value="false",
        description="true: apply the no-sideslip update; false: skip it, for a robot that strafes")
    return LaunchDescription([argument, ekf_planar_node, reference, recorder])
