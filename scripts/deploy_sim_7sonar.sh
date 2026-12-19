#!/usr/bin/env bash
# zellij session for the 7-sonar sim with the planar EKF and the zig-zag run.
# Types (without pressing Enter):
#   sim      the Gazebo pool sim: 7-sonar robot (6 m sonars) at the zig-zag start
#   kf       the planar EKF, starting at the same pose; set use_no_sideslip:=true
#            when the driver runs with yaw:=true (false suits yaw:=false, which strafes)
#   debug 1  the zig-zag driver; its legs, speed and disturbances are set in
#            src/uwr_gazebo/config/gazebo_7sonar.yaml (zigzag_driver:); it holds
#            its heading, set yaw:=true to turn at each vertex instead
#   debug 2  pixi run reset-run: robot back to its spawn pose and EKF reset, for a
#            new run without restarting anything (then rerun the driver)
# Both ground truths are published and recorded: /pose_gt_sonar (the reference sonars)
# and /pose_gt_sim (Gazebo). The analysis scores against truth_topic in the EKF yaml;
# use /pose_gt_sim with yaw:=true, where the sonar ground truth has too many gaps.
# Start sim, then kf, then the driver.
# Run from a normal terminal (not pixi):
#   scripts/deploy_sim_7sonar.sh [session-name]   (default: uwr-sim-7sonar)
# Ctrl+q inside the session stops everything cleanly.
SESSION="${1:-uwr-sim-7sonar}"
declare -A PREFILL=(
    [sim]="ros2 launch uwr_gazebo sim.launch.py config:=gazebo_7sonar"
    [kf]="ros2 launch kalman_filter ekf_planar_sim.launch.py use_no_sideslip:=false"
    ["debug 1"]="ros2 run uwr_gazebo zigzag_driver --ros-args -p use_sim_time:=true -p yaw:=false"
    ["debug 2"]="pixi run reset-run"
)
source "$(dirname "${BASH_SOURCE[0]}")/sim_session.sh"
