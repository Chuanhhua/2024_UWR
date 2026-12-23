#!/usr/bin/env bash
# zellij session for the 5-sonar sim with the planar EKF and the zig-zag run.
# Same as deploy_sim_7sonar.sh, with the 5-sonar robot (uwr_5sonar.urdf.xacro: one EKF
# sonar per side, reference Ping1Ds front and right). Types (without pressing Enter):
#   sim      the Gazebo pool sim: 5-sonar robot (8 m DYP-L08 sonars) at the zig-zag start
#   kf       the planar EKF, starting at the same pose; set use_no_sideslip:=true
#            when the driver runs with yaw:=true (false suits yaw:=false, which strafes)
#   debug 1  the zig-zag driver; its legs, speed and disturbances are set in
#            src/uwr_gazebo/config/gazebo_5sonar.yaml (zigzag_driver:); it holds
#            its heading, set yaw:=true to turn at each vertex instead
#   debug 2  pixi run reset-run: robot back to its spawn pose and EKF reset, for a
#            new run without restarting anything (then rerun the driver)
# Both ground truths are published and recorded: /pose_gt_sonar (the reference sonars,
# position only here: its heading is the EKF's own BNO086) and /pose_gt_sim (Gazebo,
# also for heading).
# Start sim, then kf, then the driver.
# Run from a normal terminal (not pixi):
#   scripts/deploy_sim_5sonar.sh [session-name]   (default: uwr-sim-5sonar)
# Ctrl+q inside the session stops everything cleanly.
SESSION="${1:-uwr-sim-5sonar}"
declare -A PREFILL=(
    [sim]="ros2 launch uwr_gazebo sim.launch.py config:=gazebo_5sonar"
    [kf]="ros2 launch kalman_filter ekf_planar_sim.launch.py robot:=5sonar use_no_sideslip:=false"
    ["debug 1"]="ros2 run uwr_gazebo zigzag_driver --ros-args -p use_sim_time:=true -p yaw:=false -p config:=gazebo_5sonar"
    ["debug 2"]="pixi run reset-run gazebo_5sonar"
)
source "$(dirname "${BASH_SOURCE[0]}")/sim_session.sh"
