"""Gazebo pool (15 x 25 m) with a UWR robot. Which robot, its sonar range and
converter, sensor noise, where it spawns and the ROS-Gazebo bridge topics come
from a config in uwr_gazebo/config/, picked by name (without .yaml):

  ros2 launch uwr_gazebo sim.launch.py config:=gazebo_7sonar   # 7-sonar robot, zig-zag start
  ros2 launch uwr_gazebo sim.launch.py config:=gazebo_3sonar   # 3-sonar robot, pool centre

  gui:=false   run Gazebo without its window (the sonars still work), for
               batch runs or a slow machine; Foxglove still shows everything
  seed:=N      one seed for this launch's randomness: the sonar dropouts and outliers
               (instead of the config's sonar_seed) and Gazebo's sensor noise (otherwise
               different every launch). The water disturbances are zigzag_driver's own seed

Default: gazebo_7sonar. Its planar EKF (fixed to gazebo_7sonar; it reads its start
pose and sonar range from the same config):
  ros2 launch kalman_filter ekf_planar_sim.launch.py

Starts: Gazebo with the pool, robot_state_publisher, the robot spawn, the
ROS-Gazebo bridge, the sonar converter and foxglove_bridge (ws://localhost:8765).
"""
import math
import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue



def make_sim(context):
    # The config decides which files and programs to start, so it is read here
    # in Python (a missing name fails with "No such file").
    gazebo_share = get_package_share_directory('uwr_gazebo')
    name = LaunchConfiguration('config').perform(context)
    with open(os.path.join(gazebo_share, 'config', name + '.yaml')) as f:
        cfg = yaml.safe_load(f)

    xacro_file = os.path.join(get_package_share_directory('uwr_description'), 'urdf', cfg['robot'])
    noise = cfg['noise']
    xacro_cmd = (f"xacro {xacro_file} sonar_max_range:={cfg['sonar_max_range']}"
                 f" sonar_noise_std:={noise['sonar_std']}"
                 f" imu_gyro_std:={noise['imu_gyro_std']} imu_accel_std:={noise['imu_accel_std']}"
                 f" imu_gyro_bias:={noise['imu_gyro_bias']} imu_accel_bias:={noise['imu_accel_bias']}")
    if 'imu_bias_drift_tau' in noise:     # IMU bias drift (7-sonar robot)
        xacro_cmd += (f" imu_gyro_bias_drift:={noise['imu_gyro_bias_drift']}"
                      f" imu_accel_bias_drift:={noise['imu_accel_bias_drift']}"
                      f" imu_bias_drift_tau:={noise['imu_bias_drift_tau']}")
    if 'sonar_half_angle' in cfg:        # beam width of the EKF's sonars (7-sonar robot)
        xacro_cmd += f" sonar_half_angle:={cfg['sonar_half_angle']}"
    if 'ref_sonar_max_range' in cfg:      # reference Ping1Ds (7-sonar robot)
        xacro_cmd += (f" ref_sonar_max_range:={cfg['ref_sonar_max_range']}"
                      f" ref_sonar_half_angle:={cfg['ref_sonar_half_angle']}")
    robot_description = ParameterValue(Command(xacro_cmd), value_type=str)

    spawn = cfg['spawn']

    # Gazebo itself, via ros_gz_sim's ready-made launch file; -s = server only (no window)
    gui = LaunchConfiguration('gui').perform(context).lower() in ('true', '1')
    gz_flags = '-r ' if gui else '-r -s '
    seed = LaunchConfiguration('seed').perform(context)
    if seed:
        gz_flags += f'--seed {int(seed)} '
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': gz_flags + os.path.join(gazebo_share, 'worlds', 'pool.sdf')}.items())

    # publishes the URDF on /robot_description (and TF)
    rsp = Node(package='robot_state_publisher', executable='robot_state_publisher',
               parameters=[{'robot_description': robot_description, 'use_sim_time': True}])

    # reads /robot_description and creates the robot inside Gazebo
    spawner = Node(package='ros_gz_sim', executable='create', output='screen',
                   arguments=['-topic', 'robot_description', '-name', 'uwr', '-z', '0',
                              '-x', str(spawn['x']), '-y', str(spawn['y']), '-Y', str(spawn['yaw'])])

    # the bridge between ROS 2 and Gazebo; parameter_bridge only takes a file,
    # so the config's bridge list is written to a temporary one
    # (one fixed file per config, overwritten each launch, so they don't pile up)
    topics = cfg['bridge']                # includes Gazebo's true pose, /pose_gt_sim
    bridge_file = os.path.join(tempfile.gettempdir(), f'uwr_bridge_{name}.yaml')
    with open(bridge_file, 'w') as f:
        yaml.safe_dump(topics, f, sort_keys=False)
    bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
                  parameters=[{'config_file': bridge_file, 'use_sim_time': True}])

    # turns the simulated sonar scans into what the filter reads
    converter = Node(package='uwr_gazebo', executable=cfg['sonar_converter'], output='screen',
                     parameters=[{'use_sim_time': True,
                                  'sonar_dropout': float(noise['sonar_dropout']),
                                  'sonar_outlier': float(noise['sonar_outlier']),
                                  'sonar_seed': int(seed or noise['sonar_seed'])}])

    # live connection for Foxglove: ws://localhost:8765
    foxglove = Node(package='foxglove_bridge', executable='foxglove_bridge', output='screen',
                    parameters=[{'use_sim_time': True}])

    print(f"[sim.launch.py] {name}: {cfg['robot']} at pool ({spawn['x']}, {spawn['y']}), "
          f"heading {math.degrees(spawn['yaw']):.0f} deg, sonars {cfg['sonar_max_range']} m, "
          f"{len(topics)} bridged topics")
    return [gazebo, rsp, spawner, bridge, converter, foxglove]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='false: run Gazebo without its window (much less CPU)'),
        DeclareLaunchArgument('config', default_value='gazebo_7sonar',
                              description='sim config name in uwr_gazebo/config/ '
                                          '(without .yaml), e.g. gazebo_7sonar or gazebo_3sonar'),
        DeclareLaunchArgument('seed', default_value='',
                              description="seed for the sonar faults and Gazebo's sensor noise; default: "
                                          "the config's sonar_seed, and Gazebo unseeded"),
        OpaqueFunction(function=make_sim),
    ])
