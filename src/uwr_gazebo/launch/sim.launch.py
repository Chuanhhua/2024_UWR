"""Gazebo pool (15 x 25 m) with a UWR robot. Which robot, its sonar range and
converter, sensor noise, where it spawns and the ROS-Gazebo bridge topics come
from a config in uwr_gazebo/config/, picked by name (without .yaml):

  ros2 launch uwr_gazebo sim.launch.py                         # 5-sonar robot, zig-zag start (gazebo_5sonar)
  ros2 launch uwr_gazebo sim.launch.py config:=gazebo_7sonar   # 7-sonar robot, zig-zag start
  ros2 launch uwr_gazebo sim.launch.py config:=gazebo_3sonar   # 3-sonar robot, pool centre

  gui:=false   run Gazebo without its window (the sonars still work), for
               batch runs or a slow machine; Foxglove still shows everything
  seed:=N      one seed for this launch's randomness: the sonar dropouts and outliers
               (instead of the config's sonar_seed) and Gazebo's sensor noise (otherwise
               different every launch). The water disturbances are zigzag_driver's own seed

Default: gazebo_5sonar. The planar EKF reads its start pose and sonar range from
the same config, picked by its robot argument:
  ros2 launch kalman_filter ekf_planar_sim.launch.py                 # gazebo_5sonar
  ros2 launch kalman_filter ekf_planar_sim.launch.py robot:=7sonar   # gazebo_7sonar

Starts: Gazebo with the pool, robot_state_publisher, the robot spawn, the
ROS-Gazebo bridge, the sonar converter, the config's IMU emulators (imu_emulators:
an orientation computed from the IMU's own gyro and accelerometer, instead of
Gazebo's exact one) and foxglove_bridge (ws://localhost:8765).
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



def echo_params(cfg):
    """scan_to_range parameters of the config's echo_model section (none without one)."""
    echo = cfg.get('echo_model')
    if not echo:
        return {}
    params = {'echo_sonars': list(echo['sonars']), 'echo_half_angle': float(cfg['ref_sonar_half_angle'])}
    for key in ('pool_width', 'pool_length', 'pool_depth'):
        params[key] = float(echo[key])
    for key in ('wall_loss', 'floor_loss', 'surface_loss', 'wall_mu', 'floor_mu', 'surface_mu',
                'noise_frac', 'noise_min', 'sound_speed_error'):
        params['echo_' + key] = float(echo[key])
    return params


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
    if 'ref_imu_gyro_std' in noise:       # reference IMU (7-sonar robot)
        xacro_cmd += ''.join(f" ref_imu_{k}:={noise['ref_imu_' + k]}" for k in (
            'gyro_std', 'accel_std', 'gyro_bias', 'accel_bias', 'gyro_bias_drift', 'accel_bias_drift'))
    if 'sonar_half_angle' in cfg:       # beam width of the EKF's sonars (7-sonar robot)
        xacro_cmd += f" sonar_half_angle:={cfg['sonar_half_angle']}"
    if 'sonar_corner_angle' in cfg:       # direction of the corner sonars (7-sonar robot)
        xacro_cmd += f" sonar_corner_angle:={cfg['sonar_corner_angle']}"
    if 'ref_sonar_max_range' in cfg:      # reference Ping1Ds (7- and 5-sonar robots)
        xacro_cmd += (f" ref_sonar_max_range:={cfg['ref_sonar_max_range']}"
                      f" ref_sonar_half_angle:={cfg['ref_sonar_half_angle']}")
    if 'ref_sonar_std' in noise:          # their own range noise (5-sonar robot; the 7-sonar one uses sonar_std)
        xacro_cmd += f" ref_sonar_noise_std:={noise['ref_sonar_std']}"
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
                                  'sonar_seed': int(seed or noise['sonar_seed']),
                                  # which sonars to convert; without it the converter's default (the 7-sonar robot's)
                                  **({'sonars': cfg['sonars']} if 'sonars' in cfg else {}),
                                  # strongest-echo sonars (echo_model:), with the reference beam width
                                  **echo_params(cfg)}])

    # Gazebo's IMU orientation is exact: each emulator republishes an IMU with the orientation
    # computed from its own gyro and accelerometer, as the real chip does
    emulators = [Node(package='uwr_gazebo', executable='imu_emulator', output='screen',
                      name='imu_emulator' + e['input_topic'].replace('/', '_').removesuffix('_raw'),
                      parameters=[{'use_sim_time': True, **e}])
                 for e in cfg.get('imu_emulators', [])]

    # live connection for Foxglove: ws://localhost:8765
    foxglove = Node(package='foxglove_bridge', executable='foxglove_bridge', output='screen',
                    parameters=[{'use_sim_time': True}])

    print(f"[sim.launch.py] {name}: {cfg['robot']} at pool ({spawn['x']}, {spawn['y']}), "
          f"heading {math.degrees(spawn['yaw']):.0f} deg, sonars {cfg['sonar_max_range']} m, "
          f"{len(topics)} bridged topics")
    return [gazebo, rsp, spawner, bridge, converter, *emulators, foxglove]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='false: run Gazebo without its window (much less CPU)'),
        DeclareLaunchArgument('config', default_value='gazebo_5sonar',
                              description='sim config name in uwr_gazebo/config/ '
                                          '(without .yaml), e.g. gazebo_5sonar, gazebo_7sonar or gazebo_3sonar'),
        DeclareLaunchArgument('seed', default_value='',
                              description="seed for the sonar faults and Gazebo's sensor noise; default: "
                                          "the config's sonar_seed, and Gazebo unseeded"),
        OpaqueFunction(function=make_sim),
    ])
