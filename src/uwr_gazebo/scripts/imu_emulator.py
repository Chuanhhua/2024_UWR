#!/usr/bin/env python3
"""Gives a simulated IMU the orientation a real one would compute.

Gazebo adds noise, bias and bias drift to an IMU's angular velocity and linear
acceleration, but its orientation is the exact simulated pose, so anything that
reads it gets a perfect heading and tilt. A real IMU without a magnetometer (the
MPU's onboard fusion, or an Xsens MTi in VRU mode) computes its orientation from
its own noisy gyro and accelerometer. This node does the same:

  1. Bias: after settle_time, the robot is still for bias_duration; the mean gyro
     is the gyro bias, and the mean accelerometer gives the starting roll and pitch.
  2. Then a complementary (Mahony) filter: the bias-corrected gyro is integrated,
     and roll and pitch are pulled towards the accelerometer's gravity direction
     (gain kp; skipped while the robot accelerates). Yaw has nothing to correct
     it, so it is integrated gyro and drifts, as on the real sensor.

The angular velocity and linear acceleration are passed on unchanged.

  in:  input_topic   (sensor_msgs/Imu)  the Gazebo IMU (orientation exact)
  out: output_topic  (sensor_msgs/Imu)  the same with the computed orientation;
                                        nothing until the bias is measured

Parameters:
  input_topic, output_topic
  settle_time     [s] wait after the first sample before measuring the bias
                  (the spawned robot settles on the water)
  bias_duration   [s] how long the bias and starting tilt are averaged
  kp              [1/s] how fast roll and pitch follow the accelerometer (1 / kp is
                  the time constant). Keep it slow: while the robot accelerates, the
                  accelerometer's 'gravity' tilts, and a fast filter follows it, which
                  hides the acceleration from the EKF's tilt compensation
  accel_gate      [m/s^2] skip the correction when |accel| differs from gravity
                  by more than this (the robot is accelerating)
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu

GRAVITY = 9.80665


def yaw_of(q):
    """Yaw [rad] of a geometry_msgs Quaternion."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def from_euler(roll, pitch, yaw):
    """Quaternion [w, x, y, z] (body to world) from roll, pitch, yaw [rad]."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return np.array([cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
                     cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy])


def multiply(a, b):
    """Quaternion product a * b, [w, x, y, z]."""
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return np.array([aw * bw - ax * bx - ay * by - az * bz, aw * bx + ax * bw + ay * bz - az * by,
                     aw * by - ax * bz + ay * bw + az * bx, aw * bz + ax * by - ay * bx + az * bw])


class ImuEmulator(Node):
    """Republishes a Gazebo IMU with an orientation computed from its own gyro and accelerometer."""

    def __init__(self):
        super().__init__('imu_emulator')
        in_topic = self.declare_parameter('input_topic', '/imu/raw').value
        self.out_topic = self.declare_parameter('output_topic', '/imu/data').value
        self.settle = self.declare_parameter('settle_time', 3.0).value
        self.window = self.declare_parameter('bias_duration', 2.0).value
        self.kp = self.declare_parameter('kp', 0.05).value
        self.gate = self.declare_parameter('accel_gate', 1.0).value
        self.start = None             # time of the first sample [s]
        self.gyro, self.accel = [], []  # samples in the bias window
        self.bias = None              # gyro bias [rad/s], x y z
        self.q = None                 # orientation [w, x, y, z], body to world
        self.last = None              # time of the last sample [s]
        self.pub = self.create_publisher(Imu, self.out_topic, qos_profile_sensor_data)
        self.create_subscription(Imu, in_topic, self.on_imu, qos_profile_sensor_data)

    def on_imu(self, msg):
        """Measure the bias first; then update the orientation and republish."""
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        w = np.array([msg.angular_velocity.x, msg.angular_velocity.y, msg.angular_velocity.z])
        a = np.array([msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z])
        if self.start is None:
            self.start = t
        if self.q is None:
            if t - self.start >= self.settle:
                self.gyro.append(w)
                self.accel.append(a)
            if t - self.start >= self.settle + self.window and self.gyro:
                self.bias = np.mean(self.gyro, axis=0)
                ax, ay, az = np.mean(self.accel, axis=0)
                roll, pitch = math.atan2(ay, az), math.atan2(-ax, math.hypot(ay, az))
                # the start heading is Gazebo's: a real IMU starts at an arbitrary yaw, and its
                # users (the EKF, pool_reference) only use how far it has turned since
                self.q = from_euler(roll, pitch, yaw_of(msg.orientation))
                self.last = t
                self.get_logger().info(
                    f'gyro bias {np.degrees(self.bias[2]):+.3f} deg/s (z), start roll {math.degrees(roll):+.2f} '
                    f'pitch {math.degrees(pitch):+.2f} deg, from {len(self.gyro)} samples; publishing {self.out_topic}')
            return

        dt = t - self.last
        self.last = t
        if 0.0 < dt <= 0.5:          # otherwise out of order or a gap: hold the orientation
            rate = w - self.bias
            norm = np.linalg.norm(a)
            if abs(norm - GRAVITY) < self.gate:
                qw, qx, qy, qz = self.q
                up = np.array([2 * (qx * qz - qw * qy), 2 * (qy * qz + qw * qx),
                               qw * qw - qx * qx - qy * qy + qz * qz])  # world up in the body frame
                rate = rate + self.kp * np.cross(a / norm, up)        # turn the estimate towards gravity
            self.q = multiply(self.q, np.concatenate(([1.0], 0.5 * rate * dt)))
            self.q /= np.linalg.norm(self.q)

        msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z = (float(v) for v in self.q)
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ImuEmulator()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
