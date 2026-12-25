#!/usr/bin/env python3
"""Reference position of the robot from three extra Ping1D sonars, for judging the EKF
where there is no ground truth (the real pool).

One sonar points along the body x axis and one along the body y axis (by default
back and left; ref_ox / ref_oy / ref_alpha set the mounts, e.g. front and right).
Facing up the pool (90 deg) they measure straight to an end wall (y) and a side
wall (x). The third points down and measures the height (z) from the
pool floor. The EKF does not use these three sonars, so the reference is
independent of it.

  in:  ref_range_topics (sensor_msgs/Range)  the x-axis sonar, the y-axis sonar
       ref_down_topic   (sensor_msgs/Range)  down sonar
       ref_imu_topic    (sensor_msgs/Imu)    orientation: heading, and tilt for z. The
                                             reference IMU (an Xsens MTi, magnetometer off),
                                             not the EKF's MPU, so the reference heading does
                                             not share the EKF's gyro errors
  out: /pose_gt_sonar  (nav_msgs/Odometry)  x, y, heading in the pool frame, and z
                                             (up, 0 at the water surface): the sonar
                                             ground truth, in the sim and the real pool
                                             (Gazebo's own is /pose_gt_sim, sim only)

Heading: init_psi plus how far the reference IMU's yaw has turned since the first
sample, so start this node with the robot placed at init_psi. Without a
magnetometer that yaw is integrated gyro, so it drifts slowly (an MTi: a fraction
of a degree over a run).

z allows for roll and pitch (the mount moves, and a beam tilted past half its
width reaches the floor at a slant). It is NaN when the down sonar has no recent
reading that agrees with the ones before it, or one long enough to be an echo off
a nearby wall.

A position is published only when BOTH x and y are measured by a reading that
can be trusted. A reading is dropped when
  - the beam is more than half the beam width off square to the wall (so a
    heading more than that off 0 / 90 / 180 / 270 deg gives no reference),
  - it disagrees with the recent readings of that sonar (a spurious echo), or
  - the beam's edge may be catching a side wall first: a wide beam far from the
    wall it faces and close to a side wall hears the side wall, if the sonar reports the
    NEAREST echo (side_echo_check, default true). Off for a sonar that reports the
    strongest echo (the Ping firmware; in the sim, scan_to_range's echo_sonars), where
    a wall square to the beam outshouts a side wall the beam only grazes.

The outlier tolerance is max(OUTLIER_TOL, ref_outlier_frac * range), so a sonar whose
noise grows with range (a Ping: 0.5 % of range) is not rejected far from its wall.
"""
import math
from collections import deque

import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.impl.implementation_singleton import rclpy_implementation
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, Range

OUTLIER_WINDOW = 5      # readings per sonar the newest one is compared with
OUTLIER_TOL = 0.2       # [m] most it may differ from their median
SIDE_ECHO_MARGIN = 0.15  # [m] a reading must be this much shorter than the side-wall echo
SIDE_BEAM_EXTRA = math.radians(3)  # a beam's edge is soft: for side echoes, assume it reaches this much wider
MAX_AGE = 0.15          # [s] oldest reading still paired with the other sonar's


def wrap(a):
    """Wrap an angle to [-pi, pi]."""
    return math.remainder(a, 2 * math.pi)


def height(reading, roll, pitch, mount, depth, walls_at, half_angle):
    """Body z [m] (up, 0 at the surface) from the down range, or NaN if it cannot be trusted.

    mount: (ox, oy, oz) of the sonar in the body frame. depth: pool depth [m].
    walls_at: the robot's distance to the nearest wall [m].
    """
    tilt = math.acos(max(-1.0, min(1.0, math.cos(roll) * math.cos(pitch))))
    if reading is None or reading * math.sin(min(math.pi / 2, tilt + half_angle)) > walls_at:
        return math.nan              # nothing to go on, or the cone's edge may have hit a wall
    ox, oy, oz = mount
    sensor_z = (-math.sin(pitch) * ox
                + math.cos(pitch) * (math.sin(roll) * oy + math.cos(roll) * oz))
    return reading * math.cos(max(0.0, tilt - half_angle)) - sensor_z - depth


def position(psi, readings, mounts, pool, half_angle, side_echo_check=True):
    """Pool position (x, y) from the two ranges, or None if they do not give both.

    psi: heading [rad]. readings: the two ranges [m]. mounts: (ox, oy, alpha) of
    each sonar in the body frame. pool: (width, length) [m]. side_echo_check: reject
    readings a nearer side wall could have given (a nearest-echo sonar).
    """
    c, s = math.cos(psi), math.sin(psi)
    found = {}                       # axis -> (coordinate of the robot, sonar index)
    sensors = []                     # per sonar: offset in the pool frame, beam direction
    for i, (r, (ox, oy, alpha)) in enumerate(zip(readings, mounts)):
        off = (c * ox - s * oy, s * ox + c * oy)
        beam = wrap(psi + alpha)
        sensors.append((off, beam))
        axis = 0 if abs(math.cos(beam)) > abs(math.sin(beam)) else 1
        direction = math.copysign(1.0, (math.cos(beam), math.sin(beam))[axis])
        tilt = math.acos(min(1.0, abs((math.cos(beam), math.sin(beam))[axis])))
        if tilt > half_angle or r is None:
            continue                 # the wall's closest point is outside the cone
        # inside the cone, so the range is the perpendicular distance to the wall
        sensor = pool[axis] - r if direction > 0 else r
        found[axis] = (sensor - off[axis], i)
    if len(found) != 2:
        return None
    if not side_echo_check:
        return found[0][0], found[1][0]

    # side echoes: the other coordinate says how far each side wall is
    for axis, (_, i) in found.items():
        side = 1 - axis
        off, beam = sensors[i]
        at = found[side][0] + off[side]
        component = math.cos(beam) if side == 0 else math.sin(beam)
        for dist, towards in ((at, -component), (pool[side] - at, component)):
            angle = math.acos(max(-1.0, min(1.0, towards)))     # beam axis to the side wall's normal
            edge = max(0.0, angle - half_angle - SIDE_BEAM_EXTRA)
            if edge < math.pi / 2 and readings[i] > dist / math.cos(edge) - SIDE_ECHO_MARGIN:
                return None
    return found[0][0], found[1][0]


class PoolReference(Node):
    """Publishes the position measured by the three reference sonars."""

    def __init__(self):
        """Read the parameters and connect the two sonars and the IMU."""
        super().__init__('pool_reference')
        topics = self.declare_parameter(
            'ref_range_topics', ['/sonar/sonar_ref_back/range', '/sonar/sonar_ref_left/range']).value
        ox = self.declare_parameter('ref_ox', [-0.15, 0.0]).value
        oy = self.declare_parameter('ref_oy', [0.0, 0.15]).value
        alpha = self.declare_parameter('ref_alpha', [math.pi, math.pi / 2]).value
        self.mounts = list(zip(ox, oy, alpha))
        down_topic = self.declare_parameter('ref_down_topic', '/sonar/sonar_ref_down/range').value
        self.down_mount = tuple(self.declare_parameter('ref_down_mount', [0.07, 0.0, -0.3]).value)
        self.depth = self.declare_parameter('pool_depth', 2.0).value
        self.half_angle = self.declare_parameter('ref_beam_half_angle', 0.2182).value  # 12.5 deg, a 25 deg beam
        self.pool = (self.declare_parameter('pool_width', 15.0).value,
                     self.declare_parameter('pool_length', 25.0).value)
        self.side_echo_check = self.declare_parameter('side_echo_check', True).value
        self.outlier_frac = self.declare_parameter('ref_outlier_frac', 0.0).value
        self.init_psi = self.declare_parameter('init_psi', math.pi / 2).value
        self.frame = self.declare_parameter('frame_id', 'map').value

        self.yaw0 = None
        self.psi = None
        self.roll = self.pitch = 0.0
        sonars = len(topics) + 1                          # the down sonar is the last one
        self.recent = [deque(maxlen=OUTLIER_WINDOW) for _ in range(sonars)]
        self.latest = [(None, -math.inf)] * sonars        # accepted range, time

        self.pub = self.create_publisher(Odometry, '/pose_gt_sonar', 10)
        self.create_subscription(Imu, self.declare_parameter('ref_imu_topic', '/imu_ref/data').value,
                                 self.on_imu, qos_profile_sensor_data)
        for i, topic in enumerate(topics):
            self.create_subscription(Range, topic, lambda msg, i=i: self.on_range(i, msg),
                                     qos_profile_sensor_data)
        self.create_subscription(Range, down_topic, self.on_down, qos_profile_sensor_data)

    def on_imu(self, msg):
        """Turn the IMU orientation into a pool heading, and keep roll and pitch."""
        q = msg.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.roll = math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y))
        self.pitch = math.asin(max(-1.0, min(1.0, 2 * (q.w * q.y - q.z * q.x))))
        if self.yaw0 is None:
            self.yaw0 = yaw
        self.psi = wrap(self.init_psi + yaw - self.yaw0)

    def accept(self, i, msg):
        """Keep sonar i's reading if it agrees with its recent ones; its time, else None."""
        if not math.isfinite(msg.range):
            return None
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.recent[i].append(msg.range)
        median = sorted(self.recent[i])[len(self.recent[i]) // 2]
        if len(self.recent[i]) < 3 or abs(msg.range - median) > max(OUTLIER_TOL, self.outlier_frac * median):
            return None
        self.latest[i] = (msg.range, t)
        return t

    def on_down(self, msg):
        """Filter one down reading, for the next position."""
        self.accept(len(self.latest) - 1, msg)

    def on_range(self, i, msg):
        """Filter one reading and publish a position if both coordinates are now known."""
        if self.psi is None:
            return
        t = self.accept(i, msg)
        if t is None:
            return
        *readings, down = [r if abs(t - stamp) <= MAX_AGE else None for r, stamp in self.latest]
        xy = position(self.psi, readings, self.mounts, self.pool, self.half_angle, self.side_echo_check)
        if xy is None:
            return
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame
        out.child_frame_id = 'base_link_ref'
        out.pose.pose.position.x, out.pose.pose.position.y = xy
        x, y = xy
        out.pose.pose.position.z = height(down, self.roll, self.pitch, self.down_mount, self.depth,
                                          min(x, self.pool[0] - x, y, self.pool[1] - y), self.half_angle)
        out.pose.pose.orientation.z = math.sin(self.psi / 2)
        out.pose.pose.orientation.w = math.cos(self.psi / 2)
        self.pub.publish(out)


def main():
    """Run until Ctrl+C or launch shutdown."""
    rclpy.init()
    try:
        rclpy.spin(PoolReference())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except rclpy_implementation.RCLError:
        if rclpy.ok():          # only expected when Ctrl+C shuts ROS down mid-wait
            raise
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
