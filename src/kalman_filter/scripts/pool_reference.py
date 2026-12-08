#!/usr/bin/env python3
"""Reference position of the robot from two extra Ping1D sonars, for judging the EKF
where there is no ground truth (the real pool).

One sonar points back (along the body x axis) and one left (along the body y
axis). Facing up the pool (90 deg) they measure straight to the bottom wall (y)
and the left wall (x). The EKF does not use these two sonars, so the reference
is independent of it.

  in:  ref_range_topics (sensor_msgs/Range)  back sonar, left sonar
       imu_topic        (sensor_msgs/Imu)    orientation, for the heading
  out: /pose_ref        (nav_msgs/Odometry)  x, y, heading in the pool frame
       /pose_topic_gt   the same message, only with publish_gt:=true: use the
                        reference as ground truth for the analysis

Heading: init_psi plus how far the IMU's yaw has turned since the first sample,
so start this node with the robot placed at init_psi.

A position is published only when BOTH x and y are measured by a reading that
can be trusted. A reading is dropped when
  - the beam is more than half the beam width off square to the wall (so a
    heading more than that off 0 / 90 / 180 / 270 deg gives no reference),
  - it disagrees with the recent readings of that sonar (a spurious echo), or
  - the beam's edge may be catching a side wall first: a wide beam far from the
    wall it faces and close to a side wall hears the side wall.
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


def position(psi, readings, mounts, pool, half_angle):
    """Pool position (x, y) from the two ranges, or None if they do not give both.

    psi: heading [rad]. readings: the two ranges [m]. mounts: (ox, oy, alpha) of
    each sonar in the body frame. pool: (width, length) [m].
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
    """Publishes the position measured by the two reference sonars."""

    def __init__(self):
        """Read the parameters and connect the two sonars and the IMU."""
        super().__init__('pool_reference')
        topics = self.declare_parameter(
            'ref_range_topics', ['/sonar/sonar_ref_back/range', '/sonar/sonar_ref_left/range']).value
        ox = self.declare_parameter('ref_ox', [-0.15, 0.0]).value
        oy = self.declare_parameter('ref_oy', [0.0, 0.15]).value
        alpha = self.declare_parameter('ref_alpha', [math.pi, math.pi / 2]).value
        self.mounts = list(zip(ox, oy, alpha))
        self.half_angle = self.declare_parameter('ref_beam_half_angle', 0.2618).value
        self.pool = (self.declare_parameter('pool_width', 15.0).value,
                     self.declare_parameter('pool_length', 25.0).value)
        self.init_psi = self.declare_parameter('init_psi', math.pi / 2).value
        self.frame = self.declare_parameter('frame_id', 'world').value

        self.yaw0 = None
        self.psi = None
        self.recent = [deque(maxlen=OUTLIER_WINDOW) for _ in topics]
        self.latest = [(None, -math.inf)] * len(topics)   # accepted range, time

        self.pubs = [self.create_publisher(Odometry, '/pose_ref', 10)]
        if self.declare_parameter('publish_gt', False).value:
            self.pubs.append(self.create_publisher(Odometry, '/pose_topic_gt', 10))
            self.create_timer(5.0, self.check_gt_publishers)
        self.create_subscription(Imu, self.declare_parameter('imu_topic', '/imu/data').value,
                                 self.on_imu, qos_profile_sensor_data)
        for i, topic in enumerate(topics):
            self.create_subscription(Range, topic, lambda msg, i=i: self.on_range(i, msg),
                                     qos_profile_sensor_data)

    def check_gt_publishers(self):
        """Complain if something else (the Gazebo bridge) is publishing ground truth too."""
        if self.count_publishers('/pose_topic_gt') > 1:
            self.get_logger().error('/pose_topic_gt has another publisher, so the two are mixed; '
                                    'start the sim with publish_gt:=false')

    def on_imu(self, msg):
        """Turn the IMU orientation into a pool heading."""
        q = msg.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if self.yaw0 is None:
            self.yaw0 = yaw
        self.psi = wrap(self.init_psi + yaw - self.yaw0)

    def on_range(self, i, msg):
        """Filter one reading and publish a position if both coordinates are now known."""
        if self.psi is None or not math.isfinite(msg.range):
            return
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.recent[i].append(msg.range)
        median = sorted(self.recent[i])[len(self.recent[i]) // 2]
        if len(self.recent[i]) < 3 or abs(msg.range - median) > OUTLIER_TOL:
            return
        self.latest[i] = (msg.range, t)
        readings = [r if abs(t - stamp) <= MAX_AGE else None for r, stamp in self.latest]
        xy = position(self.psi, readings, self.mounts, self.pool, self.half_angle)
        if xy is None:
            return
        out = Odometry()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame
        out.child_frame_id = 'base_link_ref'
        out.pose.pose.position.x, out.pose.pose.position.y = xy
        out.pose.pose.orientation.z = math.sin(self.psi / 2)
        out.pose.pose.orientation.w = math.cos(self.psi / 2)
        for pub in self.pubs:
            pub.publish(out)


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
