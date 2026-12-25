#!/usr/bin/env python3
"""Turn each simulated sonar LaserScan into a sensor_msgs/Range.

/sonar/<name> (LaserScan, a small grid of rays over the beam cone)
  -> /sonar/<name>/range (Range, the nearest echo, like a real Ping1D)

When nothing is hit, range is +inf (the Range convention for "no detection").

Echo-strength sonars (echo_sonars, e.g. the reference Ping1Ds): instead of the nearest
ray, the range of the STRONGEST echo, which is what the Ping firmware reports (Blue
Robotics: "the strongest echo after the initial ringing"). The lidar rays carry no echo
strength, so this is computed from the pool's geometry (a box: four walls, the floor and
the water surface) and the sonar's true pose (/pose_gt_sim and the mount from TF); the
scan only times the reading. Each surface gives
  - a specular echo from its point square to the sonar, at the perpendicular distance d:
      level = B(theta) + R - 20 log10(2 d)
    theta: angle of that point off the beam axis; R: the surface's reflection loss [dB]
  - diffuse (Lambert) backscatter, sampled over the cone, at range r and incidence i:
      level = B(theta) + mu + 10 log10(cos^2 i) - 20 log10(2 r)
    mu: the surface's backscatter strength [dB]
with the two-way beam pattern B(theta) = -6 (theta / echo_half_angle)^2 dB (a Gaussian
beam, -3 dB one way at the half angle). So a wall square to the beam (specular, near the
axis) beats a nearer floor or side wall the beam only grazes (diffuse, at the cone's
edge), as with the real sonar; a floor echo wins only when no wall is near square.
Their range noise, instead of Gazebo's fixed std per ray:
  - a Gaussian of std max(echo_noise_min, echo_noise_frac * range) per reading: the
    Ping's resolution is 0.5 % of range (its echo profile has 200 samples over the
    range), and rounding to such a step has a std of step / sqrt(12) = 0.14 % of range
  - a speed-of-sound error: every range scaled by (1 + e), e drawn once per run from a
    Gaussian of std echo_sound_speed_error (the sonar assumes a sound speed; the water's
    differs with its temperature, ~0.2 % per deg C)

Bad readings, like a real sonar's (rates from the noise: section of the sim
config, passed in by sim.launch.py; each reading independently):
  sonar_dropout   probability a reading is lost: no echo, published as +inf
  sonar_outlier   probability a reading is a spurious echo: a random range,
                  uniform between the sonar's min and max range
  sonar_seed      random seed, so a run's bad readings can be repeated
"""
import math
import random
from collections import deque

import numpy as np
import rclpy
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time
from sensor_msgs.msg import LaserScan, Range
from tf2_ros import Buffer, TransformException, TransformListener

DEFAULT_SONARS = ['sonar_front', 'sonar_back', 'sonar_front_left', 'sonar_front_right',
                  'sonar_back_left', 'sonar_back_right', 'sonar_down',
                  'sonar_ref_back', 'sonar_ref_left', 'sonar_ref_down']
POSE_GAP = 0.05   # [s] a scan is skipped when no true pose lies this close to its time


def quat_matrix(q):
    """Rotation matrix of a quaternion (x, y, z, w)."""
    x, y, z, w = q
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class EchoModel:
    """Strongest echo of a sonar in a box pool (see the module docstring)."""

    def __init__(self, width, length, depth, half_angle, wall_loss, floor_loss, surface_loss,
                 wall_mu, floor_mu, surface_mu, rings=12, spokes=36, reach=3.0):
        # surfaces: inward unit normal n and offset c, the water side being n . q >= c;
        # (reflection loss, backscatter strength) [dB]
        self.surfaces = [((1, 0, 0), 0.0, wall_loss, wall_mu),             # left wall, x = 0
                         ((-1, 0, 0), -width, wall_loss, wall_mu),         # right wall, x = width
                         ((0, 1, 0), 0.0, wall_loss, wall_mu),             # back wall, y = 0
                         ((0, -1, 0), -length, wall_loss, wall_mu),        # front wall, y = length
                         ((0, 0, 1), -depth, floor_loss, floor_mu),        # floor, z = -depth
                         ((0, 0, -1), 0.0, surface_loss, surface_mu)]      # water surface, z = 0
        self.normals = np.array([s[0] for s in self.surfaces], dtype=float)
        self.offsets = np.array([s[1] for s in self.surfaces])
        self.loss = np.array([s[2] for s in self.surfaces])
        self.mu = np.array([s[3] for s in self.surfaces])
        self.half_angle = half_angle
        # diffuse sample directions in the sonar frame (x = beam axis): the axis, then rings
        # out to reach half angles, where the two-way pattern is -6 reach^2 dB (-54 dB at 3)
        theta = [0.0] + [reach * half_angle * (k + 1) / rings for k in range(rings) for _ in range(spokes)]
        phi = [0.0] + [2 * math.pi * j / spokes for _ in range(rings) for j in range(spokes)]
        theta, phi = np.array(theta), np.array(phi)
        self.dirs = np.stack([np.cos(theta), np.sin(theta) * np.cos(phi), np.sin(theta) * np.sin(phi)], axis=1)
        self.pattern = self.beam(theta)

    def beam(self, theta):
        """Two-way beam pattern [dB] at theta [rad] off the axis."""
        return -6.0 * (np.asarray(theta) / self.half_angle) ** 2

    def strongest(self, pos, rot):
        """(range, level) of the strongest echo for a sonar at pos (3,) whose frame is rot (3 x 3,
        columns: its axes in the pool frame; x is the beam axis); range is inf if it is outside the pool."""
        d = self.normals @ pos - self.offsets                 # distance to each surface
        if np.any(d <= 0):
            return math.inf, -math.inf
        axis = rot[:, 0]
        # specular: towards each surface's square point, -n
        cos_foot = np.clip(-(self.normals @ axis), -1.0, 1.0)
        spec = self.beam(np.arccos(cos_foot)) + self.loss - 20 * np.log10(2 * d)
        # diffuse: each sample direction hits the nearest surface it heads towards
        world = self.dirs @ rot.T                             # sample directions in the pool frame
        towards = -(world @ self.normals.T)                   # cos of incidence on each surface (> 0: heading to it)
        with np.errstate(divide='ignore', invalid='ignore'):
            r = np.where(towards > 1e-9, d / towards, np.inf)
        hit = np.argmin(r, axis=1)
        rows = np.arange(len(world))
        r_hit, cos_i = r[rows, hit], towards[rows, hit]
        diffuse = self.pattern + self.mu[hit] + 10 * np.log10(cos_i ** 2) - 20 * np.log10(2 * r_hit)
        i, j = int(np.argmax(spec)), int(np.argmax(diffuse))
        if spec[i] >= diffuse[j]:
            return float(d[i]), float(spec[i])
        return float(r_hit[j]), float(diffuse[j])


class ScanToRange(Node):
    """Publishes one Range per simulated sonar, with dropouts and outliers mixed in."""

    def __init__(self):
        """Read the sonar list and bad-reading rates and connect every sonar."""
        super().__init__('scan_to_range')
        names = self.declare_parameter('sonars', DEFAULT_SONARS).value
        self.dropout = self.declare_parameter('sonar_dropout', 0.0).value
        self.outlier = self.declare_parameter('sonar_outlier', 0.0).value
        seed = self.declare_parameter('sonar_seed', 0).value
        self.rng = random.Random(seed)
        self.ref_rng = random.Random(seed + 1)   # reference sonars draw apart, so the others' bad readings repeat as before
        self.get_logger().info(f'sonar dropout {self.dropout:.3f}, outlier {self.outlier:.3f}')

        # echo-strength sonars: strongest echo from the pool's geometry and the true pose
        self.echo_sonars = set(self.declare_parameter('echo_sonars', ['']).value) - {''}
        if self.echo_sonars:
            p = lambda name, default: self.declare_parameter(name, default).value
            self.echo = EchoModel(p('pool_width', 15.0), p('pool_length', 25.0), p('pool_depth', 2.0),
                                  p('echo_half_angle', 0.2182),
                                  p('echo_wall_loss', -3.0), p('echo_floor_loss', -3.0), p('echo_surface_loss', 0.0),
                                  p('echo_wall_mu', -35.0), p('echo_floor_mu', -35.0), p('echo_surface_mu', -50.0))
            self.noise_frac = p('echo_noise_frac', 0.005)
            self.noise_min = p('echo_noise_min', 0.01)
            self.scale = 1.0 + self.ref_rng.gauss(0.0, p('echo_sound_speed_error', 0.0))   # this run's sound-speed error
            self.base_frame = p('base_frame', 'base_link_gt')
            self.poses = deque(maxlen=50)                     # (time, position, rotation) of the base
            self.mounts = {}                                  # sonar frame -> (offset, rotation) in the base
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.create_subscription(Odometry, p('pose_topic', '/pose_gt_sim'), self.on_pose, 50)
            self.get_logger().info(f'strongest-echo model for {sorted(self.echo_sonars)}, '
                                   f'sound-speed scale {self.scale:.4f}')
        self.pubs = {}
        for name in names:
            self.pubs[name] = self.create_publisher(Range, f'/sonar/{name}/range', 10)
            self.create_subscription(LaserScan, f'/sonar/{name}',
                                     lambda msg, name=name: self.on_scan(name, msg), 10)

    def on_pose(self, msg):
        """Keep the recent true poses of the base."""
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.poses.append((t, np.array([p.x, p.y, p.z]), quat_matrix((q.x, q.y, q.z, q.w))))

    def mount(self, frame):
        """The sonar frame's offset and rotation in the base frame (from the static TF), or None yet."""
        if frame not in self.mounts:
            try:
                tf = self.tf_buffer.lookup_transform(self.base_frame, frame, Time()).transform
            except TransformException:
                return None
            t, q = tf.translation, tf.rotation
            self.mounts[frame] = (np.array([t.x, t.y, t.z]), quat_matrix((q.x, q.y, q.z, q.w)))
        return self.mounts[frame]

    def echo_range(self, scan):
        """Range of the strongest echo at the scan's time, with range noise; None if the pose or mount is unknown."""
        mount = self.mount(scan.header.frame_id)
        if mount is None or not self.poses:
            return None
        t = scan.header.stamp.sec + scan.header.stamp.nanosec * 1e-9
        when, pos, rot = min(self.poses, key=lambda pose: abs(pose[0] - t))
        if abs(when - t) > POSE_GAP:
            return None
        offset, turn = mount
        r, _ = self.echo.strongest(pos + rot @ offset, rot @ turn)
        if not (scan.range_min <= r <= scan.range_max):
            return math.inf
        return self.scale * r + self.ref_rng.gauss(0.0, max(self.noise_min, self.noise_frac * r))

    def on_scan(self, name, scan):
        """Publish the nearest echo of one scan (or the strongest, for an echo sonar), or a dropout / outlier in its place."""
        hits = [r for r in scan.ranges                                   # the rays across the beam cone
                if math.isfinite(r) and scan.range_min <= r <= scan.range_max]   # keep only rays that hit something in range
        echo = None
        if name in self.echo_sonars:
            echo = self.echo_range(scan)
            if echo is None:
                return                                                   # no pose or mount yet: no reading
        out = Range()
        out.header = scan.header                                         # same time stamp and sonar frame as the scan
        out.radiation_type = Range.ULTRASOUND
        out.field_of_view = scan.angle_max - scan.angle_min              # full cone width (the scan spans both sides of the beam axis)
        out.min_range = scan.range_min
        out.max_range = scan.range_max
        out.range = min(hits) if hits else math.inf                      # true reading: the nearest echo, or +inf if no ray hit
        if echo is not None:
            out.range = echo                                             # echo sonar: the strongest echo instead
        rng = self.ref_rng if name.startswith('sonar_ref') else self.rng
        u = rng.random()                                                 # one random number in [0, 1) per reading decides its fate:
        if u < self.dropout:                                             #   u in [0, dropout): dropout
            out.range = math.inf                                         #     no echo; the EKF skips it
        elif u < self.dropout + self.outlier:                            #   u in [dropout, dropout + outlier): outlier
            out.range = rng.uniform(scan.range_min, scan.range_max) #     true range replaced by a random one anywhere in min..max
                                                                         #   otherwise the true reading is kept
        self.pubs[name].publish(out)


def main():
    """Run the converter until Ctrl+C or launch shutdown."""
    rclpy.init()
    try:
        rclpy.spin(ScanToRange())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                        # Ctrl+C / launch shutdown
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
