#!/usr/bin/env python3
"""Drive the 7-sonar robot through the zig-zag run along the left wall, with or without yaw.

Pushes the robot with real forces (ApplyLinkWrench, bridged by the bridge list
in uwr_gazebo config/gazebo_7sonar.yaml), so the simulated IMU sees the true accelerations. It
follows the sim's true pose (/pose_gt_sim), so it tests the EKF, not a
controller.

Pool frame: x across the pool from the left wall, y along it from the bottom
wall, heading psi from +x (90 deg = straight up the pool).

  leg "out":  heading leg_angle (45 deg by default),  for leg_time  (away from the left wall)
  yaw +(180 - 2 leg_angle) deg (towards the wall)
  leg "in":   heading 180 - leg_angle, for leg_time  (back towards the wall)
  yaw -(180 - 2 leg_angle) deg
  ... repeat for `legs` legs, then stop.

That is the run with yaw:=true. By default (yaw:=false) the robot follows the
same zig-zag but never turns: it holds the heading it starts with and thrusts
forward and sideways to move along 45 and 135 deg in turn, with no turn between
the legs (the first leg is always "out"). From a 45 deg start the "out" legs
are pure forward motion and the "in" legs pure sideways motion; from 90 deg
(the sim config's spawn) every leg is part forward, part sideways.

  ros2 run uwr_gazebo zigzag_driver --ros-args -p use_sim_time:=true [-p yaw:=true]

Legs are timed, not driven to a waypoint, like the real robot driving on its
IMU heading without knowing its position: each leg ramps up at accel, cruises
at speed and ramps down to stop exactly at leg_time, all through the water. So
the current changes where a leg ends, not how long it takes. The heading is
held, and turns end, on the true heading (the real robot's IMU gives it that).
The true position is used only to keep the robot inside the test region:
  - turn back: a leg is cut short, with the usual smooth stop, when it would
    end within turn_margin of a wall or beyond turn_x_max from the left wall
    (where the side sonars lose that wall), and the next leg starts. The
    current, surge and sway noise move where a timed leg ends, so without this
    some runs ended against the left wall, where the side sonars cannot measure
    and the collision jolts the IMU.
  - safety stop: the run ends if the robot gets within wall_margin of a wall.

Gazebo's persistent wrenches add up, so each tick sends only the change in
wrench; the stack is cleared while the robot is stopped between phases.

Speed and yaw rate follow ramped profiles, and every leg ends in a smooth stop.
Start the robot near the left wall. For yaw:=true, start it facing 45 deg: the
first leg does not stop to turn onto its heading. In still water a leg covers
speed * (leg_time - speed / accel) (3.0 m with the sim config: 2.8 m across and
1.0 m up the pool at 20 deg), so its 4 legs go ~4.1 m up the pool.

The run is signalled on /run_in_progress (std_msgs/Bool, latched): true when it
starts, false when it ends (legs done, wall stop or Ctrl+C). analyze-ekf
evaluates that stretch of the bag.

Water current: the water moves at a velocity in the pool frame, so the drag
force is drag * (current - robot velocity). The driver controls the robot's
speed THROUGH THE WATER, like a real robot with no idea of the current, so the
current carries it sideways and along. Sideways slip is what the EKF's
no-sideslip assumption gets wrong. The current is random with zero mean, so it
goes both ways: each pool axis wanders on its own (an Ornstein-Uhlenbeck
process: std current_noise, correlation time current_noise_tau, much slower
than the sway noise).

Sway noise (sway_noise, sway_noise_tau): a random sideways water velocity in
the robot's frame, added to the current. It wanders smoothly (an
Ornstein-Uhlenbeck process: std sway_noise, correlation time sway_noise_tau),
like turbulence or a tether tugging, and the driver does not correct it.

Surge noise (surge_noise, surge_noise_tau): the same along the robot's forward
axis. The driver holds the speed through the water, so it changes the speed
over the ground. With sway noise of the same std and tau, the two make
turbulence with no preferred direction.

Yaw noise (yaw_noise, yaw_noise_tau): the same for the heading, a random water
rotation rate (std yaw_noise, correlation time yaw_noise_tau) that turns the
robot. The yaw-rate loop does not fight it; the heading hold only steers back
once the heading is already off, so it wobbles like a real robot's.

Pitch-roll noise (pitch_roll_noise, pitch_roll_noise_tau): random roll and pitch, each its own
Ornstein-Uhlenbeck angle with std pitch_roll_noise. It is applied as the torque that
holds the robot at that angle against its buoyancy (pitch_roll_stiffness), and nothing
corrects it: the robot has no roll or pitch control.

Settings: the ROS parameters yaw (above), seed (default: the yaml's) and config (default
gazebo_7sonar; -p config:=gazebo_5sonar for the 5-sonar sim), and the zigzag_driver: section of
uwr_gazebo config/<config>.yaml (legs, leg_time, speed, the disturbances
and their seed); edit the yaml to change those.
That section also holds the motion profile, the safety stop, the pool size and
the robot model for the feed-forward (keep those matched to the world and URDF).
"""
import math
import os
import random
import time

import rclpy
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from geometry_msgs.msg import Vector3
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from ros_gz_interfaces.msg import Entity, EntityWrench
from std_msgs.msg import Bool
import yaml
from ament_index_python.packages import get_package_share_directory

ENTITY = Entity(name='uwr::base_link_gt', type=Entity.LINK)
CONFIG = 'gazebo_7sonar'          # default of the config parameter: uwr_gazebo/config/<config>.yaml, section zigzag_driver:


def wrap(a):
    """Wrap an angle to [-pi, pi]."""
    return math.remainder(a, 2 * math.pi)


def yaw_of(q):
    """Yaw [rad] of a quaternion."""
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def ramp(prev, target_mag, remaining, accel, dt, sign):
    """Next setpoint: ramp up by accel*dt, capped at target_mag, slowing to 0 at remaining = 0."""
    mag = min(target_mag, abs(prev) + accel * dt, math.sqrt(2 * accel * max(remaining, 0.0)))
    return sign * mag


class ZigZag(Node):
    """Drives the zig-zag run with forces on the simulated robot."""

    def __init__(self):
        """Read the zigzag_driver: settings and set up the publishers, truth input and timer."""
        super().__init__('zigzag_driver')
        # ROS parameter; the sim config whose zigzag_driver: section to read (match the sim's config:=)
        config = self.declare_parameter('config', CONFIG).value
        with open(os.path.join(get_package_share_directory('uwr_gazebo'), 'config', config + '.yaml')) as f:
            cfg = yaml.safe_load(f)['zigzag_driver']

        # ROS parameter; true: turn to face each leg, false: hold the start heading
        self.yaw = self.declare_parameter('yaw', False).value

        # --- settings, from the yaml's zigzag_driver: section ---
        self.n_legs = int(cfg['legs'])
        self.leg_time = float(cfg['leg_time'])
        # leg direction from the pool x axis: "out" legs at +leg_angle, "in" legs at 180 - leg_angle
        self.leg_angle = math.radians(float(cfg.get('leg_angle', 45.0)))
        self.speed = float(cfg['speed'])
        self.accel = float(cfg['accel'])
        self.yaw_rate = math.radians(float(cfg['yaw_rate']))
        self.yaw_accel = math.radians(float(cfg['yaw_accel']))
        self.wall_margin = float(cfg['wall_margin'])
        self.turn_margin = float(cfg.get('turn_margin', 0.0))      # 0 = off
        self.turn_x_max = float(cfg.get('turn_x_max', float('inf')))
        self.leg_end = None               # time the current leg ends: leg_start + leg_time, or earlier on a turn back
        self.pool = (float(cfg['pool_width']), float(cfg['pool_length']))
        self.mass, self.drag, self.yaw_drag = float(cfg['mass']), float(cfg['drag']), float(cfg['yaw_drag'])
        self.kv, self.kw = float(cfg['kv']), float(cfg['kw'])
        self.cur_std, self.cur_tau = float(cfg['current_noise']), float(cfg['current_noise_tau'])
        self.sway_std, self.sway_tau = float(cfg['sway_noise']), float(cfg['sway_noise_tau'])
        self.surge_std, self.surge_tau = float(cfg.get('surge_noise', 0.0)), float(cfg.get('surge_noise_tau', 2.0))
        self.yaw_std = math.radians(float(cfg['yaw_noise']))
        self.yaw_tau = float(cfg['yaw_noise_tau'])
        self.pitch_roll_std = math.radians(float(cfg['pitch_roll_noise']))
        self.pitch_roll_tau, self.pitch_roll_stiffness = float(cfg['pitch_roll_noise_tau']), float(cfg['pitch_roll_stiffness'])
        seed = self.declare_parameter('seed', -1).value      # -1: the yaml's
        seed = int(cfg['seed']) if seed < 0 else seed
        self.pitch_roll_rng = random.Random(seed + 2)  # apart, like yaw_rng
        self.rng = random.Random(seed)   # for the current and sway noise
        self.yaw_rng = random.Random(seed + 1)   # apart, so those two repeat with or without yaw noise
        self.surge_rng = random.Random(seed + 3)  # apart, so the current and sway repeat with or without surge noise

        # --- run state, not from the yaml: starts here and changes during the run ---
        self.cur_noise = [0.0, 0.0]       # random current, pool frame
        self.sway = 0.0                   # sideways noise velocity, body frame (+ = left)
        self.surge = 0.0                  # forward noise velocity, body frame (+ = forward)
        self.current = (0.0, 0.0)         # current + sway and surge noise, pool frame
        self.yaw_water = 0.0              # yaw noise: rotation rate of the water [rad/s]
        self.pitch_roll = [0.0, 0.0]      # pitch-roll noise: roll, pitch the water pushes towards [rad]
        self.pose = None                  # (t, x, y, psi) in the pool frame
        self.prev = None
        self.vel = (0.0, 0.0, 0.0)        # body (u, v, r), from differencing the truth
        self.phase = 'wait'
        self.heading = math.radians(45)   # direction of the current leg, pool frame
        self.hold = None                  # heading kept for the whole run (no-yaw only)
        self.v = self.w = 0.0             # speed / yaw-rate setpoints
        self.legs = 0
        self.leg_start = None             # time the current leg started [s]
        self.last = None
        self.applied = (0.0,) * 5          # world (fx, fy, tz, tx, ty) currently applied

        # --- ROS interfaces ---
        self.pub = self.create_publisher(EntityWrench, '/world/pool/wrench/persistent', 10)
        self.clear = self.create_publisher(Entity, '/world/pool/wrench/clear', 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.run_pub = self.create_publisher(Bool, '/run_in_progress', latched)
        self.create_subscription(Odometry, '/pose_gt_sim', self.on_gt, 10)
        self.create_timer(0.02, self.step)

    def on_gt(self, m):
        """Store the true pose and a smoothed body velocity from the ground truth."""
        q = m.pose.pose
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        cur = (t, q.position.x, q.position.y, yaw_of(q.orientation))   # map = pool frame
        if self.prev is not None and cur[0] > self.prev[0]:
            dt = cur[0] - self.prev[0]
            vx, vy = (cur[1] - self.prev[1]) / dt, (cur[2] - self.prev[2]) / dt
            c, s = math.cos(cur[3]), math.sin(cur[3])
            new = (c * vx + s * vy, -s * vx + c * vy, wrap(cur[3] - self.prev[3]) / dt)
            a = 0.5  # light smoothing
            self.vel = tuple(a * n + (1 - a) * o for n, o in zip(new, self.vel))
        self.prev = cur
        self.pose = cur

    def push(self, fu, fv, tz):
        """Apply a body-frame thrust (fu forward, fv left), yaw torque and the current's push."""
        # Persistent wrenches add up in Gazebo, and a clear sent in the same
        # step as a new wrench wipes the new one too. So only the change from
        # what is already applied is sent; reset_wrench() empties the stack
        # while the robot is stopped between phases.
        psi = self.pose[3]
        c, s = math.cos(psi), math.sin(psi)
        want = (c * fu - s * fv + self.drag * self.current[0],
                s * fu + c * fv + self.drag * self.current[1],
                tz + self.yaw_drag * self.yaw_water,
                self.pitch_roll_stiffness * (c * self.pitch_roll[0] - s * self.pitch_roll[1]),    # roll and pitch torques,
                self.pitch_roll_stiffness * (s * self.pitch_roll[0] + c * self.pitch_roll[1]))    # turned into the pool frame
        d = tuple(w - a for w, a in zip(want, self.applied))
        if max(abs(v) for v in d) < 1e-3:
            return
        m = EntityWrench(entity=ENTITY)
        m.wrench.force = Vector3(x=d[0], y=d[1], z=0.0)
        m.wrench.torque = Vector3(x=d[3], y=d[4], z=d[2])
        self.pub.publish(m)
        self.applied = want

    def reset_wrench(self):
        """Remove every persistent wrench; the next push() sends the full wrench."""
        self.clear.publish(ENTITY)
        self.applied = (0.0,) * 5

    def control(self, u_d, au_d, v_d, av_d, r_d):
        """Thrust to hit body velocity (u_d, v_d), accelerating at (au_d, av_d), through the water and yaw rate r_d."""
        u, v, r = self.vel
        psi = self.pose[3]
        c, s = math.cos(psi), math.sin(psi)
        u -= c * self.current[0] + s * self.current[1]      # velocity relative to the water
        v -= -s * self.current[0] + c * self.current[1]
        r -= self.yaw_water
        fu = self.drag * u_d + self.mass * au_d + self.kv * (u_d - u)
        fv = self.drag * v_d + self.mass * av_d + self.kv * (v_d - v)
        tz = self.yaw_drag * r_d + self.kw * (r_d - r)
        self.push(fu, fv, tz)

    def update_water(self, dt, psi):
        """Advance the random current, sway, surge, yaw and pitch-roll noise (zero-mean Ornstein-Uhlenbeck)."""
        if self.pitch_roll_std > 0.0:
            a = math.exp(-dt / self.pitch_roll_tau)
            for i in range(2):
                self.pitch_roll[i] = a * self.pitch_roll[i] + self.pitch_roll_std * math.sqrt(1 - a * a) * self.pitch_roll_rng.gauss(0.0, 1.0)
        if self.yaw_std > 0.0:
            a = math.exp(-dt / self.yaw_tau)
            self.yaw_water = a * self.yaw_water + self.yaw_std * math.sqrt(1 - a * a) * self.yaw_rng.gauss(0.0, 1.0)
        if self.cur_std > 0.0:
            a = math.exp(-dt / self.cur_tau)
            for i in range(2):
                self.cur_noise[i] = (a * self.cur_noise[i]
                                     + self.cur_std * math.sqrt(1 - a * a) * self.rng.gauss(0.0, 1.0))
        if self.sway_std > 0.0:
            a = math.exp(-dt / self.sway_tau)
            self.sway = a * self.sway + self.sway_std * math.sqrt(1 - a * a) * self.rng.gauss(0.0, 1.0)
        if self.surge_std > 0.0:
            a = math.exp(-dt / self.surge_tau)
            self.surge = a * self.surge + self.surge_std * math.sqrt(1 - a * a) * self.surge_rng.gauss(0.0, 1.0)
        c, s = math.cos(psi), math.sin(psi)
        self.current = (self.cur_noise[0] + c * self.surge - s * self.sway,
                        self.cur_noise[1] + s * self.surge + c * self.sway)

    def step(self):
        """One 50 Hz tick: update the water, check the walls and run the leg / turn phase."""
        now = self.get_clock().now().nanoseconds * 1e-9
        dt = 0.02 if self.last is None else min(max(now - self.last, 0.0), 0.1)
        self.last = now
        if self.pose is None or dt == 0.0:
            return
        _, x, y, psi = self.pose
        self.update_water(dt, psi)

        if self.phase == 'wait':
            self.get_logger().info(
                f'{"yaw" if self.yaw else "no-yaw"} run, '
                f'start at pool ({x:.2f}, {y:.2f}), heading {math.degrees(psi):.0f} deg; '
                f'{self.n_legs} legs of {self.leg_time} s at {self.speed} m/s, {math.degrees(self.leg_angle):g} deg from x; '
                f'current +- {self.cur_std} m/s (tau {self.cur_tau} s), sway noise {self.sway_std} m/s, surge noise {self.surge_std} m/s, '
                f'yaw noise {math.degrees(self.yaw_std):g} deg/s, pitch-roll noise {math.degrees(self.pitch_roll_std):g} deg')
            if self.yaw:
                self.heading = self.leg_angle if math.cos(psi) > 0 else math.pi - self.leg_angle
            else:
                self.hold = psi
                self.heading = self.leg_angle
            self.phase = 'leg'
            self.leg_start, self.leg_end = now, now + self.leg_time
            self.run_pub.publish(Bool(data=True))

        # safety stop: the only use of the true position
        gap = min(x, self.pool[0] - x, y, self.pool[1] - y)
        if gap < self.wall_margin:
            self.get_logger().error(f'{gap:.2f} m from a wall at pool ({x:.2f}, {y:.2f}), stopping')
            self.phase = 'done'
            return

        if self.phase == 'leg':
            out = math.cos(self.heading) > 0          # moving away from the left wall
            # turn back: where would the robot stop if it started ramping down now?
            stop = self.v * self.v / (2.0 * self.accel)
            sx, sy = x + stop * math.cos(self.heading), y + stop * math.sin(self.heading)
            ch, sh = math.cos(self.heading), math.sin(self.heading)
            ahead = min(sx if ch < 0 else self.pool[0] - sx,  # the walls the leg heads towards
                        sy if sh < 0 else self.pool[1] - sy)
            if self.turn_margin > 0.0 and self.leg_end - now > self.v / self.accel + dt and (
                    ahead < self.turn_margin or (ch > 0 and sx > self.turn_x_max)):
                self.leg_end = now + self.v / self.accel
                self.get_logger().info(f'turning back at pool ({x:.2f}, {y:.2f}): the leg would end at ({sx:.2f}, {sy:.2f})')
            # trapezoid in time: ramp up, cruise, ramp down to 0 at leg_end
            v_new = max(0.0, min(self.speed, self.v + self.accel * dt, self.accel * (self.leg_end - now)))
            a_d = (v_new - self.v) / dt
            self.v = v_new
            face = self.heading if self.yaw else self.hold
            r_d = max(-self.yaw_rate, min(self.yaw_rate, 1.5 * wrap(face - psi)))  # hold the heading
            rel = 0.0 if self.yaw else wrap(self.heading - psi)     # leg direction in the body frame
            c, s = math.cos(rel), math.sin(rel)
            self.control(c * self.v, c * a_d, s * self.v, s * a_d, r_d)
            if now >= self.leg_end:
                self.legs += 1
                self.v = 0.0
                self.reset_wrench()
                self.get_logger().info(f'leg {self.legs} done at pool ({x:.2f}, {y:.2f})')
                if self.legs >= self.n_legs:
                    self.phase = 'done'
                    self.get_logger().info(f'{self.legs} legs done, stopping')
                    return
                turn = math.pi - 2 * self.leg_angle     # from leg_angle to 180 - leg_angle and back
                next_heading = self.heading + (turn if out else -turn)
                if self.yaw:
                    self.target = next_heading
                    self.phase = 'turn'
                else:                       # no turn: straight into the next leg
                    self.heading = wrap(next_heading)
                    self.leg_start, self.leg_end = now, now + self.leg_time

        elif self.phase == 'turn':
            err = wrap(self.target - psi)
            self.w = ramp(self.w, self.yaw_rate, abs(err), self.yaw_accel, dt, math.copysign(1.0, err))
            self.control(0.0, 0.0, 0.0, 0.0, self.w)
            if abs(err) < math.radians(0.5):
                self.w = 0.0
                self.reset_wrench()
                self.heading = wrap(self.target)
                self.phase = 'leg'
                self.leg_start, self.leg_end = now, now + self.leg_time


def main():
    """Run the driver until the run is done or Ctrl+C, then remove all forces."""
    # Handle Ctrl+C ourselves: rclpy's own handler shuts ROS down first, and then
    # the forces can no longer be cleared, leaving the robot pushed.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = ZigZag()
    try:
        while rclpy.ok() and node.phase != 'done':
            rclpy.spin_once(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        node.get_logger().info('stopped early')
    finally:
        if rclpy.ok():
            if node.phase != 'wait':  # a run was started: signal its end
                node.run_pub.publish(Bool(data=False))
                node.run_pub.wait_for_all_acked(Duration(seconds=2.0))
            for _ in range(5):       # remove all forces so the robot drifts to a stop
                node.clear.publish(ENTITY)
            time.sleep(0.2)          # let the clears go out before shutting down
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
