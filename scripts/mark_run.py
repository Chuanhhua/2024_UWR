#!/usr/bin/env python3
"""Mark a run by hand, for driving without the zig-zag driver (the real robot):

  pixi run mark-run     # the run starts now; Ctrl+C ends it

Publishes true on /run_in_progress (std_msgs/Bool), and false on Ctrl+C. The
EKF launch files record the topic, and analyze-ekf evaluates from the true to
the false. Start the EKF launch first, and end the run before stopping it.
The topic is latched: one message each, which a subscriber joining later still gets.
"""
import signal
import threading

import rclpy
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Bool

LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def main():
    end = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: end.set())
    # rclpy's own handler would shut ROS down before the false could be sent
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('mark_run')
    pub = node.create_publisher(Bool, '/run_in_progress', LATCHED)
    pub.publish(Bool(data=True))
    if not end.wait(2.0) and pub.get_subscription_count() == 0:
        print('warning: nothing is subscribed to /run_in_progress. Is the EKF launch (and its bag) running?')
    print('run in progress; Ctrl+C to end it', flush=True)
    end.wait()
    pub.publish(Bool(data=False))
    pub.wait_for_all_acked(Duration(seconds=2.0))
    print('run ended')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
