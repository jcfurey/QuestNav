"""Exercise the native Quest wire endpoints with a real rclpy subscriber and control writer."""

import argparse
import json
import math
import os
import statistics
import subprocess
import time

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def run(args):
    rclpy.init()
    node = rclpy.create_node('questnav_wire_test')
    seen = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    control = node.create_publisher(String, args.topic + '/covariance_config', qos)
    ready = False
    switched = False

    def receive(msg):
        nonlocal switched
        seen.append((time.monotonic(), msg))
        if msg.pose.pose.position.x > 2.25 and not switched:
            control.publish(String(data=json.dumps(dict(
                mode='fixed', poseVariance=[.01, .02, .25, .04, .05, .06],
                twistVariance=[.1, .2, .3, .4, .5, .6]))))
            switched = True

    node.create_subscription(Odometry, args.topic, receive, 20)
    proc = None
    try:
        if args.publisher:
            proc = subprocess.Popen([args.publisher, os.environ['ROS_DOMAIN_ID'], args.address,
                                     args.topic, args.vendor, args.peer])
        deadline = time.monotonic() + 22
        while time.monotonic() < deadline:
            if not ready and node.count_publishers(args.topic):
                control.publish(String(data='{"mode":"headset"}'))
                ready = True
            rclpy.spin_once(node, timeout_sec=.05)
            if seen and seen[-1][1].pose.pose.position.x >= 12.24:
                break
            if proc and proc.poll() not in (None, 0):
                raise RuntimeError(f'publisher exited {proc.returncode}')
        if proc:
            assert proc.wait(timeout=3) == 0
        assert len(seen) > 310, f'only received {len(seen)} samples'
        moving = fixed = reset = False
        for _, msg in seen:
            assert msg.child_frame_id == 'quest_link'
            t = math.sqrt(msg.pose.pose.position.x)
            angle = math.pi/2 + t
            q = msg.pose.pose.orientation
            assert abs(abs(q.z * math.sin(angle/2) + q.w * math.cos(angle/2)) - 1) < 1e-8
            pose, twist = msg.pose.covariance, msg.twist.covariance
            assert all(math.isfinite(x) and x >= 0 for x in (*pose, *twist))
            assert all(pose[i] == twist[i] == 0 for i in range(36) if i % 7)
            if twist[0] == 1e6:
                assert msg.twist.twist.linear.x == 0 and pose[0] == .01
                reset |= msg.header.frame_id == 'quest_local_reset'
            else:
                assert abs(msg.twist.twist.linear.y + (2*t-.01) * math.sin(angle)) < 1e-8
                assert abs(msg.twist.twist.angular.z - 1) < 1e-8
                if .4 < t < 1.4:
                    assert pose[0] > .01 and pose[7] == .02 and twist[7] > .2
                    moving = True
                if pose[14] == .25:
                    assert list(pose[::7]) == [.01, .02, .25, .04, .05, .06]
                    assert list(twist[::7]) == [.1, .2, .3, .4, .5, .6]
                    fixed = True
        assert moving and fixed and reset, (moving, fixed, reset)
        gaps = [(b[0]-a[0])*1000 for a, b in zip(seen, seen[1:])]
        print(f'{len(seen)} samples, {1000/statistics.mean(gaps):.2f} Hz, '
              f'p95 gap {statistics.quantiles(gaps, n=100)[94]:.2f} ms, '
              'adaptive, live fixed override and segment reset passed', flush=True)
    finally:
        if proc and proc.poll() is None:
            proc.terminate()
            proc.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('publisher', nargs='?', help='interop_publisher, omit for an external device')
    parser.add_argument('--address', default='127.0.0.1')
    parser.add_argument('--peer', default='')
    parser.add_argument('--topic', default='/questnav_test/odom')
    parser.add_argument('--vendor', choices=['cyclone', 'fastdds'], default='cyclone')
    run(parser.parse_args())
