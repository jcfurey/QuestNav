"""Exercise the native Quest wire endpoints with a real rclpy subscriber and control writer."""

import argparse
import json
import math
import os
import statistics
import subprocess
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import String


def run(args):
    rclpy.init()
    node = rclpy.create_node('questnav_wire_test')
    seen = []
    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)
    suffix = '/covariance_config' if len(args.topic) <= 235 else '/c'
    control = node.create_publisher(String, args.topic + suffix, qos)
    # The native reader must retrieve the retained value as a late joiner.
    control.publish(String(data='{"mode":"headset"}'))
    switched = False

    def receive(msg):
        nonlocal switched
        seen.append((time.monotonic(), msg))
        if msg.pose.pose.position.x > 2.25 and not switched:
            control.publish(String(data=json.dumps(dict(
                mode='fixed', poseVariance=[.01, .02, .25, .04, .05, .06],
                twistVariance=[.1, .2, .3, .4, .5, .6]))))
            switched = True

    reliability = ReliabilityPolicy.BEST_EFFORT if args.best_effort else ReliabilityPolicy.RELIABLE
    sensor_qos = QoSProfile(depth=20, reliability=reliability)
    node.create_subscription(Odometry, args.topic, receive, sensor_qos)
    grips = {'left': [], 'right': []}
    for hand, messages in grips.items():
        node.create_subscription(PoseStamped, f'/questnav_test/{hand}_controller/pose',
                                 messages.append, sensor_qos)
    proc = None
    try:
        if args.publisher:
            proc = subprocess.Popen([
                args.publisher, os.getenv('ROS_DOMAIN_ID', '0'), args.address,
                args.topic, args.vendor, args.peer, str(int(not args.best_effort)),
                str(args.port), str(int(args.protocol == 'udp')),
                str(int(os.getenv('ROS_DISTRO') == 'humble'))])
        deadline = time.monotonic() + 22
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if (seen and seen[-1][1].pose.pose.position.x >= 12.24
                    and all(items and items[-1].pose.position.x >= 3.5 for items in grips.values())):
                break
            if seen and time.monotonic() - seen[-1][0] > 1:
                break
            if proc and proc.poll() not in (None, 0):
                raise RuntimeError(f'publisher exited {proc.returncode}')
        if proc:
            assert proc.wait(timeout=3) == 0
        assert len(seen) > 310, f'only received {len(seen)} samples'
        moving = fixed = reset = recovered = False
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
                if math.isclose(t, .70):
                    assert list(twist[::7]) == [1e6] * 6
                    assert list(pose[::7]) == [.01, .02, .03, .04, .05, .06]
                    recovered = True
                reset |= msg.header.frame_id == 'quest_local_reset'
            else:
                assert not math.isclose(t, .70)
                assert abs(msg.twist.twist.linear.y + (2*t-.01) * math.sin(angle)) < 1e-8
                assert abs(msg.twist.twist.angular.z - 1) < 1e-8
                if .4 < t < 1.4 and not math.isclose(t, .71):
                    assert pose[0] > .01 and pose[7] == .02 and twist[7] > .2
                    moving = True
                if pose[14] == .25:
                    assert list(pose[::7]) == [.01, .02, .25, .04, .05, .06]
                    assert list(twist[::7]) == [.1, .2, .3, .4, .5, .6]
                    fixed = True
        assert moving and fixed and reset, (moving, fixed, reset)
        if args.publisher and not args.best_effort:
            assert recovered, 'missing first pose after invalid input'
        headers = {round(100 * math.sqrt(m.pose.pose.position.x)): m.header for _, m in seen}
        for hand, messages in grips.items():
            left = hand == 'left'
            missing = set(range(40, 60)) | {100, 102} if left else set(range(160, 180)) | {101}
            assert len(messages) > 285, (hand, len(messages))
            indices = []
            for m in messages:
                p, q = m.pose.position, m.pose.orientation
                index = round(100 * p.x)
                indices.append(index)
                assert index not in missing
                assert (p.y, p.z) == (.25 if left else -.25, .5)
                assert (q.x, q.y, q.z, q.w) == ((0, 0, 0, 1) if left else (.5, -.5, .5, -.5))
                if index in headers:
                    assert m.header == headers[index], (hand, index)
            assert indices == sorted(set(indices))
            assert indices[0] < min(missing) and indices[-1] > 300
            assert messages[-1].header.frame_id == 'quest_local_reset'
        gaps = [(b[0]-a[0])*1000 for a, b in zip(seen, seen[1:])]
        print(f'{len(seen)} samples, {len(grips["left"])} left and {len(grips["right"])} right, '
              f'{1000/statistics.mean(gaps):.2f} Hz, '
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
    parser.add_argument('--vendor', choices=['cyclone', 'fastdds', 'zenoh'], default='cyclone')
    parser.add_argument('--best-effort', action='store_true')
    parser.add_argument('--port', type=int)
    parser.add_argument('--protocol', choices=['tcp', 'udp'])
    options = parser.parse_args()
    if options.port is None:
        options.port = 7447 if options.vendor == 'zenoh' else 5100
    if options.protocol is None:
        options.protocol = 'tcp' if options.vendor == 'zenoh' else 'udp'
    run(options)
