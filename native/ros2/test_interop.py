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


def verify_odometry(args, seen):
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


def verify_outputs(args, seen, headset, grips):
    odom = args.headset_output != 'pose'
    stamped = args.headset_output != 'odom'
    assert (len(seen) > 310 if odom else not seen), len(seen)
    assert (len(headset) > 310 if stamped else not headset), len(headset)
    if odom:
        verify_odometry(args, seen)

    # Match by segment and acquisition time, independent of callback order.
    def key(m):
        return m.header.frame_id, m.header.stamp.sec, m.header.stamp.nanosec

    frames = {}
    for name, samples in [('odom', seen), ('pose', headset)]:
        indices = []
        for _, m in samples:
            pose = m.pose.pose if name == 'odom' else m.pose
            t = math.sqrt(pose.position.x)
            index = round(100 * t)
            assert abs(index / 100 - t) < 1e-9
            assert m.header.frame_id == ('quest_local_test' if index < 300 else 'quest_local_reset')
            angle = math.pi/2 + t
            q = pose.orientation
            assert abs(abs(q.z * math.sin(angle/2) + q.w * math.cos(angle/2)) - 1) < 1e-8
            assert frames.setdefault(index, (key(m), pose)) == (key(m), pose), (name, index)
            indices.append(index)
        assert indices == sorted(set(indices))
        if args.strict and samples:
            assert indices == list(range(351)), (name, sorted(set(range(351)) - set(indices)))
    assert len({item[0] for item in frames.values()}) == len(frames)
    if args.headset_output == 'both':
        assert len(seen) + len(headset) - len(frames) > 300
    for hand, messages in grips.items():
        if args.no_controllers:
            assert not messages
            continue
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
            if index in frames:
                assert key(m) == frames[index][0], (hand, index)
        assert indices == sorted(set(indices))
        assert indices[0] < min(missing) and indices[-1] > 300
        assert messages[-1].header.frame_id == 'quest_local_reset'
        if args.strict:
            expected = set(range(351)) - missing
            assert set(indices) == expected, (hand, sorted(expected - set(indices)))
    samples = seen or headset
    gaps = [(b[0]-a[0])*1000 for a, b in zip(samples, samples[1:])]
    print(f'{len(seen)} odom, {len(headset)} headset, '
          f'{len(grips["left"])} left, {len(grips["right"])} right, '
          f'{1000/statistics.mean(gaps):.2f} Hz, '
          f'p95 gap {statistics.quantiles(gaps, n=100)[94]:.2f} ms', flush=True)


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
    headset = []
    head_topic = '/questnav_test/headset/pose'
    node.create_subscription(PoseStamped, head_topic,
                             lambda m: headset.append((time.monotonic(), m)), sensor_qos)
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
                str(int(os.getenv('ROS_DISTRO') == 'humble')),
                args.headset_output, str(int(not args.no_controllers))])
        deadline = time.monotonic() + 22
        checked = False
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if not checked and max(len(seen), len(headset)) > 150:
                assert node.count_publishers(args.topic) == int(args.headset_output != 'pose')
                assert node.count_subscribers(args.topic + suffix) == int(args.headset_output != 'pose')
                assert node.count_publishers(head_topic) == int(args.headset_output != 'odom')
                for hand in grips:
                    topic = f'/questnav_test/{hand}_controller/pose'
                    assert node.count_publishers(topic) == int(not args.no_controllers)
                checked = True
            if ((args.headset_output == 'pose' or
                 (seen and seen[-1][1].pose.pose.position.x >= 12.24)) and
                    (args.headset_output == 'odom' or
                     (headset and headset[-1][1].pose.position.x >= 12.24)) and
                    (args.no_controllers or all(items and items[-1].pose.position.x >= 3.5
                                                for items in grips.values()))):
                break
            if (seen or headset) and time.monotonic() - (seen or headset)[-1][0] > 1:
                break
            if proc and proc.poll() not in (None, 0):
                raise RuntimeError(f'publisher exited {proc.returncode}')
        if proc:
            assert proc.wait(timeout=3) == 0
        assert checked
        verify_outputs(args, seen, headset, grips)
    finally:
        if proc and proc.poll() is None:
            proc.terminate()
            proc.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('publisher', nargs='?', help='interop_publisher, omit for an external device')
    parser.add_argument('--headset-output', choices=['odom', 'both', 'pose'], default='odom')
    parser.add_argument('--no-controllers', action='store_true')
    parser.add_argument('--strict', action='store_true', help='require every deterministic sample')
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
