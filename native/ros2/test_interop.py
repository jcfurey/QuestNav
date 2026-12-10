"""Exercise the host build of the Unity plugin with an actual ROS 2 subscriber."""
import argparse
import ctypes
import math
import os
import statistics
import subprocess
import sys
import time


def publish(library, domain, address, topic):
    plugin = ctypes.CDLL(library)
    diagonal = ctypes.c_double * 6
    sample = ctypes.c_double * 8
    plugin.qn_open.argtypes = [ctypes.c_int, ctypes.c_char_p, ctypes.c_char_p, ctypes.c_int,
                               diagonal, diagonal]
    plugin.qn_write.argtypes = [ctypes.c_char_p, ctypes.c_char_p, sample, ctypes.c_int]
    assert plugin.qn_open(domain, address.encode(), topic.encode(), 1,
                          diagonal(.01, .02, .03, .04, .05, .06), diagonal(.1, .2, .3, .4, .5, .6)) == 0
    try:
        deadline = time.monotonic() + 8
        while not plugin.qn_readers() and time.monotonic() < deadline:
            time.sleep(.02)
        assert plugin.qn_readers(), 'DDS subscriber did not match'
        start = time.monotonic()
        for i in range(501):
            t = i / 100
            angle = math.pi / 2 + t
            pose = sample(t, t, 0, 0, 0, 0, math.sin(angle / 2), math.cos(angle / 2))
            parent = b'quest_local_test' if i < 450 else b'quest_local_reset'
            assert plugin.qn_write(parent, b'quest_link', pose, i in (0, 450)) == 0
            time.sleep(max(0, start + (i + 1) / 100 - time.monotonic()))
        time.sleep(.15)
    finally:
        plugin.qn_close()


def subscribe(args):
    import rclpy
    from nav_msgs.msg import Odometry

    rclpy.init()
    node = rclpy.create_node('questnav_wire_test')
    seen = []

    def receive(message):
        seen.append((time.monotonic(), time.time_ns(), message))

    node.create_subscription(Odometry, args.topic, receive, 20)
    proc = subprocess.Popen([sys.executable, __file__, *sys.argv[1:], '--publish'])
    try:
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline and (proc.poll() is None or not seen):
            rclpy.spin_once(node, timeout_sec=.05)
        assert proc.wait(timeout=2) == 0
        assert len(seen) > 450, f'only {len(seen)} messages'
        ages = []
        reset_seen = False
        for _, received, msg in seen:
            assert msg.child_frame_id == 'quest_link'
            assert list(msg.pose.covariance[::7]) == [.01, .02, .03, .04, .05, .06]
            assert msg.pose.covariance[1] == 0
            t = msg.pose.pose.position.x
            q = msg.pose.pose.orientation
            assert abs(q.z - math.sin((math.pi / 2 + t) / 2)) < 1e-8
            if msg.twist.covariance[0] == 1e6:
                reset_seen |= msg.header.frame_id == 'quest_local_reset'
                assert msg.twist.twist.linear.x == 0
            else:
                assert list(msg.twist.covariance[::7]) == [.1, .2, .3, .4, .5, .6]
                assert abs(msg.twist.twist.linear.y + math.sin(math.pi / 2 + t)) < 1e-8
                assert abs(msg.twist.twist.angular.z - 1) < 1e-8
            stamp = msg.header.stamp
            ages.append((received - stamp.sec * 10**9 - stamp.nanosec) / 1e6)
        assert reset_seen
        rate = (len(seen) - 1) / (seen[-1][0] - seen[0][0])
        print(f'{len(seen)} samples, {rate:.2f} Hz, same-host synthetic stamp to callback '
              f'{statistics.median(ages):.2f} ms median, {statistics.quantiles(ages, n=100)[94]:.2f} ms p95')
    finally:
        if proc.poll() is None:
            proc.terminate()
            proc.wait()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('library')
    parser.add_argument('--address', default='127.0.0.1')
    parser.add_argument('--topic', default='/questnav_test/odom')
    parser.add_argument('--publish', action='store_true', help=argparse.SUPPRESS)
    args = parser.parse_args()
    if args.publish:
        publish(args.library, int(os.environ['ROS_DOMAIN_ID']), args.address, args.topic)
    else:
        subscribe(args)
