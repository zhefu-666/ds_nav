"""Offline motion benchmarks, optional loopback ROS cloud test via --ros."""
import math
import os
import sys
import time
import unittest

import numpy as np

from rmul.moving_tracks import Tracker, clusters
from rmul.navigation_bench import crossing, scan, terrain


class MotionTests(unittest.TestCase):
    def test_two_targets(self):
        tr = Tracker()
        for i in range(15):
            t = 0.05 * i
            points = scan([(t, 1.0), (1 - t, -1.0)])
            tracks = tr.update(clusters(points), t)
        self.assertEqual(len(tracks), 2)
        for key, p, v, r, c in tracks:
            self.assertLess(abs(v[0] - np.sign(p[1])), 0.25)
        self.assertEqual(len(tr.update([], 0.8)), 2)
        self.assertEqual(tr.update([], 1.0), [])
        self.assertEqual(tr.update([], 0.0), [])

    def test_wall_and_stop(self):
        wall = np.array([(x, 1.0, 0.2) for x in np.linspace(0, 1.1, 64)])
        self.assertEqual(clusters(wall), [])
        tr = Tracker()
        for i in range(40):
            out = tr.update([((min(i, 10) * 0.05, 1.0), 0.3)], i * 0.05)
        self.assertEqual(len(out), 1)
        self.assertLess(np.linalg.norm(out[0][2]), 0.01)

    def test_terrain(self):
        report = terrain()
        for name, label in report['profiles'].items():
            self.assertEqual(name, label)
        self.assertTrue(report['tunnels'])
        for gap in report['tunnels']:
            self.assertLess(gap['standing_m'], 0)
            self.assertGreater(gap['folded_m'], 0)

    def test_traffic(self):
        for case in ('empty', 'cross', 'head_on', 'stop', 'four'):
            row, _ = crossing(case, True)
            self.assertTrue(row['arrived'] and not row['contact_proxy'], case)


def loopback():
    import subprocess

    os.environ.update(ROS_DOMAIN_ID='173', ROS_LOCALHOST_ONLY='1')
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import PointCloud2, PointCloud
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header

    rclpy.init(args=[])
    node = rclpy.create_node('motion_loopback')
    pub = node.create_publisher(PointCloud2, 'cloud_registered_full', qos_profile_sensor_data)
    results = []
    node.create_subscription(PointCloud, 'dynamic_tracks', results.append, qos_profile_sensor_data)
    proc = subprocess.Popen(
        [sys.executable, '-B', '-m', 'rmul.moving_tracks', '--ros-args', '-p', 'base_frame:=map']
    )
    try:
        start = time.monotonic()
        while pub.get_subscription_count() == 0 and time.monotonic() - start < 6:
            rclpy.spin_once(node, timeout_sec=0.1)
        for i in range(24):
            stamp = node.get_clock().now().to_msg()
            cloud = create_cloud_xyz32(
                Header(stamp=stamp, frame_id='map'), scan([(1 + i * 0.05, 1.0)]).tolist()
            )
            pub.publish(cloud)
            deadline = time.monotonic() + 0.05
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=max(0.0, deadline - time.monotonic()))
        valid = [m for m in results if len(m.points) == 1 and m.header.frame_id == 'map']
        assert len(valid) >= 8 and [c.name for c in valid[-1].channels] == [
            'vx',
            'vy',
            'radius',
            'confidence',
        ]
        vx = valid[-1].channels[0].values[0]
        print(len(valid), 'track frames, vx=', vx)
        assert math.isclose(vx, 1, abs_tol=0.35)
    finally:
        proc.terminate()
        proc.wait(timeout=5)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    if '--ros' in sys.argv:
        loopback()
    else:
        unittest.main()
