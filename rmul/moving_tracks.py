"""Bounded planar cluster tracking for registered, world-frame lidar points."""
import math
import numpy as np
from scipy.optimize import linear_sum_assignment
from scipy.spatial import cKDTree


def clusters(points):
    # Bound the neighbour graph by quantizing to 8 cm cells before flood fill.
    xy = points[np.isfinite(points).all(axis=1), :2]
    if not len(xy):
        return []
    cells, counts = np.unique(np.floor(xy / 0.08).astype(np.int64), axis=0, return_counts=True)
    if len(cells) > 16000:
        return []
    centers = (cells + 0.5) * 0.08
    tree = cKDTree(centers)
    seen = set()
    result = []
    for i in range(len(cells)):
        if i in seen:
            continue
        group = [i]
        seen.add(i)
        for k in group:
            for n in tree.query_ball_point(centers[k], 0.19):
                if n not in seen:
                    group.append(n)
                    seen.add(n)
        if len(group) < 3 or counts[group].sum() < 6:
            continue
        pts = centers[group]
        # Reject long, nearly linear wall returns independent of their heading.
        spread = np.linalg.eigvalsh(np.cov(pts.T))
        if spread[1] > 0.035 and spread[0] < 0.025 * spread[1]:
            continue
        center = (pts.max(axis=0) + pts.min(axis=0)) / 2
        radius = np.linalg.norm(pts - center, axis=1).max()
        if 0.07 <= radius <= 0.65:
            result.append((center, max(0.30, radius + 0.04)))
    return result


class Tracker:
    """One tracker per frame. State stores the last measurement, not a coasted position."""

    def __init__(self):
        self.tracks = {}
        self.serial = 0
        self.movers = set()
        self.history = {}
        self.stamp = None

    def update(self, detections, stamp):
        if self.stamp is not None and stamp <= self.stamp:
            if stamp == self.stamp:
                return []
            self.tracks.clear()
        self.stamp = stamp
        self.tracks = {i: r for i, r in self.tracks.items() if stamp - r[2] < 0.25}
        self.movers.intersection_update(self.tracks)
        self.history = {k: h for k, h in self.history.items() if k in self.tracks}
        keys = list(self.tracks)
        detections = detections[:64]
        cost = np.full((len(keys), len(detections)), 1e5)
        for i, key in enumerate(keys):
            p, v, last, radius, hits = self.tracks[key]
            dt = stamp - last
            for j, (z, r) in enumerate(detections):
                d = math.dist(p + v * dt, z)
                if d <= 0.17 + dt * (6 if hits < 3 else 2):
                    cost[i, j] = d + abs(radius - r)
        used = set()
        for i, j in zip(*linear_sum_assignment(cost)):
            if cost[i, j] >= 1e5:
                continue
            key = keys[i]
            p, v, last, radius, hits = self.tracks[key]
            z, r = detections[j]
            dt = stamp - last
            gain = min(0.8, dt / 0.16)
            filtered = p + dt * v + 0.7 * (z - p - dt * v)
            velocity = v + gain * (filtered - p - dt * v) / dt
            if np.linalg.norm(velocity) > 6:
                continue
            self.tracks[key] = (filtered, velocity, stamp, r, hits + 1)
            used.add(j)
        for j, (p, r) in enumerate(detections):
            if j not in used and len(self.tracks) < 64:
                self.serial += 1
                self.tracks[self.serial] = (np.asarray(p), np.zeros(2), stamp, r, 1)
        out = []
        for key, (p, v, last, r, hits) in self.tracks.items():
            age = stamp - last
            history = self.history.setdefault(key, [])
            if age == 0:
                history.append((stamp, p))
            while history and stamp - history[0][0] > 0.85:
                history.pop(0)
            # Quantization and changing visible surfaces can give a stationary cluster apparent speed.
            if (
                hits >= 3
                and history
                and math.dist(history[0][1], p) >= 0.105
                and np.linalg.norm(v) > 0.08
            ):
                self.movers.add(key)
            if key in self.movers:
                out.append((key, p + v * age, v, r, min(1.0, hits / 5) * (1 - age / 0.25)))
        return sorted(out, key=lambda row: -row[4])[:16]


def detect_cloud(msg, rot, offset, origin):
    from sensor_msgs_py.point_cloud2 import read_points

    raw = read_points(msg, field_names=['x', 'y', 'z'], skip_nans=True)
    xyz = np.column_stack([raw[k] for k in 'xyz']) @ rot.T + offset
    rel = xyz - origin
    dist = np.hypot(rel[:, 0], rel[:, 1])
    band = (dist > 0.55) & (dist < 8) & (rel[:, 2] > 0.08) & (rel[:, 2] < 0.55)
    roi = xyz[band]
    detections = clusters(roi)
    detections.sort(key=lambda z: math.dist(z[0], origin[:2]))
    return detections


def main():
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.executors import ExternalShutdownException
    from rclpy.time import Time
    from tf2_ros import Buffer, TransformListener, TransformException
    from scipy.spatial.transform import Rotation
    from sensor_msgs.msg import PointCloud2, PointCloud, ChannelFloat32
    from geometry_msgs.msg import Point32

    rclpy.init()
    node = rclpy.create_node('lidar_motion_tracker')
    frame = node.declare_parameter('planning_frame', 'map').value
    base = node.declare_parameter('base_frame', 'base_footprint').value
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    tracker = Tracker()
    pub = node.create_publisher(PointCloud, 'dynamic_tracks', qos_profile_sensor_data)

    def transform(source, stamp):
        tf = buffer.lookup_transform(frame, source, stamp).transform
        q, t = tf.rotation, tf.translation
        return Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix(), np.array([t.x, t.y, t.z])

    def callback(msg):
        stamp = Time.from_msg(msg.header.stamp)
        if stamp.nanoseconds <= 0:
            return
        try:
            rot, offset = transform(msg.header.frame_id, stamp)
            _, origin = transform(base, stamp)
        except TransformException:
            return
        detections = detect_cloud(msg, rot, offset, origin)
        tracks = tracker.update(detections, stamp.nanoseconds * 1e-9)
        cloud = PointCloud()
        cloud.header.stamp = msg.header.stamp
        cloud.header.frame_id = frame
        cloud.channels = [ChannelFloat32(name=k) for k in ('vx', 'vy', 'radius', 'confidence')]
        for _, p, v, r, confidence in tracks:
            cloud.points.append(Point32(x=float(p[0]), y=float(p[1])))
            for ch, value in zip(cloud.channels, (*v, r, confidence)):
                ch.values.append(float(value))
        pub.publish(cloud)

    node.create_subscription(PointCloud2, 'cloud_registered_full', callback, qos_profile_sensor_data)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
