"""Score recorded H08 crossing clouds against fixture truth, never feeding truth to tracking."""
import argparse
import sqlite3
import time
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
from tf2_msgs.msg import TFMessage
from sensor_msgs.msg import PointCloud2
from rmul.moving_tracks import Tracker, detect_cloud


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('bag', type=Path)
    args = ap.parse_args()
    db = sqlite3.connect(args.bag.resolve().as_uri() + '?mode=ro', uri=True)

    def read(name, kind):
        for (raw,) in db.execute(
            'select data from messages join topics on topics.id=topic_id where name=? order by timestamp',
            (name,),
        ):
            yield deserialize_message(raw, kind)

    def stamp(m):
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def transforms(topic, child, parent):
        return [
            tr
            for msg in read(topic, TFMessage)
            for tr in msg.transforms
            if tr.child_frame_id == child and tr.header.frame_id == parent
        ]

    def xyz(p):
        return np.array([p.x, p.y, p.z])

    tf = transforms('/tf', 'camera_init', 'map')
    truth = transforms('/assessment/algorithm_crossing_pose', 'algorithm_bench_cross', 'default')
    odom = [m for m in read('/sim/base_odom', Odometry) if m.header.frame_id == 'camera_init']
    if not (tf and truth and odom):
        raise ValueError('expected H08 map TF, fixture and base odometry')
    tf.sort(key=stamp)
    times = np.array(list(map(stamp, tf)))
    ot = np.array(list(map(stamp, odom)))
    gt = np.array(list(map(stamp, truth)))
    tracker = Tracker()
    rows = []
    for m in read('/cloud_registered_full', PointCloud2):
        t = stamp(m)
        i = np.searchsorted(times, t, side='right') - 1
        j = np.argmin(abs(ot - t))
        if i < 0 or abs(ot[j] - t) > 0.05 or m.header.frame_id != 'camera_init':
            continue
        tr = tf[i].transform
        q = tr.rotation
        rot = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
        offset = xyz(tr.translation)
        origin = rot @ xyz(odom[j].pose.pose.position) + offset
        start = time.perf_counter()
        det = detect_cloud(m, rot, offset, origin)
        tracks = tracker.update(det, t)
        ms = (time.perf_counter() - start) * 1000
        k = np.argmin(abs(gt - t))
        if abs(gt[k] - t) > 0.06:
            continue
        pos = xyz(truth[k].transform.translation)[:2]
        distances = [np.linalg.norm(r[1] - pos) for r in tracks]
        rows.append(
            (
                len(tracks),
                min(distances, default=99) < 0.35,
                ms,
                min((np.linalg.norm(p - pos) for p, _ in det), default=99) < 0.35,
            )
        )
    if not rows:
        raise ValueError('no aligned frames')
    counts, matched, ms, detected = np.array(rows).T
    print(
        json.dumps(
            dict(
                frames=len(rows),
                detected=int(detected.sum()),
                matched=int(matched.sum()),
                unmatched_outputs=int(counts.sum() - matched.sum()),
                p95_ms=np.percentile(ms, 95),
            )
        )
    )


if __name__ == '__main__':
    main()
