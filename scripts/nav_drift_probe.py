"""Run the installed GICP node on isolated synthetic clouds. No vehicle or reset commands."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import subprocess
import time

import numpy as np
import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    out = args.output.resolve()
    out.mkdir(parents=True)
    root = Path(__file__).resolve().parents[1]
    exe = root / 'install/icp_relocalization/lib/icp_relocalization/gicp_node'
    cfg = root / 'src/simulation_integration/huananhu_sim_bringup/config/gicp_sim.yaml'
    params = yaml.safe_load(cfg.read_text())['gicp_relocalization_node']['ros__parameters']
    params.update(
        initial_pose=[0.0] * 6,
        target_pcd_file=str(out / 'prior.pcd'),
        source_cloud_topic='/bench/cloud',
        enable_continuous_relocalization=True,
    )
    params['results']['path'] = str(out / 'alignment.csv')
    (out / 'probe.yaml').write_text(yaml.safe_dump({'/**': {'ros__parameters': params}}))
    rng = np.random.default_rng(27)
    xyz = rng.uniform([-4, -3, 0], [4, 3, 1.5], (2000, 3))
    for i, wall in enumerate([-3, 2, -2, 1.5, 0]):
        xyz[i * 400 : (i + 1) * 400, i // 2] = wall
    xyz = xyz.astype('f4')
    with (out / 'prior.pcd').open('wb') as f:
        f.write(
            b'VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH 2000\nHEIGHT 1\nPOINTS 2000\nDATA binary\n'
        )
        f.write(xyz.tobytes())
    xyz = (xyz + rng.normal(0, 0.003, xyz.shape)).astype("f4")
    angle = math.radians(55.4)
    c, s = math.cos(angle), math.sin(angle)
    shifted = (xyz @ np.array([[c, s, 0], [-s, c, 0], [0, 0, 1]]) + [1.09, 0, 0]).astype('f4')
    os.environ.update(ROS_LOCALHOST_ONLY='1', ROS_DOMAIN_ID='172', OMP_NUM_THREADS='2')
    import rclpy
    from sensor_msgs.msg import PointCloud2
    from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
    from std_msgs.msg import Header

    rclpy.init(args=[])
    node = rclpy.create_node('ds_drift_probe')
    pub = node.create_publisher(PointCloud2, '/bench/cloud', 1)
    with (out / 'node.log').open('w') as log:
        proc = subprocess.Popen(
            [exe, '--ros-args', '--params-file', out / 'probe.yaml', '-r', '/tf:=/bench/tf'],
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        try:
            start = time.monotonic()
            injected = None
            while time.monotonic() - start < 12 or injected is not None:
                if proc.poll() is not None:
                    raise RuntimeError('see node.log')
                path = out / 'alignment.csv'
                rows = list(csv.DictReader(path.read_text().splitlines())) if path.exists() else []
                if injected is None and any(r['localized'] == '1' for r in rows):
                    injected = node.get_clock().now().nanoseconds * 1e-9
                now = node.get_clock().now()
                if injected and now.nanoseconds * 1e-9 - injected >= 5:
                    break
                sample = shifted if injected is not None else xyz
                cloud = create_cloud_xyz32(
                    Header(frame_id="camera_init"),
                    (sample + rng.normal(0, 0.008, sample.shape)).tolist(),
                )
                cloud.header.stamp = now.to_msg()
                pub.publish(cloud)
                rclpy.spin_once(node, timeout_sec=0.08)
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
            node.destroy_node()
            rclpy.shutdown()
    if not injected:
        raise RuntimeError('baseline did not localize, see node.log')
    after = [
        r for r in rows if float(r["cloud_time"]) >= injected and float(r["ros_time"]) <= injected + 5
    ]
    good = 0
    recovered = None
    for r in after:
        error = math.hypot(float(r['x']) + 1.09 * c, float(r['y']) - 1.09 * s)
        yaw = abs(math.remainder(float(r['yaw']) + angle, math.tau))
        good = good + 1 if r['localized'] == '1' and error < 0.1 and yaw < 0.1 else 0
        if good >= 3:
            recovered = float(r['ros_time']) - injected
            break
    report = dict(
        injected=injected,
        translation_m=1.09,
        yaw_deg=55.4,
        post_samples=len(after),
        recovery_s=recovered,
        window_s=5,
        recovered=recovered is not None,
    )
    (out / 'metrics.json').write_text(json.dumps(report, indent=2))
    print(report)
    if not after:
        raise RuntimeError('no post-injection registration samples')


if __name__ == '__main__':
    main()
