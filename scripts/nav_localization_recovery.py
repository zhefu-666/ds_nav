#!/usr/bin/env python3
"""Supervise the real-robot Livox, Point-LIO, GICP and dependent Nav2 launches."""

import argparse
from collections import deque
from copy import deepcopy
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage
import yaml


class LocalizationRecovery(Node):
    LINK_STABLE_SECONDS = 2.0
    SENSOR_START_SECONDS = 18.0
    SENSOR_LOST_SECONDS = 1.0
    MESSAGE_FRESH_SECONDS = 0.5
    TRUST_DELAY_SECONDS = 0.6
    RETRY_SECONDS = 2.0
    LINK_RECOVERY_XY_RADIUS_M = 0.6

    def __init__(self, config_path, carrier_file, log_dir, nav_args, temp_dir):
        super().__init__("nav_localization_recovery", enable_rosout=False)
        self.log = self.get_logger()
        self.config = yaml.safe_load(config_path.read_text())
        params = self.config["gicp_relocalization_node"]["ros__parameters"]
        if params["mode"] != "multi_guess" or params["multi_guess"].get("use_initial_xy") is not True:
            raise ValueError("recovery requires GICP multi_guess.use_initial_xy for confirmed-only TF")
        if params.get("map_frame", "map") != "map":
            raise ValueError("recovery expects the map frame used by the real navigation launch")
        self.initial_pose = list(params["initial_pose"])
        if len(self.initial_pose) != 6 or not all(math.isfinite(v) for v in self.initial_pose):
            raise ValueError("recovery requires six finite GICP initial_pose values")
        # Preserve package substitutions and all existing GICP acceptance parameters.
        self.recovery_config = temp_dir / "gicp.yaml"
        self.cloud_topic = params["source_cloud_topic"]
        self.carrier_file = carrier_file
        self.nav_args = list(nav_args)
        self.logs = {name: log_dir / f"ds_nav_{name}.log" for name in ("pointlio", "gicp", "nav2")}
        for path in self.logs.values():
            path.write_text("")
        self.children = {}
        self.carrier_since = None
        self.link_recovery_pending = False
        self.retry_at = 0.0
        self.gicp_retry_at = 0.0
        self.sensor_started = 0.0
        self.sensor_stamp = 0.0
        self.gicp_stamp = 0.0
        self.had_ready_cloud = False
        self.cloud_stamp = 0.0
        self.sparse_stamp = 0.0
        self.monitor_sparse = False
        self.source_subscription = None
        self.cloud_streak = 0
        self.odom_stamp = 0.0
        self.localized_at = None
        self.map_transform = None
        self.map_transform_at = None
        self.anchor_samples = deque()
        self.last_trusted_xy = None
        self.generation_xy = self.initial_pose[:2]
        self.nav_started = False

        if self.cloud_topic != "/cloud_registered":
            self.create_subscription(
                PointCloud2, "/cloud_registered", self.on_sparse_cloud, qos_profile_sensor_data)
        self.create_subscription(Odometry, "/aft_mapped_to_init", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(TFMessage, "/tf", self.on_tf, qos_profile_sensor_data)
        self.create_subscription(
            String, "/gicp_relocalization_node/localization_state", self.on_state,
            qos_profile_sensor_data)

    @staticmethod
    def stamp(header):
        return header.stamp.sec + header.stamp.nanosec * 1e-9

    def ros_seconds(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def fresh(self, stamp, now, epoch):
        return epoch <= stamp and -0.1 <= now - stamp <= self.MESSAGE_FRESH_SECONDS

    def on_cloud(self, message):
        if "pointlio" not in self.children or message.header.frame_id != "camera_init":
            return
        stamp = self.stamp(message.header)
        if message.width == 0 or message.height == 0 or not self.fresh(
                stamp, self.ros_seconds(), self.sensor_stamp):
            return
        if stamp <= self.cloud_stamp:
            return
        self.cloud_streak = self.cloud_streak + 1 if stamp - self.cloud_stamp <= 0.5 else 1
        self.cloud_stamp = stamp

    def on_sparse_cloud(self, message):
        if "pointlio" in self.children and message.header.frame_id == "camera_init":
            stamp = self.stamp(message.header)
            if (message.width and message.height and stamp > self.sparse_stamp and
                    self.fresh(stamp, self.ros_seconds(), self.sensor_stamp)):
                self.sparse_stamp = stamp

    def health_cloud_stamp(self):
        return self.sparse_stamp if self.monitor_sparse else self.cloud_stamp

    def on_odom(self, message):
        if "pointlio" not in self.children or message.header.frame_id != "camera_init":
            return
        stamp = self.stamp(message.header)
        now = self.ros_seconds()
        p = message.pose.pose.position
        if (stamp <= self.odom_stamp or not self.fresh(stamp, now, self.sensor_stamp) or
                not all(math.isfinite(v) for v in (p.x, p.y, p.z))):
            return
        self.odom_stamp = stamp
        if self.localization_ready(time.monotonic()) and self.fresh(
                self.health_cloud_stamp(), now, self.sensor_stamp):
            x, y, sin_yaw, cos_yaw = self.map_transform
            xy = (x + cos_yaw * p.x - sin_yaw * p.y, y + sin_yaw * p.x + cos_yaw * p.y)
            self.anchor_samples.append((time.monotonic(), xy))

    def on_tf(self, message):
        if "gicp" not in self.children:
            return
        now = self.ros_seconds()
        for transform in message.transforms:
            if (transform.header.frame_id != "map" or transform.child_frame_id != "camera_init" or
                    not self.fresh(self.stamp(transform.header), now, self.gicp_stamp)):
                continue
            t = transform.transform.translation
            q = transform.transform.rotation
            if not all(math.isfinite(v) for v in (t.x, t.y, q.x, q.y, q.z, q.w)):
                continue
            yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
            self.map_transform = (t.x, t.y, math.sin(yaw), math.cos(yaw))
            self.map_transform_at = time.monotonic()

    def on_state(self, message):
        if "gicp" in self.children:
            self.localized_at = time.monotonic() if message.data == "localized" else None

    def localization_ready(self, now):
        return (self.localized_at is not None and self.map_transform_at is not None and
                now - self.localized_at <= self.MESSAGE_FRESH_SECONDS and
                now - self.map_transform_at <= self.MESSAGE_FRESH_SECONDS)

    def command(self, name):
        if name == "pointlio":
            return ["ros2", "launch", "point_lio", "mixed_livox_pointlio_intra_process.launch.py"]
        if name == "gicp":
            return ["ros2", "launch", "icp_relocalization", "gicp_relocalization.launch.py",
                    f"gicp_config:={self.recovery_config}"]
        return ["ros2", "launch", "navi2", "navigation2.launch.py", *self.nav_args]

    def start_child(self, name):
        with self.logs[name].open("ab") as log_file:
            self.children[name] = subprocess.Popen(
                self.command(name), stdin=subprocess.DEVNULL, stdout=log_file,
                stderr=subprocess.STDOUT, start_new_session=True)
        self.log.info(f"Started {name}, PID {self.children[name].pid}")

    def stop_children(self, names):
        names = set(names)
        children = [self.children.pop(name) for name in self.children.copy() if name in names]
        for sig, grace in ((signal.SIGINT, 1.4), (signal.SIGTERM, 0.3), (signal.SIGKILL, 0.1)):
            living = []
            for child in children:
                child.poll()
                try:
                    os.killpg(child.pid, sig)
                    living.append(child)
                except ProcessLookupError:
                    pass
            if not living:
                return
            deadline = time.monotonic() + grace
            while living and time.monotonic() < deadline:
                for child in living.copy():
                    child.poll()
                    try:
                        os.killpg(child.pid, 0)
                    except ProcessLookupError:
                        living.remove(child)
                if living:
                    time.sleep(0.04)
            children = living

    def sensor_reset(self, reason):
        self.log.warning(f"{reason}; stopping GICP, Nav2 and the sensor container before recovery")
        self.stop_children(self.children)
        self.anchor_samples.clear()
        self.localized_at = self.map_transform_at = None
        self.map_transform = None
        self.cloud_stamp = self.sparse_stamp = self.odom_stamp = 0.0
        self.monitor_sparse = False
        if self.source_subscription is not None:
            self.destroy_subscription(self.source_subscription)
            self.source_subscription = None
        self.cloud_streak = 0
        self.had_ready_cloud = False
        self.nav_started = False
        self.retry_at = time.monotonic() + self.RETRY_SECONDS

    def advance(self):
        now = time.monotonic()
        try:
            carrier = self.carrier_file.read_text().strip()
        except OSError:
            carrier = None
        if carrier != "1":
            self.carrier_since = None
            if self.children:
                if carrier == "0":
                    self.link_recovery_pending = True
                self.sensor_reset("LiDAR Ethernet carrier lost")
            return
        if self.carrier_since is None:
            self.carrier_since = now
        if "pointlio" not in self.children:
            if now >= self.retry_at and now - self.carrier_since >= self.LINK_STABLE_SECONDS:
                self.generation_xy = self.last_trusted_xy or self.initial_pose[:2]
                self.sensor_stamp = self.ros_seconds()
                self.sensor_started = now
                self.source_subscription = self.create_subscription(
                    PointCloud2, self.cloud_topic, self.on_cloud, qos_profile_sensor_data)
                self.start_child("pointlio")
            return

        sensor = self.children["pointlio"]
        if sensor.poll() is not None:
            self.sensor_reset(f"Point-LIO/Livox launch exited ({sensor.returncode})")
            return

        wall = self.ros_seconds()
        cloud_stamp = self.health_cloud_stamp()
        ready = (self.cloud_streak >= 3 and self.fresh(cloud_stamp, wall, self.sensor_stamp) and
                 self.fresh(self.odom_stamp, wall, self.sensor_stamp))
        if not ready:
            if not self.had_ready_cloud and now - self.sensor_started >= self.SENSOR_START_SECONDS:
                self.sensor_reset("No fresh startup cloud and odometry")
            elif (self.had_ready_cloud and
                  wall - min(cloud_stamp, self.odom_stamp) >= self.SENSOR_LOST_SECONDS):
                self.sensor_reset("Cloud or odometry stopped updating")
            return

        self.had_ready_cloud = True
        if self.localization_ready(now):
            self.link_recovery_pending = False
            # Discard buffered updates from the moments immediately before a link or process failure.
            while self.anchor_samples and now - self.anchor_samples[0][0] >= self.TRUST_DELAY_SECONDS:
                _, self.last_trusted_xy = self.anchor_samples.popleft()
        else:
            self.anchor_samples.clear()

        gicp = self.children.get("gicp")
        if gicp is not None and gicp.poll() is not None:
            self.log.warning(f"GICP exited ({gicp.returncode}); waiting to restart localization")
            self.stop_children(("nav2", "gicp"))
            self.nav_started = False
            self.localized_at = self.map_transform_at = None
            self.map_transform = None
            self.anchor_samples.clear()
            self.gicp_retry_at = now + self.RETRY_SECONDS
            return
        if gicp is None and now >= self.gicp_retry_at:
            pose = list(self.initial_pose)
            pose[:2] = self.generation_xy
            config = deepcopy(self.config)
            params = config["gicp_relocalization_node"]["ros__parameters"]
            params["initial_pose"] = pose
            if self.link_recovery_pending:
                params.setdefault("initial_pose_guard", {})["max_translation_correction"] = (
                    self.LINK_RECOVERY_XY_RADIUS_M
                )
            self.recovery_config.write_text(yaml.safe_dump(config, sort_keys=False))
            self.gicp_stamp = self.ros_seconds()
            self.log.info(f"Cloud and odometry ready; starting GICP with XY ({pose[0]:.3f}, {pose[1]:.3f})")
            self.start_child("gicp")
            return
        if self.localization_ready(now):
            if (not self.monitor_sparse and self.cloud_topic != "/cloud_registered" and
                    self.fresh(self.sparse_stamp, wall, self.sensor_stamp)):
                # The full cloud is required for GICP readiness. Follow the smaller cloud after confirmation.
                self.monitor_sparse = True
                self.destroy_subscription(self.source_subscription)
                self.source_subscription = None
            if not self.nav_started:
                # The existing Nav2 launch loads planner_server into this generation of the shared container.
                self.start_child("nav2")
                self.nav_started = True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gicp-config", type=Path, required=True)
    parser.add_argument("--carrier-file", type=Path, default=Path("/sys/class/net/enp2s0/carrier"))
    parser.add_argument("--log-dir", type=Path, default=Path("/tmp"))
    parser.add_argument("--nav-args", nargs=argparse.REMAINDER)
    args = parser.parse_args()
    terminating = False

    def stop(_signal, _frame):
        nonlocal terminating
        terminating = True

    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    supervisor = None
    try:
        with tempfile.TemporaryDirectory(prefix="ds_nav_recovery_") as tmp:
            supervisor = LocalizationRecovery(
                args.gicp_config, args.carrier_file, args.log_dir, args.nav_args or (), Path(tmp))
            try:
                while not terminating and rclpy.ok():
                    rclpy.spin_once(supervisor, timeout_sec=0.04)
                    supervisor.advance()
            finally:
                supervisor.stop_children(supervisor.children)
                supervisor.destroy_node()
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
