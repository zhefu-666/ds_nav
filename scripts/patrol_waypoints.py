#!/usr/bin/env python3
import argparse
import math
import signal
import sys
import time
from pathlib import Path

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.node import Node


def yaw_to_quat(yaw_rad: float):
    half = 0.5 * yaw_rad
    return 0.0, 0.0, math.sin(half), math.cos(half)


def load_waypoints(path: Path):
    data = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(data, dict) or not data.get("waypoints"):
        raise ValueError(f"No waypoints found in {path}")
    frame_id = data.get("frame_id", "map")
    default_wait = float(data.get("wait_sec", 0.5))
    points = []
    for idx, wp in enumerate(data["waypoints"], start=1):
        if "yaw_deg" in wp:
            yaw = math.radians(float(wp["yaw_deg"]))
        else:
            yaw = float(wp.get("yaw_rad", 0.0))
        points.append({
            "name": str(wp.get("name", f"P{idx}")),
            "frame_id": str(wp.get("frame_id", frame_id)),
            "x": float(wp["x"]),
            "y": float(wp["y"]),
            "z": float(wp.get("z", 0.0)),
            "yaw": yaw,
            "wait_sec": float(wp.get("wait_sec", default_wait)),
        })
    return points


class PatrolNode(Node):
    def __init__(self, waypoints, loops: int, wait_override, retry_limit: int):
        super().__init__("ds_nav_patrol_runner")
        self.waypoints = waypoints
        self.loops = loops
        self.wait_override = wait_override
        self.retry_limit = retry_limit
        self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.active_goal_handle = None
        self.stop_requested = False

    def request_stop(self):
        self.stop_requested = True
        if self.active_goal_handle is not None:
            try:
                self.active_goal_handle.cancel_goal_async()
            except Exception:
                pass

    def make_goal_msg(self, wp) -> NavigateToPose.Goal:
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = wp["frame_id"]
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x = wp["x"]
        pose.pose.position.y = wp["y"]
        pose.pose.position.z = wp["z"]
        qx, qy, qz, qw = yaw_to_quat(wp["yaw"])
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        goal.pose = pose
        return goal

    def wait_future(self, future, timeout_sec=None):
        start = time.monotonic()
        while rclpy.ok() and not future.done():
            if self.stop_requested:
                return False
            rclpy.spin_once(self, timeout_sec=0.1)
            if timeout_sec is not None and (time.monotonic() - start) >= timeout_sec:
                return False
        return future.done()

    def sleep_interruptible(self, seconds: float):
        if seconds <= 0:
            return
        end = time.monotonic() + seconds
        while rclpy.ok() and not self.stop_requested and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.1, end - time.monotonic()))

    def send_and_wait(self, wp) -> bool:
        goal_msg = self.make_goal_msg(wp)
        self.get_logger().info(
            f"前往 {wp['name']}: x={wp['x']:.4f}, y={wp['y']:.4f}, yaw={math.degrees(wp['yaw']):.1f}°"
        )
        send_future = self.client.send_goal_async(goal_msg)
        if not self.wait_future(send_future, timeout_sec=10.0):
            self.get_logger().warning(f"{wp['name']} 发送目标超时或被中断")
            return False
        goal_handle = send_future.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().warning(f"{wp['name']} 目标被 Nav2 拒绝")
            return False

        self.active_goal_handle = goal_handle
        try:
            result_future = goal_handle.get_result_async()
            if not self.wait_future(result_future):
                return False
            status = result_future.result().status
            if status == GoalStatus.STATUS_SUCCEEDED:
                self.get_logger().info(f"到达 {wp['name']} (SUCCEEDED)")
                return True
            self.get_logger().warning(f"{wp['name']} 未到达，status={status}")
            return False
        finally:
            self.active_goal_handle = None

    def run(self, start_index: int = 1):
        self.get_logger().info("等待 /navigate_to_pose action server...")
        while rclpy.ok() and not self.stop_requested:
            if self.client.wait_for_server(timeout_sec=1.0):
                break
        if self.stop_requested or not rclpy.ok():
            return

        loop_idx = 0
        total = len(self.waypoints)
        first_offset = max(0, min(start_index - 1, total - 1))
        self.get_logger().info(
            f"开始巡航: 共 {total} 个航点, 起始点={self.waypoints[first_offset]['name']}, "
            f"圈数={'无限循环' if self.loops == 0 else self.loops}"
        )

        while rclpy.ok() and not self.stop_requested:
            loop_idx += 1
            self.get_logger().info(f"=== 第 {loop_idx} 圈 ===")
            start = first_offset if loop_idx == 1 else 0
            for idx, wp in enumerate(self.waypoints[start:], start=start):
                if self.stop_requested:
                    break
                ok = False
                for attempt in range(1, self.retry_limit + 2):
                    if self.stop_requested:
                        break
                    if attempt > 1:
                        self.get_logger().info(f"重试 {wp['name']} ({attempt}/{self.retry_limit + 1})")
                    ok = self.send_and_wait(wp)
                    if ok:
                        break
                    self.sleep_interruptible(1.0)
                if not ok and not self.stop_requested:
                    self.get_logger().warning(f"跳过 {wp['name']}，继续下一个航点")
                is_final = (self.loops > 0 and loop_idx >= self.loops and idx == total - 1)
                if not is_final and not self.stop_requested:
                    wait_s = wp["wait_sec"] if self.wait_override is None else self.wait_override
                    self.sleep_interruptible(wait_s)

            if self.loops > 0 and loop_idx >= self.loops:
                self.get_logger().info("已到达最后一个目标点，巡航结束。")
                break


def main():
    parser = argparse.ArgumentParser(description="ds_nav 一键多点巡航脚本")
    parser.add_argument(
        "--waypoints",
        default="/home/rmconstruction/ds_nav_maps/nav_20261230_2352/patrol_waypoints.yaml",
        help="航点 YAML 文件路径",
    )
    parser.add_argument("--loops", type=int, default=1, help="巡航圈数，默认 1（到达最后一个目标点后停止；0 表示无限循环）")
    parser.add_argument("--wait", type=float, default=None, help="覆盖每个航点的停留时间(秒)")
    parser.add_argument("--start-index", type=int, default=1, help="从第几个航点开始 (1-based)")
    parser.add_argument("--retries", type=int, default=1, help="单点失败重试次数")
    args = parser.parse_args()

    waypoints = load_waypoints(Path(args.waypoints))
    rclpy.init()
    node = PatrolNode(waypoints, loops=args.loops, wait_override=args.wait, retry_limit=args.retries)

    def handle_sig(signum, frame):
        node.get_logger().info("收到停止信号，正在取消当前导航目标...")
        node.request_stop()

    signal.signal(signal.SIGINT, handle_sig)
    signal.signal(signal.SIGTERM, handle_sig)

    try:
        node.run(start_index=args.start_index)
    finally:
        node.request_stop()
        # Give cancel request a brief chance to flush
        for _ in range(5):
            if rclpy.ok():
                rclpy.spin_once(node, timeout_sec=0.05)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
