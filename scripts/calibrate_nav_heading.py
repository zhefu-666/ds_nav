#!/usr/bin/env python3
"""Read-only heading offset calibrator comparing /cmd_vel_mpc vs actual odom motion."""
import argparse
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from tf2_msgs.msg import TFMessage


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def circular_mean_deg(angles_rad):
    if not angles_rad:
        return float("nan"), float("nan")
    s = sum(math.sin(a) for a in angles_rad) / len(angles_rad)
    c = sum(math.cos(a) for a in angles_rad) / len(angles_rad)
    r = math.hypot(s, c)
    return math.degrees(math.atan2(s, c)), r


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--duration", type=float, default=12.0, help="Sampling duration in seconds")
    ap.add_argument("--min-cmd", type=float, default=0.08, help="Min |cmd_vel_mpc| (m/s)")
    ap.add_argument("--min-act", type=float, default=0.05, help="Min |actual_vel| (m/s)")
    args = ap.parse_args()

    rclpy.init()
    node = rclpy.create_node("calibrate_nav_heading")

    latest_cmd = None
    latest_map_yaw = None
    prev_odom = None
    samples = []

    def cb_cmd(msg: Twist):
        nonlocal latest_cmd
        latest_cmd = (time.monotonic(), msg.linear.x, msg.linear.y, msg.angular.z)

    def cb_tf(msg: TFMessage):
        nonlocal latest_map_yaw
        for t in msg.transforms:
            if t.header.frame_id == "map" and t.child_frame_id == "camera_init":
                latest_map_yaw = quat_to_yaw(t.transform.rotation)

    def cb_odom(msg: Odometry):
        nonlocal prev_odom
        now = time.monotonic()
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        if prev_odom is not None and latest_cmd is not None and (now - latest_cmd[0]) < 0.2:
            dt = stamp - prev_odom[0]
            if dt >= 0.08:
                vx_act = (x - prev_odom[1]) / dt
                vy_act = (y - prev_odom[2]) / dt
                v_act = math.hypot(vx_act, vy_act)
                vx_cmd, vy_cmd = latest_cmd[1], latest_cmd[2]
                v_cmd = math.hypot(vx_cmd, vy_cmd)
                if v_cmd >= args.min_cmd and v_act >= args.min_act:
                    th_cmd = math.atan2(vy_cmd, vx_cmd)
                    th_act = math.atan2(vy_act, vx_act)
                    # Difference in world frame: actual = R(d_world) * cmd
                    d_world = wrap_pi(th_act - th_cmd)
                    # If chassis interprets cmd in body/gimbal frame (yaw = odom_yaw):
                    # actual_world = R(odom_yaw + offset) * cmd  =>  offset = th_act - th_cmd - odom_yaw
                    d_body_rot = wrap_pi(th_act - th_cmd - yaw)
                    # Check mirrored/swapped hypothesis: th_act + th_cmd - yaw = const
                    d_body_mirror = wrap_pi(th_act + th_cmd - yaw)
                    samples.append((now, vx_cmd, vy_cmd, vx_act, vy_act, yaw, d_world, d_body_rot, d_body_mirror))
                prev_odom = (stamp, x, y, yaw)
        elif prev_odom is None:
            prev_odom = (stamp, x, y, yaw)

    node.create_subscription(Twist, "/cmd_vel_mpc", cb_cmd, 20)
    node.create_subscription(Odometry, "/aft_mapped_to_init", cb_odom, qos_profile_sensor_data)
    node.create_subscription(TFMessage, "/tf", cb_tf, 50)

    print(f"Sampling for {args.duration:.1f}s (min_cmd={args.min_cmd}, min_act={args.min_act})...")
    t0 = time.monotonic()
    try:
        while time.monotonic() - t0 < args.duration:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()

    print(f"\nValid motion samples: {len(samples)}")
    if latest_map_yaw is not None:
        print(f"GICP map -> camera_init yaw: {math.degrees(latest_map_yaw):+.2f} deg")
    if not samples:
        print("No valid moving samples captured (check that goal is active and robot moved).")
        return

    w_deg, w_r = circular_mean_deg([s[6] for s in samples])
    b_deg, b_r = circular_mean_deg([s[7] for s in samples])
    m_deg, m_r = circular_mean_deg([s[8] for s in samples])
    yaw_min = math.degrees(min(s[5] for s in samples))
    yaw_max = math.degrees(max(s[5] for s in samples))

    print(f"odom_yaw range during motion: [{yaw_min:+.1f}, {yaw_max:+.1f}] deg")
    print(f"[Model A] World-frame angle diff (act - cmd):             {w_deg:+7.2f} deg (consistency R={w_r:.3f})")
    print(f"[Model B] Body-frame rotation (act - cmd - odom_yaw):     {b_deg:+7.2f} deg (consistency R={b_r:.3f})")
    print(f"[Model C] Body-frame mirror   (act + cmd - odom_yaw):     {m_deg:+7.2f} deg (consistency R={m_r:.3f})")
    print("Note: To compensate Model B in bridge (cmd_body = R(-(odom_yaw + offset)) * cmd_world),")
    print(f"      use body_heading_offset = {b_deg:+.2f} deg (R closer to 1.0 indicates better model fit).")
    print("\nLast 5 samples (vx_c, vy_c -> vx_a, vy_a | odom_yaw | d_world | d_body):")
    for s in samples[-5:]:
        print(f"  cmd=({s[1]:+.2f},{s[2]:+.2f}) -> act=({s[3]:+.2f},{s[4]:+.2f}) | yaw={math.degrees(s[5]):+6.1f}deg | dW={math.degrees(s[6]):+6.1f}deg | dB={math.degrees(s[7]):+6.1f}deg")


if __name__ == "__main__":
    main()
