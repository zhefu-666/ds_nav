#!/usr/bin/env python3
"""Headless ds_nav control services for Foxglove."""
import argparse
from collections import deque
from concurrent.futures import ThreadPoolExecutor
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time

PREFIX = "/ds_nav_control/"
SPEEDS = {"speed_0": 0.0, "speed_0_25": 0.25, "speed_0_5": 0.5, "speed_1_0": 1.0}
STACK = ("ecat_bridge", "bt_manager", "nav_recovery", "mapping_slam", "mapping_pointlio")
DUST_SOCKET_PATH = "/tmp/dust.sock"
LIFTER_DOWN_UP_PITCH_DEG = 10.0
QINGYU_GIMBAL_CMD_LIFT_UP = 2
QINGYU_GIMBAL_CMD_LIFT_DOWN = 3


def arguments():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--workspace", type=Path, default=Path(__file__).resolve().parents[1])
    p.add_argument("--nav-map", default="/home/rmconstruction/ds_nav_maps/nav_20261230_1605/map.yaml")
    p.add_argument("--gicp-config", default="")
    p.add_argument("--nav-params", default="")
    p.add_argument("--filter-config", default="")
    p.add_argument("--log-dir", type=Path, default=Path("/tmp"))
    p.add_argument("--initial-speed", type=float, default=1.0)
    p.add_argument("--max-speed-cap", type=float, default=2.5)
    p.add_argument("--auto-start", choices=("none", "navigation", "mapping"), default="none")
    a = p.parse_args()
    a.workspace = a.workspace.resolve()
    a.log_dir = a.log_dir.resolve()
    if not a.gicp_config:
        a.gicp_config = str(a.workspace / "src/perception/icp_relocalization/config/gicp_nav3_startup.yaml")
    if not 0 <= a.initial_speed <= a.max_speed_cap <= 3.4028234663852886e38:
        p.error("require 0 <= initial-speed <= max-speed-cap <= float32 maximum")
    return a


def network():
    result = {}
    for key in ("carrier", "speed", "carrier_changes", "statistics/rx_errors"):
        try:
            result[key] = int((Path("/sys/class/net/enp2s0") / key).read_text())
        except (OSError, ValueError):
            result[key] = None
    return result


class Console:
    def __init__(self, node, args, closing):
        from action_msgs.srv import CancelGoal
        from diagnostic_msgs.msg import DiagnosticArray
        from nav_msgs.msg import OccupancyGrid, Odometry
        from rcl_interfaces.msg import Log, SetParametersResult
        from rclpy.callback_groups import ReentrantCallbackGroup
        from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
        from ros_interfaces.msg import Behavior
        from std_msgs.msg import Bool, Float32, Int32, String
        from std_srvs.srv import Trigger

        self.node = node
        self.args, self.closing = args, closing
        self.mode = "idle"
        self.speed = args.initial_speed
        self.lifter_target = None
        self.behavior_cls = Behavior
        self.last = ("init", "ready")
        self.children = dict.fromkeys((*STACK, "node_list", "save_map"))
        self.transition = threading.Lock()
        self.bridge = threading.Lock()
        self.saving = threading.Lock()
        self.interrupt = threading.Event()
        self.zero_requested = threading.Event()
        self.group = ReentrantCallbackGroup()
        self.client = node.create_client(CancelGoal, "/navigate_to_pose/_action/cancel_goal",
                                         callback_group=self.group)
        self.request = CancelGoal.Request
        self.string = String
        self.publisher = node.create_publisher(String, PREFIX + "status", 1)
        self.behavior_pub = node.create_publisher(Behavior, "/sentry/behaivor_send", 1)
        self.diag_lock = threading.Lock()
        self.net_baseline = network()
        self.odom = self.ecat = self.gicp = None
        self.ros_logs = deque(maxlen=10)
        self.last_error = self.last_warn = None
        self.diag_pub = node.create_publisher(DiagnosticArray, "/diagnostics", 1)
        self.health_pub = node.create_publisher(Int32, PREFIX + "health_level", 1)
        self.cached_map = None
        self.map_lock = threading.Lock()
        self.map_display_pub = node.create_publisher(OccupancyGrid, "/map_display", 1)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "/map", self.on_map, map_qos,
                                 callback_group=self.group)
        node.create_timer(2.0, self.publish_map_display, callback_group=self.group)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        node.create_subscription(Odometry, "/aft_mapped_to_init", self.on_odom, qos,
                                 callback_group=self.group)
        node.create_subscription(Bool, "/ecat/status_valid", self.on_ecat, qos,
                                 callback_group=self.group)
        node.create_subscription(String, "/gicp_relocalization_node/localization_state",
                                 self.on_gicp, 10, callback_group=self.group)
        node.create_subscription(Log, "/rosout", self.on_rosout, 50, callback_group=self.group)
        node.create_timer(1.0, self.status, callback_group=self.group)
        node.create_subscription(Float32, PREFIX + "set_speed_mps",
                                 lambda msg: self.run("set_speed_mps", msg.data), 1,
                                 callback_group=self.group)
        for name in ("start_navigation", "start_mapping", "stop_all", "cancel_goal",
                     "estop", "relocalize", "save_map",
                     "lifter_up", "lifter_down", "lifter_toggle", *SPEEDS):
            node.create_service(Trigger, PREFIX + name, self.callback(name), callback_group=self.group)

        node.declare_parameter("max_speed_mps", float(args.initial_speed))

        def on_params(params):
            for p in params:
                if p.name == "max_speed_mps":
                    try:
                        val = float(p.value)
                    except (TypeError, ValueError):
                        return SetParametersResult(successful=False, reason="max_speed_mps must be a number")
                    if not math.isfinite(val) or not 0.0 <= val <= self.args.max_speed_cap:
                        return SetParametersResult(
                            successful=False,
                            reason=f"max_speed_mps must be in [0.0, {self.args.max_speed_cap}]",
                        )
                    threading.Thread(target=self.run, args=("set_speed_mps", val), daemon=True).start()
            return SetParametersResult(successful=True)

        node.add_on_set_parameters_callback(on_params)

    def callback(self, name):
        def handle(request, response):
            response.success, response.message = self.run(name)
            return response
        return handle

    def on_odom(self, msg):
        p = msg.pose.pose.position
        finite = all(map(math.isfinite, (p.x, p.y, p.z)))
        with self.diag_lock:
            self.odom = (time.monotonic(), finite, p.z)

    def on_map(self, msg):
        with self.map_lock:
            self.cached_map = msg
        self.map_display_pub.publish(msg)

    def publish_map_display(self):
        with self.map_lock:
            msg = self.cached_map
        if msg is not None:
            self.map_display_pub.publish(msg)

    def on_ecat(self, msg):
        with self.diag_lock:
            self.ecat = (time.monotonic(), msg.data)

    def on_gicp(self, msg):
        with self.diag_lock:
            self.gicp = (time.monotonic(), msg.data)

    def on_rosout(self, msg):
        if msg.level < 30 or msg.name == "ds_nav_foxglove_console":
            return
        with self.diag_lock:
            entry = dict(monotonic=time.monotonic(), timestamp=time.time(), level=msg.level,
                         node=msg.name, msg=msg.msg[:160])
            self.ros_logs.append(entry)
            if msg.level >= 40:
                self.last_error = entry
            elif msg.level == 30:
                self.last_warn = entry

    def diagnostics(self, data):
        from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

        with self.diag_lock:
            odom, ecat, gicp = self.odom, self.ecat, self.gicp
            error, warn = self.last_error, self.last_warn
            recent = list(self.ros_logs)[-5:]
        now = time.monotonic()
        mode = data["mode"]
        ok, warning, fault = DiagnosticStatus.OK, DiagnosticStatus.WARN, DiagnosticStatus.ERROR
        statuses = []

        def add(name, level, message, **values):
            statuses.append(DiagnosticStatus(
                name=name, level=level, message=message, hardware_id="ds_nav",
                values=[KeyValue(key=k, value=str(v)) for k, v in values.items()]))

        net = data["enp2s0"]

        def delta(key):
            base, current = self.net_baseline[key], net[key]
            return None if base is None or current is None else current - base

        carrier, speed = net["carrier"], net["speed"]
        rx, changes = delta("statistics/rx_errors"), delta("carrier_changes")
        level = ok
        if carrier != 1 or (speed is not None and speed < 1000):
            level = fault
        elif (rx or 0) > 0 or (changes or 0) > 0:
            level = warning
        add("雷达网口 enp2s0", level,
            f"carrier={carrier}, speed={speed} Mbps, rx_errors Δ={rx}, carrier_changes Δ={changes}",
            carrier=carrier, speed=speed, rx_errors_delta=rx, carrier_changes_delta=changes)

        name = "里程计 Point-LIO"
        if mode not in ("navigation", "mapping"):
            add(name, ok, "待机/启动中")
        elif odom is None:
            add(name, fault, "未收到里程计")
        else:
            stamp, finite, z = odom
            age = now - stamp
            level = fault if age > 1.5 or not finite or abs(z) > 3.0 else ok
            add(name, level, f"age={age:.2f}s, xyz有限={finite}, z={z:.3f} m")

        name = "重定位 GICP"
        if mode != "navigation":
            add(name, ok, "非导航模式")
        elif gicp is None:
            add(name, fault, "未收到定位状态")
        else:
            stamp, state = gicp
            age = now - stamp
            level = fault
            if age <= 5.0:
                if state == "localized":
                    level = ok
                elif state in ("initializing", "converging"):
                    level = warning
            add(name, level, f"{state}, age={age:.2f}s")

        name = "底盘链路 EtherCAT"
        if mode != "navigation":
            add(name, ok, "非导航模式")
        elif ecat is None:
            add(name, fault, "未收到底盘状态")
        else:
            stamp, valid = ecat
            age = now - stamp
            add(name, ok if valid and age <= 2.5 else fault, f"valid={valid}, age={age:.2f}s")

        expected = {"navigation": ("nav_recovery", "bt_manager", "ecat_bridge"),
                    "mapping": ("mapping_pointlio", "mapping_slam")}.get(mode, ())
        missing = [key for key in expected if not data["processes"][key]["alive"]]
        if missing:
            add("关键节点进程", fault, "未运行 " + ", ".join(missing))
        elif data["last_result"].startswith("ERROR "):
            add("关键节点进程", warning, data["last_result"])
        else:
            add("关键节点进程", ok, "运行正常" if expected else "待机/启动中")

        for entry, limit, level in ((error, 20.0, fault), (warn, 15.0, warning)):
            if entry and now - entry["monotonic"] <= limit:
                add("ROS错误日志 /rosout", level, f"[{entry['node']}] {entry['msg']}")
                break
        else:
            add("ROS错误日志 /rosout", ok, "近期无 WARN/ERROR")

        # Humble represents DiagnosticStatus.level as a single byte.
        labels = {warning: "WARN", fault: "ERROR"}
        data["health_level"] = max(item.level for item in statuses)[0]
        data["alerts"] = [f"[{labels[item.level]}] {item.name}: {item.message}"
                          for item in statuses if item.level != ok]
        data["recent_ros_errors"] = recent
        return DiagnosticArray(status=statuses)

    def status(self):
        from std_msgs.msg import Int32

        processes = {}
        for name, child in self.children.items():
            alive = child is not None and child.poll() is None
            processes[name] = dict(alive=alive, pid=child.pid if alive else None)
        action, result = self.last
        data = dict(mode=self.mode, max_speed_mps=self.speed, lifter_target=self.lifter_target,
                    processes=processes, enp2s0=network(), last_action=action, last_result=result,
                    timestamp=time.time())
        diagnostics = self.diagnostics(data)
        diagnostics.header.stamp = self.node.get_clock().now().to_msg()
        self.health_pub.publish(Int32(data=data["health_level"]))
        self.diag_pub.publish(diagnostics)
        self.publisher.publish(self.string(data=json.dumps(data, ensure_ascii=False)))

    def log(self, name):
        if name == "node_list":
            return self.args.log_dir / f"ds_nav_node_list_{os.getpid()}.log"
        return self.args.log_dir / f"ds_nav_{name}.log"

    def spawn(self, name, cmd):
        if self.closing.is_set():
            raise RuntimeError("shutting down")
        with self.log(name).open("wb" if name == "node_list" else "ab") as log:
            child = subprocess.Popen(cmd, cwd=self.args.workspace, stdin=subprocess.DEVNULL,
                                     stdout=log, stderr=subprocess.STDOUT, start_new_session=True,
                                     env=dict(os.environ, AUTO_SAVE_INTERVAL=""))
        self.children[name] = child
        if "DS_NAV_PID_DIR" in os.environ:
            (Path(os.environ["DS_NAV_PID_DIR"]) / name).write_text(str(child.pid))
        return child

    def stop(self, name):
        child = self.children[name]
        if child is None:
            return
        try:
            os.killpg(child.pid, signal.SIGINT)
            end = time.monotonic() + (10 if name == "mapping_pointlio" else 3)
            while time.monotonic() < end:
                child.poll()
                os.killpg(child.pid, 0)
                time.sleep(0.05)
            os.killpg(child.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        child.wait()
        self.children[name] = None
        if "DS_NAV_PID_DIR" in os.environ:
            (Path(os.environ["DS_NAV_PID_DIR"]) / name).unlink(missing_ok=True)

    def pause(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if self.closing.is_set() or self.interrupt.wait(0.05):
                raise RuntimeError("operation interrupted")

    def command(self, name, cmd, timeout):
        child = self.spawn(name, cmd)
        try:
            end = time.monotonic() + timeout
            while child.poll() is None:
                if (self.closing.wait(0.05) or self.interrupt.is_set()
                        or time.monotonic() >= end):
                    raise RuntimeError(f"{name} interrupted or timed out")
            if child.returncode:
                raise RuntimeError(f"{name} failed: {self.log(name)}")
        finally:
            self.stop(name)

    def check_external(self):
        self.command("node_list", ["ros2", "node", "list", "--no-daemon", "--spin-time", "1"], 10)
        nodes = self.log("node_list").read_text()
        if any(n in nodes for n in ("ecat_nav_bridge", "basic_nav_serial", "communication_sentry")):
            raise RuntimeError("external chassis communication detected")

    def cancel(self):
        if not self.client.service_is_ready():
            return None
        done = threading.Event()
        future = self.client.call_async(self.request())  # zero UUID and timestamp
        future.add_done_callback(lambda _: done.set())
        return future, done, time.monotonic() + 3

    def result(self, pending):
        if pending is None:
            return False, "cancel service unavailable"
        future, done, deadline = pending
        if not done.wait(max(0, deadline - time.monotonic())):
            self.client.remove_pending_request(future)
            return False, "cancel timeout"
        reply = future.result()
        return reply.return_code == 0, f"cancel code={reply.return_code}, goals={len(reply.goals_canceling)}"

    def launch_bridge(self):
        if self.zero_requested.is_set():
            self.speed = 0.0
        self.spawn("ecat_bridge", ["ros2", "run", "communication", "ecat_nav_bridge",
                                   "--ros-args", "-p", f"max_speed_mps:={self.speed}"])

    def set_speed(self, value, emergency=False):
        if not math.isfinite(value) or not 0 <= value <= self.args.max_speed_cap:
            raise ValueError("speed outside allowed range")
        if not self.bridge.acquire(blocking=emergency):
            raise RuntimeError("bridge busy")
        try:
            if not emergency and (self.transition.locked() or self.interrupt.is_set()
                                  or self.zero_requested.is_set()):
                raise RuntimeError("mode change in progress")
            self.speed = value
            child = self.children["ecat_bridge"]
            if child is not None and child.poll() is None:
                self.stop("ecat_bridge")
                if self.mode == "navigation" and not self.closing.is_set():
                    self.launch_bridge()
            elif self.mode == "navigation":
                raise RuntimeError("bridge down, restart navigation")
        finally:
            self.bridge.release()
        return True, f"speed limit requested: {value} m/s"

    def lock_zero(self):
        self.zero_requested.set()
        try:
            try:
                pending = self.cancel()
            finally:
                self.set_speed(0.0, emergency=True)
        finally:
            self.zero_requested.clear()
        return self.result(pending)

    def recovery(self):
        a = self.args
        nav = ["use_rviz:=false", "map:=" + a.nav_map]
        if a.nav_params:
            nav.append("params_file:=" + a.nav_params)
        if a.filter_config:
            nav.append("filter_config:=" + a.filter_config)
        self.spawn("nav_recovery", ["python3", "-B", "scripts/nav_localization_recovery.py",
                   "--gicp-config", a.gicp_config, "--carrier-file", "/sys/class/net/enp2s0/carrier",
                   "--log-dir", str(a.log_dir), "--nav-args", *nav])

    def stop_all(self):
        try:
            if self.mode == "navigation":
                self.cancel()
        finally:
            with self.bridge:
                self.mode = "stopping"
                self.stop("ecat_bridge")
                self.speed = self.args.initial_speed
            with ThreadPoolExecutor(max_workers=4) as pool:
                list(pool.map(self.stop, STACK[1:]))
            self.mode = "idle"

    def switch(self, name):
        if name == "relocalize":
            if self.mode != "navigation":
                raise RuntimeError("navigation required")
            _, msg = self.lock_zero()
            self.stop("nav_recovery")
            self.recovery()
            return True, "recovery restarted at zero, " + msg
        if name == "start_navigation":
            a = self.args
            for path in (a.nav_map, a.gicp_config, a.nav_params, a.filter_config):
                if path and not (Path(path).is_absolute() and Path(path).is_file() and os.access(path, os.R_OK)):
                    raise ValueError(f"unreadable absolute file: {path}")
            child = self.children["ecat_bridge"]
            if child is None or child.poll() is not None:
                self.check_external()
        self.stop_all()
        if name == "stop_all":
            with self.saving:
                return True, "idle"
        try:
            if name == "start_navigation":
                self.mode = "starting_navigation"
                self.recovery()
                self.pause(11)
                self.spawn("bt_manager", ["ros2", "launch", "bt_manager", "bt_manager.launch.py",
                                          "rmul_status_only:=true"])
                self.pause(3)
                if any(self.children[k].poll() is not None for k in ("nav_recovery", "bt_manager")):
                    raise RuntimeError("navigation startup failed")
                with self.bridge:
                    self.launch_bridge()
                    self.mode = "navigation"
            else:
                self.mode = "starting_mapping"
                self.spawn("mapping_pointlio", ["ros2", "launch", "point_lio",
                           "livox_pointlio_intra_process.launch.py", "mapping_pcd:=true"])
                self.pause(5)
                if self.children["mapping_pointlio"].poll() is not None:
                    raise RuntimeError("Point-LIO exited")
                self.spawn("mapping_slam", ["ros2", "launch", "navi2", "slam.launch.py", "use_rviz:=false"])
                self.mode = "mapping"
            return True, self.mode + " launched"
        except Exception:
            self.stop_all()
            raise

    def send_lifter_ipc(self, target):
        up_pitch_deg = LIFTER_DOWN_UP_PITCH_DEG if target == "down" else 0.0
        gimbal_cmd = (
            QINGYU_GIMBAL_CMD_LIFT_DOWN if target == "down" else QINGYU_GIMBAL_CMD_LIFT_UP
        )
        cmds = (
            "req ds_nav_console",
            f"var set gimbal_target_up {up_pitch_deg:.2f}",
            f"var set gimbal_cmd_ {gimbal_cmd}",
            "bye",
        )
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(1.0)
            sock.connect(DUST_SOCKET_PATH)
            buf = ""

            def exchange(line):
                nonlocal buf
                sock.sendall((line + "\n").encode("ascii"))
                while "\n" not in buf:
                    chunk = sock.recv(256)
                    if not chunk:
                        raise RuntimeError("dust.sock closed unexpectedly")
                    buf += chunk.decode("utf-8", errors="replace")
                reply, buf = buf.split("\n", 1)
                return reply.strip()

            ack = exchange(cmds[0])
            if not ack.startswith("OK granted"):
                raise RuntimeError(f"ipc grant rejected: {ack}")
            for line in cmds[1:3]:
                reply = exchange(line)
                if reply.startswith("ERR:"):
                    raise RuntimeError(f"ipc command failed ({line}): {reply}")
            try:
                exchange(cmds[3])
            except OSError:
                pass

    def set_lifter(self, target):
        if target == "toggle":
            target = "up" if self.lifter_target == "down" else "down"
        msg = self.behavior_cls()
        msg.desire_lifter_pos = (
            self.behavior_cls.LIFTER_TOP if target == "up" else self.behavior_cls.LIFTER_BOTTOM
        )
        self.behavior_pub.publish(msg)
        self.lifter_target = target
        child = self.children["ecat_bridge"]
        bridge_alive = child is not None and child.poll() is None
        if bridge_alive or self.behavior_pub.get_subscription_count() > 0:
            return True, f"lifter via bridge: {target} (desire_lifter_pos={msg.desire_lifter_pos})"
        self.send_lifter_ipc(target)
        return True, f"lifter via dust.sock: {target}"

    def dispatch(self, name, value):
        if self.closing.is_set():
            raise RuntimeError("shutting down")
        if name == "cancel_goal":
            return self.result(self.cancel())
        if name == "estop":
            ok, msg = self.lock_zero()
            return ok, "zero limit requested, " + msg
        if name == "lifter_up":
            return self.set_lifter("up")
        if name == "lifter_down":
            return self.set_lifter("down")
        if name == "lifter_toggle":
            return self.set_lifter("toggle")
        if name in SPEEDS or name == "set_speed_mps":
            return self.set_speed(SPEEDS.get(name, value))
        if name == "save_map":
            if self.interrupt.is_set() or not self.saving.acquire(False):
                raise RuntimeError("save in progress")
            try:
                path = Path.home() / "ds_nav_maps" / time.strftime("foxglove_map_%Y%m%d_%H%M%S")
                self.command(name, ["bash", "scripts/savemap.bash", "/map", str(path)], 60)
                return True, str(path) + ".yaml"
            finally:
                self.saving.release()
        if name == "stop_all":
            self.interrupt.set()
        if not self.transition.acquire(blocking=name == "stop_all"):
            raise RuntimeError("mode change in progress")
        try:
            return self.switch(name)
        finally:
            if name == "stop_all":
                self.interrupt.clear()
            self.transition.release()

    def run(self, name, value=None):
        try:
            ok, msg = self.dispatch(name, value)
        except Exception as exc:
            ok, msg = False, str(exc)
        self.last = (name, ("OK " if ok else "ERROR ") + msg)
        return ok, msg


def main():
    args = arguments()
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    args.log_dir.mkdir(parents=True, exist_ok=True)
    closing = threading.Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: closing.set())
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("ds_nav_foxglove_console")
    console = Console(node, args, closing)
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        if args.auto_start != "none":
            executor.create_task(console.run, "start_" + args.auto_start)
        while not closing.is_set() and rclpy.ok():
            executor.spin_once(timeout_sec=0.1)
    finally:
        closing.set()
        with console.transition:
            console.stop_all()
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
