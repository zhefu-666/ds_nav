"""Reliable, volatile JSON requests and status events for the isolated simulator.

Each request has a unique goal_id, frame_id, position [x,y,z] and orientation
[x,y,z,w]. Status echoes goal_id with status and reason. Only ACCEPTED can
be followed by a terminal event. REJECTED ends the request immediately.
"""
import json
import time
from types import SimpleNamespace
import uuid

from geometry_msgs.msg import PoseStamped
import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.task import Future
from std_msgs.msg import String
from std_srvs.srv import Trigger


GOAL = '/algorithm_sim/goal_pose'
STATUS = '/algorithm_sim/goal_status'
CANCEL = '/algorithm_sim/cancel_goal'
# Numeric outcomes are part of the existing trial reports.
TERMINAL = {'SUCCEEDED': 4, 'CANCELED': 5, 'FAILED': 6}


def cancel_service(goal_id):
    # Trigger has no request fields. A delayed cancel must never target a successor.
    return CANCEL + '/g_' + goal_id


class TaskGoal:
    def __init__(self):
        self.pose = PoseStamped()


class GoalHandle:
    def __init__(self, node):
        self.goal_id = uuid.uuid4().hex
        self.accepted = False
        self.reason = ''
        self.reply = Future()
        self.result = Future()
        self.node = node
        self.cancel = node.create_client(Trigger, cancel_service(self.goal_id))
        self.cancel_reply = None
        self.discovery_timer = None

    def get_result_async(self):
        return self.result

    def cancel_goal_async(self):
        if self.cancel_reply is not None:
            return self.cancel_reply
        self.cancel_reply = Future()
        if not self.accepted or self.result.done():
            self.cancel_reply.set_result(SimpleNamespace(goals_canceling=[]))
            return self.cancel_reply

        def acknowledged(future):
            response = future.result()
            ids = [self.goal_id] if response.success and response.message == self.goal_id else []
            self.cancel_reply.set_result(SimpleNamespace(goals_canceling=ids))
            self.node.destroy_client(self.cancel)

        def send_when_ready():
            if not self.cancel.service_is_ready():
                return False
            if self.discovery_timer is not None:
                self.node.destroy_timer(self.discovery_timer)
                self.discovery_timer = None
            self.cancel.call_async(Trigger.Request()).add_done_callback(acknowledged)
            return True

        # Acceptance may arrive before discovery. Keep spinning under the
        # caller's existing wall deadline, even if simulation time is paused.
        if not send_when_ready():
            self.discovery_timer = self.node.create_timer(
                .02, send_when_ready, clock=Clock(clock_type=ClockType.STEADY_TIME))
        return self.cancel_reply


class TaskClient:
    def __init__(self, node):
        self.node = node
        self.pending = {}
        self.goals = node.create_publisher(String, GOAL, 10)
        self.status = node.create_subscription(String, STATUS, self.on_status, 32)
        self.cancel = node.create_client(Trigger, CANCEL)

    def server_is_ready(self):
        return (self.goals.get_subscription_count() > 0 and self.node.count_publishers(STATUS) > 0
                and self.cancel.service_is_ready())

    def wait_for_server(self, timeout_sec):
        deadline = time.monotonic() + timeout_sec
        while rclpy.ok() and time.monotonic() < deadline:
            if self.server_is_ready():
                return True
            rclpy.spin_once(self.node, timeout_sec=.05)
        return False

    def send_goal_async(self, goal):
        handle = GoalHandle(self.node)
        self.pending[handle.goal_id] = handle
        p, q = goal.pose.pose.position, goal.pose.pose.orientation
        request = dict(goal_id=handle.goal_id, frame_id=goal.pose.header.frame_id,
                       position=[p.x, p.y, p.z], orientation=[q.x, q.y, q.z, q.w])
        self.goals.publish(String(data=json.dumps(request)))
        return handle.reply

    def on_status(self, msg):
        try:
            event = json.loads(msg.data)
            handle = self.pending.get(event['goal_id'])
            status, reason = event['status'], event['reason']
        except (ValueError, TypeError, KeyError, RecursionError):
            return
        if handle is None or not isinstance(status, str) or not isinstance(reason, str):
            return
        if status in ('ACCEPTED', 'REJECTED') and not handle.reply.done():
            handle.accepted = status == 'ACCEPTED'
            handle.reason = reason
            handle.reply.set_result(handle)
            if handle.accepted:
                return
        elif status in TERMINAL and handle.accepted:
            handle.result.set_result(SimpleNamespace(status=TERMINAL[status], reason=reason))
        else:
            return
        del self.pending[handle.goal_id]
        if handle.discovery_timer is not None:
            self.node.destroy_timer(handle.discovery_timer)
            handle.discovery_timer = None
            handle.cancel_reply.set_result(SimpleNamespace(goals_canceling=[]))
            self.node.destroy_client(handle.cancel)
        elif handle.cancel_reply is None:
            self.node.destroy_client(handle.cancel)

    def destroy(self):
        self.node.destroy_publisher(self.goals)
        self.node.destroy_subscription(self.status)
        self.node.destroy_client(self.cancel)
        for handle in self.pending.values():
            if handle.cancel_reply is None:
                self.node.destroy_client(handle.cancel)
        self.pending.clear()
