#!/usr/bin/env python3
import math
import threading

import rospy
from geometry_msgs.msg import Twist
from std_msgs.msg import Bool

from hand_up_follow.msg import (
    ActionStatus,
    FollowCommand,
    FollowStatus,
    SelectedTarget,
    TaskState,
    TrackedTarget,
)


class FollowStatusNode:
    MODE_NAMES = {
        SelectedTarget.MODE_IDLE: "IDLE",
        SelectedTarget.MODE_FOLLOW: "FOLLOW",
        SelectedTarget.MODE_APPROACH: "APPROACH",
        SelectedTarget.MODE_HOLD: "HOLD",
        SelectedTarget.MODE_ACTION: "ACTION",
    }
    SOURCE_NAMES = {
        TrackedTarget.SOURCE_UNKNOWN: "NONE",
        TrackedTarget.SOURCE_VISUAL_RANGE: "VISUAL_RANGE",
        TrackedTarget.SOURCE_UWB: "UWB",
    }

    def __init__(self):
        self.rate_hz = max(float(rospy.get_param("~status_rate", 10.0)), 1.0)
        self.stale_age = float(rospy.get_param("~selected_target_timeout", 0.7))
        self.task_stale_age = float(rospy.get_param("~task_state_timeout", 0.7))
        policy = rospy.get_param("~behavior_policy", "visual_range")
        self.task_state_required = bool(rospy.get_param(
            "~task_state_required", policy == "uwb_primary"))
        self.visual = None
        self.visual_time = rospy.Time(0)
        self.owner = None
        self.owner_time = rospy.Time(0)
        self.selected = None
        self.selected_time = rospy.Time(0)
        self.command = None
        self.task = None
        self.task_time = rospy.Time(0)
        self.action = None
        self.action_time = rospy.Time(0)
        self.output = Twist()
        self.armed = False
        self.emergency_stop = False
        self.lock = threading.Lock()
        self.publisher = rospy.Publisher("follow/status", FollowStatus, queue_size=1)
        rospy.Subscriber("follow/visual_target", TrackedTarget, self.on_visual, queue_size=1)
        rospy.Subscriber("follow/owner_target", TrackedTarget, self.on_owner, queue_size=1)
        rospy.Subscriber("follow/selected_target", SelectedTarget, self.on_selected, queue_size=1)
        rospy.Subscriber("follow/command", FollowCommand, self.on_command, queue_size=1)
        rospy.Subscriber("follow/task_state", TaskState, self.on_task, queue_size=1)
        rospy.Subscriber("follow/action_status", ActionStatus, self.on_action, queue_size=1)
        rospy.Subscriber("cmd_vel", Twist, self.on_output, queue_size=1)
        rospy.Subscriber("follow/armed", Bool, self.on_armed, queue_size=1)
        rospy.Subscriber("follow/emergency_stop", Bool, self.on_estop, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.on_timer)
        rospy.on_shutdown(self.shutdown)

    def on_visual(self, message):
        with self.lock:
            self.visual, self.visual_time = message, rospy.Time.now()

    def on_owner(self, message):
        with self.lock:
            self.owner, self.owner_time = message, rospy.Time.now()

    def on_selected(self, message):
        with self.lock:
            self.selected, self.selected_time = message, rospy.Time.now()

    def on_command(self, message):
        with self.lock:
            self.command = message

    def on_task(self, message):
        with self.lock:
            self.task, self.task_time = message, rospy.Time.now()

    def on_action(self, message):
        with self.lock:
            self.action, self.action_time = message, rospy.Time.now()

    def on_output(self, message):
        with self.lock:
            self.output = message

    def on_armed(self, message):
        with self.lock:
            self.armed = message.data

    def on_estop(self, message):
        with self.lock:
            self.emergency_stop = message.data

    @staticmethod
    def age(now, stamp):
        return (now - stamp).to_sec() if stamp != rospy.Time(0) else float("inf")

    def on_timer(self, _event):
        now = rospy.Time.now()
        with self.lock:
            visual, owner, selected = self.visual, self.owner, self.selected
            command, output, task, action = (
                self.command, self.output, self.task, self.action)
            visual_age = self.age(now, self.visual_time)
            owner_age = self.age(now, self.owner_time)
            selected_age = self.age(now, self.selected_time)
            task_age = self.age(now, self.task_time)
            action_age = self.age(now, self.action_time)
            armed, emergency_stop = self.armed, self.emergency_stop
        status = FollowStatus()
        status.header.stamp = now
        status.mode = SelectedTarget.MODE_IDLE
        status.mode_name = "IDLE"
        status.selected_source = TrackedTarget.SOURCE_UNKNOWN
        status.selected_source_name = "NONE"
        status.task_state = TaskState.STATE_IDLE
        status.task_state_name = "IDLE"
        status.visual_age, status.owner_age, status.selected_age = visual_age, owner_age, selected_age
        status.visual_valid = visual is not None and visual.valid and visual_age <= self.stale_age
        status.owner_valid = owner is not None and owner.valid and owner_age <= self.stale_age
        status.armed, status.emergency_stop = armed, emergency_stop
        status.output_vx = output.linear.x
        status.output_vy = output.linear.y
        status.output_wz = output.angular.z
        status.task_age = task_age
        status.action_age = action_age
        if task is not None:
            status.task_id = task.task_id
            status.task_revision = task.revision
            status.task_track_id = task.track_id
            status.task_state = task.state
            status.task_state_name = task.state_name
            status.task_active = task.active
            status.task_action = task.action
            status.task_detail = task.detail
            status.task_duration = task.duration
            status.task_remaining = task.remaining
        if action is not None:
            status.action_state = action.state
            status.action_state_name = action.state_name
            status.action_backend = action.backend
            status.action_dry_run = action.dry_run
            status.action_enabled = action.enabled
            status.action_backend_ready = action.backend_ready
            status.action_safety_fresh = action.safety_state_fresh
            status.action_base_zero = action.base_zero
            status.action_dispatch_count = action.dispatch_count
            status.action_detail = action.detail
        if selected is not None:
            status.policy = selected.policy
            status.mode = selected.mode
            status.mode_name = self.MODE_NAMES.get(selected.mode, "UNKNOWN")
            status.selected_source = selected.target.source
            status.selected_source_name = self.SOURCE_NAMES.get(selected.target.source, "UNKNOWN")
            status.target_state = selected.target.state
            status.selected_valid = selected.target.valid and selected_age <= self.stale_age
            x, y = selected.target.pose.position.x, selected.target.pose.position.y
            status.target_distance = math.hypot(x, y)
            status.target_bearing = math.atan2(y, x)
        if command is not None:
            status.requested_vx = command.vx
            status.requested_vy = command.vy
            status.requested_wz = command.wz
        if emergency_stop:
            status.stop_reason = "emergency_stop"
        elif not armed:
            status.stop_reason = "disarmed"
        elif self.task_state_required and task_age > self.task_stale_age:
            status.stop_reason = "task_state_stale"
        elif selected is None or selected_age > self.stale_age:
            status.stop_reason = "selected_target_stale"
        elif status.mode == SelectedTarget.MODE_IDLE:
            status.stop_reason = "idle"
        elif status.mode == SelectedTarget.MODE_HOLD:
            status.stop_reason = "hold"
        elif status.mode == SelectedTarget.MODE_ACTION:
            status.stop_reason = "action"
        elif status.mode not in (SelectedTarget.MODE_FOLLOW, SelectedTarget.MODE_APPROACH):
            status.stop_reason = "unsupported_mode"
        elif (status.mode, status.selected_source) not in (
                (SelectedTarget.MODE_FOLLOW, TrackedTarget.SOURCE_UWB),
                (SelectedTarget.MODE_FOLLOW, TrackedTarget.SOURCE_VISUAL_RANGE),
                (SelectedTarget.MODE_APPROACH, TrackedTarget.SOURCE_VISUAL_RANGE)):
            status.stop_reason = "unsupported_mode_source"
        elif not status.selected_valid:
            status.stop_reason = "no_valid_target"
        else:
            status.stop_reason = ""
        self.publisher.publish(status)

    def shutdown(self):
        self.timer.shutdown()


def main():
    rospy.init_node("follow_status_node")
    FollowStatusNode()
    rospy.spin()


if __name__ == "__main__":
    main()
