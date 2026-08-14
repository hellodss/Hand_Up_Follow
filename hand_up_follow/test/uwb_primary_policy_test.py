#!/usr/bin/env python3
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool

from hand_up_follow.msg import (
    FollowCommand,
    FollowStatus,
    SelectedTarget,
    SafetyState,
    TaskState,
    TrackedTarget,
    UwbState,
)
from hand_up_follow.srv import CancelTask, CompleteTask, StartTask


class UwbPrimaryPolicyTest:
    def __init__(self):
        self.selected = None
        self.command = None
        self.velocity = None
        self.task_state = None
        self.status = None
        self.safety_state = None
        self.task_history = []
        self.uwb_pub = rospy.Publisher("uwb/state", UwbState, queue_size=1)
        self.visual_pub = rospy.Publisher("follow/visual_target", TrackedTarget, queue_size=1)
        rospy.Subscriber("follow/selected_target", SelectedTarget, self.on_selected, queue_size=1)
        rospy.Subscriber("follow/command", FollowCommand, self.on_command, queue_size=1)
        rospy.Subscriber("cmd_vel", Twist, self.on_velocity, queue_size=1)
        rospy.Subscriber("follow/task_state", TaskState, self.on_task_state, queue_size=10)
        rospy.Subscriber("follow/status", FollowStatus, self.on_status, queue_size=10)
        rospy.Subscriber("follow/safety_state", SafetyState, self.on_safety, queue_size=10)

    def on_selected(self, message):
        self.selected = message

    def on_command(self, message):
        self.command = message

    def on_velocity(self, message):
        self.velocity = message

    def on_task_state(self, message):
        self.task_state = message
        self.task_history.append((message.task_id, message.state))

    def on_status(self, message):
        self.status = message

    def on_safety(self, message):
        self.safety_state = message

    def safety_revision(self):
        self.require(self.safety_state is not None, "safety state is unavailable")
        return self.safety_state.revision

    def publish_inputs(self, seconds, uwb=None, visual=None):
        """Publish deterministic sources.

        visual is (x, y, state[, track_id]). Passing bool for state remains
        convenient for TRACKED/NONE cases, while explicit COASTING exercises
        the start gate.
        """
        deadline = time.monotonic() + seconds
        rate = rospy.Rate(30)
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if uwb is not None:
                distance, bearing, available = uwb
                self.uwb_pub.publish(UwbState(distance, bearing, 0, available))
            if visual is not None:
                x, y, state = visual[:3]
                track_id = visual[3] if len(visual) > 3 else 1
                if isinstance(state, bool):
                    state = TrackedTarget.STATE_TRACKED if state else TrackedTarget.STATE_NONE
                target = TrackedTarget()
                target.header.stamp = rospy.Time.now()
                target.header.frame_id = "base_link"
                target.track_id = track_id
                target.pose.position.x = x
                target.pose.position.y = y
                target.pose.orientation.w = 1.0
                target.state = state
                target.source = TrackedTarget.SOURCE_VISUAL_RANGE
                target.valid = state != TrackedTarget.STATE_NONE
                target.confidence = 0.9 if target.valid else 0.0
                target.position_variance = 0.25
                self.visual_pub.publish(target)
            rate.sleep()

    def wait_until(self, predicate, timeout, message):
        deadline = time.monotonic() + timeout
        while not predicate() and time.monotonic() < deadline and not rospy.is_shutdown():
            rospy.sleep(0.02)
        self.require(predicate(), message)

    def wait_for_task_state(self, task_id, state, timeout=2.0):
        self.wait_until(
            lambda: self.task_state is not None
            and self.task_state.task_id == task_id
            and self.task_state.state == state,
            timeout,
            "task %u did not enter state %u (latest=%s)" % (
                task_id, state,
                None if self.task_state is None
                else (self.task_state.task_id, self.task_state.state,
                      self.task_state.state_name, self.task_state.detail)),
        )

    @staticmethod
    def require(condition, message):
        if not condition:
            raise AssertionError(message)

    def require_owner_follow(self, message):
        self.require(self.selected is not None, "%s: no selected target" % message)
        self.require(self.selected.mode == SelectedTarget.MODE_FOLLOW,
                     "%s: expected FOLLOW" % message)
        self.require(self.selected.target.source == TrackedTarget.SOURCE_UWB,
                     "%s: expected UWB owner source" % message)

    def wait_for_selected_mode(self, task_id, mode, timeout=2.0):
        self.wait_until(
            lambda: self.selected is not None
            and self.selected.task_id == task_id
            and self.task_state is not None
            and self.selected.task_revision == self.task_state.revision
            and self.selected.mode == mode,
            timeout,
            "task %u did not publish selected mode %u" % (task_id, mode),
        )

    def run(self):
        deadline = time.monotonic() + 5.0
        while (self.uwb_pub.get_num_connections() == 0 or self.visual_pub.get_num_connections() == 0) \
                and time.monotonic() < deadline:
            rospy.sleep(0.05)
        self.require(self.uwb_pub.get_num_connections() > 0, "UWB adapter did not subscribe")
        self.require(self.visual_pub.get_num_connections() > 0, "visual pipeline did not subscribe")

        rospy.wait_for_service("follow/set_armed", timeout=3.0)
        rospy.wait_for_service("follow/set_emergency_stop", timeout=3.0)
        rospy.wait_for_service("follow/task/start", timeout=3.0)
        rospy.wait_for_service("follow/task/cancel", timeout=3.0)
        rospy.wait_for_service("follow/task/complete", timeout=3.0)
        arm = rospy.ServiceProxy("follow/set_armed", SetBool)
        estop = rospy.ServiceProxy("follow/set_emergency_stop", SetBool)
        start = rospy.ServiceProxy("follow/task/start", StartTask)
        cancel = rospy.ServiceProxy("follow/task/cancel", CancelTask)
        complete = rospy.ServiceProxy("follow/task/complete", CompleteTask)

        # A task cannot be opened around an absent or coasting candidate. This
        # prevents a later arbitrary person from being acquired under old consent.
        self.publish_inputs(0.3, uwb=(2.0, 0.4, True), visual=(0.0, 0.0, False))
        self.require(not start(1000, "hello", 8.0).success,
                     "start without a fresh TRACKED visual target must fail")
        self.publish_inputs(
            0.2, uwb=(2.0, 0.4, True),
            visual=(2.0, 0.0, TrackedTarget.STATE_COASTING))
        self.require(not start(1001, "hello", 8.0).success,
                     "start from a COASTING visual target must fail")

        # Even a continuously valid visual candidate cannot steal control before
        # an explicit task start.
        self.publish_inputs(0.8, uwb=(2.0, 0.4, True), visual=(2.0, -0.4, True))
        self.require_owner_follow("inactive task gate")
        self.require(self.command.vx > 0.2 and self.command.wz > 0.0,
                     "UWB distance/bearing must command motion while gate is closed")
        self.require(abs(self.velocity.linear.x) < 1e-5,
                     "controller must default to disarmed")
        self.require(arm(True).success, "arming service failed")
        self.publish_inputs(0.35, uwb=(2.0, 0.4, True), visual=(2.0, -0.4, True))
        self.require(self.velocity.linear.x > 0.0,
                     "controller must accept UWB FOLLOW velocity")

        # Start binds the current fresh target to a concrete task generation.
        started = start(1101, "hello", 8.0)
        self.require(started.success and started.task_id != 0,
                     "fresh TRACKED target must start a nonzero task")
        first_task_id = started.task_id
        retry = start(1101, "hello", 8.0)
        self.require(retry.success and retry.task_id == first_task_id,
                     "same request_id and payload must be idempotent")
        self.require(not start(1101, "hello", 9.0).success,
                     "same request_id with a different payload must be rejected")
        self.require(not start(1102, "hello", 8.0).success,
                     "a second start while a task is active must be rejected")
        self.publish_inputs(0.6, uwb=(2.0, 0.0, True), visual=(2.0, -0.4, True))
        self.wait_for_task_state(first_task_id, TaskState.STATE_APPROACHING)
        self.wait_for_selected_mode(first_task_id, SelectedTarget.MODE_APPROACH)
        self.require(self.selected.mode == SelectedTarget.MODE_APPROACH,
                     "active visual task must enter APPROACH")
        self.require(self.selected.target.source == TrackedTarget.SOURCE_VISUAL_RANGE,
                     "APPROACH must select the gated visual task target")
        self.require(self.command.wz < 0.0,
                     "visual task target on the right must command negative yaw")

        # A stale completion cannot finish the current task.
        self.require(not complete(
            first_task_id + 1, self.task_state.revision,
            self.safety_revision(), True, "stale completion").success,
                     "complete with a wrong task_id must be rejected")

        # Arrival must pass through HOLD before ACTION; both modes are hard stops.
        # Move in physically plausible steps so the continuity jump gate remains
        # active in this production-path integration test.
        self.publish_inputs(0.15, uwb=(2.0, 0.0, True), visual=(1.7, -0.25, True))
        self.publish_inputs(0.15, uwb=(2.0, 0.0, True), visual=(1.4, -0.10, True))
        self.publish_inputs(0.25, uwb=(2.0, 0.0, True), visual=(1.2, 0.0, True))
        self.wait_for_task_state(first_task_id, TaskState.STATE_HOLDING)
        self.wait_for_selected_mode(first_task_id, SelectedTarget.MODE_HOLD)
        self.require(self.selected.mode == SelectedTarget.MODE_HOLD,
                     "reached visual task target must HOLD")
        self.require(abs(self.velocity.linear.x) < 1e-5,
                     "HOLD must stop the base")
        self.publish_inputs(0.7, uwb=(2.0, 0.0, True), visual=(1.2, 0.0, True))
        self.wait_for_task_state(first_task_id, TaskState.STATE_ACTION)
        action_revision = self.task_state.revision
        self.wait_for_selected_mode(first_task_id, SelectedTarget.MODE_ACTION)
        self.require(self.selected.mode == SelectedTarget.MODE_ACTION,
                     "confirmed HOLD must enter ACTION")
        self.require(abs(self.velocity.linear.x) < 1e-5
                     and abs(self.velocity.angular.z) < 1e-5,
                     "ACTION must keep the base stopped")
        self.wait_until(
            lambda: self.status is not None
            and self.status.task_id == first_task_id
            and self.status.task_state == TaskState.STATE_ACTION
            and self.status.task_active
            and self.status.task_action == "hello",
            1.0,
            "follow/status must expose the active task context",
        )
        self.require(not cancel(first_task_id + 1, "stale cancellation").success,
                     "cancel with a wrong task_id must be rejected")

        finished = complete(
            first_task_id, action_revision, self.safety_revision(),
            True, "test action completed")
        self.require(finished.success, "matching completion must be accepted")
        self.require(complete(
            first_task_id, action_revision, self.safety_revision(),
            True, "test action completed").success,
                     "matching completion retry must be idempotent")
        self.wait_for_task_state(first_task_id, TaskState.STATE_COMPLETED)
        self.publish_inputs(0.25, uwb=(2.0, 0.0, True), visual=(1.2, 0.0, True))
        self.require_owner_follow("completed task")

        # Cancel is task-ID matched and idempotent. A cancelled visual task must
        # immediately return control to the UWB owner.
        self.publish_inputs(0.25, uwb=(2.0, 0.0, True), visual=(2.0, 0.2, True))
        cancelled_task = start(1151, "hello", 8.0)
        self.require(cancelled_task.success, "cancel test task must start")
        self.publish_inputs(0.35, uwb=(2.0, 0.0, True), visual=(2.0, 0.2, True))
        self.wait_for_task_state(cancelled_task.task_id, TaskState.STATE_APPROACHING)
        self.require(cancel(cancelled_task.task_id, "operator_cancelled").success,
                     "matching cancel must be accepted")
        self.require(cancel(cancelled_task.task_id, "operator_cancelled").success,
                     "matching cancel retry must be idempotent")
        self.wait_for_task_state(cancelled_task.task_id, TaskState.STATE_CANCELLED)
        self.publish_inputs(0.2, uwb=(2.0, 0.0, True), visual=(2.0, 0.2, True))
        self.require_owner_follow("cancelled task")

        # A hard loss closes the task generation. A newly visible person after
        # failure must not be silently acquired; another explicit start is needed.
        self.publish_inputs(0.25, uwb=(2.0, 0.0, True), visual=(2.0, 0.2, True))
        started = start(1201, "hello", 8.0)
        self.require(started.success and started.task_id != first_task_id,
                     "a new request must create a new task generation")
        second_task_id = started.task_id
        self.publish_inputs(0.5, uwb=(2.0, 0.0, True), visual=(2.0, 0.2, True))
        self.wait_for_task_state(second_task_id, TaskState.STATE_APPROACHING)
        self.require(not cancel(first_task_id, "delayed old cancel").success,
                     "delayed cancel for an old task must not close the new task")
        self.publish_inputs(0.3, uwb=(2.0, 0.0, True), visual=(2.0, 0.2, False, 1))
        self.wait_for_task_state(second_task_id, TaskState.STATE_FAILED)
        self.require_owner_follow("failed task fallback")
        # Keep the replacement candidate visible beyond the terminal-state hold;
        # returning to task IDLE still must not reopen the gate.
        self.publish_inputs(2.3, uwb=(2.0, 0.0, True), visual=(2.0, -0.5, True, 2))
        self.require_owner_follow("new person after hard loss")
        self.require(self.task_state is not None and not self.task_state.active,
                     "failed task must remain closed after terminal diagnostics expire")

        # Emergency stop cancels a fresh task and disarms the base. Clearing it
        # does not revive that task or automatically re-arm motion.
        emergency_task = start(1301, "hello", 8.0)
        self.require(emergency_task.success, "emergency-stop test task must start")
        self.publish_inputs(0.35, uwb=(2.0, 0.0, True), visual=(2.0, -0.5, True, 2))
        self.require(estop(True).success, "emergency stop must be accepted")
        self.wait_for_task_state(emergency_task.task_id, TaskState.STATE_CANCELLED)
        self.require(abs(self.velocity.linear.x) < 1e-5,
                     "emergency stop must stop the base")
        self.require(estop(False).success, "emergency stop must clear")
        self.publish_inputs(0.2, uwb=(2.0, 0.0, True), visual=(2.0, -0.5, True, 2))
        self.require_owner_follow("cleared emergency stop with cancelled task")
        self.require(abs(self.velocity.linear.x) < 1e-5,
                     "clearing emergency stop must leave the base disarmed")

        # Existing fail-closed behavior remains intact when no source is valid.
        self.publish_inputs(0.8, uwb=(0.0, 0.0, False), visual=(2.0, -0.5, True, 2))
        self.require(not self.selected.target.valid,
                     "inactive visual gate cannot replace a lost owner")
        self.require(self.selected.mode == SelectedTarget.MODE_IDLE,
                     "loss of the owner with no active task must enter IDLE")
        self.require(abs(self.velocity.linear.x) < 1e-5
                     and abs(self.velocity.angular.z) < 1e-5,
                     "loss of all authorized sources must stop")


class UwbPrimaryPolicyTestCase(unittest.TestCase):
    def test_uwb_primary_policy(self):
        UwbPrimaryPolicyTest().run()
        rospy.loginfo("UWB-primary explicit task-gate integration test passed")


if __name__ == "__main__":
    rospy.init_node("uwb_primary_policy_test")
    rostest.rosrun("hand_up_follow", "uwb_primary_policy", UwbPrimaryPolicyTestCase)
