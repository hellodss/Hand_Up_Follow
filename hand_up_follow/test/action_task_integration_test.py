#!/usr/bin/env python3
"""Real-node task-to-action integration test with no UWB dependency."""

import copy
import threading
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool

from hand_up_follow.msg import ActionStatus, TaskState, TrackedTarget
from hand_up_follow.srv import StartTask


class ActionTaskIntegrationHarness:
    def __init__(self):
        self.lock = threading.Lock()
        self.task_history = []
        self.action_history = []
        self.velocity_history = []
        self.latest_task = None

        self.visual_pub = rospy.Publisher(
            "follow/visual_target", TrackedTarget, queue_size=1)
        rospy.Subscriber(
            "follow/task_state", TaskState, self.on_task_state, queue_size=100)
        rospy.Subscriber(
            "follow/action_status", ActionStatus, self.on_action_status,
            queue_size=100)
        rospy.Subscriber("cmd_vel", Twist, self.on_velocity, queue_size=100)

    def on_task_state(self, message):
        received = time.monotonic()
        with self.lock:
            snapshot = copy.deepcopy(message)
            self.latest_task = snapshot
            self.task_history.append((received, snapshot))

    def on_action_status(self, message):
        with self.lock:
            self.action_history.append((time.monotonic(), copy.deepcopy(message)))

    def on_velocity(self, message):
        with self.lock:
            task = copy.deepcopy(self.latest_task)
            self.velocity_history.append((
                time.monotonic(),
                0 if task is None else int(task.task_id),
                TaskState.STATE_IDLE if task is None else int(task.state),
                0 if task is None else int(task.revision),
                float(message.linear.x),
                float(message.angular.z),
            ))

    @staticmethod
    def require(condition, message):
        if not condition:
            raise AssertionError(message)

    def wait_until(self, predicate, timeout, message):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if predicate():
                return
            rospy.sleep(0.01)
        self.require(predicate(), message)

    def task_messages(self, task_id, state=None, revision=None):
        with self.lock:
            messages = [copy.deepcopy(item[1]) for item in self.task_history
                        if item[1].task_id == task_id]
        if state is not None:
            messages = [message for message in messages if message.state == state]
        if revision is not None:
            messages = [message for message in messages
                        if message.revision == revision]
        return messages

    def action_messages(self, task_id, revision=None):
        with self.lock:
            messages = [copy.deepcopy(item[1]) for item in self.action_history
                        if item[1].task_id == task_id]
        if revision is not None:
            messages = [message for message in messages
                        if message.task_revision == revision]
        return messages

    def velocity_snapshot(self):
        with self.lock:
            return list(self.velocity_history)

    def wait_for_task_state(self, task_id, state, timeout=3.0):
        self.wait_until(
            lambda: bool(self.task_messages(task_id, state=state)),
            timeout,
            "task %u did not enter state %u; history=%s" % (
                task_id, state,
                [(message.revision, message.state_name, message.detail)
                 for message in self.task_messages(task_id)]),
        )
        return self.task_messages(task_id, state=state)[-1]

    def publish_target_for(self, seconds, x, y=0.0, track_id=17):
        deadline = time.monotonic() + seconds
        rate = rospy.Rate(50)
        while time.monotonic() < deadline and not rospy.is_shutdown():
            target = TrackedTarget()
            target.header.stamp = rospy.Time.now()
            target.header.frame_id = "base_link"
            target.track_id = track_id
            target.pose.position.x = x
            target.pose.position.y = y
            target.pose.orientation.w = 1.0
            target.state = TrackedTarget.STATE_TRACKED
            target.source = TrackedTarget.SOURCE_VISUAL_RANGE
            target.valid = True
            target.confidence = 0.95
            target.position_variance = 0.04
            self.visual_pub.publish(target)
            rate.sleep()

    def wait_for_zero_velocity(self, task_id, state, timeout=1.0):
        def has_zero_sample():
            return any(
                sample[1] == task_id and sample[2] == state
                and abs(sample[4]) <= 1e-5 and abs(sample[5]) <= 1e-5
                for sample in self.velocity_snapshot())

        self.wait_until(
            has_zero_sample, timeout,
            "task %u state %u did not produce a zero cmd_vel" % (task_id, state))

    def run(self):
        self.wait_until(
            lambda: self.visual_pub.get_num_connections() >= 2,
            5.0,
            "task_manager and behavior_manager did not subscribe to visual target",
        )
        rospy.wait_for_service("follow/set_armed", timeout=5.0)
        rospy.wait_for_service("follow/task/start", timeout=5.0)
        arm = rospy.ServiceProxy("follow/set_armed", SetBool)
        start = rospy.ServiceProxy("follow/task/start", StartTask)

        # Establish a fresh candidate first, then arm the real controller and
        # open one explicit task. No owner/UWB topic is present in this test.
        self.publish_target_for(0.30, 2.0, 0.20)
        self.require(arm(True).success, "controller arm request failed")
        started = start(81001, "hello", 8.0)
        self.require(started.success and started.task_id != 0,
                     "fresh visual target did not start a task: %s" % started.message)
        task_id = int(started.task_id)

        self.publish_target_for(0.35, 2.0, 0.20)
        self.wait_for_task_state(task_id, TaskState.STATE_APPROACHING)
        self.wait_until(
            lambda: any(sample[1] == task_id
                        and sample[2] == TaskState.STATE_APPROACHING
                        and (abs(sample[4]) > 1e-3 or abs(sample[5]) > 1e-3)
                        for sample in self.velocity_snapshot()),
            1.0,
            "armed visual APPROACH did not command motion",
        )

        # Approach the hold point in increments below the continuity jump gate.
        self.publish_target_for(0.14, 1.70, 0.12)
        self.publish_target_for(0.14, 1.42, 0.05)
        self.publish_target_for(0.22, 1.20, 0.00)
        holding = self.wait_for_task_state(task_id, TaskState.STATE_HOLDING)
        self.wait_for_zero_velocity(task_id, TaskState.STATE_HOLDING)

        # Continue the same target heartbeat. The task manager must emit
        # repeated ACTION snapshots, while the executor dispatches only once and
        # calls CompleteTask itself after its dry-run backend finishes.
        self.publish_target_for(0.85, 1.20, 0.00)
        action = self.wait_for_task_state(task_id, TaskState.STATE_ACTION)
        self.require(action.revision > holding.revision,
                     "ACTION must use a newer task revision than HOLDING")
        action_revision = int(action.revision)
        self.wait_for_zero_velocity(task_id, TaskState.STATE_ACTION)
        completed = self.wait_for_task_state(
            task_id, TaskState.STATE_COMPLETED, timeout=3.0)
        self.require(completed.detail == "dry_run_completed",
                     "task was not completed automatically by dry-run executor: %s"
                     % completed.detail)

        action_heartbeats = self.task_messages(
            task_id, state=TaskState.STATE_ACTION, revision=action_revision)
        self.require(len(action_heartbeats) >= 3,
                     "test did not observe repeated ACTION heartbeats: %u"
                     % len(action_heartbeats))

        self.wait_until(
            lambda: any(message.dispatch_count == 1
                        for message in self.action_messages(task_id, action_revision)),
            2.0,
            "executor did not publish the matching one-shot dispatch status",
        )
        rospy.sleep(0.25)
        statuses = self.action_messages(task_id, action_revision)
        self.require(statuses, "no ActionStatus matched the task ACTION token")
        self.require(all(message.backend == "dry_run" and message.dry_run
                         for message in statuses),
                     "matching ActionStatus did not identify the dry-run backend")
        self.require(max(message.dispatch_count for message in statuses) == 1,
                     "repeated ACTION state redispatched the backend")
        self.require(not any(message.dispatch_count > 1 for message in statuses),
                     "executor reported more than one dispatch")

        # A normal disarm during ACTION is a task cancellation, not a latent
        # action that remains open until its long timeout. This also verifies
        # that an old safety-revision completion cannot finish the task.
        self.wait_for_task_state(task_id, TaskState.STATE_IDLE, timeout=3.0)
        self.publish_target_for(0.20, 1.20, 0.00, track_id=18)
        self.require(arm(True).success, "controller re-arm request failed")
        cancelled = start(81002, "hello", 8.0)
        self.require(cancelled.success, "disarm test task did not start")
        cancelled_id = int(cancelled.task_id)
        self.publish_target_for(0.30, 1.20, 0.00, track_id=18)
        self.wait_for_task_state(cancelled_id, TaskState.STATE_HOLDING)
        self.publish_target_for(0.30, 1.20, 0.00, track_id=18)
        cancel_action = self.wait_for_task_state(
            cancelled_id, TaskState.STATE_ACTION)
        self.wait_until(
            lambda: any(
                message.task_revision == cancel_action.revision
                and message.state == ActionStatus.STATE_RUNNING
                and message.dispatch_count == 1
                for message in self.action_messages(cancelled_id)),
            1.0,
            "dry-run executor did not enter RUNNING before disarm",
        )
        self.require(arm(False).success, "disarm during ACTION failed")
        cancelled_state = self.wait_for_task_state(
            cancelled_id, TaskState.STATE_CANCELLED, timeout=1.0)
        self.require(cancelled_state.detail == "disarmed_during_action",
                     "disarm did not close ACTION immediately: %s"
                     % cancelled_state.detail)


class ActionTaskIntegrationTestCase(unittest.TestCase):
    def test_action_task_integration(self):
        ActionTaskIntegrationHarness().run()
        rospy.loginfo(
            "task-manager to dry-run action-executor integration test passed")


if __name__ == "__main__":
    rospy.init_node("action_task_integration_test")
    rostest.rosrun(
        "hand_up_follow", "action_task_integration", ActionTaskIntegrationTestCase)
