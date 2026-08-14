#!/usr/bin/env python3
import threading
import time
import unittest

import rospy
import rostest
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool

from hand_up_follow.msg import ActionStatus, SafetyState, TaskState
from hand_up_follow.srv import CompleteTask, CompleteTaskResponse


STATE_NAMES = {
    TaskState.STATE_IDLE: "IDLE",
    TaskState.STATE_ACQUIRING: "ACQUIRING",
    TaskState.STATE_APPROACHING: "APPROACHING",
    TaskState.STATE_HOLDING: "HOLDING",
    TaskState.STATE_ACTION: "ACTION",
    TaskState.STATE_COMPLETED: "COMPLETED",
    TaskState.STATE_FAILED: "FAILED",
    TaskState.STATE_CANCELLED: "CANCELLED",
}


class ActionExecutorHarness:
    def __init__(self):
        self.lock = threading.Lock()
        self.status = None
        self.completions = []
        self.armed = True
        self.emergency_stop = False
        self.safety_revision = 0

        self.task_pub = rospy.Publisher(
            "follow/task_state", TaskState, queue_size=10, latch=True)
        self.safety_pub = rospy.Publisher(
            "follow/safety_state", SafetyState, queue_size=10)
        self.velocity_pub = rospy.Publisher("cmd_vel", Twist, queue_size=10)
        self.complete_service = rospy.Service(
            "follow/task/complete", CompleteTask, self.on_complete)
        rospy.Subscriber(
            "follow/action_status", ActionStatus, self.on_status, queue_size=20)
        self.heartbeat = rospy.Timer(rospy.Duration(0.02), self.publish_heartbeat)

    def on_status(self, message):
        with self.lock:
            self.status = message

    def on_complete(self, request):
        with self.lock:
            self.completions.append((
                int(request.task_id), int(request.revision),
                int(request.safety_revision), bool(request.action_success),
                str(request.detail)))
        return CompleteTaskResponse(True, "completion recorded by test")

    def publish_heartbeat(self, _event=None):
        with self.lock:
            armed = self.armed
            emergency_stop = self.emergency_stop
            revision = self.safety_revision
        safety = SafetyState()
        safety.header.stamp = rospy.Time.now()
        safety.revision = revision
        safety.armed = armed
        safety.emergency_stop = emergency_stop
        self.safety_pub.publish(safety)
        self.velocity_pub.publish(Twist())

    def set_safety(self, armed, emergency_stop=False):
        with self.lock:
            if self.armed != armed or self.emergency_stop != emergency_stop:
                self.safety_revision += 1
            self.armed = armed
            self.emergency_stop = emergency_stop
        self.publish_heartbeat()

    @staticmethod
    def task_message(task_id, revision, state, action="hello"):
        message = TaskState()
        message.header.stamp = rospy.Time.now()
        message.request_id = task_id + 10000
        message.task_id = task_id
        message.revision = revision
        message.track_id = 1
        message.state = state
        message.state_name = STATE_NAMES[state]
        message.active = state in (
            TaskState.STATE_ACQUIRING,
            TaskState.STATE_APPROACHING,
            TaskState.STATE_HOLDING,
            TaskState.STATE_ACTION,
        )
        message.action = action
        message.target_valid = state in (
            TaskState.STATE_ACQUIRING,
            TaskState.STATE_APPROACHING,
            TaskState.STATE_HOLDING,
        )
        message.timeout = 10.0
        message.duration = 0.0
        message.remaining = 10.0
        message.detail = "rostest_%s" % STATE_NAMES[state].lower()
        return message

    def publish_task_for(self, task_id, revision, state, seconds, action="hello"):
        deadline = time.monotonic() + seconds
        rate = rospy.Rate(50)
        while time.monotonic() < deadline and not rospy.is_shutdown():
            self.task_pub.publish(
                self.task_message(task_id, revision, state, action))
            rate.sleep()

    def completion_count(self, task_id):
        with self.lock:
            return sum(item[0] == task_id for item in self.completions)

    def completion_for(self, task_id):
        with self.lock:
            return [item for item in self.completions if item[0] == task_id]

    def latest_status(self):
        with self.lock:
            return self.status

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

    def wait_status(self, task_id, states, timeout=2.0):
        if not isinstance(states, (tuple, list, set)):
            states = (states,)

        def matches():
            status = self.latest_status()
            return (status is not None and status.task_id == task_id
                    and status.state in states)

        self.wait_until(
            matches, timeout,
            "task %u did not enter executor states %s (latest=%s)" % (
                task_id, tuple(states), self.describe_status()))
        return self.latest_status()

    def describe_status(self):
        status = self.latest_status()
        if status is None:
            return None
        return (status.task_id, status.task_revision, status.state,
                status.state_name, status.dispatch_count, status.detail)

    def enter_action(self, task_id, hold_revision, action="hello"):
        self.publish_task_for(
            task_id, hold_revision, TaskState.STATE_HOLDING, 0.16, action)
        self.publish_task_for(
            task_id, hold_revision + 1, TaskState.STATE_ACTION, 0.10, action)

    def run(self):
        deadline = time.monotonic() + 5.0
        while time.monotonic() < deadline and not rospy.is_shutdown():
            if (self.task_pub.get_num_connections() > 0
                    and self.safety_pub.get_num_connections() > 0
                    and self.velocity_pub.get_num_connections() > 0):
                break
            rospy.sleep(0.02)
        self.require(self.task_pub.get_num_connections() > 0,
                     "action executor did not subscribe to task state")
        self.require(self.safety_pub.get_num_connections() > 0,
                     "action executor did not subscribe to safety state")
        self.require(self.velocity_pub.get_num_connections() > 0,
                     "action executor did not subscribe to cmd_vel")
        rospy.wait_for_service("follow/action/set_enabled", timeout=3.0)
        set_enabled = rospy.ServiceProxy("follow/action/set_enabled", SetBool)
        self.require(set_enabled(True).success, "executor enable service failed")
        self.set_safety(True, False)
        rospy.sleep(0.12)

        # A latched ACTION observed without the preceding task edge is not
        # authority to replay a physical action after an executor restart.
        self.publish_task_for(101, 2, TaskState.STATE_ACTION, 0.22)
        blocked = self.wait_status(101, ActionStatus.STATE_BLOCKED)
        self.require(blocked.dispatch_count == 0,
                     "unclaimed startup ACTION must not increment dispatch_count")
        rospy.sleep(0.12)
        self.require(self.completion_count(101) == 0,
                     "unclaimed startup ACTION must not complete the task")

        # The sole valid claim edge is HOLDING revision N -> ACTION revision
        # N+1. Repeated ACTION heartbeats may dispatch and complete only once.
        self.enter_action(201, 10)
        self.wait_until(
            lambda: self.completion_count(201) == 1, 2.0,
            "valid hello ACTION did not complete")
        self.publish_task_for(201, 11, TaskState.STATE_ACTION, 0.35)
        rospy.sleep(0.10)
        hello_calls = self.completion_for(201)
        self.require(len(hello_calls) == 1,
                     "repeated ACTION heartbeat dispatched more than once: %s"
                     % (hello_calls,))
        self.require(hello_calls[0][1] == 11 and hello_calls[0][3],
                     "hello completion must match ACTION revision and succeed")
        succeeded = self.wait_status(201, ActionStatus.STATE_SUCCEEDED)
        self.require(succeeded.dispatch_count == 1,
                     "successful hello must have exactly one dispatch")

        # An unsupported name passes through a valid edge but is rejected before
        # backend dispatch. It closes the claimed ACTION as a task failure.
        self.enter_action(301, 20, "not_whitelisted")
        self.wait_until(
            lambda: self.completion_count(301) == 1, 1.5,
            "unknown action was not reported to task manager")
        unknown_calls = self.completion_for(301)
        self.require(not unknown_calls[0][3] and unknown_calls[0][1] == 21,
                     "unknown action must fail the matching ACTION revision")
        unknown = self.wait_status(301, ActionStatus.STATE_FAILED)
        self.require(unknown.dispatch_count == 0,
                     "unknown action must fail before backend dispatch")

        # Reusing the HOLD revision for ACTION is stale. It cannot be claimed,
        # dispatched, or used to close the task.
        self.publish_task_for(401, 30, TaskState.STATE_HOLDING, 0.15)
        self.publish_task_for(401, 30, TaskState.STATE_ACTION, 0.22)
        stale = self.wait_status(401, ActionStatus.STATE_BLOCKED)
        self.require(stale.dispatch_count == 0,
                     "stale ACTION revision must not dispatch")
        rospy.sleep(0.10)
        self.require(self.completion_count(401) == 0,
                     "stale ACTION revision must not complete the task")

        # Loss of the armed safety condition while a claimed action is running
        # cancels it and reports failure exactly once.
        self.set_safety(True, False)
        self.enter_action(501, 40)
        self.wait_status(501, ActionStatus.STATE_RUNNING, timeout=1.0)
        self.set_safety(False, False)
        self.wait_until(
            lambda: self.completion_count(501) == 1, 1.5,
            "disarmed running ACTION was not cancelled")
        disarm_calls = self.completion_for(501)
        self.require(not disarm_calls[0][3] and disarm_calls[0][1] == 41,
                     "disarm cancellation must fail the matching revision")
        self.wait_status(
            501, (ActionStatus.STATE_CANCELLED, ActionStatus.STATE_FAILED))
        self.publish_task_for(501, 41, TaskState.STATE_ACTION, 0.15)
        self.require(self.completion_count(501) == 1,
                     "cancelled ACTION heartbeat must not redispatch")

        # Emergency stop has the same fail-closed cancellation semantics and
        # remains distinct in the published diagnostic safety state.
        self.set_safety(True, False)
        rospy.sleep(0.08)
        self.enter_action(601, 50)
        self.wait_status(601, ActionStatus.STATE_RUNNING, timeout=1.0)
        self.set_safety(True, True)
        self.wait_until(
            lambda: self.completion_count(601) == 1, 1.5,
            "emergency-stopped ACTION was not cancelled")
        estop_calls = self.completion_for(601)
        self.require(not estop_calls[0][3] and estop_calls[0][1] == 51,
                     "emergency-stop cancellation must fail matching revision")
        estopped = self.wait_status(
            601, (ActionStatus.STATE_CANCELLED, ActionStatus.STATE_FAILED))
        self.require(estopped.emergency_stop,
                     "action status must expose active emergency stop")

        # A controller/heartbeat producer can disappear without publishing a
        # final disarm message.  Stop both safety and velocity heartbeats while
        # a deliberately longer dry-run is active; the executor must cancel on
        # freshness timeout before the backend reports success.
        self.set_safety(True, False)
        rospy.sleep(0.08)
        self.enter_action(701, 60)
        self.wait_status(701, ActionStatus.STATE_RUNNING, timeout=1.0)
        self.heartbeat.shutdown()
        self.wait_until(
            lambda: self.completion_count(701) == 1, 1.5,
            "stale safety heartbeat did not cancel running ACTION")
        stale_safety_calls = self.completion_for(701)
        self.require(
            not stale_safety_calls[0][3]
            and stale_safety_calls[0][1] == 61
            and "safety_state_stale" in stale_safety_calls[0][4],
            "stale safety cancellation must fail the exact ACTION revision: %s"
            % (stale_safety_calls,))
        stale_safety = self.wait_status(
            701, (ActionStatus.STATE_CANCELLED, ActionStatus.STATE_FAILED))
        self.require(stale_safety.dispatch_count == 1,
                     "stale heartbeat cancellation must not redispatch")


class ActionExecutorTestCase(unittest.TestCase):
    def test_action_executor(self):
        ActionExecutorHarness().run()
        rospy.loginfo("action executor safety and idempotency rostest passed")


if __name__ == "__main__":
    rospy.init_node("action_executor_test")
    rostest.rosrun(
        "hand_up_follow", "action_executor", ActionExecutorTestCase)
