#!/usr/bin/env python3
import copy
from collections import OrderedDict
import math
import secrets
import threading
import time

import rospy
from std_msgs.msg import Bool

from hand_up_follow.msg import SafetyState, SelectedTarget, TaskState, TaskTarget, TrackedTarget
from hand_up_follow.srv import (
    CancelTask,
    CancelTaskResponse,
    CompleteTask,
    CompleteTaskResponse,
    StartTask,
    StartTaskResponse,
)


class TaskManager:
    """Owns the explicit visual-approach task lifecycle.

    A task binds the current tracker lock generation (track_id). This is not a
    biometric identity, but it prevents a hard-loss reacquisition from silently
    continuing under the old task generation.
    """

    ACTIVE_STATES = (
        TaskState.STATE_ACQUIRING,
        TaskState.STATE_APPROACHING,
        TaskState.STATE_HOLDING,
        TaskState.STATE_ACTION,
    )
    TERMINAL_STATES = (
        TaskState.STATE_COMPLETED,
        TaskState.STATE_FAILED,
        TaskState.STATE_CANCELLED,
    )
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

    def __init__(self):
        self.rate_hz = max(float(rospy.get_param("~task_rate", 25.0)), 1.0)
        self.visual_timeout = max(float(rospy.get_param("~task_visual_timeout", 0.7)), 0.05)
        self.visual_loss_timeout = max(
            float(rospy.get_param("~task_visual_loss_timeout", self.visual_timeout)), 0.05)
        self.selected_timeout = max(
            float(rospy.get_param("~selected_target_timeout", 0.7)), 0.05)
        self.selected_heartbeat_timeout = max(
            float(rospy.get_param("~task_selected_heartbeat_timeout", 0.12)), 0.05)
        self.safety_state_timeout = max(
            float(rospy.get_param("~task_safety_state_timeout", 0.5)), 0.05)
        self.future_stamp_tolerance = max(
            float(rospy.get_param("~task_future_stamp_tolerance", 0.10)), 0.0)
        self.acquire_time = max(float(rospy.get_param("~task_acquire_time", 0.2)), 0.0)
        self.hold_confirm_time = max(
            float(rospy.get_param("~task_hold_confirm_time", 0.5)), 0.0)
        self.action_timeout = max(
            float(rospy.get_param("~task_action_timeout", 15.0)), 0.0)
        self.default_total_timeout = max(
            float(rospy.get_param("~task_total_timeout", 30.0)), 0.1)
        self.max_total_timeout = max(
            float(rospy.get_param("~task_max_timeout", 300.0)), self.default_total_timeout)
        self.terminal_hold = max(
            float(rospy.get_param("~task_terminal_state_hold", 1.0)), 0.0)
        self.max_target_jump = max(
            float(rospy.get_param("~task_max_target_jump", 0.75)), 0.0)
        self.request_cache_size = max(
            int(rospy.get_param("~task_request_cache_size", 256)), 1)
        self.default_action = str(rospy.get_param("~task_action", "hello")).strip()
        configured_actions = rospy.get_param("~task_allowed_actions", [self.default_action])
        if isinstance(configured_actions, str):
            configured_actions = [configured_actions]
        self.allowed_actions = {
            str(action).strip() for action in configured_actions if str(action).strip()}
        if not self.allowed_actions:
            raise rospy.ROSInitException("task_allowed_actions must not be empty")
        self.base_frame = rospy.get_param("~base_frame", "base_link")

        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        self.state = TaskState.STATE_IDLE
        self.state_since_ros = now_ros
        self.state_since_mono = now_mono
        self.task_started_ros = rospy.Time(0)
        self.task_started_mono = None
        self.task_finished_mono = None
        self.task_deadline_mono = None
        self.terminal_until_mono = None
        self.approach_started_mono = None
        self.acquire_since_mono = None
        self.hold_confirm_since_mono = None
        # A randomized process epoch makes a delayed request from a previous
        # task-manager process extremely unlikely to collide after restart.
        self.task_sequence = secrets.randbelow(4294967295)
        self.task_id = 0
        self.revision = 0
        self.task_track_id = 0
        self.request_id = 0
        self.request_records = OrderedDict()
        self.cancel_records = OrderedDict()
        self.complete_records = OrderedDict()
        self.action = ""
        self.task_timeout = 0.0
        self.detail = ""

        self.visual = None
        self.visual_received_mono = None
        self.saw_post_start_visual = False
        self.authorized_target = None
        self.selected = None
        self.selected_received_mono = None
        self.emergency_stop = False
        self.safety_state = None
        self.safety_received_mono = None
        self.lock = threading.RLock()

        self.target_publisher = rospy.Publisher(
            "follow/task_target", TaskTarget, queue_size=1)
        self.state_publisher = rospy.Publisher(
            "follow/task_state", TaskState, queue_size=1, latch=True)
        rospy.Subscriber(
            "follow/visual_target", TrackedTarget, self.on_visual_target, queue_size=1)
        rospy.Subscriber(
            "follow/selected_target", SelectedTarget, self.on_selected_target, queue_size=1)
        rospy.Subscriber(
            "follow/emergency_stop", Bool, self.on_emergency_stop, queue_size=1)
        rospy.Subscriber(
            "follow/safety_state", SafetyState, self.on_safety_state, queue_size=1)
        self.start_service = rospy.Service(
            "follow/task/start", StartTask, self.start_task)
        self.cancel_service = rospy.Service(
            "follow/task/cancel", CancelTask, self.cancel_task)
        self.complete_service = rospy.Service(
            "follow/task/complete", CompleteTask, self.complete_action)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.on_timer)
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo(
            "Task manager started; explicit fresh TRACKED target required; allowed actions=%s",
            sorted(self.allowed_actions))

    @staticmethod
    def finite_target(target):
        values = (
            target.pose.position.x,
            target.pose.position.y,
            target.pose.position.z,
            target.pose.orientation.x,
            target.pose.orientation.y,
            target.pose.orientation.z,
            target.pose.orientation.w,
            target.confidence,
        )
        variance = float(target.position_variance)
        return (all(math.isfinite(float(value)) for value in values)
                and (math.isfinite(variance) or math.isinf(variance) and variance > 0.0))

    @staticmethod
    def ros_stamp_age(now_ros, stamp):
        if stamp == rospy.Time(0):
            return float("inf")
        return (now_ros - stamp).to_sec()

    def visual_is_valid_locked(self, now_ros, now_mono, require_tracked=False,
                               timeout=None):
        target = self.visual
        if target is None or self.visual_received_mono is None:
            return False
        max_age = self.visual_timeout if timeout is None else timeout
        receipt_age = now_mono - self.visual_received_mono
        stamp_age = self.ros_stamp_age(now_ros, target.header.stamp)
        allowed_states = ((TrackedTarget.STATE_TRACKED,)
                          if require_tracked else
                          (TrackedTarget.STATE_TRACKED, TrackedTarget.STATE_COASTING))
        return (
            0.0 <= receipt_age <= max_age
            and -self.future_stamp_tolerance <= stamp_age <= max_age
            and target.header.frame_id == self.base_frame
            and target.source == TrackedTarget.SOURCE_VISUAL_RANGE
            and target.state in allowed_states
            and target.valid
            and self.finite_target(target)
        )

    def on_visual_target(self, target):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            self.visual = copy.deepcopy(target)
            self.visual_received_mono = now_mono
            if self.state not in self.ACTIVE_STATES:
                return
            if self.state == TaskState.STATE_ACTION:
                return

            if target.track_id == 0 or target.track_id != self.task_track_id:
                self.transition_locked(
                    TaskState.STATE_FAILED, "visual_track_changed", now_ros, now_mono)
                self.publish_snapshot_locked(now_ros, now_mono)
                return

            if self.authorized_target is not None and self.max_target_jump > 0.0:
                dx = target.pose.position.x - self.authorized_target.pose.position.x
                dy = target.pose.position.y - self.authorized_target.pose.position.y
                dz = target.pose.position.z - self.authorized_target.pose.position.z
                if math.sqrt(dx * dx + dy * dy + dz * dz) > self.max_target_jump:
                    self.transition_locked(
                        TaskState.STATE_FAILED, "visual_target_jump", now_ros, now_mono)
                    self.publish_snapshot_locked(now_ros, now_mono)
                    return

            require_tracked = self.state == TaskState.STATE_ACQUIRING
            if not self.visual_is_valid_locked(
                    now_ros, now_mono, require_tracked=require_tracked,
                    timeout=self.visual_loss_timeout):
                reason = ("visual_not_stably_tracked" if require_tracked
                          else "visual_target_lost")
                self.transition_locked(TaskState.STATE_FAILED, reason, now_ros, now_mono)
                self.publish_snapshot_locked(now_ros, now_mono)
                return

            if self.visual_is_valid_locked(
                    now_ros, now_mono, require_tracked=require_tracked,
                    timeout=self.visual_loss_timeout):
                self.authorized_target = copy.deepcopy(self.visual)
                if (self.task_started_mono is not None
                        and self.visual_received_mono >= self.task_started_mono):
                    self.saw_post_start_visual = True

    def on_selected_target(self, selected):
        with self.lock:
            self.selected = copy.deepcopy(selected)
            self.selected_received_mono = time.monotonic()

    def on_emergency_stop(self, message):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            self.emergency_stop = bool(message.data)
            if self.emergency_stop and self.state in self.ACTIVE_STATES:
                self.transition_locked(
                    TaskState.STATE_CANCELLED, "emergency_stop", now_ros, now_mono)
                self.publish_snapshot_locked(now_ros, now_mono)

    def on_safety_state(self, message):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            self.safety_state = copy.deepcopy(message)
            self.safety_received_mono = now_mono
            safety_cancel = (
                message.emergency_stop and self.state in self.ACTIVE_STATES
                or not message.armed and self.state == TaskState.STATE_ACTION)
            if safety_cancel:
                self.emergency_stop = bool(message.emergency_stop)
                reason = ("emergency_stop" if message.emergency_stop
                          else "disarmed_during_action")
                self.transition_locked(
                    TaskState.STATE_CANCELLED, reason, now_ros, now_mono)
                self.publish_snapshot_locked(now_ros, now_mono)

    def next_task_id_locked(self):
        self.task_sequence = (self.task_sequence % 4294967295) + 1
        self.task_id = self.task_sequence
        return self.task_id

    def start_task(self, request):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            if request.request_id == 0:
                return StartTaskResponse(False, 0, "request_id must be non-zero")
            action = str(request.action).strip() or self.default_action
            requested_timeout = float(request.timeout)
            if not math.isfinite(requested_timeout):
                return StartTaskResponse(False, 0, "timeout must be finite")
            timeout = (requested_timeout if requested_timeout > 0.0
                       else self.default_total_timeout)
            fingerprint = (action, timeout)
            existing = self.request_records.get(request.request_id)
            if existing is not None:
                existing_task_id, existing_fingerprint = existing
                if existing_fingerprint != fingerprint:
                    return StartTaskResponse(
                        False, existing_task_id,
                        "request_id was already used with different parameters")
                self.request_records.move_to_end(request.request_id)
                return StartTaskResponse(
                    True, existing_task_id,
                    "request_id already belongs to task %u" % existing_task_id)
            if self.emergency_stop:
                return StartTaskResponse(False, 0, "emergency stop is active")
            if self.state in self.ACTIVE_STATES:
                return StartTaskResponse(
                    False, self.task_id, "task %u is already active" % self.task_id)

            if not action:
                return StartTaskResponse(False, 0, "action must be non-empty")
            if self.allowed_actions and action not in self.allowed_actions:
                return StartTaskResponse(False, 0, "action '%s' is not allowed" % action)
            if not math.isfinite(timeout) or timeout <= 0.0:
                return StartTaskResponse(False, 0, "timeout must be finite and positive")
            if timeout > self.max_total_timeout:
                return StartTaskResponse(
                    False, 0, "timeout exceeds maximum %.1f s" % self.max_total_timeout)
            if not self.visual_is_valid_locked(
                    now_ros, now_mono, require_tracked=True):
                return StartTaskResponse(
                    False, 0,
                    "a fresh TRACKED visual target in %s is required" % self.base_frame)
            if self.visual.track_id == 0:
                return StartTaskResponse(False, 0, "visual target has no track_id")

            task_id = self.next_task_id_locked()
            self.request_id = int(request.request_id)
            self.request_records[self.request_id] = (task_id, fingerprint)
            while len(self.request_records) > self.request_cache_size:
                self.request_records.popitem(last=False)
            self.cancel_records.pop(task_id, None)
            # Completion records are keyed by the immutable ACTION token
            # (task_id, revision). Task IDs are randomized per process and are
            # never reused intentionally, so old bounded records can remain for
            # idempotent retries.
            self.task_track_id = self.visual.track_id
            self.action = action
            self.task_timeout = timeout
            self.task_started_ros = now_ros
            self.task_started_mono = now_mono
            self.task_finished_mono = None
            self.task_deadline_mono = now_mono + timeout
            self.terminal_until_mono = None
            self.approach_started_mono = None
            self.acquire_since_mono = now_mono
            self.saw_post_start_visual = False
            self.authorized_target = copy.deepcopy(self.visual)
            self.selected = None
            self.selected_received_mono = None
            self.transition_locked(
                TaskState.STATE_ACQUIRING, "confirming_visual_target", now_ros, now_mono)
            self.publish_snapshot_locked(now_ros, now_mono)
            return StartTaskResponse(
                True, task_id, "started visual task %u (%s)" % (task_id, action))

    def cancel_task(self, request):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            existing = self.cancel_records.get(request.task_id)
            reason = str(request.reason).strip() or "cancelled_by_request"
            if existing is not None:
                if existing != reason:
                    return CancelTaskResponse(
                        False, "task cancel was already applied with a different reason")
                return CancelTaskResponse(True, "task %u is already cancelled" % request.task_id)
            if self.state not in self.ACTIVE_STATES:
                return CancelTaskResponse(False, "no active task")
            if request.task_id != self.task_id:
                return CancelTaskResponse(
                    False, "task_id does not match active task %u" % self.task_id)
            self.transition_locked(TaskState.STATE_CANCELLED, reason, now_ros, now_mono)
            self.cancel_records[request.task_id] = reason
            while len(self.cancel_records) > self.request_cache_size:
                self.cancel_records.popitem(last=False)
            self.publish_snapshot_locked(now_ros, now_mono)
            return CancelTaskResponse(True, "cancelled task %u" % self.task_id)

    def complete_action(self, request):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            completion_key = (int(request.task_id), int(request.revision))
            fingerprint = (int(request.safety_revision), bool(request.action_success),
                           str(request.detail).strip())
            existing = self.complete_records.get(completion_key)
            if existing is not None:
                if existing != fingerprint:
                    return CompleteTaskResponse(
                        False, "task completion was already applied with different results")
                self.complete_records.move_to_end(completion_key)
                return CompleteTaskResponse(
                    True, "task %u revision %u is already complete" % completion_key)
            if request.task_id != self.task_id:
                return CompleteTaskResponse(
                    False, "task_id does not match current task %u" % self.task_id)
            if request.revision == 0 or request.revision != self.revision:
                return CompleteTaskResponse(
                    False, "revision does not match current ACTION revision %u" % self.revision)
            if (self.safety_state is None or self.safety_received_mono is None
                    or not 0.0 <= now_mono - self.safety_received_mono <= self.safety_state_timeout
                    or self.safety_state.header.stamp == rospy.Time(0)
                    or not -self.future_stamp_tolerance <= (
                        now_ros - self.safety_state.header.stamp).to_sec()
                        <= self.safety_state_timeout):
                return CompleteTaskResponse(False, "safety state is stale")
            if request.safety_revision != self.safety_state.revision:
                return CompleteTaskResponse(
                    False, "safety revision does not match current state %u"
                    % self.safety_state.revision)
            if self.safety_state.emergency_stop or not self.safety_state.armed:
                if self.state in self.ACTIVE_STATES:
                    reason = ("emergency_stop" if self.safety_state.emergency_stop
                              else "disarmed_during_action")
                    self.transition_locked(
                        TaskState.STATE_CANCELLED, reason, now_ros, now_mono)
                    self.publish_snapshot_locked(now_ros, now_mono)
                return CompleteTaskResponse(False, "current safety state rejects completion")
            if self.emergency_stop:
                if self.state in self.ACTIVE_STATES:
                    self.transition_locked(
                        TaskState.STATE_CANCELLED, "emergency_stop", now_ros, now_mono)
                    self.publish_snapshot_locked(now_ros, now_mono)
                return CompleteTaskResponse(False, "emergency stop is active")
            if self.state != TaskState.STATE_ACTION:
                return CompleteTaskResponse(False, "task is not in ACTION")
            if self.task_deadline_mono is not None and now_mono >= self.task_deadline_mono:
                self.transition_locked(
                    TaskState.STATE_FAILED, "task_timeout", now_ros, now_mono)
                self.publish_snapshot_locked(now_ros, now_mono)
                return CompleteTaskResponse(False, "task deadline has expired")
            if (self.action_timeout > 0.0
                    and now_mono - self.state_since_mono >= self.action_timeout):
                self.transition_locked(
                    TaskState.STATE_FAILED, "action_timeout", now_ros, now_mono)
                self.publish_snapshot_locked(now_ros, now_mono)
                return CompleteTaskResponse(False, "ACTION deadline has expired")
            detail = str(request.detail).strip()
            if request.action_success:
                self.transition_locked(
                    TaskState.STATE_COMPLETED, detail or "action_completed",
                    now_ros, now_mono)
            else:
                self.transition_locked(
                    TaskState.STATE_FAILED, detail or "action_failed", now_ros, now_mono)
            self.complete_records[completion_key] = fingerprint
            while len(self.complete_records) > self.request_cache_size:
                self.complete_records.popitem(last=False)
            self.publish_snapshot_locked(now_ros, now_mono)
            result = "completed" if request.action_success else "failed"
            return CompleteTaskResponse(
                True, "%s task %u" % (result, self.task_id))

    def clear_authorized_target_locked(self):
        self.authorized_target = None
        self.saw_post_start_visual = False
        self.acquire_since_mono = None
        self.approach_started_mono = None
        self.hold_confirm_since_mono = None
        self.selected = None
        self.selected_received_mono = None

    def transition_locked(self, new_state, detail, now_ros, now_mono):
        old_state = self.state
        if old_state != new_state:
            rospy.loginfo(
                "Task %u: %s -> %s (%s)", self.task_id,
                self.STATE_NAMES.get(old_state, "UNKNOWN"),
                self.STATE_NAMES.get(new_state, "UNKNOWN"), detail)
        if old_state != new_state:
            self.revision = (self.revision % 4294967295) + 1
        self.state = new_state
        self.state_since_ros = now_ros
        self.state_since_mono = now_mono
        self.detail = detail
        if new_state == TaskState.STATE_APPROACHING:
            self.approach_started_mono = now_mono
        if new_state == TaskState.STATE_HOLDING:
            # Confirmation starts only after behavior has acknowledged this
            # exact task revision with a fresh HOLD selection.
            self.hold_confirm_since_mono = None
        elif old_state == TaskState.STATE_HOLDING:
            self.hold_confirm_since_mono = None
        if new_state in self.TERMINAL_STATES:
            self.task_finished_mono = now_mono
            self.terminal_until_mono = now_mono + self.terminal_hold
            self.clear_authorized_target_locked()
        elif new_state == TaskState.STATE_IDLE:
            self.action = ""
            self.task_track_id = 0
            self.task_deadline_mono = None
            self.clear_authorized_target_locked()

    def selected_is_current_task_locked(self, now_mono):
        if (self.selected is None or self.selected_received_mono is None
                or self.approach_started_mono is None):
            return False
        return (
            0.0 <= now_mono - self.selected_received_mono <= self.selected_heartbeat_timeout
            and self.selected_received_mono >= self.approach_started_mono
            and self.selected.header.frame_id == self.base_frame
            and self.selected.header.stamp != rospy.Time(0)
            and -self.future_stamp_tolerance <= (
                rospy.Time.now() - self.selected.header.stamp).to_sec() <= self.selected_heartbeat_timeout
            and self.selected.policy == "uwb_primary"
            and self.selected.task_id == self.task_id
            and self.selected.task_revision == self.revision
            and self.selected.target.header.frame_id == self.base_frame
            and self.selected.target.header.stamp != rospy.Time(0)
            and -self.future_stamp_tolerance <= (
                rospy.Time.now() - self.selected.target.header.stamp).to_sec() <= self.selected_heartbeat_timeout
            and self.selected.target.track_id == self.task_track_id
            and self.selected.target.source == TrackedTarget.SOURCE_VISUAL_RANGE
            and self.selected.target.state in (
                TrackedTarget.STATE_TRACKED, TrackedTarget.STATE_COASTING)
            and self.selected.target.valid
            and self.finite_target(self.selected.target)
        )

    def update_state_locked(self, now_ros, now_mono):
        if self.state in self.TERMINAL_STATES:
            if (self.terminal_until_mono is not None
                    and now_mono >= self.terminal_until_mono):
                self.transition_locked(TaskState.STATE_IDLE, "", now_ros, now_mono)
            return
        if self.state not in self.ACTIVE_STATES:
            return
        if self.task_deadline_mono is not None and now_mono >= self.task_deadline_mono:
            self.transition_locked(TaskState.STATE_FAILED, "task_timeout", now_ros, now_mono)
            return

        if self.state == TaskState.STATE_ACQUIRING:
            if not self.visual_is_valid_locked(
                    now_ros, now_mono, require_tracked=True,
                    timeout=self.visual_loss_timeout):
                self.transition_locked(
                    TaskState.STATE_FAILED, "visual_target_timeout", now_ros, now_mono)
            elif (self.saw_post_start_visual
                  and now_mono - self.acquire_since_mono >= self.acquire_time):
                self.transition_locked(
                    TaskState.STATE_APPROACHING, "visual_target_confirmed",
                    now_ros, now_mono)
            return

        if self.state in (TaskState.STATE_APPROACHING, TaskState.STATE_HOLDING):
            if not self.visual_is_valid_locked(
                    now_ros, now_mono, require_tracked=False,
                    timeout=self.visual_loss_timeout):
                self.transition_locked(
                    TaskState.STATE_FAILED, "visual_target_timeout", now_ros, now_mono)
                return
            selected_current = self.selected_is_current_task_locked(now_mono)
            selected_hold = selected_current and self.selected.mode == SelectedTarget.MODE_HOLD
            if self.state == TaskState.STATE_APPROACHING and selected_hold:
                self.transition_locked(
                    TaskState.STATE_HOLDING, "target_reached", now_ros, now_mono)
            elif self.state == TaskState.STATE_HOLDING:
                # transition_locked() advances the task revision.  TaskState
                # and TaskTarget are published on separate ROS topics, so the
                # behavior manager deliberately emits a short fail-closed
                # IDLE window while it waits for the matching revision pair.
                # Do not interpret that transport window as the target leaving
                # the hold region.  Only a fresh, revision-matched selection
                # may move HOLDING back to APPROACHING or confirm ACTION.
                if not selected_current:
                    self.hold_confirm_since_mono = None
                    if now_mono - self.state_since_mono >= self.selected_heartbeat_timeout:
                        self.transition_locked(
                            TaskState.STATE_FAILED, "selected_target_timeout",
                            now_ros, now_mono)
                elif not selected_hold:
                    self.hold_confirm_since_mono = None
                    self.transition_locked(
                        TaskState.STATE_APPROACHING, "target_left_hold_region",
                        now_ros, now_mono)
                elif self.hold_confirm_since_mono is None:
                    self.hold_confirm_since_mono = now_mono
                elif (now_mono - self.hold_confirm_since_mono
                      >= self.hold_confirm_time):
                    self.transition_locked(
                        TaskState.STATE_ACTION, "hold_confirmed", now_ros, now_mono)
            return

        if (self.state == TaskState.STATE_ACTION and self.action_timeout > 0.0
                and now_mono - self.state_since_mono >= self.action_timeout):
            self.transition_locked(
                TaskState.STATE_FAILED, "action_timeout", now_ros, now_mono)

    def build_target_locked(self, now_ros, now_mono):
        message = TaskTarget()
        message.header.stamp = now_ros
        message.header.frame_id = self.base_frame
        message.task_id = self.task_id
        message.revision = self.revision
        message.target.header.stamp = now_ros
        message.target.header.frame_id = self.base_frame
        message.target.source = TrackedTarget.SOURCE_VISUAL_RANGE
        message.target.state = TrackedTarget.STATE_NONE
        message.target.valid = False
        if (self.state not in (
                TaskState.STATE_ACQUIRING,
                TaskState.STATE_APPROACHING,
                TaskState.STATE_HOLDING)
                or self.authorized_target is None):
            return message

        require_tracked = self.state == TaskState.STATE_ACQUIRING
        if self.visual_is_valid_locked(
                now_ros, now_mono, require_tracked=require_tracked,
                timeout=self.visual_loss_timeout):
            message.target = copy.deepcopy(self.authorized_target)
        return message

    def build_state_locked(self, now_ros, now_mono, target_valid):
        message = TaskState()
        message.header.stamp = now_ros
        message.header.frame_id = self.base_frame
        message.request_id = self.request_id
        message.task_id = self.task_id
        message.revision = self.revision
        message.track_id = self.task_track_id
        message.state = self.state
        message.state_name = self.STATE_NAMES.get(self.state, "UNKNOWN")
        message.active = self.state in self.ACTIVE_STATES
        message.action = self.action
        message.target_valid = target_valid
        message.timeout = self.task_timeout
        if self.task_started_mono is not None:
            end = self.task_finished_mono if self.task_finished_mono is not None else now_mono
            message.duration = max(0.0, end - self.task_started_mono)
        if message.active and self.task_deadline_mono is not None:
            message.remaining = max(0.0, self.task_deadline_mono - now_mono)
        message.detail = self.detail
        return message

    def publish_snapshot_locked(self, now_ros=None, now_mono=None):
        """Publish one coherent revision while the state lock is held."""
        now_ros = rospy.Time.now() if now_ros is None else now_ros
        now_mono = time.monotonic() if now_mono is None else now_mono
        target = self.build_target_locked(now_ros, now_mono)
        state = self.build_state_locked(now_ros, now_mono, target.target.valid)
        self.state_publisher.publish(state)
        self.target_publisher.publish(target)

    def on_timer(self, _event):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            self.update_state_locked(now_ros, now_mono)
            self.publish_snapshot_locked(now_ros, now_mono)

    def shutdown(self):
        self.timer.shutdown()


def main():
    rospy.init_node("task_manager_node")
    TaskManager()
    rospy.spin()


if __name__ == "__main__":
    main()
