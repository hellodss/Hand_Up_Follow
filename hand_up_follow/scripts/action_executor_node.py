#!/usr/bin/env python3
"""One-shot, fail-closed task ACTION executor.

The first implementation intentionally contains only a dry-run backend.  The
executor owns lifecycle, safety gating, persistence and completion reporting;
future hardware backends must fit behind that contract rather than subscribe to
TaskState directly.
"""

import fcntl
import json
import math
import os
import tempfile
import threading
import time
from collections import OrderedDict

import rospy
from geometry_msgs.msg import Twist
from std_srvs.srv import SetBool, SetBoolResponse

from hand_up_follow.msg import ActionStatus, SafetyState, TaskState
from hand_up_follow.srv import CompleteTask, CompleteTaskRequest


class DryRunBackend:
    """Cancellable clock-based backend with no physical side effects."""

    def __init__(self, duration):
        self.duration = max(float(duration), 0.0)
        self.deadline = None
        self.cancelled = False

    @staticmethod
    def is_ready():
        return True

    def start(self, task_id, revision, action):
        self.cancelled = False
        self.deadline = time.monotonic() + self.duration
        rospy.loginfo(
            "DRY RUN action dispatch: task=%u revision=%u action=%s duration=%.3fs",
            task_id, revision, action, self.duration)

    def poll(self):
        if self.cancelled:
            return "cancelled"
        if self.deadline is not None and time.monotonic() >= self.deadline:
            return "succeeded"
        return "running"

    def cancel(self, _reason):
        self.cancelled = True

    def safe_stop(self):
        self.cancelled = True


class ActionExecutor:
    STATE_NAMES = {
        ActionStatus.STATE_IDLE: "IDLE",
        ActionStatus.STATE_BLOCKED: "BLOCKED",
        ActionStatus.STATE_CLAIMED: "CLAIMED",
        ActionStatus.STATE_RUNNING: "RUNNING",
        ActionStatus.STATE_REPORTING: "REPORTING",
        ActionStatus.STATE_SUCCEEDED: "SUCCEEDED",
        ActionStatus.STATE_FAILED: "FAILED",
        ActionStatus.STATE_CANCELLED: "CANCELLED",
    }
    FINAL_JOURNAL_STATES = ("SUCCEEDED", "FAILED", "REPORTED")

    def __init__(self):
        self.rate_hz = max(float(rospy.get_param("~action_executor_rate", 20.0)), 1.0)
        self.status_rate_hz = max(float(rospy.get_param("~action_status_rate", 10.0)), 1.0)
        self.backend_name = str(rospy.get_param("~action_backend", "dry_run")).strip()
        self.enabled = bool(rospy.get_param("~action_enabled_on_start", False))
        self.require_armed = bool(rospy.get_param("~action_require_armed", True))
        self.require_zero_velocity = bool(
            rospy.get_param("~action_require_zero_velocity", True))
        self.task_state_timeout = max(
            float(rospy.get_param("~action_task_state_timeout", 0.5)), 0.05)
        self.safety_state_timeout = max(
            float(rospy.get_param("~action_safety_state_timeout", 0.5)), 0.05)
        self.cmd_vel_timeout = max(
            float(rospy.get_param("~action_cmd_vel_timeout", 0.5)), 0.05)
        self.start_guard_time = max(
            float(rospy.get_param("~action_start_guard_time", 0.10)), 0.0)
        self.zero_guard_time = max(
            float(rospy.get_param("~action_zero_guard_time", 0.10)), 0.0)
        self.zero_threshold = max(
            float(rospy.get_param("~action_zero_velocity_threshold", 0.01)), 0.0)
        self.action_timeout = max(
            float(rospy.get_param("~action_timeout", 2.0)), 0.05)
        self.dry_run_duration = max(
            float(rospy.get_param("~action_dry_run_duration", 0.25)), 0.0)
        self.completion_retry_period = max(
            float(rospy.get_param("~action_completion_retry_period", 0.25)), 0.05)
        self.journal_max_entries = max(
            int(rospy.get_param("~action_journal_max_entries", 256)), 1)
        numeric_parameters = (
            self.rate_hz, self.status_rate_hz, self.task_state_timeout,
            self.safety_state_timeout, self.cmd_vel_timeout,
            self.start_guard_time, self.zero_guard_time, self.zero_threshold,
            self.action_timeout, self.dry_run_duration,
            self.completion_retry_period)
        if not all(math.isfinite(value) for value in numeric_parameters):
            raise rospy.ROSInitException("action executor timing parameters must be finite")
        configured_actions = rospy.get_param("~action_allowed_actions", ["hello"])
        if isinstance(configured_actions, str):
            configured_actions = [configured_actions]
        self.allowed_actions = {
            str(action).strip() for action in configured_actions if str(action).strip()}
        if not self.allowed_actions:
            raise rospy.ROSInitException("action_allowed_actions must not be empty")
        self.journal_path = os.path.abspath(os.path.expanduser(str(rospy.get_param(
            "~action_journal_path", "~/.ros/hand_up_follow/action_executor_journal.json"))))

        # Only side-effect-free dry_run is implemented in this release. Refuse
        # any unknown backend at initialization; never silently fall back.
        if self.backend_name != "dry_run":
            raise rospy.ROSInitException(
                "unsupported action_backend '%s'; this release only supports dry_run"
                % self.backend_name)
        self.backend = DryRunBackend(self.dry_run_duration)

        self.lock = threading.RLock()
        self.task = None
        self.task_received_mono = None
        self.safety = None
        self.safety_received_mono = None
        self.velocity = None
        self.velocity_received_mono = None
        self.zero_since_mono = None
        self.pre_action_tokens = OrderedDict()
        self.candidate_token = None
        self.candidate_since_mono = None
        self.active_token = None
        self.active_action = ""
        self.active_safety_revision = None
        self.last_token = None
        self.last_action = ""
        self.last_dispatch_count = 0
        self.started_mono = None
        self.dispatch_count = 0
        self.state = ActionStatus.STATE_IDLE
        self.detail = "waiting_for_action_edge"
        self.result = None
        self.completion_in_flight = False
        self.last_completion_attempt_mono = None
        self.journal = OrderedDict()
        self.journal_ready = False
        self.journal_lock_fd = None
        self.load_journal()
        if not self.journal_ready:
            raise rospy.ROSInitException(self.detail)

        self.status_publisher = rospy.Publisher(
            "follow/action_status", ActionStatus, queue_size=1, latch=True)
        rospy.Subscriber("follow/task_state", TaskState, self.on_task_state, queue_size=10)
        rospy.Subscriber("follow/safety_state", SafetyState, self.on_safety, queue_size=10)
        rospy.Subscriber("cmd_vel", Twist, self.on_velocity, queue_size=10)
        self.enabled_service = rospy.Service(
            "follow/action/set_enabled", SetBool, self.set_enabled)
        self.complete_proxy = rospy.ServiceProxy("follow/task/complete", CompleteTask)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.on_timer)
        self.last_status_mono = 0.0
        rospy.on_shutdown(self.shutdown)
        self.publish_status()
        rospy.loginfo(
            "Action executor started: backend=%s enabled=%s allowed=%s journal=%s",
            self.backend_name, self.enabled, sorted(self.allowed_actions), self.journal_path)

    @staticmethod
    def token_key(token):
        return "%u:%u" % token

    @staticmethod
    def stamp_is_fresh(stamp, timeout):
        if stamp == rospy.Time(0):
            return False
        age = (rospy.Time.now() - stamp).to_sec()
        return -0.1 <= age <= timeout

    def load_journal(self):
        try:
            directory = os.path.dirname(self.journal_path)
            if not directory:
                raise ValueError("journal path must include a directory")
            os.makedirs(directory, exist_ok=True)
            lock_fd = os.open(self.journal_path + ".lock", os.O_CREAT | os.O_RDWR, 0o600)
            try:
                fcntl.flock(lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except Exception:
                os.close(lock_fd)
                raise RuntimeError("another action executor owns this journal")
            self.journal_lock_fd = lock_fd
            if os.path.exists(self.journal_path):
                with open(self.journal_path, "r", encoding="utf-8") as stream:
                    raw = json.load(stream)
                if not isinstance(raw, dict) or raw.get("version") != 1:
                    raise ValueError("unsupported journal format")
                records = raw.get("records", {})
                if not isinstance(records, dict):
                    raise ValueError("journal records must be an object")
                for key, record in records.items():
                    if not isinstance(record, dict) or record.get("state") not in (
                            "CLAIMED", "RUNNING", "SUCCEEDED", "FAILED", "REPORTED"):
                        raise ValueError("invalid journal record %s" % key)
                    parts = str(key).split(":")
                    if len(parts) != 2:
                        raise ValueError("invalid journal key %s" % key)
                    task_id, revision = int(parts[0]), int(parts[1])
                    dispatch_count = int(record.get("dispatch_count", 0))
                    if (task_id <= 0 or task_id > 4294967295
                            or revision <= 0 or revision > 4294967295
                            or int(record.get("task_id", 0)) != task_id
                            or int(record.get("revision", 0)) != revision
                            or not isinstance(record.get("action"), str)
                            or not record.get("action")
                            or not isinstance(record.get("detail", ""), str)
                            or dispatch_count not in (0, 1)):
                        raise ValueError("inconsistent journal record %s" % key)
                    state, success = record.get("state"), record.get("success")
                    if ((state == "SUCCEEDED" and success is not True)
                            or (state == "FAILED" and success is not False)
                            or (state == "REPORTED" and not isinstance(success, bool))
                            or (state in ("CLAIMED", "RUNNING") and success is not None)
                            or (state in ("RUNNING", "SUCCEEDED") and dispatch_count != 1)):
                        raise ValueError("final journal result missing for %s" % key)
                    self.journal[str(key)] = record
            self.persist_journal()
            self.journal_ready = True
        except Exception as error:
            self.journal_ready = False
            self.state = ActionStatus.STATE_BLOCKED
            self.detail = "journal_unavailable: %s" % error
            rospy.logerr("Action executor journal unavailable: %s", error)

    def persist_journal(self):
        if self.journal_lock_fd is None:
            raise RuntimeError("journal lock is not held")
        while len(self.journal) > self.journal_max_entries:
            removable = next((key for key, record in self.journal.items()
                              if record.get("state") == "REPORTED"), None)
            if removable is None:
                raise RuntimeError("journal is full of unreported executions")
            del self.journal[removable]
        directory = os.path.dirname(self.journal_path)
        fd, temp_path = tempfile.mkstemp(prefix=".action-journal-", dir=directory)
        try:
            with os.fdopen(fd, "w", encoding="utf-8") as stream:
                json.dump({"version": 1, "records": self.journal}, stream,
                          sort_keys=True, separators=(",", ":"))
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp_path, self.journal_path)
            directory_fd = os.open(directory, os.O_RDONLY)
            try:
                os.fsync(directory_fd)
            finally:
                os.close(directory_fd)
        finally:
            if os.path.exists(temp_path):
                os.unlink(temp_path)

    def write_record_locked(self, token, state, action, success=None, detail=""):
        key = self.token_key(token)
        self.journal[key] = {
            "task_id": int(token[0]),
            "revision": int(token[1]),
            "action": str(action),
            "state": state,
            "success": success,
            "detail": str(detail),
            "dispatch_count": int(self.dispatch_count),
            "updated": time.time(),
        }
        self.journal.move_to_end(key)
        self.persist_journal()

    def set_enabled(self, request):
        with self.lock:
            if request.data and not self.journal_ready:
                return SetBoolResponse(False, "journal is not writable")
            self.enabled = bool(request.data)
            if not self.enabled and self.active_token is not None:
                self.cancel_locked("executor_disabled", report_failure=True)
            message = "action executor enabled" if self.enabled else "action executor disabled"
        return SetBoolResponse(True, message)

    def remember_pre_action_locked(self, task):
        if (task.active and task.task_id != 0 and task.revision != 0
                and task.state == TaskState.STATE_HOLDING):
            self.pre_action_tokens[task.task_id] = (
                int(task.revision), str(task.action))
            self.pre_action_tokens.move_to_end(task.task_id)
            while len(self.pre_action_tokens) > 64:
                self.pre_action_tokens.popitem(last=False)

    def on_task_state(self, message):
        now = time.monotonic()
        with self.lock:
            self.task = message
            self.task_received_mono = now
            token = (int(message.task_id), int(message.revision))

            if self.active_token is not None and (
                    token != self.active_token
                    or not message.active
                    or message.state != TaskState.STATE_ACTION
                    or message.action != self.active_action):
                self.cancel_locked("task_left_action", report_failure=False)

            if (message.active and message.state == TaskState.STATE_ACTION
                    and message.task_id != 0 and message.revision != 0):
                record = self.journal.get(self.token_key(token))
                if record is not None and self.active_token is None:
                    self.dispatch_count = int(record.get("dispatch_count", 0))
                    self.candidate_token = token
                    if record.get("state") == "REPORTED":
                        self.candidate_since_mono = None
                        self.state = (ActionStatus.STATE_SUCCEEDED
                                      if bool(record.get("success"))
                                      else ActionStatus.STATE_FAILED)
                        self.detail = record.get("detail") or "already_reported"
                    else:
                        # Recovery never repeats backend dispatch. The timer
                        # converts CLAIMED/RUNNING to outcome-unknown failure or
                        # retries a persisted final completion.
                        self.candidate_since_mono = now - self.start_guard_time
                        self.state = ActionStatus.STATE_BLOCKED
                        self.detail = "journal_recovery"
                    self.remember_pre_action_locked(message)
                    return
                pre_action = self.pre_action_tokens.get(message.task_id)
                saw_edge = (
                    pre_action is not None
                    and message.revision == (pre_action[0] % 4294967295) + 1
                    and message.action == pre_action[1])
                if saw_edge and self.candidate_token != token and self.active_token is None:
                    self.candidate_token = token
                    self.candidate_since_mono = now
                    self.state = ActionStatus.STATE_BLOCKED
                    self.detail = "action_start_guard"
                elif not saw_edge and self.active_token is None:
                    # Preserve the rejected token in diagnostics. A first
                    # latched ACTION after process start is deliberately not an
                    # execution edge and must never become latent authority.
                    self.candidate_token = token
                    self.candidate_since_mono = None
                    self.state = ActionStatus.STATE_BLOCKED
                    self.detail = "missing_action_edge"
            elif self.active_token is None:
                self.candidate_token = None
                self.candidate_since_mono = None
                self.last_token = None
                self.last_action = ""
                self.last_dispatch_count = 0
                self.state = ActionStatus.STATE_IDLE
                self.detail = "waiting_for_action_edge"
            self.remember_pre_action_locked(message)

    def on_safety(self, message):
        with self.lock:
            self.safety = message
            self.safety_received_mono = time.monotonic()
            if self.active_token is not None and (
                    self.active_safety_revision is not None
                    and message.revision != self.active_safety_revision
                    or message.emergency_stop
                    or self.require_armed and not message.armed):
                if message.emergency_stop:
                    reason = "emergency_stop"
                elif self.require_armed and not message.armed:
                    reason = "disarmed"
                else:
                    reason = "safety_revision_changed"
                self.cancel_locked(reason, report_failure=True)

    def on_velocity(self, message):
        now = time.monotonic()
        with self.lock:
            self.velocity = message
            self.velocity_received_mono = now
            components = (
                message.linear.x, message.linear.y, message.linear.z,
                message.angular.x, message.angular.y, message.angular.z)
            finite = all(math.isfinite(value) for value in components)
            zero = finite and all(
                abs(value) <= self.zero_threshold for value in components)
            if zero:
                if self.zero_since_mono is None:
                    self.zero_since_mono = now
            else:
                self.zero_since_mono = None
                if self.active_token is not None:
                    self.cancel_locked("base_velocity_nonzero", report_failure=True)

    def safety_reason_locked(self, now):
        if not self.enabled:
            return "executor_disabled"
        if not self.journal_ready:
            return "journal_unavailable"
        if self.safety is None or self.safety_received_mono is None:
            return "safety_state_missing"
        receipt_age = now - self.safety_received_mono
        if (receipt_age < 0.0 or receipt_age > self.safety_state_timeout
                or not self.stamp_is_fresh(
                    self.safety.header.stamp, self.safety_state_timeout)):
            return "safety_state_stale"
        if self.safety.emergency_stop:
            return "emergency_stop"
        if self.require_armed and not self.safety.armed:
            return "disarmed"
        if self.require_zero_velocity:
            if self.velocity is None or self.velocity_received_mono is None:
                return "cmd_vel_missing"
            velocity_age = now - self.velocity_received_mono
            if velocity_age < 0.0 or velocity_age > self.cmd_vel_timeout:
                return "cmd_vel_stale"
            if self.zero_since_mono is None or now - self.zero_since_mono < self.zero_guard_time:
                return "base_not_stably_zero"
        return ""

    def task_is_fresh_locked(self, now):
        return (self.task is not None and self.task_received_mono is not None
                and 0.0 <= now - self.task_received_mono <= self.task_state_timeout
                and self.stamp_is_fresh(self.task.header.stamp, self.task_state_timeout))

    def claim_candidate_locked(self, now):
        if self.candidate_token is None or self.active_token is not None:
            return
        if self.candidate_since_mono is None:
            return
        task = self.task
        token = self.candidate_token
        if (task is None or token != (task.task_id, task.revision)
                or not task.active or task.state != TaskState.STATE_ACTION):
            self.candidate_token = None
            self.candidate_since_mono = None
            return
        if not self.task_is_fresh_locked(now):
            self.claim_failure_locked(token, task.action, now, "task_state_stale")
            return
        if now - self.candidate_since_mono < self.start_guard_time:
            self.state, self.detail = ActionStatus.STATE_BLOCKED, "action_start_guard"
            return
        safety_reason = self.safety_reason_locked(now)
        if safety_reason:
            # An ACTION request is not latent: a safety failure at dispatch time
            # closes it instead of unexpectedly starting after a later arm.
            self.claim_failure_locked(token, task.action, now, safety_reason)
            return
        if task.action not in self.allowed_actions:
            self.claim_failure_locked(token, task.action, now, "action_not_allowed")
            return

        key = self.token_key(token)
        record = self.journal.get(key)
        if record is not None:
            self.active_token = token
            self.active_action = task.action
            self.active_safety_revision = int(self.safety.revision)
            self.started_mono = now
            self.dispatch_count = int(record.get("dispatch_count", 0))
            if record.get("action") != task.action:
                self.result = (False, "journal_action_mismatch")
            elif record.get("state") in ("CLAIMED", "RUNNING"):
                self.result = (False, "execution_outcome_unknown_after_restart")
            elif record.get("state") == "SUCCEEDED":
                self.result = (True, record.get("detail") or "dry_run_completed")
            elif record.get("state") == "FAILED":
                self.result = (False, record.get("detail") or "action_failed")
            else:
                self.active_token = None
                reported_success = bool(record.get("success"))
                self.state = (ActionStatus.STATE_SUCCEEDED if reported_success
                              else ActionStatus.STATE_FAILED)
                self.detail = record.get("detail") or "already_reported"
                # Keep this token visible but inert. Repeated heartbeats can
                # neither dispatch again nor erase the terminal diagnostic.
                self.candidate_token = token
                self.candidate_since_mono = None
                return
            self.state, self.detail = ActionStatus.STATE_REPORTING, self.result[1]
            self.candidate_token = None
            self.candidate_since_mono = None
            return

        self.active_token = token
        self.active_action = task.action
        self.active_safety_revision = int(self.safety.revision)
        self.started_mono = now
        self.dispatch_count = 0
        self.state, self.detail = ActionStatus.STATE_CLAIMED, "journal_claimed"
        try:
            self.write_record_locked(token, "CLAIMED", task.action)
            self.backend.start(token[0], token[1], task.action)
            self.dispatch_count = 1
            self.write_record_locked(token, "RUNNING", task.action)
            self.state, self.detail = ActionStatus.STATE_RUNNING, "dry_run_running"
        except Exception as error:
            self.result = (False, "backend_start_failed: %s" % error)
            try:
                self.write_record_locked(
                    token, "FAILED", task.action, False, self.result[1])
            except Exception as journal_error:
                self.journal_ready = False
                self.result = (False, "journal_write_failed: %s" % journal_error)
            self.state, self.detail = ActionStatus.STATE_FAILED, self.result[1]
        self.candidate_token = None
        self.candidate_since_mono = None

    def claim_failure_locked(self, token, action, now, reason):
        """Claim an invalid ACTION edge without dispatching a backend."""
        self.active_token = token
        self.active_action = action
        self.active_safety_revision = (
            None if self.safety is None else int(self.safety.revision))
        self.started_mono = now
        self.dispatch_count = 0
        self.result = (False, reason)
        self.state, self.detail = ActionStatus.STATE_FAILED, reason
        try:
            self.write_record_locked(token, "FAILED", action, False, reason)
        except Exception as error:
            self.journal_ready = False
            self.result = (False, "journal_write_failed: %s" % error)
            self.state, self.detail = ActionStatus.STATE_FAILED, self.result[1]
        self.candidate_token = None
        self.candidate_since_mono = None

    def cancel_locked(self, reason, report_failure):
        token = self.active_token
        if token is None:
            return
        self.backend.cancel(reason)
        if report_failure:
            self.result = (False, reason)
            try:
                self.write_record_locked(
                    token, "FAILED", self.active_action, False, reason)
            except Exception as error:
                self.journal_ready = False
                self.detail = "journal_write_failed: %s" % error
            self.state, self.detail = ActionStatus.STATE_CANCELLED, reason
            self.publish_status_locked(time.monotonic())
        else:
            self.clear_execution_locked(ActionStatus.STATE_CANCELLED, reason)

    def clear_execution_locked(self, state, detail):
        if self.active_token is not None:
            self.last_token = self.active_token
            self.last_action = self.active_action
            self.last_dispatch_count = self.dispatch_count
        self.state, self.detail = state, detail
        self.active_token = None
        self.active_action = ""
        self.active_safety_revision = None
        self.started_mono = None
        self.result = None
        self.completion_in_flight = False
        self.last_completion_attempt_mono = None

    def update_running_locked(self, now):
        if self.active_token is None:
            return
        if self.result is not None:
            return
        if not self.task_is_fresh_locked(now):
            self.cancel_locked("task_state_stale", report_failure=True)
            return
        safety_reason = self.safety_reason_locked(now)
        if safety_reason:
            self.cancel_locked(safety_reason, report_failure=True)
            return
        if self.started_mono is not None and now - self.started_mono >= self.action_timeout:
            self.cancel_locked("action_executor_timeout", report_failure=True)
            return
        try:
            outcome = self.backend.poll()
        except Exception as error:
            outcome = "failed"
            self.detail = "backend_poll_failed: %s" % error
        if outcome == "running":
            return
        success = outcome == "succeeded"
        detail = "dry_run_completed" if success else (self.detail or "backend_failed")
        self.result = (success, detail)
        state = "SUCCEEDED" if success else "FAILED"
        try:
            self.write_record_locked(
                self.active_token, state, self.active_action, success, detail)
        except Exception as error:
            self.journal_ready = False
            self.result = (False, "journal_write_failed: %s" % error)
        self.state = ActionStatus.STATE_SUCCEEDED if success else ActionStatus.STATE_FAILED
        self.detail = self.result[1]

    def completion_request_locked(self, now):
        if self.active_token is None or self.result is None or self.completion_in_flight:
            return None
        if (self.last_completion_attempt_mono is not None
                and now - self.last_completion_attempt_mono < self.completion_retry_period):
            return None
        self.completion_in_flight = True
        self.last_completion_attempt_mono = now
        self.state = ActionStatus.STATE_REPORTING
        task_id, revision = self.active_token
        safety_revision = (0 if self.active_safety_revision is None
                           else self.active_safety_revision)
        return CompleteTaskRequest(
            task_id, revision, safety_revision, self.result[0], self.result[1])

    def report_completion(self, request):
        try:
            response = self.complete_proxy(request)
            accepted = bool(response.success)
            response_message = response.message
        except (rospy.ServiceException, rospy.ROSException) as error:
            accepted = False
            response_message = "completion_service_error: %s" % error
        with self.lock:
            token = (request.task_id, request.revision)
            if token != self.active_token:
                return
            self.completion_in_flight = False
            if accepted:
                completed_action = self.active_action
                completed_dispatch_count = self.dispatch_count
                try:
                    self.write_record_locked(
                        token, "REPORTED", self.active_action,
                        bool(request.action_success), request.detail)
                except Exception as error:
                    self.journal_ready = False
                    self.state, self.detail = (
                        ActionStatus.STATE_BLOCKED, "journal_write_failed: %s" % error)
                    return
                final_state = (ActionStatus.STATE_SUCCEEDED if request.action_success
                               else ActionStatus.STATE_FAILED)
                self.clear_execution_locked(final_state, request.detail)
                self.publish_status_locked(time.monotonic(), token=token,
                                           action=completed_action,
                                           dispatch_count=completed_dispatch_count)
            else:
                self.state = ActionStatus.STATE_REPORTING
                self.detail = response_message

    def on_timer(self, _event):
        now = time.monotonic()
        request = None
        with self.lock:
            self.claim_candidate_locked(now)
            self.update_running_locked(now)
            request = self.completion_request_locked(now)
            should_publish = now - self.last_status_mono >= 1.0 / self.status_rate_hz
            if should_publish:
                self.last_status_mono = now
                self.publish_status_locked(now)
        if request is not None:
            # Never hold the state lock across an external service call.
            self.report_completion(request)

    def publish_status(self):
        with self.lock:
            self.publish_status_locked(time.monotonic())

    def publish_status_locked(self, now, token=None, action=None,
                              dispatch_count=None):
        message = ActionStatus()
        message.header.stamp = rospy.Time.now()
        if token is not None:
            message.task_id, message.task_revision = token
        elif self.active_token is not None:
            message.task_id, message.task_revision = self.active_token
        elif self.candidate_token is not None:
            message.task_id, message.task_revision = self.candidate_token
        elif self.last_token is not None:
            message.task_id, message.task_revision = self.last_token
        message.action = (action if action is not None else self.active_action
                          or self.last_action
                          or (self.task.action if self.task is not None else ""))
        message.state = self.state
        message.state_name = self.STATE_NAMES.get(self.state, "UNKNOWN")
        message.backend = self.backend_name
        message.dry_run = self.backend_name == "dry_run"
        message.enabled = self.enabled
        message.backend_ready = self.backend.is_ready() and self.journal_ready
        message.safety_state_fresh = (
            self.safety_received_mono is not None
            and 0.0 <= now - self.safety_received_mono <= self.safety_state_timeout
            and self.safety is not None
            and self.stamp_is_fresh(
                self.safety.header.stamp, self.safety_state_timeout))
        if self.safety is not None:
            message.armed = self.safety.armed
            message.emergency_stop = self.safety.emergency_stop
        message.base_zero = (
            self.zero_since_mono is not None
            and self.velocity_received_mono is not None
            and 0.0 <= now - self.velocity_received_mono <= self.cmd_vel_timeout
            and now - self.zero_since_mono >= self.zero_guard_time)
        if dispatch_count is not None:
            message.dispatch_count = dispatch_count
        elif self.active_token is not None or self.candidate_token is not None:
            message.dispatch_count = self.dispatch_count
        else:
            message.dispatch_count = self.last_dispatch_count
        if self.started_mono is not None:
            message.duration = max(0.0, now - self.started_mono)
        message.detail = self.detail
        self.status_publisher.publish(message)

    def shutdown(self):
        self.timer.shutdown()
        with self.lock:
            self.backend.safe_stop()
            if self.journal_lock_fd is not None:
                try:
                    fcntl.flock(self.journal_lock_fd, fcntl.LOCK_UN)
                finally:
                    os.close(self.journal_lock_fd)
                    self.journal_lock_fd = None


def main():
    rospy.init_node("action_executor_node")
    ActionExecutor()
    rospy.spin()


if __name__ == "__main__":
    main()
