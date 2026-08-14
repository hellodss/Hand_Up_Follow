#!/usr/bin/env python3
import math
import threading
import time

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped

from hand_up_follow.msg import (
    SelectedTarget,
    TargetSession,
    TaskState,
    TaskTarget,
    TrackedTarget,
)


class BehaviorManager:
    def __init__(self):
        self.policy = rospy.get_param("~behavior_policy", "visual_range")
        if self.policy not in ("visual_range", "uwb_primary"):
            raise rospy.ROSInitException("unsupported behavior_policy: %s" % self.policy)
        self.desired_distance = float(rospy.get_param("~desired_distance", 1.2))
        self.distance_tolerance = float(rospy.get_param("~distance_tolerance", 0.15))
        self.heading_tolerance = float(rospy.get_param("~heading_tolerance", 0.10))
        self.target_timeout = max(
            float(rospy.get_param("~selected_target_timeout", 0.7)), 0.05)
        self.task_state_timeout = max(
            float(rospy.get_param("~task_state_timeout", 0.7)), 0.05)
        self.task_target_timeout = max(
            float(rospy.get_param("~task_visual_timeout", self.target_timeout)), 0.05)
        self.target_session_timeout = max(
            float(rospy.get_param("~target_session_timeout", 0.5)), 0.05)
        self.future_stamp_tolerance = max(
            float(rospy.get_param("~task_future_stamp_tolerance", 0.10)), 0.0)
        self.task_state_required = bool(rospy.get_param(
            "~task_state_required", self.policy == "uwb_primary"))
        self.rate_hz = max(float(rospy.get_param("~behavior_rate", 25.0)), 1.0)
        self.base_frame = rospy.get_param("~base_frame", "base_link")
        self.selected_frame = rospy.get_param("~selected_target_frame", "selected_target")

        self.visual_target = None
        self.visual_received_mono = None
        self.owner_target = None
        self.owner_received_mono = None
        self.task_state = None
        self.task_state_received_mono = None
        self.task_target = None
        self.task_target_received_mono = None
        self.target_session = None
        self.target_session_received_mono = None
        # Once REIDENTIFYING is observed, keep the whole behavior layer
        # inhibited until the session authority explicitly publishes a newer
        # non-ReID state.  A manager crash must not make UWB fallback motion
        # resume merely because its last heartbeat became stale.
        self.reid_inhibit = False
        self.lock = threading.Lock()

        self.publisher = rospy.Publisher("follow/selected_target", SelectedTarget, queue_size=1)
        self.broadcaster = tf2_ros.TransformBroadcaster()
        rospy.Subscriber(
            "follow/visual_target", TrackedTarget, self.on_visual_target, queue_size=1)
        rospy.Subscriber(
            "follow/owner_target", TrackedTarget, self.on_owner_target, queue_size=1)
        rospy.Subscriber(
            "follow/task_state", TaskState, self.on_task_state, queue_size=1)
        rospy.Subscriber(
            "follow/task_target", TaskTarget, self.on_task_target, queue_size=1)
        rospy.Subscriber(
            "follow/target_session", TargetSession,
            self.on_target_session, queue_size=1)
        self.timer = rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self.on_timer)
        rospy.on_shutdown(self.shutdown)
        rospy.loginfo(
            "Behavior manager started with policy '%s'; task_state_required=%s",
            self.policy, self.task_state_required)

    def on_visual_target(self, target):
        with self.lock:
            self.visual_target = target
            self.visual_received_mono = time.monotonic()

    def on_owner_target(self, target):
        with self.lock:
            self.owner_target = target
            self.owner_received_mono = time.monotonic()

    def on_task_state(self, state):
        now_mono = time.monotonic()
        with self.lock:
            if (self.task_state is not None
                    and state.task_id == self.task_state.task_id
                    and state.revision < self.task_state.revision):
                return
            generation_changed = (
                self.task_state is None or state.task_id != self.task_state.task_id)
            self.task_state = state
            self.task_state_received_mono = now_mono
            if generation_changed:
                self.task_target = None
                self.task_target_received_mono = None
            if (not state.active or self.task_target is not None
                    and self.task_target.revision != state.revision):
                self.task_target = None
                self.task_target_received_mono = None

    def on_task_target(self, task_target):
        now_mono = time.monotonic()
        with self.lock:
            # A target received before its matching state generation is discarded;
            # the task manager heartbeat will publish a fresh copy next cycle.
            if (self.task_state is None
                    or not self.task_state.active
                    or task_target.task_id != self.task_state.task_id
                    or task_target.revision != self.task_state.revision
                    ):
                return
            self.task_target = task_target
            self.task_target_received_mono = now_mono

    def on_target_session(self, session):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        if session.header.stamp == rospy.Time(0) or session.manager_epoch == 0:
            return
        age = (now_ros - session.header.stamp).to_sec()
        if not -self.future_stamp_tolerance <= age <= self.target_session_timeout:
            return
        known_states = (
            TargetSession.STATE_IDLE,
            TargetSession.STATE_LOCK_PENDING,
            TargetSession.STATE_LOCKED,
            TargetSession.STATE_UNLOCK_PENDING,
            TargetSession.STATE_COASTING,
            TargetSession.STATE_RELEASED,
            TargetSession.STATE_REIDENTIFYING,
        )
        if session.state not in known_states:
            return
        expected_active = session.state in (
            TargetSession.STATE_LOCKED,
            TargetSession.STATE_UNLOCK_PENDING,
            TargetSession.STATE_COASTING,
            TargetSession.STATE_REIDENTIFYING,
        )
        if (bool(session.active) != expected_active
                or (expected_active
                    and (session.session_id == 0 or not session.tracker_id))):
            return
        with self.lock:
            if self.target_session is not None:
                current = self.target_session
                same_epoch = session.manager_epoch == current.manager_epoch
                same_session = (
                    same_epoch and session.session_id == current.session_id)
                # A REIDENTIFYING stop latch can only be cleared by a later
                # revision from the exact authority/session that created it.
                # A different random epoch is not orderable and therefore
                # cannot silently reopen motion.  In production the manager is
                # a required node, so its restart tears down this launch.
                if self.reid_inhibit and not same_session:
                    return
                if same_session:
                    if session.revision < current.revision:
                        return
                    if session.revision == current.revision:
                        if session.state != current.state:
                            return
                        if session.header.stamp <= current.header.stamp:
                            return
                elif same_epoch and session.revision <= current.revision:
                    return
            self.target_session = session
            self.target_session_received_mono = now_mono
            self.reid_inhibit = (
                session.active
                and session.state == TargetSession.STATE_REIDENTIFYING)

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

    def stamp_is_fresh(self, stamp, now_ros, timeout):
        if stamp == rospy.Time(0):
            return False
        age = (now_ros - stamp).to_sec()
        return -self.future_stamp_tolerance <= age <= timeout

    def target_is_fresh_valid(self, target, received_mono, now_ros, now_mono,
                              timeout, expected_source=None):
        if target is None or received_mono is None:
            return False
        if not 0.0 <= now_mono - received_mono <= timeout:
            return False
        if not self.stamp_is_fresh(target.header.stamp, now_ros, timeout):
            return False
        if target.header.frame_id != self.base_frame:
            return False
        if expected_source is not None and target.source != expected_source:
            return False
        return (
            target.valid
            and target.state in (TrackedTarget.STATE_TRACKED, TrackedTarget.STATE_COASTING)
            and self.finite_target(target)
        )

    def task_state_is_fresh(self, now_ros, now_mono):
        return (
            self.task_state is not None
            and self.task_state_received_mono is not None
            and 0.0 <= now_mono - self.task_state_received_mono <= self.task_state_timeout
            and self.stamp_is_fresh(
                self.task_state.header.stamp, now_ros, self.task_state_timeout)
        )

    def task_target_is_fresh_valid(self, now_ros, now_mono):
        if (self.task_state is None or self.task_target is None
                or self.task_target_received_mono is None):
            return False
        if self.task_target.task_id != self.task_state.task_id:
            return False
        if self.task_target.revision != self.task_state.revision:
            return False
        if (self.task_state.task_id == 0 or self.task_state.revision == 0
                or self.task_state.track_id == 0
                or self.task_target.target.track_id != self.task_state.track_id):
            return False
        if not 0.0 <= now_mono - self.task_target_received_mono <= self.task_target_timeout:
            return False
        if self.task_target.header.frame_id != self.base_frame:
            return False
        if not self.stamp_is_fresh(
                self.task_target.header.stamp, now_ros, self.task_target_timeout):
            return False
        return self.target_is_fresh_valid(
            self.task_target.target,
            self.task_target_received_mono,
            now_ros,
            now_mono,
            self.task_target_timeout,
            expected_source=TrackedTarget.SOURCE_VISUAL_RANGE,
        )

    def choose_target(self, now_ros, now_mono):
        # Re-identification is an identity-uncertain stop barrier, not merely a
        # visual-source preference.  This check intentionally precedes both
        # visual_range selection and uwb_primary owner fallback.
        if self.reid_inhibit:
            return None, SelectedTarget.MODE_IDLE, 0, 0
        visual_valid = self.target_is_fresh_valid(
            self.visual_target,
            self.visual_received_mono,
            now_ros,
            now_mono,
            self.target_timeout,
            expected_source=TrackedTarget.SOURCE_VISUAL_RANGE,
        )
        owner_valid = self.target_is_fresh_valid(
            self.owner_target,
            self.owner_received_mono,
            now_ros,
            now_mono,
            self.target_timeout,
            expected_source=TrackedTarget.SOURCE_UWB,
        )
        if self.policy == "visual_range":
            if visual_valid:
                return self.visual_target, SelectedTarget.MODE_FOLLOW, 0, 0
            return None, SelectedTarget.MODE_IDLE, 0, 0

        task_state_fresh = self.task_state_is_fresh(now_ros, now_mono)
        if self.task_state_required and not task_state_fresh:
            return None, SelectedTarget.MODE_IDLE, 0, 0

        if task_state_fresh and self.task_state.active:
            if self.task_state.state == TaskState.STATE_ACTION:
                # ACTION is a stopped task state. Do not expose a possibly stale
                # perception target to a future action executor.
                return (None, SelectedTarget.MODE_ACTION,
                        self.task_state.task_id, self.task_state.revision)
            if self.task_state.state in (
                    TaskState.STATE_APPROACHING, TaskState.STATE_HOLDING):
                if self.task_target_is_fresh_valid(now_ros, now_mono):
                    return (self.task_target.target, SelectedTarget.MODE_APPROACH,
                            self.task_state.task_id, self.task_state.revision)
                # Once an approach has started, loss of the authorized target
                # stops immediately while task_manager closes the task.
                return (None, SelectedTarget.MODE_IDLE,
                        self.task_state.task_id, self.task_state.revision)
            if self.task_state.state != TaskState.STATE_ACQUIRING:
                return (None, SelectedTarget.MODE_IDLE,
                        self.task_state.task_id, self.task_state.revision)
            # ACQUIRING confirms the candidate but does not move toward it yet.

        if owner_valid:
            return self.owner_target, SelectedTarget.MODE_FOLLOW, 0, 0
        return None, SelectedTarget.MODE_IDLE, 0, 0

    def on_timer(self, _event):
        now_ros = rospy.Time.now()
        now_mono = time.monotonic()
        with self.lock:
            target, mode, task_id, task_revision = self.choose_target(now_ros, now_mono)
        selected = SelectedTarget()
        selected.header.stamp = now_ros
        selected.header.frame_id = self.base_frame
        selected.policy = self.policy
        selected.task_id = task_id
        selected.task_revision = task_revision
        selected.mode = mode
        if target is None:
            selected.target.header = selected.header
            selected.target.state = TrackedTarget.STATE_NONE
            selected.target.source = TrackedTarget.SOURCE_UNKNOWN
            selected.target.valid = False
            self.publisher.publish(selected)
            return

        selected.target = target
        x, y = target.pose.position.x, target.pose.position.y
        if mode == SelectedTarget.MODE_APPROACH:
            distance_error = math.hypot(x, y) - self.desired_distance
            heading = math.atan2(y, x)
            if (abs(distance_error) <= self.distance_tolerance
                    and abs(heading) <= self.heading_tolerance):
                selected.mode = SelectedTarget.MODE_HOLD
        self.publisher.publish(selected)
        if target.valid:
            self.publish_transform(target, now_ros)

    def publish_transform(self, target, now_ros):
        transform = TransformStamped()
        transform.header.stamp = now_ros
        transform.header.frame_id = target.header.frame_id or self.base_frame
        transform.child_frame_id = self.selected_frame
        transform.transform.translation.x = target.pose.position.x
        transform.transform.translation.y = target.pose.position.y
        transform.transform.translation.z = target.pose.position.z
        transform.transform.rotation = target.pose.orientation
        self.broadcaster.sendTransform(transform)

    def shutdown(self):
        self.timer.shutdown()


def main():
    rospy.init_node("behavior_manager_node")
    BehaviorManager()
    rospy.spin()


if __name__ == "__main__":
    main()
