# Keep asynchronous Nav2 responses associated with the Web goal that initiated them.
"""Translate navigation requests and Nav2 action receipts into robot state."""

from __future__ import annotations

import math
from threading import Event, Lock, Timer
import time

from action_msgs.msg import GoalStatus
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from rclpy.action import ActionClient

from .ros_adapter import RosStateAdapter

GOAL_ACCEPTANCE_TIMEOUT_S = 5.0
PATH_PLANNING_TIMEOUT_S = 3.0


# Translate between browser goal identifiers and asynchronous Nav2 actions.
class RosNavigationBridge:
    # Create action clients and track pending goal handles and timers.
    def __init__(self, node, adapter: RosStateAdapter,
                 *, acceptance_timeout_s: float = GOAL_ACCEPTANCE_TIMEOUT_S,
                 plan_paths: bool = False) -> None:
        self.node = node
        self.adapter = adapter
        self.client = ActionClient(node, NavigateToPose, "navigate_to_pose")
        self.path_client = ActionClient(node, ComputePathToPose, "compute_path_to_pose") if plan_paths else None
        self.acceptance_timeout_s = acceptance_timeout_s
        self._lock = Lock()
        self._handle = None
        self._goal_id = None
        self._accept_timer: Timer | None = None

    # Check whether the navigation action server can accept requests.
    def server_ready(self) -> bool:
        return self.client.server_is_ready()

    # Release action resources and pending timers.
    def close(self) -> None:
        with self._lock:
            timer = self._accept_timer
            self._cancel_accept_timer_locked()
        if timer is not None:
            timer.join()
        self.client.destroy()
        if self.path_client is not None:
            self.path_client.destroy()

    # Ask the planner for the path length to an exploration candidate.
    def path_length(self, start, target, cancelled: Event) -> float | None:
        if cancelled.is_set():
            return None
        if not self.path_client.server_is_ready():
            raise RuntimeError("Nav2 path planner is unavailable")
        goal = ComputePathToPose.Goal()
        goal.use_start = True
        goal.planner_id = "GridBased"
        stamp = self.node.get_clock().now().to_msg()
        for pose, point in ((goal.start, start), (goal.goal, target)):
            pose.header.frame_id = "map"
            pose.header.stamp = stamp
            pose.pose.position.x, pose.pose.position.y = point
            pose.pose.orientation.w = 1.0

        deadline = time.monotonic() + PATH_PLANNING_TIMEOUT_S
        request = self.path_client.send_goal_async(goal)
        try:
            handle = self._wait_for_path_reply(request, deadline, cancelled)
        except TimeoutError:
            # An acceptance arriving after pause or timeout still needs to be cancelled.
            # Cancel a planning goal accepted after the caller stopped waiting.
            def cancel_late(reply):
                late_handle = reply.result()
                if late_handle.accepted:
                    late_handle.cancel_goal_async()

            request.add_done_callback(cancel_late)
            if cancelled.is_set():
                return None
            raise
        if not handle.accepted:
            return None
        try:
            reply = self._wait_for_path_reply(handle.get_result_async(), deadline, cancelled)
        except TimeoutError:
            handle.cancel_goal_async()
            if cancelled.is_set():
                return None
            raise
        if reply.status != GoalStatus.STATUS_SUCCEEDED or not reply.result.path.poses:
            return None
        points = [start, *((pose.pose.position.x, pose.pose.position.y) for pose in reply.result.path.poses), target]
        return sum(math.dist(left, right) for left, right in zip(points, points[1:]))

    # Bound the wait for a planner reply and honor cancellation.
    @staticmethod
    def _wait_for_path_reply(future, deadline: float, cancelled: Event):
        ready = Event()
        future.add_done_callback(lambda _: ready.set())
        remaining = deadline - time.monotonic()
        while not cancelled.is_set() and remaining > 0:
            if ready.wait(min(0.05, remaining)):
                return future.result()
            remaining = deadline - time.monotonic()
        raise TimeoutError("Nav2 path planning interrupted or timed out")

    # Build a map-frame target and return its identifier before navigation completes.
    def navigate(self, x: float, y: float, *, yaw: float = 0.0, behavior_tree: str = "") -> int:
        if not math.isfinite(yaw):
            raise ValueError("Navigation heading must be finite")
        if not self.server_ready() and not self.client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError("Nav2 action server is unavailable")
        goal_id = self.adapter.request_navigation(x, y)
        goal = NavigateToPose.Goal()
        goal.behavior_tree = behavior_tree
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        with self._lock:
            self._handle = None
            self._goal_id = goal_id
            self._cancel_accept_timer_locked()
            timer = Timer(self.acceptance_timeout_s, self._acceptance_timeout, (goal_id,))
            timer.daemon = True
            self._accept_timer = timer
            timer.start()
        try:
            future = self.client.send_goal_async(
                goal, feedback_callback=lambda message: self._feedback(goal_id, message))
        except Exception as exc:
            with self._lock:
                self._cancel_accept_timer_locked()
            self.adapter.goal_response(goal_id, False, "Could not send the navigation goal to Nav2.")
            raise RuntimeError("Could not send the navigation goal to Nav2.") from exc
        future.add_done_callback(lambda receipt: self._goal_response(goal_id, receipt, yaw))
        return goal_id

    # Mark the goal as cancelling and forward the request when a handle exists.
    def cancel(self) -> int:
        goal_id = self.adapter.request_cancel()
        with self._lock:
            handle = self._handle
        if handle is not None:
            handle.cancel_goal_async()
        return goal_id

    # Process acceptance or rejection and subscribe to the final action result.
    def _goal_response(self, goal_id: int, future, yaw: float) -> None:
        with self._lock:
            if self._goal_id == goal_id:
                self._cancel_accept_timer_locked()
        try:
            handle = future.result()
        except Exception:
            try:
                self.adapter.goal_response(goal_id, False, "Could not receive the navigation goal response from Nav2.")
            except ValueError:
                pass
            return
        try:
            self.adapter.goal_response(goal_id, handle.accepted)
        except ValueError:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            return
        with self._lock:
            if self._goal_id == goal_id:
                self._handle = handle
        if self.adapter.planning_state()[2]["status"] == "cancel_requested":
            handle.cancel_goal_async()
        result = handle.get_result_async()
        result.add_done_callback(lambda receipt: self._result(goal_id, receipt, yaw))

    # Fail a still-pending request if Nav2 never acknowledges it.
    def _acceptance_timeout(self, goal_id: int) -> None:
        with self._lock:
            # An older timer can fire after a new goal has been submitted.
            if self._goal_id != goal_id:
                return
            self._accept_timer = None
        navigation = self.adapter.planning_state()[2]
        if navigation["goal_id"] != goal_id or navigation["status"] != "requested":
            return
        try:
            self.adapter.goal_response(goal_id, False, "Nav2 did not acknowledge the navigation goal in time.")
        except ValueError:
            return
        self.node.get_logger().warning(
            f"No Nav2 goal response within {self.acceptance_timeout_s:.1f}s; "
            "navigation marked rejected")

    # Disarm the acceptance deadline while holding the goal lock.
    def _cancel_accept_timer_locked(self) -> None:
        if self._accept_timer is not None:
            self._accept_timer.cancel()
            self._accept_timer = None

    # Forward remaining distance for the matching goal.
    def _feedback(self, goal_id: int, message) -> None:
        distance = message.feedback.distance_remaining
        if not math.isfinite(distance) or distance < 0:
            return
        try:
            self.adapter.goal_feedback(goal_id, distance)
        except ValueError:
            pass

    # Translate the final Nav2 status into the application result and log target error.
    def _result(self, goal_id: int, future, yaw: float) -> None:
        reason = None
        try:
            result = future.result()
            status = {GoalStatus.STATUS_SUCCEEDED: "succeeded",
                      GoalStatus.STATUS_CANCELED: "cancelled"}.get(result.status, "failed")
        except Exception:
            status = "failed"
            reason = "Could not receive the navigation result from Nav2."
        _, _, goal = self.adapter.planning_state()
        if status == "failed" and goal["status"] == "cancel_requested":
            status = "cancelled"
        pose = self.adapter.robot_pose()
        try:
            self.adapter.goal_result(goal_id, status, reason)
        except ValueError:
            return
        with self._lock:
            if self._goal_id == goal_id:
                self._handle = None
        if pose is not None and goal["target"] is not None:
            target = goal["target"]
            distance = math.hypot(target["x"] - pose[0], target["y"] - pose[1])
            angle = math.degrees(math.remainder(yaw - pose[2], math.tau))
            self.node.get_logger().info(
                f"Navigation goal {goal_id} {status}: target_gap_m={distance:.3f} heading_error_deg={angle:.1f} "
                f"nav2_remaining_m={goal['distance_remaining_m']}")
