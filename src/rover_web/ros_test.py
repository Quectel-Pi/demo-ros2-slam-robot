# Manage phone-driven test scenarios independently of normal navigation sessions.
"""ROS-side driver for the phone test page: scenarios, records, and map saving."""

from __future__ import annotations

import json
import math
import os
import time
from datetime import datetime
from pathlib import Path
from threading import RLock

from .ros_map_save import save_trinary_map

SCENARIOS = {
    "precheck": {
        "label": "Precheck",
        "moves": False,
    },
    "box_stop": {
        "label": "Forward stop with box",
        "moves": True,
        "goal_m": 1.2,
        "timeout_s": 60.0,
    },
    "person_entry": {
        "label": "Person enters forward zone",
        "moves": True,
        "goal_m": 1.2,
        "timeout_s": 60.0,
    },
    "auto_detour": {
        "label": "30 s hold then detour",
        "moves": True,
        "goal_m": 1.2,
        "timeout_s": 150.0,
    },
    "long_mapping": {
        "label": "Long mapping drive",
        "moves": True,
        "timeout_s": None,
    },
}

PRECHECK_TOPICS = {
    "/scan": 1.0,
    "/odom_rf2o": 1.0,
    "/odometry/filtered": 1.0,
    "/imu/data": 1.0,
    "/map": 3.0,
    "/local_costmap/costmap_raw": 2.0,
    "/forward_stop_guard/status": 1.5,
}
PRECHECK_OPTIONAL_TOPICS = {
    "/battery_state": 5.0,
}

GOAL_FORWARD_M = 1.2
LONG_MAPPING_SPEED_MPS = 0.08
MIN_TEST_START_CLEARANCE_M = 0.20
HOLD_CONFIRM_S = 2.0
MIN_MOVING_HOLD_TRAVEL_M = 0.15
MAX_RUN_TRAVEL_M = 3.0
RELEASE_MIN_COUNTDOWN_S = 5.0
RELEASE_MAX_COUNTDOWN_S = 300.0
PAGE_HEARTBEAT_TIMEOUT_S = 10.0
DETOUR_PROGRESS_M = 0.05
DETOUR_SUPERVISION_S = 10.0


# Track the best remaining distance and flag a detour that stops making progress.
def detour_progress_update(best_distance: float, last_progress_at: float,
                           current_distance: float, now: float,
                           progress_m: float = DETOUR_PROGRESS_M,
                           timeout_s: float = DETOUR_SUPERVISION_S):
    """Return (best_distance, last_progress_at, stalled) for a detour window."""
    if current_distance <= best_distance - progress_m:
        return current_distance, now, False
    return best_distance, last_progress_at, now - last_progress_at >= timeout_s


# Format the current time for a test record.
def _iso_now() -> str:
    return datetime.now().isoformat(timespec="seconds")


# Extract the planar heading from a quaternion.
def _yaw_of(quaternion) -> float:
    return math.atan2(2 * (quaternion.w * quaternion.z + quaternion.x * quaternion.y),
                      1 - 2 * (quaternion.y * quaternion.y + quaternion.z * quaternion.z))


# Find the closest obstacle represented in the local costmap.
def nearest_local_obstacle(costmap, position):
    metadata = costmap.metadata
    origin = metadata.origin.position
    return min((math.hypot(origin.x + (i % metadata.size_x + 0.5) * metadata.resolution
                           - position[0],
                           origin.y + (i // metadata.size_x + 0.5) * metadata.resolution
                           - position[1])
                for i, value in enumerate(costmap.data) if value == 254), default=None)


# Coordinate supervised phone test scenarios and collect evidence for each run.
class RosTestController:
    """Scenarios run on the ROS executor; HTTP calls only arm, release, or stop."""

    # Connect test inputs, service clients and periodic scenario checks.
    def __init__(self, node, runs_root=None) -> None:
        from geometry_msgs.msg import Twist
        from nav2_msgs.action import NavigateToPose
        from nav2_msgs.msg import Costmap
        from nav_msgs.msg import OccupancyGrid, Odometry
        from rclpy.action import ActionClient
        from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                               qos_profile_sensor_data)
        from sensor_msgs.msg import BatteryState, Imu, LaserScan
        from std_msgs.msg import String
        from std_srvs.srv import Trigger
        from tf2_ros import Buffer, TransformListener

        self.node = node
        self._root = Path(runs_root or os.environ.get("ROVER_TEST_RUNS", "/run-data/test_runs"))
        self.nav_profile = os.environ.get("ROVER_NAV2_PROFILE", "unknown")
        self._lock = RLock()
        self._twist_cls = Twist
        self._goal_cls = NavigateToPose
        self.pending = None
        self.run = None
        self.last_result = None
        self.completed = []
        self.guard = {"state": "UNKNOWN", "points": 0, "nearest_m": None, "hold_s": 0.0,
                      "detour_attempts": 0, "detour_blocked": False, "nav_active": False}
        self.guard_seen_at = 0.0
        self.pose = None
        self.pose_seen_at = 0.0
        self.odom_position = None
        self.local_costmap = None
        self.last_status_at = 0.0
        self.topic_seen = {}
        self.nav_status = "idle"
        self.nav_run = None
        self.nav_handle = None
        self.nav_cmd = None
        self.safe_cmd = None
        self.zero_until = 0.0
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, node)
        self.cmd_publisher = node.create_publisher(Twist, "/cmd_vel_test", 10)
        self.estop_client = node.create_client(Trigger, "/motor/emergency_stop")
        self.reset_client = node.create_client(Trigger, "/motor/reset_emergency_stop")
        self.nav_client = ActionClient(node, NavigateToPose, "navigate_to_pose")

        # Build a receipt-time callback for one monitored topic.
        def note(topic):
            # Remember when this topic last delivered a message.
            def callback(_message):
                self.topic_seen[topic] = time.monotonic()
            return callback

        node.create_subscription(LaserScan, "/scan", note("/scan"), qos_profile_sensor_data)
        node.create_subscription(Odometry, "/odom_rf2o", note("/odom_rf2o"),
                                 qos_profile_sensor_data)
        node.create_subscription(Odometry, "/odometry/filtered", self._on_odometry,
                                 qos_profile_sensor_data)
        node.create_subscription(Imu, "/imu/data", note("/imu/data"), qos_profile_sensor_data)
        node.create_subscription(BatteryState, "/battery_state", note("/battery_state"),
                                 qos_profile_sensor_data)
        map_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "/map", note("/map"), map_qos)
        node.create_subscription(Costmap, "/local_costmap/costmap_raw",
                                 self._on_local_costmap, map_qos)
        node.create_subscription(String, "/forward_stop_guard/status", self._on_guard, 10)
        node.create_subscription(Twist, "/cmd_vel_nav", self._on_nav_cmd, 10)
        node.create_subscription(Twist, "/cmd_vel", self._on_smoothed_nav_cmd, 10)
        node.create_subscription(Twist, "/cmd_vel_safe", self._on_safe_cmd, 10)
        node.create_timer(0.1, self.tick)
        node.get_logger().info("Phone test controller ready")

    # ------------------------------------------------------------------ HTTP

    # Summarize test readiness, current telemetry and the latest result.
    def status(self) -> dict:
        now = time.monotonic()
        with self._lock:
            self.last_status_at = now
            pending = None
            if self.pending is not None:
                remaining = max(0.0, self.pending["release_at"] - now)
                pending = {
                    "scenario": self.pending["scenario"],
                    "label": SCENARIOS[self.pending["scenario"]]["label"],
                    "countdown_s": self.pending["countdown_s"],
                    "release_in_s": round(remaining, 1),
                    "ready": remaining <= 0.0,
                    "armed_at": self.pending["armed_at"],
                }
            run = None
            if self.run is not None:
                run = self._run_status_locked(self.run, now)
            guard = dict(self.guard)
            guard["available"] = now - self.guard_seen_at <= 1.5
            map_age = now - self.topic_seen.get("/map", 0.0)
            return {
                "server_time": now,
                "pending": pending,
                "run": run,
                "guard": guard,
                "pose": None if self.pose is None else {
                    "x": round(self.pose[0], 3), "y": round(self.pose[1], 3),
                    "yaw": round(self.pose[2], 3),
                },
                "map_available": map_age <= 3.0,
                "nav_profile": self.nav_profile,
                "nav_status": self.nav_status,
                "last_result": self.last_result,
                "scenarios": [
                    {"name": name, **settings} for name, settings in SCENARIOS.items()
                ],
            }

    # Check prerequisites before a scenario can be armed.
    def precheck(self) -> dict:
        now = time.monotonic()
        with self._lock:
            if self.run is not None:
                raise RuntimeError("A test is already running")
            self.pending = None
            self._start_run_locked("precheck", release_ack=False, now=now)
            return self._run_status_locked(self.run, now)

    # Prepare the requested scenario for explicit release.
    def arm(self, scenario: str, countdown_s: float) -> dict:
        if scenario not in SCENARIOS:
            raise ValueError(f"Unknown scenario: {scenario}")
        if not SCENARIOS[scenario]["moves"]:
            raise ValueError("Precheck does not need a release countdown")
        if not math.isfinite(countdown_s) or not (
                RELEASE_MIN_COUNTDOWN_S <= countdown_s <= RELEASE_MAX_COUNTDOWN_S):
            raise ValueError(
                f"Countdown must be within {RELEASE_MIN_COUNTDOWN_S:.0f}.."
                f"{RELEASE_MAX_COUNTDOWN_S:.0f} s")
        now = time.monotonic()
        with self._lock:
            if self.run is not None:
                raise RuntimeError("A test is already running")
            self.pending = {
                "scenario": scenario,
                "countdown_s": float(countdown_s),
                "release_at": now + countdown_s,
                "armed_at": _iso_now(),
            }
            self.node.get_logger().warning(
                f"Test armed: {scenario}; release unlocks in {countdown_s:.0f} s "
                "after the operator unplugs the network cable")
            return self.status()

    # Process the operator's release for the armed scenario.
    def release(self) -> dict:
        now = time.monotonic()
        with self._lock:
            if self.run is not None:
                raise RuntimeError("A test is already running")
            if self.nav_run is not None:
                raise RuntimeError("Waiting for the previous Nav2 goal to finish")
            if self.pending is None:
                raise RuntimeError("Arm a scenario before releasing")
            remaining = self.pending["release_at"] - now
            if remaining > 0:
                raise RuntimeError(f"Release countdown still has {remaining:.0f} s")
            blockers = self._start_area_blockers_locked(now)
            if blockers:
                raise RuntimeError("Start area blocked: " + "; ".join(blockers))
            scenario = self.pending["scenario"]
            self.pending = None
            self._start_run_locked(scenario, release_ack=True, now=now)
            self.node.get_logger().warning(
                f"Operator released {scenario}; starting the scenario")
            return self._run_status_locked(self.run, now)

    # End the current test and withdraw its motion request.
    def stop(self) -> dict:
        with self._lock:
            if self.run is None:
                self.pending = None
                return {"status": "idle", "message": "No test is running"}
            run = self.run
            scenario = run["scenario"]
            directory = run["dir"]
            result = self._finish_locked("stopped", "operator_stop", time.monotonic())
        if scenario == "long_mapping":
            saved = self.save_map(directory)
            with self._lock:
                result["map"] = saved
                if self.last_result is result:
                    self._write_result_locked(result)
        return result

    # Request a latched stop and end test motion.
    def estop(self) -> dict:
        response = self._call_trigger(self.estop_client)
        with self._lock:
            self.pending = None
            self.zero_until = time.monotonic() + 2.0
            self._publish_zero_locked()
            result = None
            if self.run is not None:
                result = self._finish_locked("aborted", "emergency_stop", time.monotonic())
        self.node.get_logger().error("Emergency stop requested from the test page")
        return {"service": response, "result": result}

    # Request a reset through the motor bridge service.
    def reset_estop(self) -> dict:
        response = self._call_trigger(self.reset_client)
        return {"service": response}

    # Save a map for the test record and report its location.
    def save_map(self, directory=None) -> dict:
        with self._lock:
            run = self.run
        if directory is None:
            directory = run["dir"] if run is not None else None
        if directory is None:
            directory = self._run_root() / f"{datetime.now():%Y%m%d_%H%M%S}_map"
        result = save_trinary_map(directory)
        with self._lock:
            if self.run is not None:
                self._event_locked(self.run, "map_saved", result)
        self.node.get_logger().warning(
            f"Map save {'succeeded' if result['ok'] else 'failed'}: "
            f"{result.get('files') or directory}")
        return result

    # List recorded test outcomes for the phone page.
    def recent_runs(self) -> list[dict]:
        with self._lock:
            return list(reversed(self.completed[-20:]))

    # ------------------------------------------------------------- scenarios

    # Advance the active scenario under the controller lock.
    def tick(self) -> None:
        now = time.monotonic()
        self._update_pose()
        with self._lock:
            if self.run is None:
                if now < self.zero_until:
                    self._publish_zero_locked()
                return
            run = self.run
            elapsed = now - run["started_monotonic"]
            scenario = run["scenario"]
            if (scenario != "precheck" and self.last_status_at > 0
                    and now - self.last_status_at > PAGE_HEARTBEAT_TIMEOUT_S):
                self._finish_locked(
                    "aborted", "test page heartbeat lost; motion stopped", now)
                return
            run["travel_m"] = self._travel_locked(run)
            self._telemetry_locked(run, now, elapsed)
            if scenario == "precheck":
                self._tick_precheck_locked(run, now, elapsed)
            elif scenario == "long_mapping":
                self._publish_drive_locked(LONG_MAPPING_SPEED_MPS)
            else:
                self._tick_goal_scenario_locked(run, now, elapsed)

    # Recheck readiness and waiting limits during the preflight phase.
    def _tick_precheck_locked(self, run, now, elapsed) -> None:
        missing = [topic for topic, timeout in PRECHECK_TOPICS.items()
                   if now - self.topic_seen.get(topic, 0.0) > timeout]
        if self.pose is None:
            missing.append("map->base_link TF")
        optional_missing = [topic for topic, timeout in PRECHECK_OPTIONAL_TOPICS.items()
                            if now - self.topic_seen.get(topic, 0.0) > timeout]
        if not missing:
            blockers = self._start_area_blockers_locked(now)
            if blockers:
                self._finish_locked("fail", "Start area blocked: " + "; ".join(blockers), now)
                return
            extra = {"optional_missing": optional_missing} if optional_missing else None
            self._finish_locked("pass", "Inputs are fresh and the start area is clear", now, extra=extra)
        elif elapsed >= 12.0:
            self._finish_locked("fail", "missing: " + ", ".join(missing), now)

    # Collect conditions that prevent starting in the current area.
    def _start_area_blockers_locked(self, now) -> list[str]:
        blockers = []
        if now - self.guard_seen_at > PRECHECK_TOPICS["/forward_stop_guard/status"]:
            blockers.append("forward guard status is unavailable")
        elif self.guard.get("state") != "CLEAR":
            blockers.append("clear the forward guard zone")
        costmap_age = now - self.topic_seen.get("/local_costmap/costmap_raw", 0.0)
        odom_age = now - self.topic_seen.get("/odometry/filtered", 0.0)
        if (self.local_costmap is None or self.odom_position is None
                or costmap_age > PRECHECK_TOPICS["/local_costmap/costmap_raw"]
                or odom_age > PRECHECK_TOPICS["/odometry/filtered"]):
            blockers.append("waiting for local costmap and odometry")
        else:
            distance = nearest_local_obstacle(self.local_costmap, self.odom_position)
            if distance is not None and distance < MIN_TEST_START_CLEARANCE_M:
                blockers.append(f"obstacle {distance:.2f} m from the rover center "
                                f"(need {MIN_TEST_START_CLEARANCE_M:.2f} m for this test)")
        return blockers

    # Evaluate goal progress, guard behavior and scenario time limits.
    def _tick_goal_scenario_locked(self, run, now, elapsed) -> None:
        scenario = run["scenario"]
        timeout = SCENARIOS[scenario]["timeout_s"]
        guard_state = self.guard.get("state", "UNKNOWN")
        if now - self.guard_seen_at > PRECHECK_TOPICS["/forward_stop_guard/status"]:
            guard_state = "UNKNOWN"
        if guard_state == "HOLD":
            run["phase"] = "holding"
        elif guard_state == "DETOUR":
            run["phase"] = "detouring"
        if self._travel_locked(run) > MAX_RUN_TRAVEL_M:
            self._finish_locked("fail", f"travel limit {MAX_RUN_TRAVEL_M:.1f} m exceeded", now)
            return
        if not run["goal_sent"]:
            if self.pose is None:
                if elapsed >= 10.0:
                    self._finish_locked("fail", "map->base_link TF unavailable", now)
                return
            if not self.nav_client.server_is_ready():
                if elapsed >= 10.0:
                    self._finish_locked("fail", "Nav2 action server unavailable", now)
                return
            self._send_goal_locked(run, now)
            return

        if guard_state == "HOLD" and run["hold_seen_at"] is None:
            run["hold_seen_at"] = now
            self._event_locked(run, "guard_hold", {
                "travel_m": round(self._travel_locked(run), 3),
                "nearest_m": self.guard.get("nearest_m"),
                "points": self.guard.get("points"),
            })

        if scenario in ("box_stop", "person_entry"):
            if guard_state != "HOLD":
                run["hold_seen_at"] = None
            if run["hold_seen_at"] is not None and now - run["hold_seen_at"] >= HOLD_CONFIRM_S:
                travel = self._travel_locked(run)
                if travel >= MIN_MOVING_HOLD_TRAVEL_M:
                    self._finish_locked(
                        "pass", f"forward hold observed after {travel:.2f} m", now,
                        extra={"hold_nearest_m": self.guard.get("nearest_m")})
                else:
                    self._finish_locked(
                        "fail", f"forward hold before moving ({travel:.2f} m); "
                                "place the obstacle farther from the robot", now)
                return
        elif scenario == "auto_detour":
            if guard_state == "DETOUR" and run["detour_seen_at"] is None:
                run["detour_seen_at"] = now
                run["detour_pose"] = self.pose
                if self.pose is not None and run["goal"] is not None:
                    run["detour_best_distance"] = math.hypot(
                        self.pose[0] - run["goal"]["x"],
                        self.pose[1] - run["goal"]["y"])
                    run["detour_last_progress_at"] = now
                self._event_locked(run, "guard_detour", {"travel_m": round(
                    self._travel_locked(run), 3)})
            if (run["detour_seen_at"] is not None
                    and guard_state in ("HOLD", "DETOUR")
                    and run["detour_best_distance"] is not None
                    and run["detour_last_progress_at"] is not None
                    and self.pose is not None and run["goal"] is not None):
                current_distance = math.hypot(
                    self.pose[0] - run["goal"]["x"],
                    self.pose[1] - run["goal"]["y"])
                best, last_progress, stalled = detour_progress_update(
                    run["detour_best_distance"], run["detour_last_progress_at"],
                    current_distance, now)
                run["detour_best_distance"] = best
                run["detour_last_progress_at"] = last_progress
                if stalled:
                    self._finish_locked(
                        "fail", "detour supervisor stopped: no progress toward goal",
                        now, extra={"detour_supervisor_stopped": True})
                    return
            if self.guard.get("detour_blocked") and guard_state == "HOLD":
                self._finish_locked(
                    "fail", "detour made no progress; guard is holding", now)
                return
            if run["detour_seen_at"] is not None and elapsed - (
                    run["detour_seen_at"] - run["started_monotonic"]) >= 30.0:
                if run["nav_result"] is None and self._detour_travel_locked(run) < 0.1:
                    self._finish_locked(
                        "fail", "detour window ended without measurable progress", now)
                    return

        if run["nav_result"] is not None:
            if scenario == "auto_detour":
                if run["detour_seen_at"] is None:
                    self._finish_locked(
                        "fail", f"navigation result {run['nav_result']} without a detour", now)
                elif run["nav_result"] == "succeeded":
                    self._finish_locked("pass", "detour reached the goal", now)
                else:
                    self._finish_locked(
                        "fail", f"detour navigation result {run['nav_result']}", now)
            elif run["nav_result"] == "succeeded":
                self._finish_locked("fail", "goal reached without a forward hold", now)
            else:
                self._finish_locked(
                    "fail", f"navigation result {run['nav_result']} without a forward hold", now)
            return
        if timeout is not None and elapsed >= timeout:
            self._finish_locked("fail", f"timeout after {timeout:.0f} s", now)

    # Submit the test destination and register asynchronous result handling.
    def _send_goal_locked(self, run, now) -> None:
        goal = self._goal_cls.Goal()
        goal.pose.header.frame_id = "map"
        goal.pose.header.stamp = self.node.get_clock().now().to_msg()
        yaw = self.pose[2]
        goal.pose.pose.position.x = self.pose[0] + GOAL_FORWARD_M * math.cos(yaw)
        goal.pose.pose.position.y = self.pose[1] + GOAL_FORWARD_M * math.sin(yaw)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)
        run["goal_sent"] = True
        run["goal"] = {"x": round(goal.pose.pose.position.x, 3),
                       "y": round(goal.pose.pose.position.y, 3)}
        self.nav_status = "requested"
        self.nav_run = run
        self._event_locked(run, "goal_sent", run["goal"])
        future = self.nav_client.send_goal_async(goal)
        future.add_done_callback(lambda response: self._on_goal_response(run, response))

    # Handle acceptance or rejection of a test goal.
    def _on_goal_response(self, run, future) -> None:
        try:
            handle = future.result()
        except Exception as exc:
            with self._lock:
                self.nav_run = None
                if self.run is run:
                    self.nav_status = run["nav_result"] = "failed"
                    self._event_locked(run, "goal_error", {"error": str(exc)})
            return
        if not handle.accepted:
            with self._lock:
                self.nav_run = None
                if self.run is run:
                    self.nav_status = run["nav_result"] = "rejected"
                    self._event_locked(run, "goal_rejected")
            return
        with self._lock:
            self.nav_handle = handle
            if self.run is run:
                self.nav_status = "executing"
                self._event_locked(run, "goal_accepted")
            else:
                self._cancel_nav_locked()
        handle.get_result_async().add_done_callback(lambda result: self._on_goal_result(run, result))

    # Feed the final Nav2 outcome back into the active scenario.
    def _on_goal_result(self, run, future) -> None:
        from action_msgs.msg import GoalStatus
        try:
            status = future.result().status
        except Exception:
            status = None
        mapping = {GoalStatus.STATUS_SUCCEEDED: "succeeded",
                   GoalStatus.STATUS_CANCELED: "cancelled",
                   GoalStatus.STATUS_ABORTED: "failed"}
        result = mapping.get(status, "failed")
        with self._lock:
            self.nav_run = None
            self.nav_handle = None
            if self.run is run:
                self.nav_status = run["nav_result"] = result
                self._publish_zero_locked()
                self._event_locked(run, "nav_result", {"status": result})

    # --------------------------------------------------------------- helpers

    # Refresh the vehicle pose used to measure travel.
    def _update_pose(self) -> None:
        from rclpy.time import Time
        from tf2_ros import TransformException
        try:
            transform = self.tf_buffer.lookup_transform("map", "base_link", Time())
        except TransformException:
            return
        translation = transform.transform.translation
        yaw = _yaw_of(transform.transform.rotation)
        if math.isfinite(translation.x) and math.isfinite(translation.y):
            self.pose = (translation.x, translation.y, yaw)
            self.pose_seen_at = time.monotonic()

    # Record guard transitions for the obstacle scenario.
    def _on_guard(self, message) -> None:
        try:
            data = json.loads(message.data)
        except (TypeError, ValueError):
            return
        with self._lock:
            self.guard = {**self.guard, **data}
            self.guard_seen_at = time.monotonic()
            self.topic_seen["/forward_stop_guard/status"] = self.guard_seen_at

    # Store the latest odometry for motion checks.
    def _on_odometry(self, message) -> None:
        if message.header.frame_id == "odom":
            position = message.pose.pose.position
            with self._lock:
                self.odom_position = (position.x, position.y)
                self.topic_seen["/odometry/filtered"] = time.monotonic()

    # Update the local obstacle evidence from the costmap.
    def _on_local_costmap(self, message) -> None:
        if message.header.frame_id == "odom":
            with self._lock:
                self.local_costmap = message
                self.topic_seen["/local_costmap/costmap_raw"] = time.monotonic()

    # Track the velocity requested by the navigation controller.
    def _on_nav_cmd(self, message) -> None:
        self.nav_cmd = (message.linear.x, message.linear.y, message.angular.z)

    # Track the velocity after smoothing.
    def _on_smoothed_nav_cmd(self, message) -> None:
        with self._lock:
            if (self.run is not None and self.run is self.nav_run
                    and self.nav_status == "executing"
                    and time.monotonic() - self.last_status_at <= PAGE_HEARTBEAT_TIMEOUT_S):
                self.cmd_publisher.publish(message)

    # Track the command leaving the safety guard.
    def _on_safe_cmd(self, message) -> None:
        self.safe_cmd = (message.linear.x, message.linear.y, message.angular.z)

    # Publish the scenario's requested forward speed.
    def _publish_drive_locked(self, speed: float) -> None:
        command = self._twist_cls()
        command.linear.x = speed
        self.cmd_publisher.publish(command)

    # Request zero motion at a scenario boundary.
    def _publish_zero_locked(self) -> None:
        self.cmd_publisher.publish(self._twist_cls())

    # Create the run record and initialize scenario timing and references.
    def _start_run_locked(self, scenario: str, *, release_ack: bool, now: float):
        directory = self._new_run_dir(scenario)
        events = (directory / "events.jsonl").open("a", encoding="utf-8", buffering=1)
        telemetry = (directory / "telemetry.jsonl").open("a", encoding="utf-8", buffering=1)
        started = _iso_now()
        (directory / "operator.txt").write_text(
            f"scenario={scenario}\nlabel={SCENARIOS[scenario]['label']}\n"
            f"nav2_profile={self.nav_profile}\nstarted_at={started}\n"
            f"release_ack={'explicit web release after countdown' if release_ack else 'no motion'}\n",
            encoding="utf-8")
        run = {
            "scenario": scenario,
            "dir": directory,
            "events": events,
            "telemetry": telemetry,
            "started_at": started,
            "started_monotonic": now,
            "phase": "checking" if scenario == "precheck" else (
                "mapping" if scenario == "long_mapping" else "driving"),
            "goal_sent": False,
            "goal": None,
            "nav_result": None,
            "hold_seen_at": None,
            "detour_seen_at": None,
            "detour_pose": None,
            "detour_best_distance": None,
            "detour_last_progress_at": None,
            "start_pose": self.pose,
            "travel_m": 0.0,
            "last_telemetry_at": 0.0,
        }
        self.run = run
        self.last_status_at = now
        self.nav_status = "idle"
        self._event_locked(run, "run_started", {
            "scenario": scenario,
            "release_ack": release_ack,
            "start_pose": None if self.pose is None else [round(v, 3) for v in self.pose],
        })
        return run

    # Terminate the scenario and preserve its outcome.
    def _finish_locked(self, status: str, reason: str, now: float,
                       extra=None) -> dict:
        run = self.run
        if run is None:
            return {"status": "idle"}
        self._cancel_nav_locked()
        self.zero_until = now + 1.0
        self._publish_zero_locked()
        travel = self._travel_locked(run)
        result = {
            "scenario": run["scenario"],
            "label": SCENARIOS[run["scenario"]]["label"],
            "status": status,
            "reason": reason,
            "started_at": run["started_at"],
            "ended_at": _iso_now(),
            "nav2_profile": self.nav_profile,
            "duration_s": round(now - run["started_monotonic"], 1),
            "start_pose": run["start_pose"],
            "end_pose": self.pose,
            "travel_m": round(travel, 3),
            "goal": run["goal"],
            "nav_result": run["nav_result"],
            "guard": self.guard,
            "directory": str(run["dir"]),
            "map": None,
        }
        if extra:
            result.update(extra)
        self._event_locked(run, "run_finished", {
            "status": status, "reason": reason, "travel_m": result["travel_m"]})
        try:
            run["events"].close()
            run["telemetry"].close()
        finally:
            pass
        self._write_result_locked(result)
        self.run = None
        self.last_result = result
        self.completed.append(result)
        self.nav_status = "idle"
        self.node.get_logger().warning(
            f"Test {result['scenario']} finished: {status} ({reason}); {result['directory']}")
        return result

    # Persist the result and supporting measurements for later inspection.
    def _write_result_locked(self, result: dict) -> None:
        directory = Path(result["directory"])
        (directory / "result.json").write_text(
            json.dumps(result, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")

    # Request cancellation of the outstanding test goal.
    def _cancel_nav_locked(self) -> None:
        handle = self.nav_handle
        if handle is not None:
            try:
                handle.cancel_goal_async()
            except Exception:
                pass

    # Measure displacement from the recorded detour start.
    def _detour_travel_locked(self, run) -> float:
        if run.get("detour_pose") is None or self.pose is None:
            return 0.0
        return math.hypot(self.pose[0] - run["detour_pose"][0],
                          self.pose[1] - run["detour_pose"][1])

    # Measure travel relative to the start of the run.
    def _travel_locked(self, run) -> float:
        if run.get("start_pose") is None:
            if self.pose is not None:
                run["start_pose"] = self.pose
            return 0.0
        if self.pose is None:
            return 0.0
        return math.hypot(self.pose[0] - run["start_pose"][0],
                          self.pose[1] - run["start_pose"][1])

    # Collect the current measurements for the test record.
    def _telemetry_locked(self, run, now: float, elapsed: float) -> None:
        if now - run["last_telemetry_at"] < 0.5:
            return
        run["last_telemetry_at"] = now
        row = {
            "t": round(elapsed, 2),
            "phase": run["phase"],
            "pose": None if self.pose is None else [round(value, 3) for value in self.pose],
            "travel_m": round(run.get("travel_m", 0.0), 3),
            "guard": self.guard,
            "nav_status": self.nav_status,
            "nav_cmd": self.nav_cmd,
            "safe_cmd": self.safe_cmd,
        }
        run["telemetry"].write(json.dumps(row) + "\n")

    # Append a timestamped event to the run history.
    def _event_locked(self, run, event: str, detail=None) -> None:
        row = {
            "t": round(time.monotonic() - run["started_monotonic"], 3),
            "time": _iso_now(),
            "event": event,
        }
        if detail is not None:
            row["detail"] = detail
        run["events"].write(json.dumps(row) + "\n")

    # Build the active run summary for display.
    def _run_status_locked(self, run, now: float) -> dict:
        return {
            "scenario": run["scenario"],
            "label": SCENARIOS[run["scenario"]]["label"],
            "phase": run["phase"],
            "started_at": run["started_at"],
            "elapsed_s": round(now - run["started_monotonic"], 1),
            "travel_m": round(self._travel_locked(run), 3),
            "goal_sent": run["goal_sent"],
            "hold_seen": run["hold_seen_at"] is not None,
            "detour_seen": run["detour_seen_at"] is not None,
            "nav_status": self.nav_status,
            "directory": str(run["dir"]),
        }

    # Allocate a distinct output directory for a new test.
    def _new_run_dir(self, scenario: str) -> Path:
        root = self._run_root()
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        candidate = root / f"{stamp}_{scenario}"
        index = 1
        while candidate.exists():
            candidate = root / f"{stamp}_{scenario}_{index}"
            index += 1
        candidate.mkdir(parents=True)
        return candidate

    # Resolve the parent folder for recorded runs.
    def _run_root(self) -> Path:
        try:
            self._root.mkdir(parents=True, exist_ok=True)
            return self._root
        except OSError:
            fallback = Path("/tmp/rover_test_runs")
            fallback.mkdir(parents=True, exist_ok=True)
            self._root = fallback
            return fallback

    # Invoke a ROS trigger service and report its result.
    def _call_trigger(self, client) -> dict:
        from std_srvs.srv import Trigger
        if not client.service_is_ready():
            return {"called": False, "message": "Service unavailable"}
        future = client.call_async(Trigger.Request())
        deadline = time.monotonic() + 1.0
        while not future.done() and time.monotonic() < deadline:
            time.sleep(0.02)
        if not future.done():
            return {"called": True, "message": "Awaiting service response"}
        try:
            response = future.result()
        except Exception as exc:
            return {"called": True, "success": False, "message": str(exc)}
        return {"called": True, "success": bool(response.success),
                "message": response.message}
