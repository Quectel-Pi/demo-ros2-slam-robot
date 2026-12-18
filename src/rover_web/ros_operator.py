# Route manual and autonomous commands through the operator's readiness checks.
"""Arbitrate the production Web and Nav2 velocity sources."""

import math
from threading import Event, Lock
import time

from .saved_map_match import MAP_MATCH_MESSAGES, SavedMapMatch, score_scan


ACTIVE_GOAL = {"requested", "accepted", "executing", "cancel_requested"}
MANUAL_TIMEOUT = 0.35
SESSION_TIMEOUT = 2.0
SENSOR_TIMEOUT = 0.5
SELECTION_INPUT_GRACE_S = 3.0
NAVIGATION_INPUT_WAIT_S = 1.5
MAX_LINEAR = 0.08
MAX_YAW = 0.30
STOPPED = (0.0, 0.0, 0.0)
CONTROLS = {
    "forward": (MAX_LINEAR, 0.0, 0.0), "backward": (-MAX_LINEAR, 0.0, 0.0),
    "left": (0.0, MAX_LINEAR, 0.0), "right": (0.0, -MAX_LINEAR, 0.0),
    "turn_left": (0.0, 0.0, MAX_YAW), "turn_right": (0.0, 0.0, -MAX_YAW),
}


# Decide which velocity source may move the rover on each cycle.
class OperatorControl:
    # Initialize ownership, input timestamps and optional saved-map checks.
    def __init__(self, adapter, write_velocity, motor_available, stop_autonomy,
                 *, hardware: bool = False, clock=time.monotonic, mapping_ready=lambda: True,
                 known_map: bool = False) -> None:
        self.adapter = adapter
        self.write_velocity = write_velocity
        self.motor_available = motor_available
        self.mapping_ready = mapping_ready
        self.stop_autonomy = stop_autonomy
        self.hardware = hardware
        self.clock = clock
        self.started = clock()
        self.lock = Lock()
        self.manual_owner = self.auto_owner = None
        self.manual_at = self.auto_at = self.auto_since = self.nav_at = -math.inf
        self.scan_at = self.pose_at = -math.inf
        self.manual_cmd = self.nav_cmd = STOPPED
        self.nav_stamp = self.guard_stamp = self.guard_transition_stamp = 0
        self.guard_state = None
        self.pose_stamp = None
        self.pose_issue = None
        self.pose_revision = 0
        self.selection_input_lost_at = None
        self.input_wait_at = self.first_recovered_pose_revision = None
        self.input_gap = None
        self.estopped = False
        self.stop_revision = 0
        self.needs_initial_pose = known_map
        self.saved_map_match = SavedMapMatch() if known_map else None
        self.navigation_started = False
        self.map_wait_at = None
        self.fault = None

    # Record when a valid laser sweep reached the controller.
    def mark_scan(self) -> None:
        with self.lock:
            self.scan_at = self.clock()

    # Track position availability and count distinct pose updates.
    def mark_pose(self, fresh: bool, stamp: int | None = None, *, issue: str | None = None) -> None:
        with self.lock:
            self.pose_at = self.clock() if fresh else -math.inf
            self.pose_issue = issue
            if fresh and (stamp is None or self.pose_stamp is None or stamp > self.pose_stamp):
                self.pose_stamp = stamp
                self.pose_revision += 1

    # Remember the latest guard state and when it was produced.
    def mark_guard(self, state: str, stamp: int) -> None:
        with self.lock:
            if stamp <= self.guard_stamp:
                return
            self.guard_stamp = stamp
            if state == self.guard_state:
                return
            self.guard_state = state
            self.guard_transition_stamp = stamp
            self.nav_at, self.nav_cmd = -math.inf, STOPPED
            if state == "HOLD" and self.auto_owner is not None:
                self.write_velocity(STOPPED)

    # Accept a navigation velocity only if its timing and control state allow it.
    def offer_navigation(self, values, *, stamp: int = 0, age: float = 0.0) -> None:
        if not all(map(math.isfinite, values)):
            return
        vx, vy, yaw = values
        factor = max(1.0, math.hypot(vx, vy) / MAX_LINEAR)
        with self.lock:
            if stamp:
                if stamp <= max(self.nav_stamp, self.guard_transition_stamp) or not 0 <= age < MANUAL_TIMEOUT:
                    return
                self.nav_stamp = stamp
                if self.guard_state == "HOLD":
                    return
            self.nav_at = self.clock() - age
            self.nav_cmd = (vx / factor, vy / factor, max(-MAX_YAW, min(MAX_YAW, yaw)))
            if stamp and self.nav_cmd == STOPPED and self.auto_owner is not None:
                self.write_velocity(STOPPED)

    # Check whether a manual command is still within its control window.
    def _manual_live(self, now) -> bool:
        return self.manual_owner is not None and now - self.manual_at < MANUAL_TIMEOUT

    # Report whether the current operation should remain active.
    def operation_in_use(self) -> bool | None:
        if not self.lock.acquire(blocking=False):
            return None
        try:
            return self._manual_live(self.clock()) or self.auto_owner is not None
        finally:
            self.lock.release()

    # Require a usable motor bridge, ready mapping state and a clear stop latch.
    def _motion_available(self) -> bool:
        return not self.estopped and self.motor_available() and self.mapping_ready()

    # Add recent lidar to the basic motion requirements.
    def _base_ready(self, now) -> bool:
        return self._motion_available() and now - self.scan_at < SENSOR_TIMEOUT

    # Require a map and a recent localized pose for autonomous motion.
    def _auto_ready(self, now, grid) -> bool:
        return (self._base_ready(now) and not self.needs_initial_pose and grid is not None
                and now - self.pose_at < SENSOR_TIMEOUT)

    # Read the saved-map verdict only when the current pose is usable.
    def _map_status(self, now, grid) -> str | None:
        if self.saved_map_match is None:
            return None
        if self.needs_initial_pose or now - self.pose_at >= SENSOR_TIMEOUT:
            return "checking"
        return self.saved_map_match.status(grid, now)

    # Explain which condition prevents a browser from starting autonomous control.
    def check_autonomy(self, owner: str) -> None:
        grid, _, _ = self.adapter.planning_state()
        with self.lock:
            now = self.clock()
            if (reason := self._map_status(now, grid)) in MAP_MATCH_MESSAGES:
                raise RuntimeError(MAP_MATCH_MESSAGES[reason])
            if not self._auto_ready(now, grid):
                if self.estopped:
                    raise RuntimeError("Emergency stop is latched.")
                if not self.motor_available():
                    raise RuntimeError("The motor bridge is unavailable.")
                if not self.mapping_ready() or grid is None:
                    raise RuntimeError("The navigation map is unavailable.")
                if self.needs_initial_pose or now - self.pose_at >= SENSOR_TIMEOUT:
                    raise RuntimeError("Localization is unavailable.")
                raise RuntimeError("Lidar data is unavailable.")
            if self._manual_live(now) or self.auto_owner not in (None, owner):
                raise RuntimeError("Motion is in use by another control mode or browser")

    # Assign autonomous ownership and initialize its timing state.
    def begin_autonomy(self, owner: str) -> None:
        with self.lock:
            now = self.clock()
            if self.auto_owner is None:
                self.auto_since = now
                self.nav_at = -math.inf
                self.navigation_started = False
                self.map_wait_at = None
            self.auto_owner, self.auto_at = owner, now
            self.selection_input_lost_at = None
            self.input_wait_at = None
            self.input_gap = None
            self.fault = None

    # Check whether exploration has the inputs needed to choose another goal.
    def exploration_selection_ready(self) -> bool:
        grid, _, _ = self.adapter.planning_state()
        with self.lock:
            now = self.clock()
            return (self.auto_owner is not None and now - self.auto_at < SESSION_TIMEOUT
                    and self.input_wait_at is None and self._auto_ready(now, grid))

    # Refresh the control session belonging to the sending browser.
    def heartbeat(self, owner: str) -> None:
        with self.lock:
            now = self.clock()
            if self.auto_owner == owner and now - self.auto_at < SESSION_TIMEOUT:
                self.auto_at = now

    # Validate a manual direction and update its owner's drive request.
    def drive(self, owner: str, control: str) -> None:
        if control == "stop":
            self.revoke_manual(owner)
            return
        if control not in CONTROLS:
            raise ValueError("Unknown manual direction")
        grid, _, goal = self.adapter.planning_state()
        with self.lock:
            now = self.clock()
            if (reason := self._map_status(now, grid)) in MAP_MATCH_MESSAGES:
                raise RuntimeError(MAP_MATCH_MESSAGES[reason])
            if not self._base_ready(now):
                raise RuntimeError("Manual control requires fresh lidar and an available motor bridge")
            if self.auto_owner is not None or goal["status"] in ACTIVE_GOAL:
                raise RuntimeError("Autonomy is active")
            if self._manual_live(now) and self.manual_owner != owner:
                raise RuntimeError("Manual control is in use by another browser")
            self.manual_owner, self.manual_at = owner, now
            self.manual_cmd = CONTROLS[control]
            self.fault = None

    # End manual control for the matching browser.
    def revoke_manual(self, owner: str) -> None:
        with self.lock:
            if self.manual_owner == owner:
                self.manual_owner = None
                self.write_velocity(STOPPED)

    # Withdraw autonomous control and discard its cached motion.
    def revoke_autonomy(self, owner: str | None = None) -> None:
        with self.lock:
            if self.auto_owner is not None and owner in (None, self.auto_owner):
                self.auto_owner = None
                self.nav_at = -math.inf
                self.input_wait_at = None
                self.map_wait_at = None
                self.write_velocity(STOPPED)

    # Record a latched stop and revoke active motion.
    def latch(self, reason: str | None = None) -> None:
        with self.lock:
            self.estopped = True
            self.stop_revision += 1
            self.manual_owner = self.auto_owner = None
            self.input_wait_at = None
            self.map_wait_at = None
            if reason is not None:
                self.fault = reason
            self.write_velocity(STOPPED)

    # Select a safe command or stop reason from ownership, fresh inputs and task state.
    def tick(self, exploring: bool, cancelling: bool = False, selecting: bool = False) -> None:
        grid, _, goal = self.adapter.planning_state()
        now = self.clock()
        stop_reason = None
        with self.lock:
            command = STOPPED
            map_status = self._map_status(now, grid)
            if self.auto_owner is not None:
                following = not cancelling and goal["status"] in ("accepted", "executing")
                available = self._motion_available() and not self.needs_initial_pose and grid is not None
                scan_age, pose_age = now - self.scan_at, now - self.pose_at
                inputs_fresh = scan_age < SENSOR_TIMEOUT and pose_age < SENSOR_TIMEOUT
                if not inputs_fresh:
                    self.input_gap = scan_age, pose_age, self.pose_issue
                if now - self.auto_at >= SESSION_TIMEOUT:
                    stop_reason = "browser_timeout"
                elif not self.navigation_started and (map_status in MAP_MATCH_MESSAGES
                                                       or self.map_wait_at is not None):
                    if (not available or map_status in ("mismatch", "insufficient") or
                            (self.map_wait_at is not None and now - self.map_wait_at >= NAVIGATION_INPUT_WAIT_S)):
                        stop_reason = "saved_map_check_lost"
                    elif map_status == "checking":
                        if self.map_wait_at is None:
                            self.map_wait_at = now
                    else:
                        self.map_wait_at, self.nav_at = None, -math.inf
                        self.auto_since = now
                elif following and self.input_wait_at is not None:
                    if not available or now - self.input_wait_at >= NAVIGATION_INPUT_WAIT_S:
                        stop_reason = "navigation_inputs_unavailable"
                    elif not inputs_fresh:
                        self.first_recovered_pose_revision = None
                    elif self.first_recovered_pose_revision is None:
                        self.first_recovered_pose_revision = self.pose_revision
                    # Wait for another distinct pose and discard the velocity cached before the interruption.
                    elif self.pose_revision > self.first_recovered_pose_revision:
                        self.input_wait_at = None
                        self.input_gap = None
                        self.nav_at = -math.inf
                elif not (available and inputs_fresh):
                    if following and available:
                        self.input_wait_at = now
                        self.first_recovered_pose_revision = None
                    else:
                        if self.selection_input_lost_at is None:
                            self.selection_input_lost_at = now
                        if (not selecting or goal["status"] in ACTIVE_GOAL or
                                now - self.selection_input_lost_at >= SELECTION_INPUT_GRACE_S):
                            stop_reason = "navigation_inputs_unavailable"
                else:
                    self.selection_input_lost_at = None
                    self.input_wait_at = None
                    self.input_gap = None
                    if goal["status"] not in ACTIVE_GOAL and not exploring:
                        self.auto_owner = None
                    elif following and self.auto_since <= self.nav_at and now - self.nav_at < MANUAL_TIMEOUT:
                        command = self.nav_cmd
                        if not self.navigation_started and command != STOPPED:
                            self.navigation_started = True
                            if self.saved_map_match is not None:
                                self.saved_map_match.reset()
                if stop_reason:
                    self.auto_owner = None
                    self.input_wait_at = None
                    self.map_wait_at = None
                    self.fault = stop_reason
            elif (self._manual_live(now) and self._base_ready(now) and goal["status"] not in ACTIVE_GOAL
                  and map_status not in MAP_MATCH_MESSAGES):
                command = self.manual_cmd
            else:
                self.manual_owner = None
            self.write_velocity(command)
        if stop_reason:
            self.stop_autonomy(stop_reason)

    # Expose control availability, mode and map checks for the requesting client.
    def snapshot(self, owner: str | None = None) -> dict:
        grid, _, goal = self.adapter.planning_state()
        with self.lock:
            now = self.clock()
            manual = self._manual_live(now)
            lidar_ready = now - self.scan_at < SENSOR_TIMEOUT
            map_status = self._map_status(now, grid)
            map_ready = map_status not in MAP_MATCH_MESSAGES
            return {
                "mode": "emergency_stop" if self.estopped else "manual" if manual
                        else "autonomous" if self.auto_owner is not None else "idle",
                "manual_available": self._base_ready(now) and map_ready and self.auto_owner is None
                                    and goal["status"] not in ACTIVE_GOAL
                                    and (not manual or self.manual_owner == owner),
                "autonomy_ready": self._auto_ready(now, grid) and map_ready
                                  and not manual and self.input_wait_at is None and self.map_wait_at is None,
                "map_match": map_status,
                "lidar_ready": lidar_ready,
                "localized": not self.needs_initial_pose and now - self.pose_at < SENSOR_TIMEOUT,
                "waiting_for_pose": self.input_wait_at is not None and lidar_ready,
                "waiting_for_lidar": self.input_wait_at is not None and not lidar_ready,
                "needs_initial_pose": self.needs_initial_pose,
                "motor_available": self.motor_available(), "hardware": self.hardware,
                "fault": self.fault, "uptime_s": int(now - self.started),
            }


# Connect operator decisions to ROS topics, localization and motor services.
class RosOperator:
    # Wire control callbacks and services according to standby or active mode.
    def __init__(self, node, adapter, navigation, exploration, *,
                 hardware: bool, known_map: bool, guarded: bool = False, loaded_map=None,
                 slam_mapping=None, standby: bool = False, stamped_guard: bool = False,
                 control_node=None) -> None:
        from collections import deque

        from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, TwistStamped
        from nav_msgs.msg import Path
        from rcl_interfaces.msg import Log
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import String
        from std_srvs.srv import Empty, Trigger

        self.node, self.adapter = node, adapter
        self.navigation, self.exploration = navigation, exploration
        self.known_map = known_map
        self.loaded_map = loaded_map
        self.trigger_type = Trigger
        self.guarded = guarded
        self.standby = standby
        motion_node = node if control_node is None else control_node
        self.publisher = None if guarded or standby else motion_node.create_publisher(Twist, "/cmd_vel_operator", 1)
        self.estop_client = node.create_client(Trigger, "/motor/emergency_stop")
        self.reset_client = node.create_client(Trigger, "/motor/reset_emergency_stop")
        self.control = OperatorControl(adapter, self.publish,
                                       self.estop_client.service_is_ready, self.cancel,
                                       hardware=hardware, known_map=known_map, mapping_ready=lambda: (
                                           slam_mapping is None or slam_mapping.snapshot()["status"] == "ready"))
        self.twist_type = Twist
        self.path = ()
        self.path_at, self.path_goal = -math.inf, None
        self.logs = deque(maxlen=40)
        self.detail_lock = Lock()
        self.emergency_lock = Lock()
        self.initial_stamp = None
        self.pending_pose = None
        self.initial_confirmed_at = None
        self.map_load_unconfirmed = False
        self.startup_pending = None
        self.nomotion_pending = None
        self.navigation_active = False
        if not guarded and not standby:
            if stamped_guard:
                motion_node.create_subscription(TwistStamped, "/cmd_vel_operator_nav_stamped", self.on_stamped_nav, 1)
            else:
                motion_node.create_subscription(Twist, "/cmd_vel_operator_nav", self.on_nav, 1)
            motion_node.create_timer(0.05, self.tick)
        node.create_subscription(Path, "/plan", self.on_path, 1)
        node.create_subscription(Log, "/rosout", self.on_log, 40)
        motion_node.create_subscription(String, "/motor/safety_fault", self.on_motor_fault,
                                        QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        if known_map:
            from nav2_msgs.srv import LoadMap, ManageLifecycleNodes, SetInitialPose

            self.load_type, self.lifecycle_type = LoadMap, ManageLifecycleNodes
            self.map_client = node.create_client(LoadMap, "/map_server/load_map")
            self.lifecycle_client = node.create_client(
                ManageLifecycleNodes, "/lifecycle_manager_navigation/manage_nodes")
            self.nomotion_type = Empty
            self.nomotion_client = node.create_client(Empty, "/request_nomotion_update")
            self.initial_request_type = SetInitialPose
            self.initial_pose_client = node.create_client(SetInitialPose, "/set_initial_pose")
            self.initial_pose_type = PoseWithCovarianceStamped
            node.create_subscription(PoseWithCovarianceStamped, "/amcl_pose", self.on_amcl, 10)
            node.create_timer(0.4, self.update_localization)

    # Propagate a motor bridge fault into the operator stop state.
    def on_motor_fault(self, message) -> None:
        if not message.data:
            if self.standby:
                with self.control.lock:
                    self.control.estopped = False
                    self.control.fault = None
            return
        self.control.latch(message.data)
        if self.guarded:
            self.exploration.release_policy.disarm()
        self.cancel(message.data)

    # Send the selected body velocity to the motor command topic.
    def publish(self, values) -> None:
        if self.publisher is None:
            return
        command = self.twist_type()
        command.linear.x, command.linear.y, command.angular.z = values
        self.publisher.publish(command)

    # Pass an unstamped navigation command into arbitration.
    def on_nav(self, msg) -> None:
        self.control.offer_navigation((msg.linear.x, msg.linear.y, msg.angular.z))

    # Use the guard timestamp to reject delayed navigation commands.
    def on_stamped_nav(self, msg) -> None:
        trace = getattr(self.node, "trace", None)
        if trace is not None:
            trace.offer("guarded_nav", msg)
        stamp = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
        if stamp > 0:
            age = (self.node.get_clock().now().nanoseconds - stamp) / 1e9
            twist = msg.twist
            self.control.offer_navigation((twist.linear.x, twist.linear.y, twist.angular.z), stamp=stamp, age=age)

    # Cache the route for display on the map.
    def on_path(self, msg) -> None:
        if msg.header.frame_id != "map":
            return
        step = max(1, math.ceil(len(msg.poses) / 256))
        points = [(pose.pose.position.x, pose.pose.position.y) for pose in msg.poses[::step]]
        if msg.poses and (len(msg.poses) - 1) % step:
            end = msg.poses[-1].pose.position
            points.append((end.x, end.y))
        if all(math.isfinite(x) and math.isfinite(y) for x, y in points):
            _, _, goal = self.adapter.planning_state()
            with self.detail_lock:
                self.path, self.path_at, self.path_goal = tuple(points), time.monotonic(), goal["goal_id"]

    # Collect relevant navigation warnings from ROS logs.
    def on_log(self, msg) -> None:
        name = msg.name.rsplit(".", 1)[0] if "." in msg.name else msg.name
        trace = getattr(self.node, "trace", None)
        if msg.level < 30:
            return
        reason = None
        if name == "planner_server" and msg.msg.startswith("Planning algorithm GridBased failed"):
            reason = "Nav2 could not plan a path to the target."
            if trace is not None:
                trace.capture_costmap(msg.msg)
        elif name == "tf_help" and msg.msg.startswith("Transform data too old"):
            reason = "Nav2 stopped because the localization transform was too old."
        elif name == "controller_server":
            if msg.msg.startswith(("Unable to transform robot pose", "Failed to obtain robot pose")):
                reason = "Nav2 could not transform the robot pose."
            elif msg.msg.startswith("Failed to make progress"):
                reason = "Nav2 stopped because the rover did not make progress."
            elif msg.msg.startswith("No valid trajectories"):
                reason = "The local controller could not find a valid trajectory."
        if reason is not None:
            stamp_ns = msg.stamp.sec * 1_000_000_000 + msg.stamp.nanosec
            self.adapter.navigation_warning(stamp_ns, reason, msg.msg[:240])
        if name.split(".")[0] in {
            "rover_web_state", "hiwonder_motor_bridge", "slam_toolbox", "bt_navigator",
            "controller_server", "planner_server", "amcl", "map_server", "lifecycle_manager_navigation",
        }:
            with self.detail_lock:
                self.logs.append({"time": msg.stamp.sec, "node": msg.name,
                                  "level": "Error" if msg.level >= 40 else "Warning",
                                  "message": msg.msg[:240]})

    # Return the current path for the Web snapshot.
    def route(self) -> tuple:
        _, _, goal = self.adapter.planning_state()
        with self.detail_lock:
            return self.path if (goal["status"] in ACTIVE_GOAL and goal["goal_id"] == self.path_goal
                                 and time.monotonic() - self.path_at < 2) else ()

    # Return uptime, active ROS node names and recent logs for the system panel.
    def system(self) -> dict:
        with self.detail_lock:
            logs = list(reversed(self.logs))
        return {"uptime_s": int(time.monotonic() - self.control.started),
                "nodes": sorted(set(self.node.get_node_names())), "logs": logs}

    # Update ROS-side control and handle task interruptions.
    def tick(self) -> None:
        state = self.exploration.snapshot()["status"] if self.exploration is not None else "idle"
        self.control.tick(state in ("selecting", "goal_in_flight", "cancelling"),
                          cancelling=state == "cancelling", selecting=state == "selecting")

    # Forward cancellation to the appropriate active task.
    def cancel(self, reason: str) -> None:
        try:
            exploring = self.exploration is not None and self.exploration.is_active()
            grid, _, goal = self.adapter.planning_state()
            evidence = None
            failure = {
                "browser_timeout": "Navigation stopped because browser control timed out.",
                "saved_map_check_lost": "Navigation stopped because the saved map could no longer be verified.",
                "emergency_stop": "Navigation stopped because the emergency stop was latched.",
                "Emergency stop latched": "Navigation stopped because the emergency stop was latched.",
                "Motor transport failed": "Navigation stopped because communication with the motor bridge failed.",
                "Operation permit expired": "Navigation stopped because the motion permit expired.",
            }.get(reason, "The motor bridge stopped navigation.")
            sensor_stop = reason.startswith("Navigation sensor stop latched:")
            if sensor_stop:
                failure = "Navigation stopped because the motor bridge detected stale sensor data."
            if reason == "navigation_inputs_unavailable" and (exploring or goal["status"] in ACTIVE_GOAL):
                with self.control.lock:
                    now = self.control.clock()
                    scan_age = now - self.control.scan_at
                    pose_age = now - self.control.pose_at
                    pose_issue = self.control.pose_issue
                    trigger = self.control.input_gap
                evidence = (f"scan_age={scan_age:.3f}s "
                    f"pose_age={pose_age:.3f}s map_ready={grid is not None} "
                    f"mapping_ready={self.control.mapping_ready()} "
                    f"motor_available={self.control.motor_available()}")
                if trigger is not None:
                    scan_age, pose_age, pose_issue = trigger
                    evidence += f"; last_unready_scan_age={scan_age:.3f}s last_unready_pose_age={pose_age:.3f}s"
                if pose_issue:
                    evidence = f"{evidence}; {pose_issue}"
                label = "Exploration" if exploring else "Navigation"
                self.node.get_logger().warning(f"{label} inputs unavailable: {evidence}")
                if scan_age >= SENSOR_TIMEOUT and pose_age >= SENSOR_TIMEOUT:
                    failure = "Navigation stopped because lidar and localization data were out of date."
                elif scan_age >= SENSOR_TIMEOUT:
                    failure = "Navigation stopped because lidar data was out of date."
                elif pose_age >= SENSOR_TIMEOUT:
                    failure = "Navigation stopped because localization data was out of date."
                else:
                    failure = "Navigation stopped because required inputs became unavailable."
            if exploring:
                if self.exploration.has_running_task():
                    self.adapter.interrupt_operation(failure, evidence or reason)
                self.exploration.pause(reason)
            elif goal["status"] in ACTIVE_GOAL:
                self.adapter.interrupt_navigation(goal["goal_id"], failure, evidence or reason)
                self.navigation.cancel()
            elif sensor_stop and not self.standby:
                self.adapter.interrupt_operation(failure, reason)
        except RuntimeError:
            pass

    # Coordinate emergency stop or reset with the motor bridge.
    def emergency(self, reset: bool) -> dict:
        if reset:
            if self.adapter.planning_state()[2]["status"] in ACTIVE_GOAL:
                raise RuntimeError("Wait for navigation to finish cancelling")
            with self.emergency_lock:
                with self.control.lock:
                    revision = self.control.stop_revision
                response = service_result(self.reset_client, self.trigger_type.Request())
                with self.control.lock:
                    if revision != self.control.stop_revision:
                        raise RuntimeError("Emergency stop was pressed again")
                    if response.success:
                        self.control.estopped = False
                        self.control.fault = None
        else:
            self.control.latch()
            if self.guarded:
                self.exploration.release_policy.disarm()
            try:
                with self.emergency_lock:
                    response = service_result(self.estop_client, self.trigger_type.Request())
            finally:
                self.cancel("emergency_stop")
        if not response.success:
            raise RuntimeError(response.message)
        return {"message": response.message, "latched": not reset}

    # Request a saved map and reset localization state for the new environment.
    def load_map(self, yaml_path) -> None:
        if not self.known_map:
            raise RuntimeError("Live SLAM is running. Use known-map mode to replace the navigation map")
        with self.control.lock:
            self.control.needs_initial_pose = True
            self.initial_stamp = None
            self.pending_pose = None
            self.initial_confirmed_at = None
            self.control.saved_map_match.reset()
            self.map_load_unconfirmed = True
        self.adapter.clear_pose()
        request = self.load_type.Request()
        request.map_url = str(yaml_path)
        response = service_result(self.map_client, request)
        if response.result != self.load_type.Response.RESULT_SUCCESS:
            with self.control.lock:
                self.map_load_unconfirmed = False
            raise RuntimeError("Map server rejected the saved map. Set an initial pose to continue")
        self.loaded_map = yaml_path.resolve()
        # The service returns the loaded grid before the subscriber necessarily receives it.
        from .ros_state_node import RosStateBridge
        RosStateBridge(self.adapter).on_map(response.map)
        with self.control.lock:
            self.map_load_unconfirmed = False

    # Publish the operator's starting position and heading for localization.
    def set_initial_pose(self, x: float, y: float, yaw: float) -> None:
        if not self.known_map or not all(map(math.isfinite, (x, y, yaw))):
            raise ValueError("A finite initial pose in known-map mode is required")
        grid, _, _ = self.adapter.planning_state()
        if grid is None or not grid.contains(cell := grid.to_cell((x, y))) or grid.value(cell) != 0:
            raise ValueError("Choose a known free cell for the initial pose")
        message = self.initial_pose_type()
        message.header.frame_id = "map"
        message.pose.pose.position.x, message.pose.pose.position.y = x, y
        message.pose.pose.orientation.z = math.sin(yaw / 2)
        message.pose.pose.orientation.w = math.cos(yaw / 2)
        for index, variance in ((0, 0.05 ** 2), (7, 0.05 ** 2), (35, 0.15 ** 2)):
            message.pose.covariance[index] = variance
        with self.control.lock:
            if self.map_load_unconfirmed:
                raise RuntimeError("Map load is unconfirmed. Reload a saved map first")
            self.control.needs_initial_pose = True
            self.initial_stamp = None
            self.pending_pose = message
            self.initial_confirmed_at = None
            self.control.saved_map_match.reset()
            self.adapter.clear_pose()

    # Track localization updates from AMCL.
    def on_amcl(self, message) -> None:
        stamp = message.header.stamp.sec * 10**9 + message.header.stamp.nanosec
        with self.control.lock:
            if self.initial_stamp is None or stamp < self.initial_stamp or message.header.frame_id != "map":
                return
            self.initial_stamp = None
            self.initial_confirmed_at = stamp

    # Compare current laser evidence with the selected saved map.
    def on_map_scan(self, stamp: int, points, transform, *, received_at: float | None = None) -> None:
        with self.control.lock:
            initial = self.initial_confirmed_at
            if (initial is None or stamp <= initial or
                    (self.control.auto_owner is not None and self.control.navigation_started)):
                return
        grid, _, _ = self.adapter.planning_state()
        if grid is None:
            return
        trace = getattr(self.node, "trace", None)
        metrics = {"scan_stamp_ns": stamp, "initial_pose_stamp_ns": initial} if trace is not None else None
        result = score_scan(grid, points, transform, metrics=metrics)
        with self.control.lock:
            if (self.initial_confirmed_at == initial and
                    not (self.control.auto_owner is not None and self.control.navigation_started)):
                self.control.saved_map_match.update(
                    grid, stamp, self.control.clock() if received_at is None else received_at, result)
                if trace is not None:
                    trace.offer("saved_map_match", {**metrics, "result": result,
                                                  "consecutive": self.control.saved_map_match.consecutive})

    # Update readiness while waiting for localization and map agreement.
    def update_localization(self) -> None:
        with self.control.lock:
            if self.pending_pose is not None:
                if self.initial_pose_client.service_is_ready():
                    stamp = self.node.get_clock().now()
                    self.pending_pose.header.stamp = stamp.to_msg()
                    self.initial_pose_client.call_async(self.initial_request_type.Request(pose=self.pending_pose))
                    self.initial_stamp = stamp.nanoseconds
                    self.pending_pose = None
                return
            refining = (self.initial_confirmed_at is not None and self.control.auto_owner is None
                        and self.control.manual_owner is None and self.control.saved_map_match.result != "matched")
            if self.initial_stamp is not None or refining:
                elapsed = self.node.get_clock().now().nanoseconds - (self.initial_stamp or self.initial_confirmed_at)
                if (elapsed < 10_000_000_000 and self.nomotion_client.service_is_ready()
                        and (self.nomotion_pending is None or self.nomotion_pending.done())):
                    self.nomotion_pending = self.nomotion_client.call_async(self.nomotion_type.Request())
                if self.initial_stamp is not None:
                    return
            if self.initial_confirmed_at is None or self.map_load_unconfirmed:
                return
            if not self.navigation_active:
                if self.startup_pending is not None:
                    if not self.startup_pending.done():
                        return
                    result = self.startup_pending.result()
                    self.startup_pending = None
                    self.navigation_active = result is not None and result.success
                if not self.navigation_active and self.lifecycle_client.service_is_ready():
                    request = self.lifecycle_type.Request(command=self.lifecycle_type.Request.STARTUP)
                    self.startup_pending = self.lifecycle_client.call_async(request)
            self.control.needs_initial_pose = not self.navigation_active


# Convert a service reply or failure into an operator response.
def service_result(client, request, *, timeout_s: float = 4.0):
    if not client.service_is_ready():
        raise RuntimeError("Robot service unavailable")
    finished = Event()
    future = client.call_async(request)
    future.add_done_callback(lambda _: finished.set())
    if not finished.wait(timeout_s):
        raise RuntimeError("Robot service did not confirm the request")
    try:
        return future.result()
    except Exception as exc:
        raise RuntimeError("Robot service failed") from exc
