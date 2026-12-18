# Correlate motor requests, sensor updates and browser timing within one operation.
"""Record session timing without putting trace file writes on the ROS executor."""

import base64
import json
import logging
from queue import Empty, Full, Queue
from threading import Event, Thread
import time
import zlib


LOG = logging.getLogger("uvicorn.error")


# Separate timing-sensitive ROS observations from disk output.
class OperationTrace:
    # Prepare the event queue and the two trace destinations.
    def __init__(self, paths) -> None:
        self.paths = paths
        self.start = time.monotonic_ns()
        self.pending = Queue(maxsize=256)
        self.done = Event()
        self.dropped = 0
        self.costmap_client = None
        self.costmap_request = None
        self.thread = Thread(target=self.write, name="rover-operation-trace", daemon=True)

    # Enqueue an observation with its timing information for the writer.
    def offer(self, source, msg) -> None:
        try:
            self.pending.put_nowait((time.monotonic_ns(), time.time_ns(), source, msg))
        except Full:
            self.dropped += 1

    # Signal the writer to drain the queue and finish.
    def close(self) -> None:
        self.done.set()
        self.thread.join(timeout=1.0)
        if self.thread.is_alive():
            LOG.warning("Operation trace writer was still draining at session close")

    # Request a costmap snapshot for a diagnostic event.
    def capture_costmap(self, reason) -> None:
        from nav2_msgs.srv import GetCostmap

        if (self.costmap_client is None or not self.costmap_client.service_is_ready()
                or self.costmap_request is not None and not self.costmap_request.done()):
            return

        # Handle the asynchronous costmap reply without blocking callbacks.
        def received(future):
            try:
                self.offer("failed_goal_costmap", (reason, future.result().map))
            except Exception:
                LOG.warning("Failed to retrieve the global costmap after a planning failure")

        self.costmap_request = self.costmap_client.call_async(GetCostmap.Request())
        self.costmap_request.add_done_callback(received)

    # Separate motion samples from navigation diagnostics and write JSON lines.
    def write(self) -> None:
        motion_path, navigation_path = self.paths
        try:
            with motion_path.open("w", buffering=1) as motion, navigation_path.open("w", buffering=1) as navigation:
                while not self.done.is_set() or not self.pending.empty():
                    try:
                        now, received_ns, source, msg = self.pending.get(timeout=0.1)
                    except Empty:
                        continue
                    row = {"monotonic_ns": now, "source": source}
                    if source in ("odometry", "scan", "rf2o", "guarded_nav"):
                        stamp = msg.header.stamp
                        row.update(stamp_ns=stamp.sec * 1_000_000_000 + stamp.nanosec,
                                   received_ns=received_ns)
                    if source in ("command", "odometry"):
                        twist = msg if source == "command" else msg.twist.twist
                        row.update(elapsed_s=round((now - self.start) / 1e9, 4),
                                   vx=twist.linear.x, vy=twist.linear.y, yaw_rate=twist.angular.z)
                        if source == "odometry":
                            row.update(x=msg.pose.pose.position.x, y=msg.pose.pose.position.y)
                        motion.write(json.dumps(row) + "\n")
                        continue
                    row["data"] = {}
                    if source in ("web_heartbeat", "web_state_send_started", "web_state_send_finished",
                                  "web_socket_closed", "pose_lookup", "saved_map_match"):
                        row.update(received_ns=received_ns, data=msg)
                    elif source == "guard":
                        try:
                            row["data"] = json.loads(msg.data)
                        except ValueError:
                            continue
                    elif source == "motor_safety":
                        row["data"] = {"fault": msg.data}
                    elif source == "guarded_nav":
                        row["data"] = {"vx": msg.twist.linear.x, "vy": msg.twist.linear.y,
                                       "yaw_rate": msg.twist.angular.z}
                    elif source == "plan":
                        row["data"] = {"frame": msg.header.frame_id,
                                       "points": [(pose.pose.position.x, pose.pose.position.y) for pose in msg.poses]}
                    elif source == "scan":
                        row["data"] = {"scan_time_s": msg.scan_time}
                    elif source == "failed_goal_costmap":
                        reason, costmap = msg
                        meta = costmap.metadata
                        origin = meta.origin
                        row["data"] = {"reason": reason, "frame": costmap.header.frame_id,
                                       "width": meta.size_x, "height": meta.size_y, "resolution": meta.resolution,
                                       "origin": [origin.position.x, origin.position.y,
                                                  origin.orientation.z, origin.orientation.w],
                                       "costs_zlib_base64": base64.b64encode(
                                           zlib.compress(bytes(costmap.data), level=1)).decode("ascii")}
                    navigation.write(json.dumps(row) + "\n")
                if self.dropped:
                    navigation.write(json.dumps({"monotonic_ns": time.monotonic_ns(), "source": "trace_overflow",
                                                 "data": {"dropped_rows": self.dropped}}) + "\n")
                    LOG.warning("Operation trace queue dropped %d rows", self.dropped)
        except OSError:
            LOG.exception("Operation trace storage unavailable")


# Subscribe to the selected topics and return the trace recorder.
def record_operation(node, paths, *, control_node=None) -> OperationTrace:
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Path
    from nav2_msgs.srv import GetCostmap
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from std_msgs.msg import String

    trace = OperationTrace(paths)
    trace.costmap_client = node.create_client(GetCostmap, "/global_costmap/get_costmap")
    motion_node = node if control_node is None else control_node
    motion_node.create_subscription(Twist, "/cmd_vel_operator", lambda msg: trace.offer("command", msg), 10)
    motion_node.create_subscription(String, "/motor/safety_fault", lambda msg: trace.offer("motor_safety", msg),
                                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(Path, "/plan", lambda msg: trace.offer("plan", msg), 10)
    trace.thread.start()
    return trace
