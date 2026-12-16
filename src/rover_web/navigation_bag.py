# Preserve ROS data from before a failure and continue collecting briefly afterward.
"""Keep a short, bounded ROS message history and save it on navigation failure."""

from collections import deque
import json
import logging
from threading import Condition, Thread
import time


PRE_NS = 5_000_000_000
POST_NS = 3_000_000_000
MAX_BYTES = 8 * 1024 * 1024
MAX_SAMPLES = 4000
MAX_PENDING = 4
LOG = logging.getLogger("uvicorn.error")


# Save a bounded time window of ROS messages around a navigation failure.
class NavigationBagRecorder:
    # Subscribe to diagnostic topics and prepare a rolling buffer and writer.
    def __init__(self, node, directory) -> None:
        from geometry_msgs.msg import PoseWithCovarianceStamped, Twist, TwistStamped
        from nav_msgs.msg import OccupancyGrid, Odometry, Path
        from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
        from rosbag2_py import TopicMetadata
        from sensor_msgs.msg import Imu, LaserScan
        from std_msgs.msg import String, UInt64
        from tf2_msgs.msg import TFMessage

        from rover_control.ros_node import MOTION_PERMIT_TOPIC

        self.directory = directory
        self.started_ns = time.monotonic_ns()
        self.condition = Condition()
        self.buffer = deque()
        self.buffer_bytes = 0
        self.last_eviction_ns = 0
        self.map_data = None
        self.static_tf = deque(maxlen=32)
        self.pending = deque()
        self.closed = False
        self.topics = {}
        latched = QoSProfile(depth=20, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for topic, message_type, qos in (
            ("/scan", LaserScan, qos_profile_sensor_data),
            ("/imu/data", Imu, qos_profile_sensor_data),
            ("/odom_rf2o_raw", Odometry, qos_profile_sensor_data),
            ("/odom_rf2o", Odometry, qos_profile_sensor_data),
            ("/odometry/filtered", Odometry, qos_profile_sensor_data),
            ("/tf", TFMessage, qos_profile_sensor_data),
            ("/tf_static", TFMessage, latched),
            ("/map", OccupancyGrid, latched),
            ("/plan", Path, 5),
            ("/pose", PoseWithCovarianceStamped, qos_profile_sensor_data),
            ("/amcl_pose", PoseWithCovarianceStamped, latched),
            ("/cmd_vel_operator_nav_stamped", TwistStamped, 1),
            ("/cmd_vel_operator", Twist, 10),
            ("/forward_stop_guard/status", String, 5),
            (MOTION_PERMIT_TOPIC, UInt64, qos_profile_sensor_data),
            ("/motor/safety_fault", String, latched),
        ):
            package = message_type.__module__.split(".")[0]
            profiles = ""
            if qos is latched:
                profiles = ("- history: 1\n  depth: 32\n  reliability: 1\n  durability: 1\n"
                            + "".join(f"  {key}: {{sec: 0, nsec: 0}}\n"
                                      for key in ("deadline", "lifespan", "liveliness_lease_duration"))
                            + "  liveliness: 1\n  avoid_ros_namespace_conventions: false\n")
            self.topics[topic] = TopicMetadata(name=topic, type=f"{package}/msg/{message_type.__name__}",
                                               serialization_format="cdr", offered_qos_profiles=profiles)
            node.create_subscription(message_type, topic,
                                     lambda data, *, name=topic: self.offer(name, data), qos, raw=True)
        self.thread = Thread(target=self._run, name="rover-navigation-bag", daemon=True)
        self.thread.start()

    # Add a sample to recent history and any open failure windows.
    def offer(self, topic, data) -> None:
        with self.condition:
            now = time.monotonic_ns()
            if topic == "/map":
                self.map_data = data if len(data) <= MAX_BYTES // 2 else None
                return
            if topic == "/tf_static":
                if len(data) <= 16 * 1024 and data not in self.static_tf:
                    self.static_tf.append(data)
                return
            sample = (now, time.time_ns(), topic, data)
            self.buffer.append(sample)
            self.buffer_bytes += len(data)
            while self.buffer and (self.buffer[0][0] < now - PRE_NS or self.buffer_bytes > MAX_BYTES
                                   or len(self.buffer) > MAX_SAMPLES):
                evicted = self.buffer.popleft()
                self.buffer_bytes -= len(evicted[3])
                if evicted[0] >= now - PRE_NS:
                    self.last_eviction_ns = evicted[0]
            for event in self.pending:
                if now <= event["deadline"]:
                    if (event["bytes"] + len(data) <= MAX_BYTES and len(event["samples"]) < MAX_SAMPLES):
                        event["samples"].append(sample)
                        event["bytes"] += len(data)
                    else:
                        event["truncated"] = True

    # Copy the available pre-failure history and schedule the remaining window.
    def trigger(self, failure) -> None:
        with self.condition:
            if self.closed or len(self.pending) >= MAX_PENDING:
                failure["recording"] = "error"
                return
            now = time.monotonic_ns()
            samples = [sample for sample in self.buffer if sample[0] >= now - PRE_NS]
            failure.update(recording="pending", bag=f"navigation-failure-{failure['time_ns']}")
            self.pending.append({"failure": failure, "deadline": now + POST_NS,
                                 "samples": samples, "bytes": sum(len(sample[3]) for sample in samples),
                                 "map": self.map_data, "static_tf": tuple(self.static_tf),
                                 "truncated": max(self.started_ns, self.last_eviction_ns) > now - PRE_NS})
            self.condition.notify()

    # Stop collection and allow the writer to finish pending events.
    def close(self) -> None:
        with self.condition:
            self.closed = True
            self.closed_at = time.monotonic_ns()
            self.condition.notify()
        self.thread.join(timeout=5.0)
        if self.thread.is_alive():
            LOG.warning("Navigation bag writer was still draining at session close")

    # Wait for recording deadlines and handle incomplete windows on shutdown.
    def _run(self) -> None:
        while True:
            with self.condition:
                if not self.pending:
                    if self.closed:
                        return
                    self.condition.wait()
                    continue
                remaining = (self.pending[0]["deadline"] - time.monotonic_ns()) / 1e9
                if remaining > 0 and not self.closed:
                    self.condition.wait(remaining)
                    continue
                event = self.pending.popleft()
                partial = (event["truncated"] or not event["samples"]
                           or (self.closed and event["deadline"] > self.closed_at))
            failure = event["failure"]
            try:
                self._write(event, partial)
            except Exception:
                LOG.exception("Could not save navigation failure bag %s", failure["bag"])
                failure["recording"] = "error"
            else:
                failure["recording"] = "partial" if partial else "saved"

    # Write map context, timed samples and the failure summary to a dedicated directory.
    def _write(self, event, partial) -> None:
        from rosbag2_py import ConverterOptions, SequentialWriter, StorageOptions

        failure = event["failure"].copy()
        directory = self.directory / failure["bag"]
        samples = event["samples"]
        first_ns = samples[0][1] if samples else failure["time_ns"]
        context = [(0, first_ns, "/tf_static", data) for data in event["static_tf"]]
        if event["map"] is not None:
            context.append((0, first_ns, "/map", event["map"]))
        writer = SequentialWriter()
        writer.open(StorageOptions(uri=str(directory), storage_id="sqlite3"), ConverterOptions("", ""))
        try:
            for topic in dict.fromkeys(sample[2] for sample in context + samples):
                writer.create_topic(self.topics[topic])
            for _, stamp_ns, topic, data in context + samples:
                writer.write(topic, data, stamp_ns)
        finally:
            writer.close()
        failure["recording"] = "partial" if partial else "saved"
        failure["requested_window_s"] = {"before": PRE_NS / 1e9, "after": POST_NS / 1e9}
        failure["first_sample_ns"] = samples[0][1] if samples else None
        failure["last_sample_ns"] = samples[-1][1] if samples else None
        (directory / "failure.json").write_text(json.dumps(failure, indent=2) + "\n", encoding="utf-8")
