# Keep the browser service available between short-lived ROS operation stacks.
"""One Web server, one motor bridge, and an on-demand ROS operation stack."""

import argparse
import asyncio
from contextlib import ExitStack
from dataclasses import dataclass, field
from ipaddress import ip_address, ip_network
import logging
import math
import os
from pathlib import Path
import secrets
import signal
from subprocess import Popen, TimeoutExpired
from tempfile import mkdtemp
from threading import Condition, Event, Lock, RLock, Thread
import time
from urllib.parse import parse_qs

from starlette.requests import Request
from starlette.responses import JSONResponse, RedirectResponse
from starlette.websockets import WebSocketDisconnect

from rover_control.ros_node import MOTION_PERMIT_S, MOTION_PERMIT_TOPIC

from .camera import CameraPreview
from .operator_maps import OperatorMaps
from .ros_state_node import ros_runtime


PROJECT = Path(__file__).resolve().parents[2]
SESSION_PATH = "/api/operator/session"
STARTUP_S = 45
IDLE_TIMEOUT_S = 300
PERMIT_PERIOD_S = 0.05
LOG = logging.getLogger("uvicorn.error")


# Stop a managed process and bound the wait for its exit.
def stop_process(process: Popen, timeout: float) -> None:
    # ROS launch gets the first signal so its normal shutdown handlers can run.
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        try:
            process.wait(timeout=timeout)
        except TimeoutExpired:
            pass
    try:
        os.killpg(process.pid, signal.SIGKILL)
    except ProcessLookupError:
        pass
    process.wait()


# Keep in-flight Web requests associated with the runtime that accepted them.
class RuntimeRoutes:
    # Prepare request tracking and a retirement signal for this route set.
    def __init__(self, app):
        self.app = app
        self.retired = Event()
        self.drained = Condition()
        self.users = 0
        self.pending_commands = 0

    # Check ongoing work without blocking a busy runtime.
    def has_work(self) -> bool | None:
        with self.drained:
            if self.pending_commands:
                return True
        return self.app.state.operation_active()

    # Dispatch a request while accounting for runtime changes.
    async def serve(self, scope, receive, send):
        socket = scope["type"] == "websocket"
        close_for_retirement = False
        socket_closed = False

        # Stop reading from a connection after its runtime retires.
        async def receive_current():
            nonlocal close_for_retirement, socket_closed
            message = await receive()
            if message["type"] == "websocket.disconnect":
                socket_closed = True
            elif socket and self.retired.is_set():
                close_for_retirement = True
                return {"type": "websocket.disconnect", "code": 1012}
            return message

        # Guard outgoing responses against a switch to another runtime.
        async def send_current(message):
            nonlocal close_for_retirement, socket_closed
            if socket and self.retired.is_set():
                close_for_retirement = True
                raise WebSocketDisconnect(code=1012)
            if message["type"] == "websocket.close":
                socket_closed = True
            await send(message)

        try:
            await self.app(scope, receive_current, send_current)
        finally:
            # The app has finished cleanup. A slow close handshake no longer needs ROS.
            with self.drained:
                self.users -= 1
                if scope.get("method") == "POST":
                    self.pending_commands -= 1
                self.drained.notify_all()
            if close_for_retirement and not socket_closed:
                await send({"type": "websocket.close", "code": 1012})

    # Drain outstanding requests before destroying their resources.
    def wait_for_requests(self) -> None:
        with self.drained:
            self.drained.wait_for(lambda: self.users == 0)


# Group the map choice, worker, permit and log directory for one operation.
@dataclass
class Operation:
    directory: Path
    map_yaml: Path | None
    end: Event = field(default_factory=Event)
    reason: str = "ended_from_phone"
    worker: Thread | None = None
    started: float = field(default_factory=time.monotonic)
    idle_since: float | None = None
    permit_deadline: int | None = None

    # Calculate the visible countdown until an idle operation closes.
    def idle_remaining(self, now: float) -> int | None:
        if self.idle_since is None:
            return None
        return max(0, math.ceil(self.idle_since + IDLE_TIMEOUT_S - now))


# Keep standby services alive while starting and stopping per-session ROS work.
class RoverBase:
    # Attach shared resources and initialize the standby routing state.
    def __init__(self, *, standby, maps, run_dir, authority, ethernet_clear,
                 publish_permit, motor_alive, hardware, runtime=ros_runtime,
                 launch_stack=None, subnet=None, camera_preview=None):
        self.standby = RuntimeRoutes(standby)
        self.routes = self.standby
        self.maps = maps
        self.run_dir = run_dir
        self.authority = authority
        self.subnet = subnet
        self.ethernet_clear = ethernet_clear
        self.publish_permit = publish_permit
        self.motor_alive = motor_alive
        self.hardware = hardware
        self.camera_preview = camera_preview
        self.runtime = runtime
        self.launch_stack = launch_stack or self._launch_stack
        self.lock = RLock()
        self.permit_lock = Condition()
        self.permit_publish_lock = Lock()
        self.operation: Operation | None = None
        self.state = "standby"
        self.last_reason: str | None = None
        self.nonce = secrets.token_urlsafe(24)
        self.closing = False

    # Select mapping or localization and start the corresponding ROS launch process.
    def _launch_stack(self, operation, log):
        # A missing map file selects online SLAM. The supervisor already owns the Web server and motor bridge.
        mapping = operation.map_yaml is None
        command = [
            "ros2", "launch", str(PROJECT / "launch" / "rover_navigation.launch.py"),
            "laser_x:=0.027", "laser_y:=0", "laser_z:=0.080", "laser_yaw:=3.141592653589793",
            "robot_radius:=0.19", "web_mode:=operator", "nav2_profile:=formal",
            "start_web:=false", "start_motor_bridge:=false", "start_forward_stop_guard:=true",
            "stamped_operator_guard:=true",
            f"start_camera:={str(self.camera_preview is None).lower()}",
            f"start_mapping:={str(mapping).lower()}",
        ]
        if not mapping:
            command.append(f"map_yaml:={operation.map_yaml}")
        return Popen(command, stdout=log, stderr=log, start_new_session=True)

    # Retire active routes and withdraw motion permission before cleanup.
    def _stop(self, reason: str) -> None:
        if self.operation is not None and not self.operation.end.is_set():
            self.operation.reason = reason
            self.last_reason = reason
            self.operation.end.set()
            if self.routes is not self.standby:
                self.routes.retired.set()
                self.standby = RuntimeRoutes(self.standby.app)
                self.routes = self.standby
            self.state = "stopping"
            with self.permit_lock:
                self.permit_lock.notify_all()
            with self.permit_publish_lock:
                # Revoke motion immediately while the ROS processes finish shutting down.
                self.publish_permit(0)

    # Issue a deadline only after checking Ethernet, process and thread health.
    def _check_permit(self, operation: Operation, process: Popen, alive) -> None:
        due = time.monotonic()
        try:
            while not operation.end.is_set():
                start = time.monotonic()
                clear = self.ethernet_clear()
                wired_at = time.monotonic()
                running = clear and process.poll() is None
                stack_at = time.monotonic()
                motor = running and self.motor_alive()
                motor_at = time.monotonic()
                threads = motor and alive()
                checked = time.monotonic()
                if not threads:
                    return
                # Only a new check can advance the deadline. Never queue old authorizations.
                if checked - start < MOTION_PERMIT_S:
                    with self.permit_lock:
                        if operation.end.is_set():
                            return
                        operation.permit_deadline = int((checked + MOTION_PERMIT_S) * 1e9)
                        self.permit_lock.notify()
                if checked - due >= MOTION_PERMIT_S * .5:
                    LOG.warning("Slow permit check: wake=%.3fs ethernet=%.3fs stack=%.3fs "
                                "motor=%.3fs threads=%.3fs",
                                start - due, wired_at - start, stack_at - wired_at,
                                motor_at - stack_at, checked - motor_at)
                due = start + PERMIT_PERIOD_S
                operation.end.wait(max(0, due - time.monotonic()))
        finally:
            with self.permit_lock:
                operation.permit_deadline = 0
                self.permit_lock.notify()

    # Publish the latest deadline without extending it for time spent waiting.
    def _renew_permit(self, operation: Operation) -> None:
        previous = None
        while True:
            with self.permit_lock:
                self.permit_lock.wait_for(lambda: operation.end.is_set() or operation.permit_deadline is not None)
                if operation.end.is_set():
                    return
                deadline = operation.permit_deadline
                operation.permit_deadline = None
            # Serialize revocation with DDS writes without blocking the next safety check.
            with self.permit_publish_lock:
                if operation.end.is_set():
                    return
                now = time.monotonic_ns()
                if deadline == 0:
                    self.publish_permit(0)
                    return
                if deadline <= now:
                    LOG.warning("Discarded expired operation permit")
                    continue
                self.publish_permit(deadline)
                sent = time.monotonic_ns()
            if sent - now >= MOTION_PERMIT_S * .5e9:
                LOG.warning("Slow permit publish: duration=%.3fs", (sent - now) / 1e9)
            if previous is not None and now - previous >= MOTION_PERMIT_S * .75e9:
                LOG.warning("Operation permit publication gap %.3fs (handoff=%.3fs, publish=%.3fs)",
                            (now - previous) / 1e9, MOTION_PERMIT_S - (deadline - now) / 1e9,
                            (sent - now) / 1e9)
            previous = now

    # Start ROS, expose ready routes, supervise activity and record the exit reason.
    def _serve_operation(self, operation: Operation) -> None:
        started = operation.started
        process = None
        routes = None
        permit_worker = check_worker = None
        reason = "startup_failed"
        failed = True
        try:
            with (operation.directory / "launch.log").open("wb") as log, ExitStack() as stack:
                trace = tuple(operation.directory / name for name in ("manual_trace.jsonl", "navigation_trace.jsonl"))
                process = self.launch_stack(operation, log)
                app, ready, alive = stack.enter_context(self.runtime(
                    navigation_enabled=True, exploration_enabled=operation.map_yaml is None,
                    operation=operation.map_yaml or "mapping",
                    maps_path=self.maps.directory, hardware=self.hardware, trace=trace,
                    camera_preview=self.camera_preview))
                routes = RuntimeRoutes(app)
                try:
                    while True:
                        busy = routes.has_work() if self.routes is routes else None
                        clear = self.ethernet_clear()
                        components_ok = process.poll() is None and self.motor_alive() and alive()
                        with self.lock:
                            now = time.monotonic()
                            if operation.end.is_set():
                                reason, failed = operation.reason, False
                                break
                            if self.closing:
                                reason, failed = "base_shutdown", False
                                break
                            if not clear:
                                reason, failed = "ethernet_reconnected", False
                                break
                            if not components_ok or (permit_worker is not None and not permit_worker.is_alive()):
                                reason = "component_exited"
                                break
                            if self.state == "starting" and ready():
                                self.standby.retired.set()
                                self.routes = routes
                                self.state = "active"
                                operation.idle_since = now
                                # Renewal must remain independent of the application activity checks.
                                permit_worker = Thread(target=self._renew_permit, args=(operation,),
                                                       name="rover-motion-permit")
                                check_worker = Thread(target=self._check_permit, args=(operation, process, alive),
                                                      name="rover-permit-check")
                                permit_worker.start()
                                check_worker.start()
                            if self.state == "active":
                                if busy is True:
                                    operation.idle_since = None
                                elif busy is False:
                                    if operation.idle_since is None:
                                        operation.idle_since = now
                                    elif (now - operation.idle_since >= IDLE_TIMEOUT_S
                                          and routes.has_work() is False):
                                        reason, failed = "idle_timeout", False
                                        self._stop(reason)
                                        break
                            elif now - started >= STARTUP_S:
                                reason = "sensors_not_ready"
                                break
                        operation.end.wait(0.05)
                finally:
                    with self.lock:
                        self._stop(reason)
                    stopping = time.monotonic()
                    stop_pose_updates = getattr(app.state, "stop_pose_updates", None)
                    if stop_pose_updates is not None:
                        stop_pose_updates()
                    if permit_worker is not None:
                        permit_worker.join()
                    if check_worker is not None:
                        check_worker.join()
                    end_operation = getattr(app.state, "end_operation", None)
                    if not failed and end_operation is not None:
                        end_operation()
                    stack_stop = time.monotonic()
                    stop_process(process, timeout=15)
                    process = None
                    draining = time.monotonic()
                    routes.wait_for_requests()
                    closing = time.monotonic()
            LOG.info("Operation %s shutdown: control=%.3fs stack=%.3fs requests=%.3fs cleanup=%.3fs",
                     operation.directory.name, stack_stop - stopping, draining - stack_stop,
                     closing - draining, time.monotonic() - closing)
        except Exception:
            LOG.exception("Operation failed")
            failed = True
        finally:
            with self.lock:
                self._stop(reason)
            try:
                if process is not None:
                    stop_process(process, timeout=15)
                (operation.directory / "result.txt").write_text(
                    f"reason={reason}\nstatus={'failed' if failed else 'complete'}\n")
            finally:
                with self.lock:
                    self.state = "failed" if failed else "standby"
                    self.operation = None

    # End the operation and wait for its background worker.
    def close(self) -> None:
        self.begin_shutdown()
        with self.lock:
            worker = self.operation.worker if self.operation else None
        if worker is not None:
            worker.join()

    # Prevent new sessions while server shutdown proceeds.
    def begin_shutdown(self) -> None:
        with self.lock:
            self.closing = True
            self._stop("base_shutdown")

    # Read session status or process a validated start or stop request.
    def session(self, parameters=None):
        if parameters is None:
            maps = self.maps.list()
        with self.lock:
            if parameters is None:
                run = self.operation
                remaining = run.idle_remaining(time.monotonic()) if self.state == "active" and run else None
                return JSONResponse({"state": self.state, "wired": not self.ethernet_clear(),
                                     "maps": maps, "nonce": self.nonce,
                                     "idle_remaining_s": remaining, "reason": self.last_reason,
                                     "map_mode": ("known" if run.map_yaml else "live") if run else None,
                                     "idle_timeout_s": IDLE_TIMEOUT_S})
            if not secrets.compare_digest(parameters.get("nonce", [""])[0].encode(),
                                          self.nonce.encode()):
                return JSONResponse({"detail": "Refresh the operation session"}, status_code=403)
            action = parameters.get("action")
            if action == ["start"]:
                if (self.closing or self.operation is not None or parameters.get("ready") != ["yes"]
                        or not self.ethernet_clear() or not self.motor_alive()):
                    return JSONResponse({"detail": "Park the rover and unplug Ethernet before starting"},
                                        status_code=409)
                name = parameters.get("map", [""])[0]
                if name and name not in self.maps.list():
                    return JSONResponse({"detail": "Saved map not found"}, status_code=404)
                directory = Path(mkdtemp(prefix="operation.", dir=self.run_dir))
                operation = Operation(directory, self.maps.path(name) / "map.yaml" if name else None)
                operation.worker = Thread(target=self._serve_operation, args=(operation,))
                self.operation, self.state = operation, "starting"
                self.last_reason = None
                operation.worker.start()
            elif action == ["end"]:
                self._stop("ended_from_phone")
            else:
                return JSONResponse({"detail": "Unknown session action"}, status_code=400)
            self.nonce = secrets.token_urlsafe(24)
            return JSONResponse({"state": self.state})

    # Route incoming HTTP and WebSocket traffic to standby or active services.
    async def __call__(self, scope, receive, send):
        if scope["type"] == "lifespan":
            await self.standby.app(scope, receive, send)
            return
        headers = dict(scope["headers"])
        host = self.authority.encode()
        origin = headers.get(b"origin")
        trusted = (headers.get(b"host") == host and (self.subnet is None or
                   scope.get("client") and ip_address(scope["client"][0]) in self.subnet))
        if scope["type"] == "websocket":
            if not trusted or origin != b"http://" + host:
                await send({"type": "websocket.close", "code": 1008})
                return
        elif not trusted:
            await JSONResponse({"detail": "Invalid host or client"}, status_code=403)(scope, receive, send)
            return

        path = scope["path"]
        post = scope.get("method") == "POST"
        response = None
        if post:
            size = headers.get(b"content-length", b"")
            limit = 512 if path == SESSION_PATH else 4096
            if origin != b"http://" + host:
                response = JSONResponse({"detail": "Invalid origin"}, status_code=403)
            elif not size.isdigit() or len(size) > 4 or not 0 < int(size) <= limit:
                response = JSONResponse({"detail": "Invalid request body"}, status_code=400)
            else:
                # Measure request timing while forwarding incoming events.
                async def timed_receive():
                    return await asyncio.wait_for(receive_original(), timeout=3.0)

                receive_original = receive
                receive = timed_receive
        if response is None and path == SESSION_PATH and scope["type"] == "http":
            if post:
                try:
                    data = await Request(scope, receive).body()
                    response = self.session(parse_qs(data.decode("ascii", errors="replace")))
                except TimeoutError:
                    response = JSONResponse({"detail": "Request body timed out"}, status_code=408)
            else:
                response = self.session()
        if response is None and path == "/field-test" and scope["type"] == "http" and not post:
            response = RedirectResponse("/", status_code=303)
        if response is None:
            with self.lock:
                if post and not (
                        path == "/api/operator/estop" and self.state != "standby"
                        or self.state == "active" and self.ethernet_clear()
                        or self.state in ("standby", "failed") and path.startswith("/api/operator/maps/")
                        and path.endswith("/delete")):
                    response = JSONResponse({"detail": "Start an operation session first"}, status_code=403)
                else:
                    # The shared camera stream can outlive an operation and its ROS nodes.
                    shared_stream = (self.camera_preview is not None and scope.get("method") == "GET"
                                     and path == "/api/robot/camera/stream")
                    routes = self.routes if path.startswith("/api/") and not shared_stream else self.standby
                    with routes.drained:
                        routes.users += 1
                        if post:
                            routes.pending_commands += 1
        if response is not None:
            await response(scope, receive, send)
        else:
            await routes.serve(scope, receive, send)


# Start the shared Web server and supervise the motor bridge.
def main() -> None:
    parser = argparse.ArgumentParser(description="Resident rover operator service")
    parser.add_argument("--motor-config", type=Path, required=True)
    parser.add_argument("--maps", type=Path, required=True)
    parser.add_argument("--runs", type=Path, required=True)
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--port", type=int, default=8767)
    parser.add_argument("--subnet", default="192.168.4.0/24", type=ip_network)
    args = parser.parse_args()
    args.runs.mkdir(parents=True, exist_ok=True)

    import rclpy
    from ament_index_python.packages import get_package_prefix
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import UInt64
    import uvicorn

    from rover_control.control import DriveConfig
    from rover_control.motor_safety import stop_motor

    configuration = DriveConfig.load(args.motor_config)
    carrier = None

    # Check the wired connection interlock before allowing operation.
    def ethernet_clear():
        nonlocal carrier
        try:
            # Offset zero refreshes sysfs without reopening the file every cycle.
            current = carrier
            if current is None:
                current = carrier = open("/sys/class/net/eth0/carrier", "rb", buffering=0)
            return os.pread(current.fileno(), 8, 0).strip() == b"0"
        except OSError:
            carrier = None
            return False

    os.environ.setdefault("FASTRTPS_DEFAULT_PROFILES_FILE", str(PROJECT / "config/rover_fastdds.xml"))
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Node("rover_operation_supervisor")
    publisher = node.create_publisher(UInt64, MOTION_PERMIT_TOPIC, 1)
    motor = None
    intentional_exit = Event()
    camera_node = Path(get_package_prefix("usb_cam")) / "lib/usb_cam/usb_cam_node_exe"
    camera_preview = CameraPreview(
        lambda: Popen(["nice", "-n", "5", str(camera_node), "--ros-args",
                       "-r", "__node:=usb_cam", "-r", "__ns:=/camera",
                       "--params-file", str(PROJECT / "config/usb_cam_node.yaml"),
                       "-p", "camera_info_url:=" + (PROJECT / "config/rover_usb_camera.yaml").as_uri()],
                      start_new_session=True),
        lambda process: stop_process(process, timeout=5),
    )
    try:
        with ros_runtime(operation="standby", maps_path=args.maps,
                         hardware=configuration.hardware_enabled,
                         camera_preview=camera_preview) as (standby, _, _):
            motor = Popen([
                "rover-motor-bridge", "--config", str(args.motor_config), "--require-navigation-sensors",
                "--cmd-topic", "/cmd_vel_operator", "--session-permit",
            ], start_new_session=True)
            base = RoverBase(
                standby=standby, run_dir=args.runs, maps=OperatorMaps(args.maps),
                authority=f"{args.host}:{args.port}", ethernet_clear=ethernet_clear,
                publish_permit=lambda deadline: publisher.publish(UInt64(data=deadline)),
                motor_alive=lambda: motor.poll() is None, hardware=configuration.hardware_enabled,
                subnet=args.subnet, camera_preview=camera_preview,
            )

            # Coordinate server exit with operation shutdown.
            class BaseServer(uvicorn.Server):
                # Begin operation shutdown as soon as the server receives an exit signal.
                def handle_exit(self, sig, frame):
                    base.begin_shutdown()
                    super().handle_exit(sig, frame)

            server = BaseServer(uvicorn.Config(
                base, host=args.host, port=args.port, access_log=False, proxy_headers=False,
                timeout_graceful_shutdown=5))

            # Detect an unexpected motor process exit while the Web server runs.
            def watch_motor():
                motor.wait()
                if not intentional_exit.is_set():
                    try:
                        with base.lock:
                            base.closing = True
                            base._stop("motor_bridge_exited")
                        stop_motor(args.motor_config)
                    except Exception:
                        LOG.exception("Hardware stop after motor bridge exit failed")
                    finally:
                        server.should_exit = True

            watcher = Thread(target=watch_motor)
            watcher.start()
            try:
                server.run()
            finally:
                intentional_exit.set()
                base.close()
                stop_process(motor, timeout=5)
                watcher.join()
    finally:
        if carrier is not None:
            carrier.close()
        camera_preview.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
