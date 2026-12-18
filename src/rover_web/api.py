# Expose simulation and live robot features through the same HTTP and WebSocket application.
"""FastAPI entry point for the local-only Web simulation."""

from __future__ import annotations

import asyncio
from itertools import count
import json
import logging
import math
import os
from pathlib import Path
import secrets
from threading import Lock
import time
from urllib.parse import urlsplit

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.staticfiles import StaticFiles
from fastapi.responses import FileResponse, JSONResponse, Response, StreamingResponse
from pydantic import BaseModel
from starlette.concurrency import run_in_threadpool

from .ros_adapter import RosStateAdapter
from .simulator import Simulation
from .camera import CameraFrameStore
from .ros_operator import ACTIVE_GOAL

SHORT_NAV_MIN_FORWARD_M = .20
SHORT_NAV_MAX_LATERAL_M = .16
OPERATOR_STATE_PERIOD_S = .25
LOG = logging.getLogger("uvicorn.error")


# Validate a simulator command and its optional arguments.
class Command(BaseModel):
    action: str
    client_id: str | None = None
    control: str | None = None
    x: float | None = None
    y: float | None = None


# Carry a browser identity and a target in map coordinates.
class RobotGoal(BaseModel):
    client_id: str
    x: float
    y: float


# Identify the client requesting cancellation.
class RobotCancel(BaseModel):
    client_id: str


# Describe an exploration action and any trial-specific options.
class RobotExplore(BaseModel):
    client_id: str
    action: str
    route_revision: int | None = None


# Build the HTTP and WebSocket interface for the supplied simulator or ROS runtime.
def create_app(simulation: Simulation | None = None,
               ros_adapter: RosStateAdapter | None = None,
               navigation=None, exploration=None,
               camera_frames: CameraFrameStore | None = None,
               test_controller=None, operator=None, operator_maps=None,
               short_navigation: bool = False, navigation_only: bool = False, slam_mapping=None,
               navigation_limit_m: float = .70,
               forward_test_goal_m: float | None = None, camera_watch=None, trace=None) -> FastAPI:
    if ros_adapter is None:
        simulation = simulation or Simulation()
    lock = Lock()
    sessions: set[str] = set()
    manual_owner: str | None = None
    navigation_owner: str | None = None
    exploration_owner: str | None = None
    operator_connections = count(1)
    corridor = getattr(exploration, "release_policy", None)
    app = FastAPI(title="Rover ROS State" if ros_adapter is not None else "Rover Web Simulation")

    # Tell the idle timer whether motion, exploration or checkpoint matching is still in progress.
    def operation_active() -> bool | None:
        controls = operator.control.operation_in_use() if operator is not None else False
        exploring = exploration.has_running_task() if exploration is not None else False
        if (controls or exploring
                or ros_adapter is not None and ros_adapter.planning_state()[2]["status"] in ACTIVE_GOAL
                or slam_mapping is not None and slam_mapping.snapshot()["status"] == "matching"):
            return True
        # A busy lock defers this sample without resetting the idle timer.
        return None if controls is None or exploring is None else False

    app.state.operation_active = operation_active

    # Revoke autonomous control and cancel any outstanding Nav2 goal during shutdown.
    def end_operation() -> None:
        if operator is not None:
            operator.control.revoke_autonomy()
        if navigation is not None:
            try:
                navigation.cancel()
            except RuntimeError:
                pass

    app.state.end_operation = end_operation

    # Return a snapshot for the simulation page.
    @app.get("/api/state")
    def state() -> dict:
        nonlocal manual_owner
        if ros_adapter is not None:
            raise HTTPException(status_code=404, detail="Simulation is unavailable in robot mode")
        with lock:
            snapshot = simulation.snapshot()
            if simulation.mode != "manual":
                manual_owner = None
            return snapshot

    if ros_adapter is not None:
        if camera_frames is not None:
            # Report whether a recent camera image is available.
            @app.get("/api/robot/camera/status")
            def camera_status() -> dict:
                return camera_frames.status()

            # Serve one recent JPEG for clients that fetch frames individually.
            @app.get("/api/robot/camera/frame.jpg")
            async def camera_frame() -> Response:
                _, jpeg = camera_frames.latest()
                if jpeg is None:
                    raise HTTPException(status_code=503, detail="Camera unavailable")
                return Response(jpeg, media_type="image/jpeg", headers={"Cache-Control": "no-store"})

            # Open a multipart response for continuous camera preview.
            @app.get("/api/robot/camera/stream")
            async def camera_stream():
                if camera_frames.latest()[1] is None:
                    raise HTTPException(status_code=503, detail="Camera unavailable")

                # Yield successive JPEGs while the preview is available.
                async def frames():
                    last_sequence = -1
                    while True:
                        sequence, jpeg = camera_frames.latest()
                        if jpeg is None:
                            break
                        if sequence != last_sequence:
                            yield (b"--frame\r\nContent-Type: image/jpeg\r\n"
                                   + f"Content-Length: {len(jpeg)}\r\n\r\n".encode("ascii")
                                   + jpeg + b"\r\n")
                            last_sequence = sequence
                        await asyncio.sleep(0.05)

                return StreamingResponse(frames(),
                                         media_type="multipart/x-mixed-replace; boundary=frame",
                                         headers={"Cache-Control": "no-store"})

        # Return the robot snapshot including map data for a full refresh.
        @app.get("/api/robot/state")
        def robot_state() -> JSONResponse:
            state = ros_adapter.snapshot()
            if exploration is not None:
                state["exploration"] = exploration.snapshot()
            return JSONResponse(state)

        # Expose laser returns and the available laser odometry.
        @app.get("/api/robot/lidar")
        def robot_lidar() -> dict:
            return ros_adapter.laser_snapshot()

        # Tell the page which features this runtime has enabled.
        @app.get("/api/robot/capabilities")
        def robot_capabilities() -> dict:
            if operator is not None:
                return {"navigation": navigation is not None and corridor is None,
                        "exploration": exploration is not None,
                        "operator": True, "manual": corridor is None and not (short_navigation or navigation_only),
                        "camera": camera_frames is not None,
                        **({"camera_on_demand": True} if camera_watch is not None else {}),
                        "maps": operator_maps is not None, "known_map": operator.known_map,
                        **({"resume_mapping": True} if slam_mapping is not None and corridor is None
                           and not (short_navigation or navigation_only) else {}),
                        "field_test": os.environ.get("ROVER_WEB_FIELD_TEST") == "true",
                        "corridor": corridor is not None,
                        "precheck_only": corridor is not None and exploration.precheck_only,
                        **({"navigation_window": {
                            "min_forward_m": SHORT_NAV_MIN_FORWARD_M,
                            "max_distance_m": navigation_limit_m,
                            "max_lateral_m": SHORT_NAV_MAX_LATERAL_M,
                        }} if short_navigation else {}),
                        **({"forward_test_goal_m": forward_test_goal_m}
                           if forward_test_goal_m is not None else {})}
            if corridor is not None:
                if exploration.precheck_only:
                    return {"navigation": False, "exploration": True, "corridor_precheck_only": True}
                if exploration.live_trial:
                    return {"navigation": False, "exploration": True, "corridor_trial": True}
                return {"navigation": False, "exploration": True, "offline_corridor": True}
            return {"navigation": navigation is not None,
                    "exploration": exploration is not None}

        if navigation is not None and corridor is None:
            # Check session, control ownership and localization before submitting a Nav2 goal.
            @app.post("/api/robot/navigate")
            def robot_navigate(request: RobotGoal) -> dict:
                nonlocal navigation_owner, exploration_owner
                with lock:
                    if request.client_id not in sessions:
                        raise HTTPException(status_code=403, detail="Active browser session required")
                    if exploration is not None and exploration.is_active():
                        raise HTTPException(status_code=409, detail="Exploration is active")
                    previous_goal = ros_adapter.planning_state()[2]["goal_id"]
                    try:
                        if operator is not None:
                            operator.control.check_autonomy(request.client_id)
                            if not navigation.server_ready():
                                raise RuntimeError("Nav2 is unavailable")
                            pose = ros_adapter.robot_pose()
                            if pose is None:
                                raise RuntimeError("Localization is unavailable")
                            if forward_test_goal_m is not None:
                                guard = ros_adapter.snapshot(include_map=False)["guard"]
                                if not guard["available"] or guard["state"] != "HOLD":
                                    raise RuntimeError("Place the obstacle in front and wait for HOLD")
                                nearest = guard.get("nearest_m")
                                if nearest is None or not math.isfinite(nearest) or nearest < .30:
                                    raise RuntimeError("Move the obstacle farther from the rover before starting")
                            if short_navigation:
                                dx, dy = request.x - pose[0], request.y - pose[1]
                                forward = dx * math.cos(pose[2]) + dy * math.sin(pose[2])
                                lateral = -dx * math.sin(pose[2]) + dy * math.cos(pose[2])
                                distance = math.hypot(dx, dy)
                                if not (forward >= SHORT_NAV_MIN_FORWARD_M and abs(lateral) <= SHORT_NAV_MAX_LATERAL_M
                                        and distance <= navigation_limit_m):
                                    logging.getLogger("uvicorn.error").info(
                                        "Short goal rejected: current pose=(%.3f, %.3f, %.3f), "
                                        "target=(%.3f, %.3f), forward=%.3f m, lateral=%.3f m, distance=%.3f m",
                                        *pose, request.x, request.y, forward, lateral, distance)
                                    limit_cm = round(navigation_limit_m * 100)
                                    raise ValueError(f"Select a goal 20–{limit_cm} cm ahead of the current rover "
                                                     "heading, with at most 16 cm sideways offset")
                            # The page selects a position. Use the vehicle's current heading for the final orientation.
                            goal_id = navigation.navigate(request.x, request.y, yaw=pose[2])
                            operator.control.begin_autonomy(request.client_id)
                        else:
                            goal_id = navigation.navigate(request.x, request.y)
                    except (ValueError, RuntimeError) as exc:
                        target = {"x": request.x, "y": request.y} if all(map(math.isfinite, (request.x, request.y))) else None
                        ros_adapter.reject_navigation(str(exc), previous_goal_id=previous_goal, target=target)
                        raise HTTPException(status_code=400 if isinstance(exc, ValueError) else 409,
                                            detail=str(exc)) from exc
                    navigation_owner = request.client_id
                    exploration_owner = None
                    return {"goal_id": goal_id, "status": "requested"}

            # Validate the client before requesting cancellation of its navigation task.
            @app.post("/api/robot/cancel")
            def robot_cancel(request: RobotCancel) -> dict:
                with lock:
                    if request.client_id not in sessions:
                        raise HTTPException(status_code=403, detail="Active browser session required")
                    try:
                        if operator is not None:
                            operator.control.revoke_autonomy()
                        goal_id = navigation.cancel()
                    except RuntimeError as exc:
                        raise HTTPException(status_code=409, detail=str(exc)) from exc
                    return {"goal_id": goal_id, "status": "cancel_requested"}

        if exploration is not None:
            # Dispatch exploration controls to the active exploration bridge.
            @app.post("/api/robot/explore")
            def robot_explore(request: RobotExplore) -> dict:
                nonlocal exploration_owner, navigation_owner
                with lock:
                    if request.client_id not in sessions:
                        raise HTTPException(status_code=403, detail="Active browser session required")
                    previous_goal = ros_adapter.planning_state()[2]["goal_id"]
                    try:
                        if corridor is not None and request.action in (
                                "precheck", "release", "confirm_detour"):
                            if operator is not None and operator.control.snapshot()["mode"] == "emergency_stop":
                                raise RuntimeError("Emergency stop is latched")
                            state = exploration.corridor_control(request.action, request.client_id,
                                                                 request.route_revision)
                            exploration_owner = request.client_id
                        elif request.action == "start":
                            if operator is not None:
                                operator.control.check_autonomy(request.client_id)
                                if not navigation.server_ready():
                                    raise RuntimeError("Nav2 is unavailable")
                            state = exploration.start()
                            if operator is not None:
                                operator.control.begin_autonomy(request.client_id)
                            exploration_owner = request.client_id
                            navigation_owner = None
                        elif request.action == "pause":
                            if operator is not None:
                                operator.control.revoke_autonomy()
                            state = exploration.pause()
                        elif request.action == "stop":
                            if operator is not None:
                                operator.control.revoke_autonomy()
                            state = exploration.stop()
                            exploration_owner = None
                        else:
                            raise ValueError("Unknown exploration action")
                    except ValueError as exc:
                        raise HTTPException(status_code=400, detail=str(exc)) from exc
                    except RuntimeError as exc:
                        if request.action == "start":
                            ros_adapter.reject_navigation(str(exc), previous_goal_id=previous_goal)
                        raise HTTPException(status_code=409, detail=str(exc)) from exc
                    return state

    # Apply an HTTP command to the simulator and return the resulting state.
    @app.post("/api/command")
    def command(request: Command) -> dict:
        nonlocal manual_owner
        if ros_adapter is not None:
            raise HTTPException(status_code=404, detail="Simulation is unavailable in robot mode")
        with lock:
            simulation.snapshot()
            if simulation.mode != "manual":
                manual_owner = None
            if request.action != "estop" and request.client_id not in sessions:
                raise HTTPException(status_code=403, detail="Active browser session required")
            if (request.action == "manual" and manual_owner is not None and
                    manual_owner != request.client_id):
                raise HTTPException(status_code=409, detail="Manual control is owned by another session")
            try:
                snapshot = simulation.apply(request.action, control=request.control,
                                            x=request.x, y=request.y)
            except ValueError as exc:
                raise HTTPException(status_code=400, detail=str(exc)) from exc
            except RuntimeError as exc:
                raise HTTPException(status_code=409, detail=str(exc)) from exc
            if request.action == "manual":
                manual_owner = request.client_id
            elif request.action in ("stop", "estop"):
                manual_owner = None
            return snapshot

    # Give each connected browser a session and manage its lifetime.
    @app.websocket("/api/ws")
    async def state_stream(websocket: WebSocket) -> None:
        nonlocal manual_owner, navigation_owner, exploration_owner
        origin = websocket.headers.get("origin")
        if origin and urlsplit(origin).netloc != websocket.headers.get("host"):
            await websocket.close(code=1008)
            return
        client_id = secrets.token_urlsafe(18)
        await websocket.accept()
        # Add this client to the set of active sessions.
        def register() -> None:
            with lock:
                sessions.add(client_id)

        last_heartbeat = time.monotonic()
        close_code = None
        connection = None
        try:
            await run_in_threadpool(register)
            if operator is not None:
                connection = next(operator_connections)

                # Measure the gap between successive browser heartbeats.
                def remember_heartbeat(received: float) -> None:
                    nonlocal last_heartbeat
                    if trace is not None:
                        trace.offer("web_heartbeat", {"connection": connection,
                                                      "interval_s": received - last_heartbeat,
                                                      "handling_s": time.monotonic() - received})
                    last_heartbeat = received

                await operator_stream(websocket, client_id, connection, remember_heartbeat)
                return
            while True:
                with lock:
                    if ros_adapter is None:
                        snapshot = simulation.snapshot()
                        if simulation.mode != "manual":
                            manual_owner = None
                        manual_available = manual_owner in (None, client_id)
                    else:
                        snapshot = {"source": "ros_adapter"}
                        manual_available = False
                await websocket.send_json({**snapshot, "client_id": client_id,
                                           "manual_available": manual_available})
                try:
                    message = await asyncio.wait_for(websocket.receive_text(),
                                                     timeout=1.0 if ros_adapter is not None else 0.2)
                    if corridor is not None and message == "heartbeat":
                        corridor.heartbeat(client_id)
                        await asyncio.sleep(0.8)
                except asyncio.TimeoutError:
                    pass
        except WebSocketDisconnect as exc:
            close_code = exc.code
        finally:
            if camera_watch is not None:
                camera_watch(client_id, False)
            heartbeat_age = time.monotonic() - last_heartbeat
            evidence = f"websocket_close_code={close_code} heartbeat_age_s={heartbeat_age:.3f}"
            if trace is not None and connection is not None:
                trace.offer("web_socket_closed", {"connection": connection, "close_code": close_code,
                                                   "heartbeat_age_s": heartbeat_age})
            # Release resources and control associated with the departing client.
            def disconnect() -> None:
                nonlocal manual_owner, navigation_owner, exploration_owner
                if operator is not None:
                    operator.control.revoke_manual(client_id)
                    operator.control.revoke_autonomy(client_id)
                with lock:
                    sessions.discard(client_id)
                    if operator is not None:
                        operator.control.revoke_manual(client_id)
                        operator.control.revoke_autonomy(client_id)
                    if manual_owner == client_id:
                        simulation.apply("stop")
                        manual_owner = None
                    operation_ended = close_code == 1012
                    reason = "Navigation stopped because the browser disconnected."
                    if navigation_owner == client_id and navigation is not None:
                        try:
                            if not operation_ended:
                                goal = ros_adapter.planning_state()[2]
                                if goal["status"] in ACTIVE_GOAL:
                                    LOG.warning("Navigation browser disconnected: %s", evidence)
                                ros_adapter.interrupt_navigation(goal["goal_id"], reason, evidence)
                            navigation.cancel()
                        except RuntimeError:
                            pass
                        navigation_owner = None
                    if exploration_owner == client_id and exploration is not None:
                        if corridor is not None:
                            corridor.disarm()
                        if exploration.is_active():
                            if not operation_ended and exploration.snapshot()["status"] in (
                                    "selecting", "goal_in_flight", "cancelling", "returning", "settling", "saving"):
                                LOG.warning("Exploration browser disconnected: %s", evidence)
                                ros_adapter.interrupt_operation(reason, evidence)
                            exploration.pause("operation_ended" if operation_ended else "browser_disconnected")
                        exploration_owner = None

            await run_in_threadpool(disconnect)

    # Run state delivery and control reception concurrently for one operator.
    async def operator_stream(websocket: WebSocket, client_id: str, connection: int, remember_heartbeat) -> None:
        error = None
        capabilities = robot_capabilities()

        # Combine robot, path and control information into a compact WebSocket payload.
        def snapshot(capabilities, current_error) -> str:
            state = ros_adapter.snapshot(include_map=False)
            if exploration is not None:
                state["exploration"] = exploration.snapshot()
            control = operator.control.snapshot(client_id)
            control["manual_available"] = (control["manual_available"] and corridor is None
                                           and not (short_navigation or navigation_only))
            control["navigation_server_ready"] = (navigation is not None and corridor is None
                                                  and bool(navigation.server_ready()))
            control["autonomy_ready"] = control["autonomy_ready"] and control["navigation_server_ready"]
            state.update(operator=control,
                         path=operator.route(), scan=ros_adapter.laser_snapshot(include_odometry=False)["scan"],
                         camera=camera_frames.status() if camera_frames is not None else None,
                         client_id=client_id, error=current_error)
            if slam_mapping is not None:
                state["mapping_resume"] = slam_mapping.snapshot()
            if capabilities is not None:
                state["capabilities"] = capabilities
            return json.dumps(state, separators=(",", ":"), ensure_ascii=False)

        # Receive heartbeats independently so a slow state transmission cannot delay their processing.
        # Prepare snapshots away from the event loop and send them to the browser.
        async def send_states() -> None:
            nonlocal capabilities, error
            while True:
                started = time.monotonic()
                current_error, error = error, None
                payload = await run_in_threadpool(snapshot, capabilities, current_error)
                sending = time.monotonic()
                if trace is not None:
                    trace.offer("web_state_send_started", {"connection": connection, "build_s": sending - started})
                await websocket.send_text(payload)
                if trace is not None:
                    trace.offer("web_state_send_finished", {"connection": connection, "send_s": time.monotonic() - sending})
                capabilities = None
                await asyncio.sleep(OPERATOR_STATE_PERIOD_S)

        # Handle heartbeats, camera demand and manual drive messages as they arrive.
        async def receive_commands() -> None:
            nonlocal error
            while True:
                message = await websocket.receive_text()
                if message in ("heartbeat", "camera:heartbeat"):
                    received = time.monotonic()
                    operator.control.heartbeat(client_id)
                    remember_heartbeat(received)
                    if corridor is not None:
                        corridor.heartbeat(client_id)
                    if camera_watch is not None:
                        camera_watch(client_id, message == "camera:heartbeat")
                    continue
                try:
                    if len(message) > 256:
                        raise ValueError("Invalid manual command")
                    command = json.loads(message)
                    if not isinstance(command, dict) or command.get("type") != "drive" or not isinstance(
                            command.get("control"), str):
                        raise ValueError("Invalid manual command")

                    # Apply a manual control request under the shared session checks.
                    def drive() -> None:
                        with lock:
                            if corridor is not None:
                                raise RuntimeError("Manual control is unavailable during a supervised corridor session")
                            if short_navigation and command["control"] != "stop":
                                raise RuntimeError("Manual control is unavailable during the short navigation test")
                            if navigation_only and command["control"] != "stop":
                                raise RuntimeError("Manual control is unavailable during map navigation")
                            if command["control"] != "stop" and exploration is not None:
                                if exploration.snapshot()["status"] in ("selecting", "goal_in_flight", "cancelling"):
                                    raise RuntimeError("Exploration is active")
                            operator.control.drive(client_id, command["control"])

                    await run_in_threadpool(drive)
                except (ValueError, RuntimeError) as exc:
                    error = str(exc)

        receiver = asyncio.create_task(receive_commands())
        sender = asyncio.create_task(send_states())
        tasks = (receiver, sender)
        try:
            finished, _ = await asyncio.wait(tasks, return_when=asyncio.FIRST_COMPLETED)
            for task in tasks:
                if task in finished:
                    task.result()
        finally:
            for task in tasks:
                task.cancel()
            await asyncio.gather(*tasks, return_exceptions=True)

    web_dir = Path(__file__).resolve().parents[2] / "web"
    operator_dir = web_dir / "operator-dist"
    if operator is not None:
        from .operator_api import register_operator_routes
        register_operator_routes(app, operator, operator_maps, ros_adapter, exploration, lock, sessions,
                                 slam_mapping=slam_mapping if corridor is None and not (
                                     short_navigation or navigation_only) else None,
                                 save_graph=slam_mapping.save_graph if slam_mapping is not None else None)
    if operator_dir.is_dir():
        app.mount("/operator-assets", StaticFiles(directory=operator_dir), name="operator-assets")

        # Serve the built Vue interface for the operator.
        @app.get("/operator")
        def operator_page() -> FileResponse:
            return FileResponse(operator_dir / "index.html", headers={"Cache-Control": "no-cache"})

    if test_controller is not None:
        from .test_api import register_test_routes
        register_test_routes(app, test_controller)
    if ros_adapter is not None:
        # Choose the landing page for the configured runtime.
        @app.get("/")
        def root_page() -> FileResponse:
            if operator is not None:
                if not (operator_dir / "index.html").is_file():
                    raise HTTPException(status_code=503, detail="Build the operator Web application first")
                return FileResponse(operator_dir / "index.html", headers={"Cache-Control": "no-cache"})
            page = "test.html" if test_controller is not None else "robot.html"
            return FileResponse(web_dir / page)

        # Serve the robot monitoring interface.
        @app.get("/robot")
        def robot_page() -> FileResponse:
            return FileResponse(web_dir / "robot.html")

    app.mount("/", StaticFiles(directory=web_dir, html=True), name="web")
    return app


# Start the standalone simulation server. The board service enters through rover_base instead.
def main() -> None:
    import uvicorn

    uvicorn.run(create_app(), host=os.environ.get("ROVER_WEB_HOST", "127.0.0.1"),
                port=8766, access_log=False)
