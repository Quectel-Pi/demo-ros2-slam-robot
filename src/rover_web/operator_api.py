# Connect operator HTTP requests to session, localization and map library operations.
"""Operator sessions, emergency stop and saved map endpoints."""

from fastapi import HTTPException
from pydantic import BaseModel

from .ros_operator import ACTIVE_GOAL


# Identify the operator session making a request.
class SessionAction(BaseModel):
    client_id: str


# Carry a map name and the requesting session.
class MapAction(SessionAction):
    name: str | None = None


# Describe the rover's starting position and heading in map coordinates.
class InitialPose(SessionAction):
    x: float
    y: float
    yaw: float


# Attach operator controls and the available map operations to the Web app.
def register_operator_routes(app, operator, maps, adapter, exploration, lock, sessions, *,
                             slam_mapping=None, save_graph=None) -> None:
    # Reject requests from clients without a live browser session.
    def require_session(client_id: str) -> None:
        if client_id not in sessions:
            raise HTTPException(403, "Active browser session required")

    # Prevent map changes while motion or an exploration task is active.
    def require_idle() -> None:
        exploring = (exploration is not None and exploration.snapshot()["status"] in
                     ("selecting", "goal_in_flight", "cancelling", "returning", "settling", "saving"))
        if (exploring or adapter.planning_state()[2]["status"] in ACTIVE_GOAL or
                operator.control.snapshot()["mode"] in ("manual", "autonomous")):
            raise HTTPException(409, "Stop motion before changing maps or resetting the emergency stop")

    # Return the operator's system status.
    @app.get("/api/operator/system")
    def system() -> dict:
        return operator.system()

    # Pass an emergency stop request to the robot controller.
    @app.post("/api/operator/estop")
    def emergency_stop(action: SessionAction) -> dict:
        require_session(action.client_id)
        try:
            return operator.emergency(reset=False)
        except RuntimeError as exc:
            raise HTTPException(409, str(exc)) from exc

    # Ask the controller to clear the latch and report its response.
    @app.post("/api/operator/estop/reset")
    def reset_stop(action: SessionAction) -> dict:
        with lock:
            require_session(action.client_id)
            require_idle()
            try:
                return operator.emergency(reset=True)
            except RuntimeError as exc:
                raise HTTPException(409, str(exc)) from exc

    # Submit a starting pose for localization in a saved map.
    @app.post("/api/operator/initial-pose")
    def initial_pose(action: InitialPose) -> dict:
        with lock:
            require_session(action.client_id)
            require_idle()
            try:
                operator.set_initial_pose(action.x, action.y, action.yaw)
            except ValueError as exc:
                raise HTTPException(400, str(exc)) from exc
            except RuntimeError as exc:
                raise HTTPException(409, str(exc)) from exc
        return {"status": "requested"}

    if maps is None:
        return

    # Find a saved preview for the initial map display.
    @app.get("/api/operator/latest-map")
    def latest_map() -> dict:
        with lock:
            return maps.latest_preview()

    # Return available map names and identify resumable checkpoints.
    @app.get("/api/operator/maps")
    def list_maps() -> dict:
        with lock:
            names = maps.list()
            active = operator.loaded_map
            result = {"maps": names, "without_preview": [name for name in names if not maps.has_preview(name)],
                      "active_map": next((name for name in names if maps.path(name) / "map.yaml" == active), None)}
            if slam_mapping is not None:
                result["resumable"] = [name for name in names if maps.can_resume(name)]
                result["active_map"] = slam_mapping.snapshot()["name"] or result["active_map"]
            return result

    # Read the selected map grid for display before use.
    @app.get("/api/operator/maps/{name}")
    def preview_map(name: str) -> dict:
        try:
            return maps.preview(name)
        except ValueError as exc:
            raise HTTPException(400, str(exc)) from exc
        except FileNotFoundError as exc:
            raise HTTPException(404, "Saved map not found") from exc

    # Save the current grid and any available SLAM checkpoint.
    @app.post("/api/operator/maps")
    def save_map(action: MapAction) -> dict:
        with lock:
            require_session(action.client_id)
            require_idle()
            grid, _, _ = adapter.planning_state()
            if grid is None:
                raise HTTPException(409, "No live map is available")
            if slam_mapping is not None and slam_mapping.snapshot()["status"] != "ready":
                raise HTTPException(409, "Confirm the restored map before saving")
            try:
                return {"name": maps.save(grid, action.name, save_graph=save_graph)}
            except ValueError as exc:
                raise HTTPException(400, str(exc)) from exc
            except FileExistsError as exc:
                raise HTTPException(409, str(exc)) from exc
            except RuntimeError as exc:
                raise HTTPException(409, str(exc)) from exc
            except OSError as exc:
                raise HTTPException(500, "Could not write the map library") from exc

    # Request a switch to a named map for localization.
    @app.post("/api/operator/maps/{name}/load")
    def load_map(name: str, action: SessionAction) -> dict:
        with lock:
            require_session(action.client_id)
            require_idle()
            try:
                yaml_path = maps.path(name) / "map.yaml"
                if not yaml_path.is_file():
                    raise HTTPException(404, "Saved map not found")
                operator.load_map(yaml_path)
            except ValueError as exc:
                raise HTTPException(400, str(exc)) from exc
            except RuntimeError as exc:
                raise HTTPException(409, str(exc)) from exc
        return {"status": "needs_initial_pose"}

    # Remove a saved map after checking whether it is in use.
    @app.post("/api/operator/maps/{name}/delete")
    def delete_map(name: str, action: SessionAction) -> dict:
        with lock:
            require_session(action.client_id)
            require_idle()
            try:
                if (maps.path(name) / "map.yaml" == operator.loaded_map
                        or (slam_mapping is not None and slam_mapping.snapshot()["name"] == name)):
                    raise HTTPException(409, "Load another map before deleting the active map")
                maps.delete(name)
            except ValueError as exc:
                raise HTTPException(400, detail=str(exc)) from exc
            except FileNotFoundError as exc:
                raise HTTPException(404, "Saved map not found") from exc
            except OSError as exc:
                raise HTTPException(500, "Could not delete the saved map") from exc
        return {"name": name, "status": "deleted"}

    if slam_mapping is not None:
        # Restore a mapping checkpoint at the operator's selected pose.
        @app.post("/api/operator/maps/{name}/resume")
        def resume_map(name: str, action: InitialPose) -> dict:
            with lock:
                require_session(action.client_id)
                require_idle()
                try:
                    path, reference = maps.checkpoint(name)
                    slam_mapping.restore(name, path, reference, action.x, action.y, action.yaw)
                except ValueError as exc:
                    raise HTTPException(400, str(exc)) from exc
                except RuntimeError as exc:
                    raise HTTPException(409, str(exc)) from exc
            return {"status": "matching"}

        # Accept the verified alignment and allow mapping to continue.
        @app.post("/api/operator/maps/confirm-resume")
        def confirm_resume(action: SessionAction) -> dict:
            with lock:
                require_session(action.client_id)
                require_idle()
                try:
                    slam_mapping.confirm()
                except RuntimeError as exc:
                    raise HTTPException(409, str(exc)) from exc
            return {"status": "ready"}
