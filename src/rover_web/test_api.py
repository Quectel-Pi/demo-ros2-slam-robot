"""HTTP routes for the phone-driven hardware test page."""

from __future__ import annotations

from fastapi import HTTPException
from pydantic import BaseModel


class TestArm(BaseModel):
    scenario: str
    countdown_s: float = 60.0


def register_test_routes(app, controller) -> None:
    @app.get("/api/test/status")
    def test_status() -> dict:
        return controller.status()

    @app.post("/api/test/precheck")
    def test_precheck() -> dict:
        try:
            return controller.precheck()
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

    @app.post("/api/test/arm")
    def test_arm(request: TestArm) -> dict:
        try:
            return controller.arm(request.scenario, request.countdown_s)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

    @app.post("/api/test/release")
    def test_release() -> dict:
        try:
            return controller.release()
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

    @app.post("/api/test/stop")
    def test_stop() -> dict:
        return controller.stop()

    @app.post("/api/test/estop")
    def test_estop() -> dict:
        return controller.estop()

    @app.post("/api/test/reset_estop")
    def test_reset_estop() -> dict:
        return controller.reset_estop()

    @app.post("/api/test/map/save")
    def test_map_save() -> dict:
        return controller.save_map()

    @app.get("/api/test/runs")
    def test_runs() -> dict:
        return {"runs": controller.recent_runs()}
