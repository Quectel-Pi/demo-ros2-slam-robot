# Expose the supervised test controller through a dedicated set of HTTP routes.
"""HTTP routes for the phone-driven hardware test page."""

from __future__ import annotations

from fastapi import HTTPException
from pydantic import BaseModel


# Describe the scenario requested from the phone test page.
class TestArm(BaseModel):
    scenario: str
    countdown_s: float = 60.0


# Register the supervised test endpoints against the ROS test controller.
def register_test_routes(app, controller) -> None:
    # Return readiness, measurements and current test progress.
    @app.get("/api/test/status")
    def test_status() -> dict:
        return controller.status()

    # Run the readiness checks before arming a scenario.
    @app.post("/api/test/precheck")
    def test_precheck() -> dict:
        try:
            return controller.precheck()
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

    # Prepare the selected test for release.
    @app.post("/api/test/arm")
    def test_arm(request: TestArm) -> dict:
        try:
            return controller.arm(request.scenario, request.countdown_s)
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

    # Forward explicit approval to the armed test.
    @app.post("/api/test/release")
    def test_release() -> dict:
        try:
            return controller.release()
        except ValueError as exc:
            raise HTTPException(status_code=400, detail=str(exc)) from exc
        except RuntimeError as exc:
            raise HTTPException(status_code=409, detail=str(exc)) from exc

    # End the current scenario normally.
    @app.post("/api/test/stop")
    def test_stop() -> dict:
        return controller.stop()

    # Request an emergency stop from the test controller.
    @app.post("/api/test/estop")
    def test_estop() -> dict:
        return controller.estop()

    # Forward a request to reset the emergency latch.
    @app.post("/api/test/reset_estop")
    def test_reset_estop() -> dict:
        return controller.reset_estop()

    # Save the current test map and return its result.
    @app.post("/api/test/map/save")
    def test_map_save() -> dict:
        return controller.save_map()

    # List recorded test runs for review.
    @app.get("/api/test/runs")
    def test_runs() -> dict:
        return {"runs": controller.recent_runs()}
