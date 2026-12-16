# Keep image capture independent from the rate at which each browser reads frames.
"""Latest JPEG frame shared between ROS callbacks and Web requests."""

import logging
import os
import time
from threading import Event, Lock, Thread
from uuid import uuid4


FRAME_TIMEOUT_S = 2.0
CAMERA_IDLE_S = 10.0
LOG = logging.getLogger("uvicorn.error")


# Read CPU counters for camera workload diagnostics.
def _cpu_ticks():
    try:
        with open("/proc/stat") as stats:
            ticks = [int(v) for v in stats.readline().split()[1:9]]
        return sum(ticks), ticks[3] + ticks[4]
    except (OSError, IndexError, ValueError):
        return None


# Share the latest JPEG between the producer and concurrent browser requests.
class CameraFrameStore:
    # Start with an empty image and timing history.
    def __init__(self) -> None:
        self._lock = Lock()
        self._frame: bytes | None = None
        self._sequence = 0
        self._generation: str | None = None
        self._received_at = 0.0

    # Replace the cached frame and record its arrival.
    def update(self, jpeg: bytes) -> None:
        with self._lock:
            now = time.monotonic()
            if not self._fresh(now):
                self._generation = uuid4().hex
            self._frame = bytes(jpeg)
            self._sequence += 1
            self._received_at = now

    # Check whether the last image is recent enough to display.
    def _fresh(self, now: float) -> bool:
        return self._frame is not None and now - self._received_at <= FRAME_TIMEOUT_S

    # Report camera availability and frame information.
    def status(self) -> dict:
        with self._lock:
            return {"available": self._fresh(time.monotonic()), "generation": self._generation}

    # Return a frame identifier and the available image together.
    def latest(self) -> tuple[int, bytes | None]:
        with self._lock:
            if not self._fresh(time.monotonic()):
                return self._sequence, None
            return self._sequence, self._frame

    # Invalidate the cached image when capture stops.
    def clear(self) -> None:
        with self._lock:
            self._frame = None


# Manage camera capture according to current viewer demand.
class CameraPreview:
    # Prepare viewer tracking and the background preview worker.
    def __init__(self, launch, stop):
        self.frames = CameraFrameStore()
        self._launch = launch
        self._stop = stop
        self._viewers = {}
        self._idle_until = 0.0
        self._lock = Lock()
        self._closed = Event()
        self._thread = Thread(target=self._run, name="rover-camera-preview")
        self._thread.start()

    # Refresh or remove one browser's request for camera frames.
    def watch(self, client: str, viewing: bool) -> None:
        with self._lock:
            if viewing:
                self._viewers[client] = time.monotonic() + 3
                self._idle_until = 0.0
            elif self._viewers.pop(client, None) is not None and not self._viewers:
                # A tab switch can reuse the device. Lost heartbeats still expire normally.
                self._idle_until = time.monotonic() + CAMERA_IDLE_S

    # Manage capture while viewers arrive, refresh their interest or leave.
    def _run(self) -> None:
        process = None
        retry = started = 0.0
        first_frame = False
        cpu = None
        try:
            while True:
                due = time.monotonic() + .25
                if self._closed.wait(.25):
                    break
                now = time.monotonic()
                lag = max(0.0, now - due)
                with self._lock:
                    self._viewers = {client: expires for client, expires in self._viewers.items()
                                     if expires > now}
                    viewing = bool(self._viewers)
                    idle = not viewing and now >= self._idle_until
                if process is not None:
                    fresh = self.frames.latest()[1] is not None
                    if fresh and not first_frame:
                        LOG.info("Camera first frame observed after %.3fs", now - started)
                        first_frame = True
                    if lag >= .1 or (now - started <= 5 and now >= next_sample):
                        current = _cpu_ticks()
                        busy = None
                        if cpu and current and current[0] > cpu[0]:
                            busy = round(100 * (1 - (current[1] - cpu[1]) / (current[0] - cpu[0])), 1)
                        LOG.info("Camera load: elapsed=%.3fs cpu_pct=%s load1=%.2f max_wake_lag=%.3fs",
                                 now - started, busy, os.getloadavg()[0], max(max_lag, lag))
                        cpu, next_sample, max_lag = current, now + 1, 0.0
                    else:
                        max_lag = max(max_lag, lag)
                    exited = process.poll() is not None
                    if idle or exited or (now - started > 8 and not fresh):
                        reason = "idle" if idle else "exited" if exited else "frame_timeout"
                        LOG.info("Camera stop: reason=%s elapsed=%.3fs", reason, now - started)
                        self._stop(process)
                        self.frames.clear()
                        process = None
                        retry = time.monotonic() + 1 if viewing else 0.0
                if viewing and process is None and now >= retry:
                    try:
                        cpu = _cpu_ticks()
                        started = time.monotonic()
                        LOG.info("Camera start: load1=%.2f wake_lag=%.3fs", os.getloadavg()[0], lag)
                        process = self._launch()
                        first_frame = False
                        max_lag = 0.0
                        next_sample = started + .5
                        LOG.info("Camera process spawned in %.3fs", time.monotonic() - started)
                    except OSError:
                        LOG.exception("Could not start the camera preview")
                        retry = time.monotonic() + 2
        finally:
            if process is not None:
                self._stop(process)
            self.frames.clear()

    # Request worker shutdown and release the preview resources.
    def close(self) -> None:
        self._closed.set()
        self._thread.join()
