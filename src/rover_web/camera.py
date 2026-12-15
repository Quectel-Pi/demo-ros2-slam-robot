"""Latest JPEG frame shared between ROS callbacks and Web requests."""

import logging
import time
from threading import Event, Lock, Thread
from uuid import uuid4


FRAME_TIMEOUT_S = 2.0


class CameraFrameStore:
    def __init__(self) -> None:
        self._lock = Lock()
        self._frame: bytes | None = None
        self._sequence = 0
        self._generation: str | None = None
        self._received_at = 0.0

    def update(self, jpeg: bytes) -> None:
        with self._lock:
            now = time.monotonic()
            if not self._fresh(now):
                self._generation = uuid4().hex
            self._frame = bytes(jpeg)
            self._sequence += 1
            self._received_at = now

    def _fresh(self, now: float) -> bool:
        return self._frame is not None and now - self._received_at <= FRAME_TIMEOUT_S

    def status(self) -> dict:
        with self._lock:
            return {"available": self._fresh(time.monotonic()), "generation": self._generation}

    def latest(self) -> tuple[int, bytes | None]:
        with self._lock:
            if not self._fresh(time.monotonic()):
                return self._sequence, None
            return self._sequence, self._frame

    def clear(self) -> None:
        with self._lock:
            self._frame = None


class CameraPreview:
    def __init__(self, launch, stop):
        self.frames = CameraFrameStore()
        self._launch = launch
        self._stop = stop
        self._viewers = {}
        self._lock = Lock()
        self._closed = Event()
        self._thread = Thread(target=self._run)
        self._thread.start()

    def watch(self, client: str, viewing: bool) -> None:
        with self._lock:
            if viewing:
                self._viewers[client] = time.monotonic() + 3
            else:
                self._viewers.pop(client, None)

    def _run(self) -> None:
        process = None
        retry = started = 0.0
        try:
            while not self._closed.wait(.25):
                now = time.monotonic()
                with self._lock:
                    self._viewers = {client: expires for client, expires in self._viewers.items()
                                     if expires > now}
                    viewing = bool(self._viewers)
                if process is not None and (not viewing or process.poll() is not None
                                            or now - started > 8 and self.frames.latest()[1] is None):
                    self._stop(process)
                    self.frames.clear()
                    process = None
                    retry = now + 1 if viewing else 0.0
                if viewing and process is None and now >= retry:
                    try:
                        process = self._launch()
                        started = now
                    except OSError:
                        logging.getLogger(__name__).exception("Could not start the camera preview")
                        retry = now + 2
        finally:
            if process is not None:
                self._stop(process)
            self.frames.clear()

    def close(self) -> None:
        self._closed.set()
        self._thread.join()
