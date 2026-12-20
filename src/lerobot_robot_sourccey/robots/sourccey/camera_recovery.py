"""Recover a failed capture without blocking the host's control loop."""

from concurrent.futures import Future, ThreadPoolExecutor
from os import PathLike
from os.path import exists
from time import monotonic

FAILURE_GRACE_S = 0.5
RETRY_INTERVAL_S = 2.0


class CameraRecovery:
    def __init__(self, camera):
        self.camera = camera
        self.health = {"healthy": False}
        self._connected = False
        self._failed_since = None
        self._retry_at = 0.0
        self._pending: Future | None = None

    def _failed(self, exc):
        self.health = {"healthy": False, "error": str(exc)[:200]}

    def _open(self):
        # Resolve the configured alias on every attempt. The underlying video
        # number can change after USB hotplug. Avoid OpenCV spam while absent.
        path = getattr(self.camera, "index_or_path", None)
        if isinstance(path, (str, PathLike)) and str(path).startswith("/dev/"):
            if not exists(path):
                raise FileNotFoundError(f"{path} is absent")
        self.camera.connect()
        self._connected = True

    def connect(self):
        try:
            self._open()
        except Exception as exc:
            self._failed(exc)
            self._retry_at = monotonic() + RETRY_INTERVAL_S

    def disconnect(self):
        # Called at shutdown after the pool has drained, or by the sole
        # recovery job for this camera. Never race a read with release().
        if self._connected:
            self.camera.disconnect()
            self._connected = False

    def _reopen(self):
        self.disconnect()
        self._open()

    def read(self, pool: ThreadPoolExecutor):
        now = monotonic()
        if self._pending is not None:
            if not self._pending.done():
                return None
            job, self._pending = self._pending, None
            self._retry_at = now + RETRY_INTERVAL_S
            try:
                job.result()
            except Exception as exc:
                self._failed(exc)
                return None

        if self._connected:
            try:
                frame = (
                    self.camera.read_latest()
                    if hasattr(self.camera, "read_latest")
                    else self.camera.async_read()
                )
                if frame is None:
                    raise RuntimeError("No camera frame")
            except Exception as exc:
                self._failed(exc)
                if self._failed_since is None:
                    self._failed_since = now
                if now - self._failed_since < FAILURE_GRACE_S:
                    return None
            else:
                self._failed_since = None
                self.health = {"healthy": True}
                return frame

        if now >= self._retry_at:
            self._failed_since = None
            self._pending = pool.submit(self._reopen)
        return None
