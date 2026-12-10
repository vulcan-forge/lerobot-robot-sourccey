"""Camera-only observation owner. Motor devices open only on explicit enable."""

import logging
from dataclasses import replace

from lerobot.cameras.utils import make_cameras_from_configs

from ..protobuf.sourccey_protobuf import SourcceyProtobuf
from .sourccey import Sourccey
from .servo_health import ServoProbe

logger = logging.getLogger(__name__)


class ObservationRobot:
    def __init__(self, config):
        self.config = config
        self.cameras = make_cameras_from_configs(config.cameras)
        self._camera_health = {}
        self.protobuf_converter = SourcceyProtobuf()
        self.controller = None
        self.servo_probe = ServoProbe(config)
        self.control_error = ""
        self._connected = []

    @property
    def actions_enabled(self):
        return self.controller is not None

    def connect(self, calibrate=False):
        for name, camera in self.cameras.items():
            try:
                camera.connect()
                self._connected.append(camera)
            except Exception as exc:  # noqa: BLE001
                self._camera_health[name] = {"healthy": False, "error": str(exc)[:200]}

        self.servo_probe.start()

    def servo_connections(self):
        if self.controller is not None:
            return self.controller.servo_connections()
        return self.servo_probe.snapshot()

    def enable_actions(self):
        if self.controller is not None:
            return
        self.servo_probe.stop()
        controller = None
        try:
            controller = Sourccey(replace(self.config, cameras={}))
            controller.connect(calibrate=False)
            controller.stop_motion()
            caps = controller.control_capabilities()
            if not all(caps["arms"][side]["ready"] for side in ("left", "right")):
                raise RuntimeError(
                    "Verify both arm calibrations before enabling actions"
                )
        except Exception:
            if controller is not None:
                try:
                    controller.stop_motion()
                finally:
                    controller.disconnect()
            self.servo_probe.start()
            raise
        self.controller = controller
        self.control_error = ""

    def disable_actions(self, *, resume_probe=True):
        controller, self.controller = self.controller, None
        if controller is not None:
            try:
                controller.stop_motion()
            finally:
                controller.disconnect()
            if resume_probe:
                self.servo_probe.start()

    def disconnect(self):
        try:
            self.disable_actions(resume_probe=False)
        finally:
            try:
                self.servo_probe.stop()
            finally:
                for camera in self._connected:
                    try:
                        camera.disconnect()
                    except Exception as exc:  # noqa: BLE001
                        logger.warning("Camera cleanup failed: %s", exc)
                self._connected.clear()

    def control_capabilities(self):
        if self.controller is not None:
            return self.controller.control_capabilities()
        return {
            "base_ready": False,
            "lift_ready": False,
            "arms": {side: {"ready": False} for side in ("left", "right")},
        }

    def get_observation(self):
        obs = {}
        if self.controller is not None:
            try:
                obs = self.controller.get_observation()
            except Exception as exc:  # noqa: BLE001
                logger.warning("Motor observation failed: %s", exc)
            if not obs:
                self.disable_actions()
                self.control_error = "Motor observations unavailable. Enable actions again after checking hardware."
        for name, camera in self.cameras.items():
            try:
                obs[name] = (
                    camera.read_latest()
                    if hasattr(camera, "read_latest")
                    else camera.async_read()
                )
                self._camera_health[name] = {"healthy": True}
            except Exception as exc:  # noqa: BLE001
                self._camera_health[name] = {"healthy": False, "error": str(exc)[:200]}
        return obs

    def send_action(self, action):
        return (
            self.controller.send_action(action) if self.controller is not None else {}
        )

    def stop_motion(self):
        if self.controller is not None:
            self.controller.stop_motion()

    def update(self):
        if self.controller is not None:
            self.controller.update()
