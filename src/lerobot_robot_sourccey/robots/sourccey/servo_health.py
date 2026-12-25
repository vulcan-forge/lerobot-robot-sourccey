"""Read-only servo discovery, owned by the observation host while disarmed.

Never construct a follower/controller: their connect/disconnect paths write
configuration and torque. No probe may overlap the action controller's ports.
"""

from lerobot_robot_sourccey.motors.gripper import gripper_mode
from lerobot_robot_sourccey.motors.shoulder import shoulder_mode

import math
import threading
import time

MOTORS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
SIDES = ("left", "right")
MAX_AGE = 10.0


def calibration_pose(left, right):
    """Normalized targets for the two-arm starting jig, using saved Feetech ranges only.

    The default and advanced routines home at 2047 except for shoulder lift.
    Lift starts at the one-sided search origin (left high, right low), which
    remains the same physical endpoint after right encoder frame translation.
    Unrecognized/manual calibrations must not be assumed to use this pose.
    """
    pose = {}
    for side, calibration in (("left", left), ("right", right)):
        if not isinstance(calibration, dict):
            return None
        for index, name in enumerate(MOTORS):
            motor = calibration.get(name)
            if getattr(motor, "id", None) != index + (1 if side == "left" else 7):
                return None
            low, high = getattr(motor, "range_min", None), getattr(motor, "range_max", None)
            if type(low) is not int or type(high) is not int or not 0 <= low < high <= 4095:
                return None
            inverted = (name == "gripper" and gripper_mode(side, leader=False)) or (
                name == "shoulder_lift" and shoulder_mode(side, leader=False)
            )
            if getattr(motor, "drive_mode", None) != int(inverted):
                return None
            if name == "wrist_roll" and (low, high) == (0, 4095):
                return None  # manual middle-of-travel calibration
            ticks = 2047
            if name == "shoulder_lift":
                ticks = high if side == "left" else low
            if not low <= ticks <= high:
                return None
            fraction = (ticks - low) / (high - low)
            if inverted:
                fraction = 1 - fraction
            value = 100 * fraction if name == "gripper" else 200 * fraction - 100
            pose[f"{side}_{name}.pos"] = round(value, 4)
    return pose


def observation_connections(observation):
    """Reuse real controller observations without adding serial traffic."""
    return {
        f"{side}_{name}": {
            "connected": True if type(value := observation.get(f"{side}_{name}.pos")) in (int, float) and math.isfinite(value) else None,
            "age_s": 0.0,
        }
        for side in SIDES for name in MOTORS
    }


def make_bus(config, side):
    from lerobot.motors.feetech.feetech import FeetechMotorsBus
    from lerobot.motors.motors_bus import Motor, MotorNormMode

    offset = 1 if side == "left" else 7
    models = getattr(config, f"{side}_arm_motor_models")
    return FeetechMotorsBus(
        port=getattr(config, f"{side}_arm_port"),
        motors={name: Motor(offset + i, models[name], MotorNormMode.RANGE_M100_100) for i, name in enumerate(MOTORS)},
    )


class ServoProbe:
    def __init__(self, config, *, factory=make_bus, clock=time.monotonic):
        self.config, self.factory, self.clock = config, factory, clock
        self._stop = threading.Event()
        self._guard = threading.Lock()
        self._samples = {}
        self._thread = None
        self._close_error = False

    def start(self):
        if self._thread and self._thread.is_alive():
            raise RuntimeError("Servo probe is still using the arm ports")
        if self._close_error:
            raise RuntimeError("Servo probe could not release an arm port; restart the host")
        self._stop.clear()
        self._thread = threading.Thread(target=self._run, daemon=True, name="servo-health")
        self._thread.start()

    def stop(self):
        self._stop.set()
        with self._guard:
            self._samples.clear()
        if self._thread:
            self._thread.join(timeout=2)
            if self._thread.is_alive():
                raise RuntimeError("Servo probe has not released the arm ports; actions remain disabled")
        if self._close_error:
            raise RuntimeError("Servo probe could not release an arm port; actions remain disabled")

    def _record(self, side, name, connected):
        with self._guard:
            if not self._stop.is_set():
                self._samples[f"{side}_{name}"] = (self.clock(), connected)

    def _sweep(self):
        for side in SIDES:
            if self._stop.is_set():
                return
            bus = None
            try:
                bus = self.factory(self.config, side)
                bus.connect(handshake=False)
                for name in MOTORS:
                    if self._stop.is_set():
                        break
                    try:
                        model = bus.ping(name, num_retry=0)
                        connected = type(model) is int and model > 0
                    except Exception:
                        connected = False
                    self._record(side, name, connected)
            except Exception:
                for name in MOTORS:
                    self._record(side, name, False)
            finally:
                if bus is not None:
                    try:
                        bus.disconnect(disable_torque=False)
                    except Exception:
                        self._close_error = True
                        self._stop.set()
                        with self._guard:
                            self._samples.clear()
                        return

    def _run(self):
        while not self._stop.is_set():
            self._sweep()
            self._stop.wait(3)

    def snapshot(self):
        now = self.clock()
        with self._guard:
            return {
                f"{side}_{name}": {
                    "connected": value[1] if (value := self._samples.get(f"{side}_{name}")) and 0 <= now - value[0] < MAX_AGE else None,
                    "age_s": max(0, now - value[0]) if value else None,
                }
                for side in SIDES for name in MOTORS
            }
