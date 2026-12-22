"""One normalized shoulder convention for both arms. Positive motion raises."""

from lerobot.motors.motors_bus import MotorCalibration


def shoulder_mode(side: str, *, leader: bool) -> int:
    """Feetech applies this software direction on reads and writes.

    The follower's left encoder and the leader's right encoder count
    downward during a lift. Raw homing and limit searches stay in ticks.
    """
    if side not in ("left", "right"):
        raise ValueError(f"Invalid Sourccey arm orientation: {side!r}")
    return int(side == ("right" if leader else "left"))


def configure_shoulder(calibration: dict[str, MotorCalibration], side: str, *, leader: bool) -> None:
    """Mounting determines direction. Per-device measurements supply offsets and travel."""
    mode = shoulder_mode(side, leader=leader)
    if "shoulder_lift" in calibration:
        shoulder = calibration["shoulder_lift"]
        if shoulder.id != (8 if side == "right" else 2):
            raise ValueError(f"Wrong shoulder motor ID for {side} arm")
        shoulder.drive_mode = mode
