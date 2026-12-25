"""Sourccey gripper coordinates are 0 closed to 100 open on either side."""

from lerobot.motors.motors_bus import MotorCalibration


def gripper_mode(side: str, *, leader: bool) -> int:
    """Only the follower right and leader left encoders count down on opening."""
    if side not in ("left", "right"):
        raise ValueError(f"Invalid Sourccey arm orientation: {side!r}")
    return int(side == ("left" if leader else "right"))


def configure_gripper(calibration: dict[str, MotorCalibration], side: str, *, leader: bool) -> None:
    """Override only software normalization, preserving raw limits and homing."""
    mode = gripper_mode(side, leader=leader)
    if "gripper" in calibration:
        motor = calibration["gripper"]
        if motor.id != (6 if side == "left" else 12):
            raise ValueError(f"Wrong gripper motor ID for {side} arm")
        motor.drive_mode = mode
