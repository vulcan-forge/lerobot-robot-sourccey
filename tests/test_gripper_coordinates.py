"""Protocol 3 uses one opening direction from the leader to the two jaws."""
from dataclasses import asdict
import json

import pytest

from lerobot_robot_sourccey.robots.protobuf.sourccey_protobuf import SourcceyProtobuf
from lerobot_robot_sourccey.robots.sourccey.servo_health import calibration_pose
from lerobot_robot_sourccey.robots.sourccey_follower.sourccey_follower import (
    SourcceyFollower, SourcceyFollowerConfig,
)
from lerobot_robot_sourccey.teleoperators.sourccey_leader.sourccey_leader import (
    SourcceyLeader, SourcceyLeaderConfig,
)


@pytest.mark.parametrize("side,leader,closed,opened", [
    ("left", False, 500, 3500), ("right", False, 3500, 500),
    ("left", True, 3500, 500), ("right", True, 500, 3500),
])
def test_gripper_roundtrip(tmp_path, side, leader, closed, opened):
    number = 6 if side == "left" else 12
    saved = dict(id=number, homing_offset=45, range_min=500, range_max=3500, drive_mode=int(not leader))
    path = tmp_path / f"{side}.json"
    path.write_text(json.dumps({"gripper": saved}))
    cls, config = (SourcceyLeader, SourcceyLeaderConfig) if leader else (SourcceyFollower, SourcceyFollowerConfig)
    arm = cls(config(id=side, port="test-only", orientation=side, calibration_dir=tmp_path))
    bus = arm.bus
    assert not bus.is_connected
    expected = int(closed > opened)
    assert asdict(bus.calibration["gripper"]) == {**saved, "drive_mode": expected}
    assert json.loads(path.read_text())["gripper"] == saved
    assert arm.calibrator._load_default_calibration()["gripper"]["drive_mode"] == expected
    make = lambda n: dict.fromkeys(bus.motors, n)
    fresh = arm.calibrator._create_calibration_dict(make(0), make(500), make(3500))
    assert fresh["gripper"].drive_mode == expected
    for percent, ticks in [(0, closed), (50, 2000), (100, opened)]:
        assert bus._normalize({number: ticks})[number] == percent
        assert bus._unnormalize({number: percent})[number] == ticks
    if leader:
        assert arm.get_action()["gripper.pos"] == 0
        arm.using_arm = True
        assert arm.get_action()["gripper.pos"] == 0


def test_reset_reaches_all_twelve_physical_homing_positions(tmp_path):
    arms = []
    for side in ("left", "right"):
        config = SourcceyFollowerConfig(id=side, port="test-only", orientation=side, calibration_dir=tmp_path)
        defaults = SourcceyFollower(config).calibrator._load_default_calibration()
        defaults["gripper"]["drive_mode"] = 1  # saved by protocol 2
        (tmp_path / f"{side}.json").write_text(json.dumps(defaults))
        arms.append(SourcceyFollower(config))
    pose = calibration_pose(*(arm.calibration for arm in arms))
    assert len(pose) == 12
    for side, arm in zip(("left", "right"), arms, strict=True):
        for name, motor in arm.calibration.items():
            goal = pose[f"{side}_{name}.pos"]
            ticks = arm.bus._unnormalize({motor.id: goal})[motor.id]
            home = 2047 if name != "shoulder_lift" else motor.range_max if side == "left" else motor.range_min
            assert abs(ticks - home) <= 1
        assert 0 <= pose[f"{side}_gripper.pos"] < 3


def test_v2_left_gripper_target_is_not_reinterpreted():
    codec = SourcceyProtobuf()
    packet = codec.action_to_protobuf({"left_gripper.pos": 100.0})
    packet.protocol_version = 2
    with pytest.raises(ValueError, match="protocol version 2"):
        codec.protobuf_to_action(packet)
