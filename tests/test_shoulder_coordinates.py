from dataclasses import asdict
import json

import pytest

from lerobot_robot_sourccey.robots.sourccey_follower.sourccey_follower import (
    SourcceyFollower, SourcceyFollowerConfig,
)
from lerobot_robot_sourccey.teleoperators.sourccey_leader.sourccey_leader import (
    SourcceyLeader, SourcceyLeaderConfig,
)
from lerobot_robot_sourccey.robots.protobuf.sourccey_protobuf import PROTOCOL_VERSION, SourcceyProtobuf


@pytest.mark.parametrize("side,leader,down,up", [
    ("left", False, 3800, 200), ("right", False, 200, 3800),
    ("left", True, 200, 3800), ("right", True, 3800, 200),
])
def test_shoulder_roundtrip_without_hardware(tmp_path, side, leader, down, up):
    number = 2 if side == "left" else 8
    settings = dict(id=side, port="test-only", orientation=side, calibration_dir=tmp_path)
    cls, config = (SourcceyLeader, SourcceyLeaderConfig) if leader else (SourcceyFollower, SourcceyFollowerConfig)
    saved = dict(id=number, homing_offset=123, range_min=200, range_max=3800,
                 drive_mode=int(down < up))
    path = tmp_path / f"{side}.json"
    path.write_text(json.dumps({"shoulder_lift": saved}))
    arm = cls(config(**settings))
    bus = arm.bus
    assert not bus.is_connected
    assert asdict(bus.calibration["shoulder_lift"]) == {**saved, "drive_mode": int(down > up)}
    assert json.loads(path.read_text())["shoulder_lift"] == saved
    for target, ticks in [(-100, down), (0, 2000), (100, up)]:
        assert bus._normalize({number: ticks})[number] == target
        assert bus._unnormalize({number: target})[number] == ticks
    assert arm.calibrator._load_default_calibration()["shoulder_lift"]["drive_mode"] == int(down > up)
    if leader:
        assert arm.get_action()["shoulder_lift.pos"] == -100
        arm.using_arm = True
        assert arm.get_action()["shoulder_lift.pos"] > 90


def test_mismatched_shoulder_action_rejected():
    converter = SourcceyProtobuf()
    assert PROTOCOL_VERSION == 2
    msg = converter.action_to_protobuf({"right_shoulder_lift.pos": -97.0})
    assert converter.protobuf_to_action(msg) == {"right_shoulder_lift.pos": -97.0}
    msg.protocol_version = 1
    with pytest.raises(ValueError, match="protocol version 1"):
        converter.protobuf_to_action(msg)
