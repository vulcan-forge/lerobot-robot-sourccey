"""Exercise the shared-host path through the actual follower, using a fake bus."""

from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from lerobot_robot_sourccey.robots.sourccey.host_control import CommandSession
from lerobot_robot_sourccey.robots.sourccey.observations import ObservationRobot
from lerobot_robot_sourccey.robots.sourccey.sourccey import Sourccey
from lerobot_robot_sourccey.robots.sourccey_follower.sourccey_follower import SourcceyFollower
from lerobot_robot_sourccey.robots.sourccey_follower.sourccey_follower_safety import SourcceyFollowerSafety


@pytest.fixture
def robot():
    controller = object.__new__(Sourccey)
    controller.config = SimpleNamespace(left_arm_use_degrees=False, right_arm_use_degrees=False)
    controller._arm_control_ready = dict(left=True, right=True)
    controller.untorque_left_prev = controller.untorque_right_prev = True
    controller.update = Mock()
    for side in ("left", "right"):
        arm = object.__new__(SourcceyFollower)
        arm.config = SimpleNamespace(orientation=side, max_relative_target=None)
        arm.bus = Mock(is_connected=True)
        arm.bus.sync_read.return_value = {"shoulder_pan": 0.0, "gripper": 10.0}
        arm.cameras = {}
        arm.safety = SourcceyFollowerSafety(arm)
        setattr(controller, side + "_arm", arm)
    return controller


@pytest.mark.parametrize("side", ["left", "right"])
def test_expiring_manual_endpoint_and_next_teleoperator(robot, side):
    host = ObservationRobot(SimpleNamespace(cameras={}))
    host.controller = robot
    session = CommandSession(host, shared=True, clock=lambda: 1, wall_clock=lambda: 1)
    arm = getattr(robot, side + "_arm")
    key = side + "_shoulder_pan.pos"
    action = {key: 80, "untorque_" + side: False}
    msg = host.protobuf_converter.action_to_protobuf(action)
    msg.expires_at_unix_ms = 1300
    assert session.accept(("lan", "studio"), msg.SerializeToString())
    writes = arm.bus.sync_write.call_args_list
    assert writes[0].args == ("Goal_Position", arm.bus.sync_read.return_value)
    assert writes[1].args == ("Goal_Position", {"shoulder_pan": 80})
    assert arm.bus.enable_torque.call_count == 1
    assert arm.safety._action_stream_start_time is None
    assert robot.send_action(action)[key] == 5
    assert arm.safety._action_stream_start_time is not None


def test_large_move_remains_limited_and_configured_limits_apply(robot):
    arm = robot.left_arm
    action = {"left_shoulder_pan.pos": 100, "untorque_left": False}
    for position in (-90, -25, -18, 25, 97):
        arm.bus.sync_read.return_value["shoulder_pan"] = position
        sent = robot.send_action(action, manual_side="left")
        assert sent["left_shoulder_pan.pos"] == min(100, position + 5)
    arm.config.max_relative_target = 2.0
    assert robot.send_action(action, manual_side="left")["left_shoulder_pan.pos"] == 99


def test_invalid_or_unaligned_arm_cannot_use_direct_path(robot):
    action = {"left_shoulder_pan.pos": -25, "untorque_left": False}
    send = lambda a: robot.send_action(a, manual_side="left")
    assert not send({**action, "left_gripper.pos": 20})
    assert not send({"left_gripper.pos": -1, "untorque_left": False})
    assert not send({**action, "left_shoulder_pan.pos": 101})
    robot.config.left_arm_use_degrees = True
    assert not send(action)
    robot.config.left_arm_use_degrees = False
    robot._arm_control_ready["left"] = False
    assert not send(action)
    robot._arm_control_ready["left"] = True
    robot.left_arm.bus.sync_read.side_effect = ConnectionError()
    assert not send(action)
    robot.left_arm.bus.enable_torque.assert_not_called()
    robot.left_arm.bus.sync_write.assert_not_called()


def test_calibration_pose_follows_mirrored_homing_without_writes():
    from lerobot_robot_sourccey.robots.sourccey.servo_health import MOTORS, calibration_pose

    def fixture(first_id):
        return {name: SimpleNamespace(id=first_id + i, range_min=900, range_max=3100,
                                      drive_mode=int((name == "gripper" and first_id == 7) or (first_id == 1 and name == "shoulder_lift")))
                for i, name in enumerate(MOTORS)}

    left, right = fixture(1), fixture(7)
    left["shoulder_lift"].range_max = 3800
    right["shoulder_lift"].range_min = 173
    right["shoulder_lift"].range_max = 3921
    left["gripper"].range_min, left["gripper"].range_max = 2017, 3572
    right["gripper"].range_min, right["gripper"].range_max = 533, 2077
    pose = calibration_pose(left, right)
    assert len(pose) == 12
    assert pose["left_shoulder_lift.pos"] == -100
    assert pose["right_shoulder_lift.pos"] == -100
    assert pose["left_shoulder_pan.pos"] == pytest.approx(4.2727)
    assert pose["left_gripper.pos"] == pytest.approx(1.9293)
    assert pose["right_gripper.pos"] == pytest.approx(1.943, abs=.001)
    assert right["shoulder_lift"].range_min == 173
    assert calibration_pose(left, {}) is None
    right["wrist_roll"].range_min, right["wrist_roll"].range_max = 0, 4095
    assert calibration_pose(left, right) is None
    left["gripper"].range_min = 3572
    assert calibration_pose(left, fixture(7)) is None
