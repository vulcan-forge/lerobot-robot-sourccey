"""Shared manual control uses simulated hardware and independent deadlines."""

from unittest.mock import Mock

import pytest

from lerobot_robot_sourccey.robots.protobuf.sourccey_protobuf import SourcceyProtobuf
from lerobot_robot_sourccey.robots.sourccey.host_control import CommandSession, SessionEnded

LAN = ("lan", "desktop")
WEB = ("cloud", "session")


@pytest.fixture
def controls():
    robot = Mock()
    robot.protobuf_converter = SourcceyProtobuf()
    clock = Mock(return_value=100.0)
    session = CommandSession(robot, shared=True, clock=clock, wall_clock=clock)

    def send(source, action, deadline=100300, *, prefer=False, **kwargs):
        msg = robot.protobuf_converter.action_to_protobuf(action)
        msg.prefer_joint_feedback = prefer
        msg.expires_at_unix_ms = deadline
        return session.accept(source, msg.SerializeToString(), **kwargs)

    return session, send, robot, clock


def test_connector_rejects_replay_and_foreign_session(controls):
    session, _, robot, _ = controls
    session.binding = "bench:boot:r1"
    session.studio_parts = frozenset({"base"})
    assert not session.accept(LAN, robot.protobuf_converter.action_to_protobuf({"x.vel": .2}).SerializeToString())
    denied = robot.protobuf_converter.action_to_protobuf({"z.pos": 10})
    denied.expires_at_unix_ms = 100300
    denied.command_id = b"b"*16
    denied.connector_binding = session.binding
    assert not session.accept(LAN, denied.SerializeToString())
    msg = robot.protobuf_converter.action_to_protobuf({"x.vel": .2})
    msg.expires_at_unix_ms = 100300
    msg.command_id = b"a"*16
    msg.connector_binding = "bench:other:r1"
    assert not session.accept(LAN, msg.SerializeToString())
    msg.connector_binding = session.binding
    assert session.accept(LAN, msg.SerializeToString())
    assert not session.accept(LAN, msg.SerializeToString())
    assert robot.send_action.call_count == 1


def test_video_opt_in_expires_with_accepted_manual_lan_arm_lease(controls):
    session, send, _, clock = controls
    joint = {"left_shoulder_pan.pos": 1, "untorque_left": False}
    assert send(LAN, {"x.vel": 1}, prefer=True)
    assert send(WEB, {"right_wrist_roll.pos": 1, "untorque_right": False}, prefer=True)
    assert send(LAN, joint)
    assert not session.joint_feedback
    assert send(LAN, joint, prefer=True)
    assert session.joint_feedback
    assert not send(LAN, joint, deadline=100000)
    assert session.joint_feedback
    assert send(LAN, joint)
    assert not session.joint_feedback
    assert send(LAN, joint, prefer=True)
    clock.return_value = 100.31
    assert not session.joint_feedback
    session.tick("session")
    assert not session.joint_feedback


def test_wheel_lift_and_arm_leases_do_not_extend_each_other(controls):
    session, send, robot, clock = controls
    assert send(LAN, {"x.vel": 0.8}, 100150)
    assert send(WEB, {"left_shoulder_pan.pos": 4}, 100250)
    assert send(LAN, {"right_shoulder_pan.pos": -4}, 100350)
    assert send(WEB, {"z.pos": 20}, 100450)
    assert session.drivers == {"base":"lan", "lift":"cloud", "left":"cloud", "right":"lan"}
    clock.return_value = 100.16
    session.tick("session")
    robot.stop_components.assert_called_once_with({"base"})
    assert send(WEB, {"x.vel": -0.8}, 100500)
    clock.return_value = 100.26
    session.tick("session")
    robot.stop_components.assert_called_with({"left"})
    robot.stop_motion.assert_not_called()
    clock.return_value = 100.51
    session.tick("session")
    robot.stop_motion.assert_called_once()
    assert not session.drivers and not session.closed


def test_conflicting_or_expired_input_cannot_override_or_extend_a_hold(controls):
    session, send, robot, clock = controls
    assert send(LAN, {"x.vel": 0.9})
    assert not send(WEB, {"x.vel": 0, "z.pos": 30})
    assert not send(("lan", "second"), {"x.vel": -1})
    assert not send(WEB, {"z.pos": 10}, 99999)
    assert not send(WEB, {"z.pos": 10}, authorized=lambda: False)
    assert not send(LAN, {"z.pos": 50}, 0)
    assert session.drivers == {"base":"lan"}
    assert robot.send_action.call_count == 1
    assert send(LAN, {"x.vel": 0})
    assert not session.drivers
    assert send(WEB, {"y.vel": 1})


def test_lost_cloud_driver_does_not_stop_desktop(controls):
    session, send, robot, _ = controls
    assert send(WEB, {"y.vel": 1})
    assert send(LAN, {"left_shoulder_pan.pos": -2})
    session.tick("new session")
    robot.stop_components.assert_called_once_with({"base"})
    robot.stop_motion.assert_not_called()
    assert session.drivers == {"left":"lan"}


def test_stop_remains_global_and_requires_a_new_start(controls):
    session, send, robot, _ = controls
    assert send(LAN, {"x.vel": 1})
    assert send(WEB, {"z.pos": 10})
    with pytest.raises(SessionEnded):
        send(WEB, {"stop_motion": True})
    robot.stop_motion.assert_called_once()
    assert session.closed and not session.drivers


def test_legacy_exclusive_session_blocks_other_movement_but_accepts_stop(controls):
    session, send, robot, _ = controls
    assert send(LAN, {"x.vel": 1}, 0)
    assert not send(WEB, {"left_shoulder_pan.pos": -2})
    with pytest.raises(SessionEnded):
        send(WEB, {"stop_motion": True})
    robot.stop_motion.assert_called_once()
