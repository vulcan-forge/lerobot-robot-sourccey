from __future__ import annotations

import base64
import fcntl
from unittest.mock import Mock

import pytest

from lerobot_robot_sourccey.robots.protobuf.sourccey_protobuf import SourcceyProtobuf
from lerobot_robot_sourccey.robots.sourccey import host_runtime
from lerobot_robot_sourccey.robots.sourccey.host_control import (
    CommandSession,
    LocalHold,
    RelayMailbox,
    SessionEnded,
)
from lerobot_robot_sourccey.robots.sourccey.modules.websocket_relay.codec import (
    RelayCodec,
)


class Clock:
    now = 100.0

    def __call__(self):
        return self.now


@pytest.fixture
def session():
    robot = Mock()
    robot.protobuf_converter = SourcceyProtobuf()
    clock = Clock()
    return CommandSession(robot, clock=clock, wall_clock=clock), robot, clock


def packet(robot, action=None, deadline=0):
    msg = robot.protobuf_converter.action_to_protobuf(action or {"x.vel": 1.0})
    msg.expires_at_unix_ms = deadline
    return msg.SerializeToString()


def test_first_valid_source_owns_control_until_a_new_session(session):
    gate, robot, clock = session
    assert gate.accept(("cloud", "first"), packet(robot, deadline=100300))
    assert not gate.accept(("lan", None), packet(robot))
    assert robot.send_action.call_count == 1
    clock.now += 0.5
    with pytest.raises(SessionEnded):
        gate.tick("first")
    robot.stop_motion.assert_called_once()
    with pytest.raises(SessionEnded):
        gate.accept(("lan", None), packet(robot))
    assert robot.send_action.call_count == 1


def test_cloud_loss_or_fast_reconnect_is_terminal(session):
    gate, robot, _ = session
    assert gate.accept(("cloud", "first"), packet(robot, deadline=100300))
    with pytest.raises(SessionEnded, match="connection changed"):
        gate.tick("replacement")
    with pytest.raises(SessionEnded):
        gate.accept(("cloud", "replacement"), packet(robot, deadline=100300))
    assert robot.send_action.call_count == 1


def test_rejected_cloud_and_heartbeat_messages_do_not_renew_lease(session):
    gate, robot, clock = session
    assert gate.accept(("lan", None), packet(robot))
    clock.now += 0.4
    assert not gate.accept(("cloud", "first"), packet(robot, deadline=100700))
    assert not gate.accept(("lan", None), b'{"type":"heartbeat"}')
    clock.now += 0.1
    with pytest.raises(SessionEnded):
        gate.tick()


@pytest.mark.parametrize("deadline", [0, 99999, 100000, 101000])
def test_cloud_requires_a_fresh_short_deadline(session, deadline):
    gate, robot, _ = session
    assert not gate.accept(("cloud", "first"), packet(robot, deadline=deadline))
    robot.send_action.assert_not_called()
    assert gate.owner is None


def test_connection_is_rechecked_before_hardware_dispatch(session):
    gate, robot, _ = session
    assert not gate.accept(
        ("cloud", "first"), packet(robot, deadline=100300), authorized=lambda: False
    )
    robot.send_action.assert_not_called()


def test_arm_packets_cannot_keep_old_wheel_motion_alive(session):
    gate, robot, clock = session
    gate.accept(("lan", None), packet(robot))
    for _ in range(4):
        clock.now += 0.1
        gate.accept(("lan", None), packet(robot, {"left_shoulder_pan.pos": 10}))
    clock.now = 100.51
    with pytest.raises(SessionEnded):
        gate.tick()
    robot.stop_motion.assert_called_once()


def test_explicit_stop_and_failed_action_are_terminal(session):
    gate, robot, _ = session
    with pytest.raises(SessionEnded, match="Explicit stop"):
        gate.accept(("lan", None), packet(robot, {"stop_motion": True}))
    robot.send_action.assert_not_called()
    assert gate.closed


def test_failed_robot_send_stops_before_another_command(session):
    gate, robot, _ = session
    robot.send_action.return_value = {}
    with pytest.raises(SessionEnded, match="rejected"):
        gate.accept(("lan", None), packet(robot))
    robot.stop_motion.assert_called_once()


def test_mailbox_drops_backlogs_and_previous_connection_commands():
    inbox = RelayMailbox()
    inbox.state("first", True)
    convert = SourcceyProtobuf()
    for i in range(100):
        latest = convert.action_to_protobuf({"x.vel": i / 100}).SerializeToString()
        assert inbox.command("first", latest)
    assert inbox.take_command() == ("first", ("first", latest))
    inbox.command("first", latest)
    inbox.state("first", False)
    inbox.state("next", True)
    assert not inbox.command("first", b"stale")
    assert inbox.take_command() == ("next", None)
    inbox.state("first", False)
    assert inbox.is_current("next")
    inbox.observation(b"older")
    inbox.observation(b"newer")
    assert inbox.take_observation() == b"newer"
    assert inbox.take_observation() is None


def test_local_press_expiry_and_release_cannot_be_renewed():
    hold = LocalHold()
    hold.accept(["w", 1.3, 1, 0, False], 1)
    assert not hold.current(1)
    hold.accept(["w", 1.3, 1, 0, True], 1)
    assert hold.current(1.2) == "w"
    hold.accept(["w", 1.65, 1, 0, False], 1.4)
    assert not hold.current(1.4)
    hold.accept(["s", 1.7, 2, 0, True], 1.5)
    hold.accept(["", 1.8, 2, 0, False], 1.6)
    hold.accept(["s", 1.9, 2, 0, False], 1.7)
    assert not hold.current(1.7)


@pytest.mark.parametrize(
    "packet",
    [
        [],
        ["w", float("nan"), 1, 0, True],
        ["w", 1.3, True, 0, True],
        ["bad", 1.3, 1, 0, True],
    ],
)
def test_malformed_local_packets_fail_closed(packet):
    with pytest.raises(ValueError):
        LocalHold().accept(packet, 1)


def test_independent_hosts_cannot_acquire_a_supervisors_lock(tmp_path):
    path = tmp_path / "lock"
    path.touch()
    with path.open("rb") as supervisor:
        fcntl.flock(supervisor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with (
            host_runtime.hardware_lock(path, supervisor.fileno()),
            pytest.raises(BlockingIOError),
            host_runtime.hardware_lock(path),
        ):
            pass
        with pytest.raises(BlockingIOError), host_runtime.hardware_lock(path):
            pass
    with host_runtime.hardware_lock(path):
        pass


def test_wrong_inherited_lock_is_rejected(tmp_path):
    a, b = tmp_path / "a", tmp_path / "b"
    a.touch()
    b.touch()
    with (
        b.open("rb") as wrong,
        pytest.raises(ValueError),
        host_runtime.hardware_lock(a, wrong.fileno()),
    ):
        pass


def test_shared_lifecycle_stops_after_connect_or_monitor_failure(monkeypatch):
    robot, monitor = Mock(), Mock()
    robot.control_capabilities.return_value = {
        "arms": {s: {"ready": True} for s in ("left", "right")}
    }
    monitor.start.side_effect = RuntimeError("sensor setup failed")
    monkeypatch.setattr(host_runtime, "Sourccey", lambda _: robot)
    monkeypatch.setattr(host_runtime, "TelemetryMonitor", lambda **_: monitor)
    with pytest.raises(RuntimeError, match="sensor setup"):
        host_runtime._run_session("local", channel=Mock())
    robot.connect.assert_called_once_with(calibrate=False)
    robot.disconnect.assert_called_once()
    monitor.stop.assert_called_once()
    assert robot.stop_motion.call_count == 2


def test_cloud_codec_preserves_deadlines_for_json_and_raw(monkeypatch):
    import lerobot_robot_sourccey.robots.sourccey.modules.websocket_relay.codec as codec_module

    monkeypatch.setattr(codec_module.time, "time", lambda: 100)
    codec = RelayCodec()
    command = {"action": {"x.vel": 0.5}, "expires_at_unix_ms": 100300}
    encoded, error = codec.encode_action(command)
    assert error is None
    assert codec.encode_action(
        {"raw_protobuf_b64": base64.b64encode(encoded).decode()}
    ) == (encoded, None)
    assert (
        codec.encode_action({"action": {"x.vel": 1}})[1] == "missing_command_deadline"
    )
    assert (
        codec.encode_action({**command, "expires_at_unix_ms": 99999})[1]
        == "expired_command"
    )
    assert codec.encode_action({"raw_protobuf_b64": "???"})[0] is None
    assert (
        codec.encode_action(
            {"input": {"axes": {"x": "bad"}}, "expires_at_unix_ms": 100300}
        )[0]
        is None
    )


def test_cloud_deadline_stops_without_waiting_for_a_full_watchdog(session):
    gate, robot, clock = session
    assert gate.accept(("cloud", "first"), packet(robot, deadline=100100))
    clock.now = 100.101
    with pytest.raises(SessionEnded):
        gate.tick("first")
    robot.stop_motion.assert_called_once()


def test_pending_cloud_stop_cannot_be_replaced_by_later_motion(session):
    _, robot, _ = session
    inbox = RelayMailbox()
    inbox.state("first", True)
    stop = packet(robot, {"stop_motion": True}, deadline=100300)
    assert inbox.command("first", stop)
    assert not inbox.command("first", packet(robot, deadline=100300))
    assert inbox.take_command() == ("first", ("first", stop))


def test_stopped_wheels_do_not_end_an_active_arm_session(session):
    gate, robot, clock = session
    gate.accept(("lan", None), packet(robot))
    gate.accept(("lan", None), packet(robot, {"x.vel": 0, "y.vel": 0, "theta.vel": 0}))
    for _ in range(10):
        clock.now += 0.1
        gate.accept(("lan", None), packet(robot, {"left_shoulder_pan.pos": 10}))
    gate.tick()
    robot.stop_motion.assert_called_once()  # The neutral release itself stops motion.
    assert not gate.closed


def test_partial_zero_does_not_clear_another_moving_axis_lease(session):
    gate, robot, clock = session
    gate.accept(("lan", None), packet(robot, {"x.vel": 1, "y.vel": 1}))
    gate.accept(("lan", None), packet(robot, {"x.vel": 0}))
    clock.now += 0.51
    with pytest.raises(SessionEnded):
        gate.tick()


@pytest.mark.parametrize("key", ["wa", "wd", "sa", "sd"])
def test_diagonal_local_inputs_keep_the_same_short_lived_lease(key):
    hold = LocalHold()
    hold.accept([key, 1.3, 1, 0, True], 1)
    assert hold.current(1.2) == key
    assert hold.current(1.31) == ""
    hold.accept([key, 1.6, 1, 0, False], 1.4)
    assert hold.current(1.4) == ""


def test_neutral_release_stops_without_disarming_and_can_move_again(session):
    gate, robot, clock = session
    assert gate.accept(("lan", None), packet(robot, {"x.vel": 1, "z.pos": 20}))
    clock.now += 0.1
    neutral = {"x.vel": 0, "y.vel": 0, "theta.vel": 0}
    assert gate.accept(("lan", None), packet(robot, neutral))
    robot.stop_motion.assert_called_once()
    assert gate.deadline == float("inf")
    clock.now += 10
    gate.tick()
    assert not gate.closed
    assert not gate.accept(("cloud", "other"), packet(robot, deadline=110300))
    assert gate.accept(("lan", None), packet(robot))
    clock.now += 0.6
    with pytest.raises(SessionEnded, match="timed out"):
        gate.tick()


@pytest.mark.parametrize("action", [
    {"x.vel": 0},
    {"x.vel": 0, "y.vel": 0, "theta.vel": 0, "z.pos": 20},
])
def test_partial_or_mixed_zero_commands_do_not_release_lift_watchdog(session, action):
    gate, robot, clock = session
    gate.accept(("lan", None), packet(robot, {"z.pos": 20}))
    clock.now += 0.4
    gate.accept(("lan", None), packet(robot, action))
    clock.now += 0.6
    with pytest.raises(SessionEnded):
        gate.tick()


def test_late_neutral_release_cannot_revive_expired_control(session):
    gate, robot, clock = session
    gate.accept(("lan", None), packet(robot))
    clock.now += 0.6
    with pytest.raises(SessionEnded):
        gate.accept(("lan", None), packet(robot, {"x.vel": 0, "y.vel": 0, "theta.vel": 0}))
    assert gate.closed
