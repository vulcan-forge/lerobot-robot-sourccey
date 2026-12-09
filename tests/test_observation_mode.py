from contextlib import ExitStack
from unittest.mock import Mock

import numpy as np
import pytest

from lerobot_robot_sourccey.robots.protobuf.generated import sourccey_pb2
from lerobot_robot_sourccey.robots.sourccey import host_runtime, observations
from lerobot_robot_sourccey.robots.sourccey.config_sourccey import (
    SourcceyConfig,
    SourcceyHostConfig,
)
from lerobot_robot_sourccey.robots.sourccey.host_control import RelayMailbox


def test_viewing_does_not_construct_motors_and_camera_failure_is_unknown(monkeypatch):
    camera, motor = Mock(), Mock()
    camera.read_latest.return_value = np.zeros((2, 2, 3), dtype=np.uint8)
    monkeypatch.setattr(
        observations, "make_cameras_from_configs", lambda _: {"front": camera}
    )
    monkeypatch.setattr(observations, "Sourccey", motor)
    robot = observations.ObservationRobot(SourcceyConfig(cameras={}))
    robot.connect()
    assert robot.get_observation()["front"].shape == (2, 2, 3)
    assert not robot.actions_enabled
    assert not robot.control_capabilities()["base_ready"]
    assert robot.send_action({"x.vel": 1}) == {}
    robot.stop_motion()
    motor.assert_not_called()
    camera.read_latest.side_effect = RuntimeError("camera unplugged")
    assert robot.get_observation() == {}
    assert not robot._camera_health["front"]["healthy"]
    robot.disconnect()
    camera.disconnect.assert_called_once()


def test_observation_host_discards_early_actions_and_keeps_streaming_after_timeout(
    monkeypatch,
):
    camera, controller = Mock(), Mock()
    camera.read_latest.return_value = np.zeros((2, 2, 3), dtype=np.uint8)
    controller.control_capabilities.return_value = {
        "base_ready": True,
        "lift_ready": False,
        "arms": {side: {"ready": True} for side in ("left", "right")},
    }
    controller.get_observation.return_value = {"x.vel": 0.0}
    monkeypatch.setattr(
        observations, "make_cameras_from_configs", lambda _: {"front": camera}
    )
    factory = Mock(return_value=controller)
    monkeypatch.setattr(observations, "Sourccey", factory)
    robot = observations.ObservationRobot(SourcceyConfig(cameras={}))
    robot.connect()
    inbox, host = RelayMailbox(), Mock()
    host.event_channel = None
    host.zmq_observation_socket.poll.return_value = False
    packet = robot.protobuf_converter.action_to_protobuf(
        {"x.vel": 0.4}
    ).SerializeToString()
    host.zmq_cmd_socket.recv.return_value = packet
    channel = Mock()
    channel.recv.side_effect = [
        BlockingIOError(),
        b'{"actions":true,"request_id":"enable-1"}',
        BlockingIOError(),
        BlockingIOError(),
        BlockingIOError(),
    ]
    now = [100.0]
    states = []
    monkeypatch.setattr(host_runtime.time, "monotonic", lambda: now[0])

    def sleep(_):
        now[0] += 0.11
        if len(states) == 5:
            raise KeyboardInterrupt

    monkeypatch.setattr(host_runtime.time, "sleep", sleep)
    monkeypatch.setattr(host_runtime, "SourcceyHost", lambda _: host)
    monkeypatch.setattr(host_runtime, "RelayMailbox", lambda: inbox)
    monkeypatch.setattr(host_runtime, "start_relay", lambda *a, **kw: None)
    save = inbox.observation

    def record(raw, status):
        import json

        states.append(
            (sourccey_pb2.SourcceyRobotState.FromString(raw), json.loads(status))
        )
        save(raw, status)

    inbox.observation = record
    monitor = Mock(snapshot=lambda: {"battery": {"healthy": False}})
    with ExitStack() as stack, pytest.raises(KeyboardInterrupt):
        host_runtime.remote(
            robot,
            SourcceyHostConfig(watchdog_timeout_ms=50),
            monitor,
            stack,
            control_channel=channel,
            observation_only=True,
        )
    # The first action before enabling, and the action buffered during enabling, never execute.
    assert controller.send_action.call_count == 1
    assert controller.send_action.call_args.args[0] == {"x.vel": pytest.approx(0.4)}
    assert [v[1]["telemetry"]["control"]["actions_enabled"] for v in states] == [
        False,
        True,
        True,
        False,
        False,
    ]
    assert [status["telemetry"]["control"]["request_id"] for _, status in states] == [
        None,
        "enable-1",
        "enable-1",
        "enable-1",
        "enable-1",
    ]
    assert all(len(state.cameras) == 1 for state, _ in states)
    assert not states[0][0].HasField("base_velocity")
    assert not states[-1][0].HasField("left_arm_joints")
    controller.disconnect.assert_called_once()
    factory.assert_called_once()
    # Events stay independently available to this authenticated viewer without a motor lease.
    inbox.state("viewer", True)
    assert inbox.events_authorized("viewer")
    assert not inbox.events_authorized("other")
    robot.disconnect()


def test_partial_motor_connect_failure_closes_connected_devices():
    from lerobot_robot_sourccey.robots.sourccey.sourccey import Sourccey

    robot = object.__new__(Sourccey)
    robot.left_arm = Mock(is_connected=True)
    robot.right_arm = Mock(is_connected=False)
    robot.z_actuator = Mock()
    robot.dc_motors_controller = Mock()
    robot.stop_motion = Mock(side_effect=RuntimeError("partial driver"))
    camera = Mock()
    robot.cameras = {"front": camera}
    robot._connected_cameras = {"front"}
    robot.disconnect()
    robot.left_arm.disconnect.assert_called_once()
    robot.right_arm.disconnect.assert_not_called()
    robot.dc_motors_controller.disconnect.assert_called_once()
    robot.z_actuator.disconnect.assert_called_once()
    camera.disconnect.assert_called_once()


def run_manual_frames(monkeypatch, inputs, network=None):
    """Exercise the real observation loop and desktop mapper with simulated devices."""
    import json

    import zmq

    controller = Mock()
    controller.control_capabilities.return_value = {
        "base_ready": True,
        "lift_ready": True,
        "arms": {side: {"ready": True} for side in ("left", "right")},
    }
    controller.z_actuator.read_position.return_value = 0.0
    controller.get_observation.return_value = {"x.vel": 0.0}
    monkeypatch.setattr(observations, "make_cameras_from_configs", lambda _: {})
    monkeypatch.setattr(observations, "Sourccey", lambda _: controller)
    robot = observations.ObservationRobot(SourcceyConfig(cameras={}))
    host, channel = Mock(), Mock()
    host.event_channel = None
    host.zmq_observation_socket.poll.return_value = False
    frame = [0]
    now = lambda: 100.0 + frame[0] * 0.11
    monkeypatch.setattr(host_runtime.time, "monotonic", now)
    monkeypatch.setattr(host_runtime.time, "time", now)
    commands, stops, statuses = [], [], []
    controller.send_action.side_effect = lambda action: (
        commands.append((frame[0], action)) or True
    )
    controller.stop_motion.side_effect = lambda: stops.append(frame[0])

    def receive(_):
        item = inputs[frame[0]]
        if item is None:
            raise BlockingIOError
        if isinstance(item, tuple):
            key, press, begin, duration = item
            item = [key, now() + duration, press, 0, begin]
        return json.dumps(item).encode()

    channel.recv.side_effect = receive
    mailbox = RelayMailbox()
    if network == "cloud":
        mailbox.state("viewer", True)

    def network_packet(*_):
        packet = robot.protobuf_converter.action_to_protobuf({"x.vel": 0.123})
        if network == "cloud":
            packet.expires_at_unix_ms = int((now() + 0.3) * 1000)
            mailbox.command("viewer", packet.SerializeToString())
        elif network == "lan":
            return packet.SerializeToString()
        raise zmq.Again

    host.zmq_cmd_socket.recv.side_effect = network_packet
    monkeypatch.setattr(host_runtime, "RelayMailbox", lambda: mailbox)
    monkeypatch.setattr(host_runtime, "SourcceyHost", lambda _: host)
    monkeypatch.setattr(host_runtime, "start_relay", lambda *a, **kw: None)

    def sleep(_):
        statuses.append((robot.actions_enabled, mailbox._owner))
        frame[0] += 1
        if frame[0] == len(inputs):
            raise KeyboardInterrupt

    monkeypatch.setattr(host_runtime.time, "sleep", sleep)
    with ExitStack() as stack, pytest.raises(KeyboardInterrupt):
        host_runtime.remote(
            robot,
            SourcceyHostConfig(),
            Mock(snapshot=dict),
            stack,
            control_channel=channel,
            observation_only=True,
        )
    robot.disconnect()
    return commands, stops, statuses


@pytest.mark.parametrize("source", ["lan", "cloud"])
def test_kiosk_owns_session_and_cannot_be_overwritten_by_network(monkeypatch, source):
    commands, stops, statuses = run_manual_frames(
        monkeypatch,
        [
            {"actions": True},
            ("w", 1, True, 0.3),
            ("w", 1, False, 0.3),
            ("", 1, False, 0.3),
            None,
            {"actions": False},
            {"actions": True},
            None,
            None,
        ],
        network=source,
    )
    assert [frame for frame, _ in commands] == [1, 2, 7, 8]
    assert commands[0][1]["x.vel"] == pytest.approx(0.8)
    assert commands[-1][1]["x.vel"] == pytest.approx(0.123)
    assert 3 in stops
    assert all(owner == ("kiosk", None) for _, owner in statuses[1:5])
    assert not statuses[5][0]


def test_workstation_owner_rejects_touchscreen_input(monkeypatch):
    commands, _, statuses = run_manual_frames(
        monkeypatch,
        [
            {"actions": True},
            None,
            ("q", 1, True, 0.3),
            None,
        ],
        network="lan",
    )
    assert len(commands) == 3
    assert all(command == {"x.vel": pytest.approx(0.123)} for _, command in commands)
    assert all(owner == ("lan", None) for _, owner in statuses[1:])


def test_kiosk_release_expiry_and_lift_do_not_replay_or_open_another_host(monkeypatch):
    commands, stops, statuses = run_manual_frames(
        monkeypatch,
        [
            ("w", 1, True, 0.3),  # disabled: discarded
            {"actions": True},
            ("w", 2, True, 0.15),
            None,
            None,
            ("w", 2, False, 0.3),  # expired press cannot resume
            ("q", 3, True, 0.3),
            ("e", 4, True, 0.3),
            ("", 4, False, 0.3),
            {"actions": False},
            ("w", 5, True, 0.3),
            {"actions": True},
            None,
        ],
    )
    assert [frame for frame, _ in commands] == [2, 3, 6, 7]
    assert 4 in stops and 8 in stops
    assert all(
        set(action) == {"z.pos"} for frame, action in commands if frame in (6, 7)
    )
    assert statuses[-1] == (True, None)
