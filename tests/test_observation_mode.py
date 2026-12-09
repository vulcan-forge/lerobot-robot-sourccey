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
        b'{"actions":true}',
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
