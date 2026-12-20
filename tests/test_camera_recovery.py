"""Hotplug through the observation host, using simulated devices only."""

import time
from threading import Event, Thread
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

from lerobot_robot_sourccey.robots.sourccey import camera_recovery, observations


@pytest.fixture
def session(monkeypatch):
    clock = SimpleNamespace(now=0.0)
    monkeypatch.setattr(camera_recovery, "monotonic", lambda: clock.now)
    monkeypatch.setattr(observations, "ServoProbe", lambda _: Mock())
    cameras = {"left": Mock(), "right": Mock()}
    monkeypatch.setattr(observations, "make_cameras_from_configs", lambda _: cameras)
    robot = observations.ObservationRobot(SimpleNamespace(cameras={}))
    try:
        yield robot, cameras["left"], clock
    finally:
        robot.disconnect()


def wait_for(robot, predicate):
    deadline = time.monotonic() + 3
    while time.monotonic() < deadline:
        obs = robot.get_observation()
        assert "right" in obs
        if predicate(obs):
            return
        time.sleep(0.005)
    pytest.fail(f"Camera state did not converge: {robot._camera_health}")


def test_missing_at_start_then_busy_before_first_frame(session):
    robot, left, clock = session
    left.connect.side_effect = [OSError("absent"), OSError("busy"), None]
    left.read_latest.return_value = "new video node"
    robot.connect()
    for _ in range(10):
        assert "left" not in robot.get_observation()
    left.connect.assert_called_once()
    left.read_latest.assert_not_called()
    clock.now = 3
    wait_for(robot, lambda _: robot._camera_health["left"].get("error") == "busy")
    assert not robot._camera_health["left"]["healthy"]
    assert "left" not in robot.get_observation()
    assert left.connect.call_count == 2
    clock.now = 6
    wait_for(robot, lambda obs: obs.get("left") == "new video node")
    assert robot._camera_health["left"]["healthy"]
    robot.disconnect()
    left.disconnect.assert_called_once()


def test_usb_alias_is_checked_again_after_removal(session, monkeypatch):
    robot, left, clock = session
    left.index_or_path = "/dev/cameraWristLeft"
    present = True
    monkeypatch.setattr(camera_recovery, "exists", lambda path: present)
    robot.connect()
    assert "left" in robot.get_observation()
    present = False
    left.read_latest.side_effect = OSError("unplugged")
    robot.get_observation()
    clock.now = 1
    wait_for(robot, lambda _: "absent" in robot._camera_health["left"].get("error", ""))
    left.disconnect.assert_called_once()
    left.connect.assert_called_once()
    present = True
    left.read_latest.side_effect = None
    clock.now = 4
    wait_for(robot, lambda obs: "left" in obs)
    assert left.connect.call_count == 2


def test_short_read_failure_does_not_cycle_usb(session):
    robot, left, clock = session
    robot.connect()
    left.read_latest.side_effect = [TimeoutError(), "fresh", RuntimeError(), "fresh"]
    for now in (0, 3):
        clock.now = now
        assert "left" not in robot.get_observation()
        assert not robot._camera_health["left"]["healthy"]
        clock.now += 0.1
        assert robot.get_observation()["left"] == "fresh"
    left.disconnect.assert_not_called()
    left.connect.assert_called_once()


def test_stalled_reopen_does_not_block_other_camera_or_change_control(session):
    robot, left, clock = session
    robot.connect()
    assert "left" in robot.get_observation()
    started, release = Event(), Event()

    def reopen():
        started.set()
        assert release.wait(3)

    left.connect.side_effect = reopen
    left.read_latest.side_effect = RuntimeError("reader thread exited")
    try:
        assert "left" not in robot.get_observation()
        clock.now = 1
        robot.get_observation()
        assert started.wait(2)
        clock.now = 10
        for _ in range(5):
            assert set(robot.get_observation()) == {"right"}
        assert not robot._camera_health["left"]["healthy"]
        assert left.connect.call_count == 2
        left.disconnect.assert_called_once()
        robot.cameras["right"].disconnect.assert_not_called()
        assert not robot.actions_enabled
        robot.servo_probe.stop.assert_not_called()
    finally:
        release.set()
    left.read_latest.side_effect = [None, "fresh"]
    wait_for(
        robot, lambda _: robot._camera_health["left"].get("error") == "No camera frame"
    )
    assert not robot._camera_health["left"]["healthy"]
    assert robot.get_observation()["left"] == "fresh"
    assert robot._camera_health["left"]["healthy"]


def test_shutdown_during_recovery_closes_reopened_device(session):
    robot, left, clock = session
    robot.connect()
    started, release = Event(), Event()

    def reopen():
        started.set()
        assert release.wait(3)

    left.connect.side_effect = reopen
    left.read_latest.side_effect = OSError("removed")
    robot.get_observation()
    clock.now = 1
    robot.get_observation()
    assert started.wait(2)
    stopped = Event()
    robot.servo_probe.stop.side_effect = stopped.set
    shutdown = Thread(target=robot.disconnect)
    shutdown.start()
    try:
        assert stopped.wait(2)
        left.disconnect.assert_called_once()
    finally:
        release.set()
        shutdown.join(3)
    assert not shutdown.is_alive()
    assert left.disconnect.call_count == 2
    assert robot.get_observation() == {}
