"""Real Unix/ZMQ wakeups with simulated devices and a deliberately slow cadence."""

import json
import math
import socket
import threading
import time
import uuid
from contextlib import ExitStack, contextmanager
from types import SimpleNamespace

import pytest
import zmq

from lerobot_robot_sourccey.robots.protobuf.sourccey_protobuf import SourcceyProtobuf
from lerobot_robot_sourccey.robots.sourccey import host_runtime
from lerobot_robot_sourccey.robots.sourccey.config_sourccey import SourcceyHostConfig
from lerobot_robot_sourccey.robots.sourccey.host_control import RelayMailbox
from lerobot_robot_sourccey.robots.sourccey.host_wake import Cadence, HostWake


class Finished(Exception):
    pass


class Robot:
    def __init__(self):
        self.actions_enabled = False
        self.controller = self
        self.control_error = ""
        self.cameras, self._camera_health = {}, {}
        self.protobuf_converter = SourcceyProtobuf()
        self.z_actuator = SimpleNamespace(read_position=lambda: 0.0)
        self.condition = threading.Condition()
        self.reads, self.writes, self.stops = [], [], []

    def enable_actions(self):
        with self.condition:
            self.actions_enabled = True
            self.condition.notify_all()

    def disable_actions(self):
        self.actions_enabled = False
        self.stop_motion()

    def control_capabilities(self):
        return {
            "base_ready": self.actions_enabled,
            "lift_ready": self.actions_enabled,
            "arms": {
                side: {"ready": self.actions_enabled} for side in ("left", "right")
            },
        }

    def get_observation(self):
        self.reads.append(time.monotonic())
        return {"x.vel": 0.0} if self.actions_enabled else {}

    def send_action(self, action):
        assert self.actions_enabled
        with self.condition:
            self.writes.append((dict(action), threading.get_ident(), len(self.reads)))
            self.condition.notify_all()
        return action

    def update(self):
        pass

    def stop_motion(self):
        with self.condition:
            self.stops.append((threading.get_ident(), len(self.reads)))
            self.condition.notify_all()

    def until(self, predicate):
        with self.condition:
            assert self.condition.wait_for(predicate, 2), (
                "Host did not process input before the test timeout"
            )


@pytest.fixture
def running_host(monkeypatch):
    @contextmanager
    def run():
        context = zmq.Context()
        sender, channel = socket.socketpair(socket.AF_UNIX, socket.SOCK_DGRAM)
        address = "inproc://wake-" + uuid.uuid4().hex
        robot = Robot()
        ready, finished = threading.Event(), threading.Event()
        holders, errors = {}, []

        class Wait(HostWake):
            def wait(self, deadline):
                holders["wake"] = self
                ready.set()
                if finished.is_set():
                    raise Finished
                super().wait(deadline)
                if finished.is_set():
                    raise Finished

        def transport(_):
            commands = context.socket(zmq.PULL)
            commands.bind(address)
            observations = context.socket(zmq.PUSH)
            observations.bind(address + "-observations")
            return SimpleNamespace(
                event_channel=None,
                zmq_cmd_socket=commands,
                zmq_observation_socket=observations,
                disconnect=lambda: (commands.close(0), observations.close(0)),
            )

        def mailbox(**args):
            holders["mailbox"] = RelayMailbox(**args)
            return holders["mailbox"]

        monkeypatch.setattr(host_runtime, "HostWake", Wait)
        monkeypatch.setattr(host_runtime, "SourcceyHost", transport)
        monkeypatch.setattr(host_runtime, "RelayMailbox", mailbox)
        monkeypatch.setattr(host_runtime, "start_relay", lambda *a, **kw: None)

        def host():
            try:
                with ExitStack() as stack:
                    host_runtime.remote(
                        robot,
                        SourcceyHostConfig(max_loop_freq_hz=1),
                        SimpleNamespace(snapshot=dict),
                        stack,
                        control_channel=channel,
                        observation_only=True,
                    )
            except Finished:
                pass
            except Exception as exc:  # noqa: BLE001
                errors.append(exc)
                ready.set()
            finally:
                robot.stop_motion()

        thread = threading.Thread(target=host, name="test-hardware-owner", daemon=True)
        push = context.socket(zmq.PUSH)
        push.setsockopt(zmq.SNDTIMEO, 1000)
        thread.start()
        try:
            assert ready.wait(2)
            assert not errors
            push.connect(address)

            def send(value):
                sender.send(json.dumps(value).encode())

            send({"actions": True, "request_id": "test-enable"})
            robot.until(lambda: robot.actions_enabled)
            yield SimpleNamespace(
                robot=robot,
                send=send,
                lan=push,
                mailbox=holders["mailbox"],
                owner=thread.ident,
            )
        finally:
            finished.set()
            if "wake" in holders:
                holders["wake"].notify()
            thread.join(2)
            assert not thread.is_alive(), "Host failed to leave its interruptible wait"
            push.close(0)
            sender.close()
            channel.close()
            context.term()
            assert not errors

    return run


def command(robot, value=0.4, *, stop=False, deadline=0):
    message = robot.protobuf_converter.action_to_protobuf(
        {"stop_motion": True} if stop else {"x.vel": value}
    )
    message.expires_at_unix_ms = deadline
    return message.SerializeToString()


@pytest.mark.parametrize("source", ["kiosk", "lan", "cloud"])
def test_commands_wake_before_periodic_observation_reads(running_host, source):
    with running_host() as host:
        if source == "kiosk":
            host.send(["w", time.monotonic() + 0.3, 1, 0, True])
        elif source == "lan":
            host.lan.send(command(host.robot))
        else:
            host.mailbox.state("first", True)
            assert host.mailbox.command(
                "first", command(host.robot, deadline=int(time.time() * 1000) + 400)
            )
        host.robot.until(lambda: bool(host.robot.writes))
        action, owner, reads = host.robot.writes[0]
        assert action["x.vel"] == pytest.approx(0.8 if source == "kiosk" else 0.4)
        assert owner == host.owner
        assert reads == 1  # The observation cadence is deliberately only 1 Hz.
        if source == "kiosk":
            count = len(host.robot.writes)
            for _ in range(20):
                host.send(["w", time.monotonic() + 0.3, 1, 0, False])
            host.send(["", time.monotonic() + 0.3, 1, 0, False])
            host.robot.until(lambda: bool(host.robot.stops))
            assert (
                len(host.robot.writes) == count
            )  # Renewals are not extra motor ticks.
        elif source == "lan":
            host.lan.send(command(host.robot, stop=True))
            host.robot.until(lambda: bool(host.robot.stops))
        else:
            host.mailbox.state("first", False)
            host.robot.until(lambda: bool(host.robot.stops))
        assert host.robot.stops[0] == (host.owner, 1)


@pytest.mark.parametrize("source", ["kiosk", "cloud", "lan"])
def test_earliest_expiry_wakes_without_waiting_for_periodic_work(running_host, source):
    with running_host() as host:
        if source == "kiosk":
            host.send(["w", time.monotonic() + 0.06, 1, 0, True])
        elif source == "lan":
            host.lan.send(command(host.robot, deadline=int(time.time() * 1000) + 60))
        else:
            host.mailbox.state("first", True)
            host.mailbox.command(
                "first", command(host.robot, deadline=int(time.time() * 1000) + 60)
            )
        host.robot.until(lambda: bool(host.robot.writes))
        host.robot.until(lambda: bool(host.robot.stops))
        assert host.robot.stops[0] == (host.owner, 1)
        if source == "kiosk":
            count = len(host.robot.writes)
            host.send(["w", time.monotonic() + 0.3, 1, 0, False])
            host.send(["w", time.monotonic() + 0.3, 2, 0, True])
            host.robot.until(lambda: len(host.robot.writes) > count)
            assert len(host.robot.writes) == count + 1  # Only the fresh press resumes.


def test_nonowner_commands_cannot_renew_owner_deadline(running_host):
    with running_host() as host:
        host.mailbox.state("first", True)
        host.mailbox.command(
            "first", command(host.robot, deadline=int(time.time() * 1000) + 60)
        )
        host.robot.until(lambda: bool(host.robot.writes))
        for _ in range(30):
            host.lan.send(command(host.robot, value=0.9))
        host.robot.until(lambda: bool(host.robot.stops))
        assert len(host.robot.writes) == 1
        assert host.robot.stops[0] == (host.owner, 1)


def test_wake_notifications_coalesce_and_remain_usable_after_draining():
    wake = HostWake()
    try:
        for _ in range(10000):
            wake.notify()
        assert wake._poller.poll(0)
        wake.wait(time.monotonic() + 2)
        assert not wake._poller.poll(0)
        wake.notify()
        assert wake._poller.poll(0)
        wake.wait(time.monotonic() + 2)
        assert not wake._poller.poll(0)
    finally:
        wake.close()
    wake.notify()  # A late disconnect callback after shutdown is harmless.


@pytest.mark.parametrize("hz", [0, -1, math.inf, math.nan])
def test_invalid_cadence_is_rejected(hz):
    with pytest.raises(ValueError):
        Cadence(hz)


def test_extra_wakes_never_reset_periodic_deadlines(monkeypatch):
    monkeypatch.setattr(time, "monotonic", lambda: 100)
    cadence = Cadence(30)
    assert cadence.due(100)
    for _ in range(100):
        assert not cadence.due(100.001)
    assert cadence.next == pytest.approx(100 + 1 / 30)
    assert cadence.due(100 + 1 / 30)
    assert cadence.next == pytest.approx(100 + 2 / 30)


def test_watchdog_keeps_acceptance_on_and_only_explicit_stop_disarms(running_host):
    with running_host() as host:
        host.lan.send(command(host.robot, deadline=int(time.time() * 1000) + 60))
        host.robot.until(lambda: bool(host.robot.writes))
        host.robot.until(lambda: bool(host.robot.stops))
        assert host.robot.actions_enabled
        host.lan.send(command(host.robot, value=0.3, deadline=int(time.time() * 1000) + 300))
        host.robot.until(lambda: len(host.robot.writes) == 2)
        assert host.robot.actions_enabled
        host.lan.send(command(host.robot, stop=True))
        host.robot.until(lambda: not host.robot.actions_enabled)
