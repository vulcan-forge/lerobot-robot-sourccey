"""Offline only: fake player and loopback ephemeral event sockets, no robot."""

import time
import sqlite3

import pytest
import zmq

from lerobot_robot_sourccey.robots.sourccey.modules.events import (
    AudioEventReceiver, AudioPolicy, EventChannel, EventChannelConfig, EventClient,
)
from lerobot_robot_sourccey.robots.sourccey.config_sourccey import SourcceyHostConfig


def event(request="r1", operation="speak_text", **changes):
    command = dict(operation=operation, device_id="speaker")
    if operation == "speak_text":
        command.update(text="Hello world", max_duration_ms=100)
    elif operation == "play_audio":
        command.update(artifact_id="clip", max_duration_ms=100)
    result = dict(schema_version=2, kind="audio_event", session_id="session", request_id=request,
                  robot_id="robot", profile_id="profile", ttl_ms=200, command=command)
    result.update(changes)
    return result


def policy():
    return AudioPolicy("session", "robot", "profile", frozenset({"speaker", "other"}),
                       frozenset({"speaker"}), frozenset({"clip"}))


class Player:
    def __init__(self):
        self.started = []
        self.cancelled = 0
        self.status = None
        self.can_cancel = True

    def start(self, command):
        self.started.append(command)

    def poll(self):
        return self.status

    def cancel(self):
        self.cancelled += 1
        return self.can_cancel


@pytest.fixture
def receiver():
    now = [1000]
    results = []
    player = Player()
    runtime = AudioEventReceiver(policy(), executor=player, clock=lambda: now[0], emit=results.append)
    yield runtime, player, now, results
    runtime.close()


def test_retry_conflict_and_completed_replay(receiver):
    runtime, player, _, results = receiver
    original = event()
    queued = runtime.submit(original)
    assert queued["status"] == "queued"
    assert runtime.submit(event()) == queued
    conflict = event()
    conflict["command"]["text"] = "Different"
    assert runtime.submit(conflict)["status"] == "rejected"
    # Caller mutation cannot change what will execute.
    original["command"]["text"] = "Mutated"
    runtime.tick()
    assert player.started[0]["text"] == "Hello world"
    assert runtime.submit(event())["status"] == "playing"
    player.status = "completed"
    runtime.tick()
    completed = runtime.submit(event())
    assert completed["status"] == "completed"
    runtime.tick()
    assert runtime.submit(event()) == completed
    assert len(player.started) == 1
    assert [r["status"] for r in results] == ["queued", "playing", "completed"]


def test_same_connection_retry_does_not_rewrite_ledger(receiver):
    runtime, _, _, _ = receiver
    original = runtime.submit(event(), route=b"client-1")
    changes = runtime.db.total_changes
    assert runtime.submit(event(), route=b"client-1") == original
    assert runtime.db.total_changes == changes
    assert runtime.submit(event(), route=b"client-2") == original
    assert runtime.db.total_changes == changes + 1


def test_queue_bounds_and_priority_stop(receiver):
    runtime, player, _, _ = receiver
    runtime.submit(event("active"))
    runtime.tick()
    for i in range(4):
        assert runtime.submit(event(str(i)))["status"] == "queued"
    assert runtime.submit(event("overflow"))["status"] == "rejected"
    assert runtime.submit(event("stop", "stop_playback"))["status"] == "completed"
    assert player.cancelled == 1
    for request in ["active", "0", "1", "2", "3"]:
        assert runtime.submit(event(request))["status"] == "cancelled"
    runtime.tick()
    assert len(player.started) == 1


def test_expiry_first_receipt_and_deadline(receiver):
    runtime, player, now, _ = receiver
    runtime.submit(event("first"))
    runtime.tick()
    waiting = event("waiting", ttl_ms=20)
    runtime.submit(waiting)
    now[0] += 19
    assert runtime.submit(waiting)["status"] == "queued"
    now[0] += 1
    runtime.tick()
    assert runtime.submit(waiting)["status"] == "expired"
    now[0] = 1100
    player.status = "completed"  # Completion at/after the deadline is not success.
    runtime.tick()
    assert runtime.submit(event("first"))["status"] == "failed"
    assert len(player.started) == 1


def test_uncertain_cancel_fences_player(receiver):
    runtime, player, _, _ = receiver
    runtime.submit(event())
    runtime.tick()
    runtime.submit(event("waiting"))
    player.can_cancel = False
    assert runtime.submit(event("stop", "stop_playback"))["status"] == "unknown"
    assert runtime.submit(event())["status"] == "unknown"
    assert runtime.submit(event("waiting"))["status"] == "cancelled"
    assert runtime.submit(event("later"))["status"] == "rejected"
    runtime.tick()
    assert len(player.started) == 1


def test_stop_targets_one_device(receiver):
    runtime, player, _, _ = receiver
    runtime.submit(event())
    runtime.tick()
    other = event("other", "play_audio")
    other["command"]["device_id"] = "other"
    runtime.submit(other)
    runtime.submit(event("stop", "stop_playback"))
    assert runtime.submit(other)["status"] == "queued"
    runtime.tick()
    assert len(player.started) == 2


@pytest.mark.parametrize("mutation", [
    lambda e: e.update(schema_version=True),
    lambda e: e.update(extra="field"),
    lambda e: e.update(ttl_ms=True),
    lambda e: e.update(ttl_ms=60001),
    lambda e: e.update(session_id="inactive"),
    lambda e: e.update(robot_id="other"),
    lambda e: e.update(profile_id="other"),
    lambda e: e["command"].update(text=" \t\n"),
    lambda e: e["command"].update(text="a" * 501),
    lambda e: e["command"].update(text="bad\rtext"),
    lambda e: e["command"].update(text="bad\x80text"),
    lambda e: e["command"].update(device_id="other"),
    lambda e: e["command"].update(operation="shell"),
    lambda e: e["command"].update(operation=[]),
    lambda e: e["command"].update(max_duration_ms=False),
    lambda e: e["command"].update(url="https://untrusted"),
])
def test_invalid_events_never_execute(receiver, mutation):
    runtime, player, _, _ = receiver
    invalid = event()
    mutation(invalid)
    assert runtime.submit(invalid)["status"] == "rejected"
    runtime.tick()
    assert player.started == []


def test_play_audio_requires_artifact_authorization(receiver):
    runtime, player, _, _ = receiver
    invalid = event("bad", "play_audio")
    invalid["command"]["artifact_id"] = "unauthorized"
    assert runtime.submit(invalid)["status"] == "rejected"
    assert runtime.submit(event(operation="play_audio"))["status"] == "queued"
    runtime.tick()
    assert player.started[0]["artifact_id"] == "clip"


def test_no_executor_does_not_claim_playback():
    runtime = AudioEventReceiver(policy())
    try:
        assert runtime.submit(event())["status"] == "rejected"
        assert runtime.submit(event("audio", "play_audio"))["status"] == "rejected"
    finally:
        runtime.close()


@pytest.mark.parametrize("failure", ["start", "poll"])
def test_executor_failures_cancel_instead_of_completing(receiver, failure):
    runtime, player, _, _ = receiver

    def broken(*args):
        raise RuntimeError("fake executor failure")

    setattr(player, failure, broken)
    runtime.submit(event())
    runtime.tick()
    runtime.tick()
    assert runtime.submit(event())["status"] == "failed"
    assert player.cancelled == 1


def test_shutdown_cancels_active_and_pending(receiver):
    runtime, player, _, results = receiver
    runtime.submit(event())
    runtime.tick()
    runtime.submit(event("waiting"))
    runtime._stop()
    assert player.cancelled == 1
    cancelled = {r["request_id"] for r in results if r["status"] == "cancelled"}
    assert cancelled == {"r1", "waiting"}


def test_ledger_failure_still_stops_player(receiver, monkeypatch):
    runtime, player, _, _ = receiver
    runtime.submit(event())
    runtime.tick()
    runtime.submit(event("waiting"))

    def disk_failure(*args, **kwargs):
        raise sqlite3.OperationalError("simulated disk failure")

    with monkeypatch.context() as patch:
        patch.setattr(runtime, "_record", disk_failure)
        with pytest.raises(sqlite3.OperationalError):
            runtime._stop()
    assert player.cancelled == 1
    assert runtime.active is None


def test_restart_never_replays_uncertain_or_completed_requests(tmp_path):
    path = str(tmp_path / "ledger.sqlite")
    runtime = AudioEventReceiver(policy(), executor=Player(), ledger_path=path)
    runtime.submit(event("queued"))
    # Simulate abrupt process loss, without graceful cancellation.
    runtime.db.close()
    player = Player()
    runtime = AudioEventReceiver(policy(), executor=player, ledger_path=path)
    try:
        assert runtime.submit(event("queued"))["status"] == "unknown"
        runtime.tick()
        assert not player.started
        runtime.submit(event("playing"))
        runtime.tick()
        runtime.db.close()
        runtime = AudioEventReceiver(policy(), executor=Player(), ledger_path=path)
        assert runtime.submit(event("playing"))["status"] == "unknown"
    finally:
        runtime.close()


def test_completed_results_and_uncertain_player_survive_restart(tmp_path):
    path = str(tmp_path / "ledger.sqlite")
    player = Player()
    runtime = AudioEventReceiver(policy(), executor=player, ledger_path=path)
    runtime.submit(event("done"))
    runtime.tick()
    player.status = "completed"
    runtime.tick()
    completed = runtime.submit(event("done"))
    player.status = None
    runtime.submit(event("uncertain"))
    runtime.tick()
    runtime.db.close()
    player = Player()
    player.can_cancel = False
    runtime = AudioEventReceiver(policy(), executor=player, ledger_path=path)
    try:
        assert runtime.submit(event("done")) == completed
        assert runtime.submit(event("uncertain"))["status"] == "unknown"
        assert runtime.submit(event("new"))["status"] == "rejected"
        assert player.cancelled == 1
        runtime.tick()
        assert not player.started
    finally:
        runtime.close()


def test_live_executor_channel_requires_durable_ledger():
    with pytest.raises(ValueError, match="persistent ledger"):
        EventChannel("tcp://127.0.0.1:*", policy(), executor=Player())


def send_when_connected(client, payload):
    assert client.socket.poll(1000, zmq.POLLOUT)
    client.send(payload)


def receive_status(client, status):
    deadline = time.monotonic() + 2
    while time.monotonic() < deadline:
        result = client.recv(50)
        if result and result["status"] == status:
            return result
    pytest.fail(f"No {status} result received")


def test_transport_reconnect_acknowledgments_and_independent_worker(tmp_path):
    player = Player()
    channel = EventChannel("tcp://127.0.0.1:*", policy(), executor=player,
                           ledger_path=str(tmp_path / "events.sqlite"))
    channel.start()
    client = EventClient(channel.endpoint)
    try:
        send_when_connected(client, event())
        assert receive_status(client, "queued")["request_id"] == "r1"
        receive_status(client, "playing")
        client.close()
        client = EventClient(channel.endpoint)
        send_when_connected(client, event())
        receive_status(client, "playing")
        send_when_connected(client, event("stop", "stop_playback"))
        receive_status(client, "cancelled")
        assert receive_status(client, "completed")["request_id"] == "stop"
        assert len(player.started) == 1
    finally:
        client.close()
        channel.close()
    assert channel.error is None


def test_malformed_json_does_not_kill_channel():
    channel = EventChannel("tcp://127.0.0.1:*", policy())
    channel.start()
    client = EventClient(channel.endpoint)
    try:
        assert client.socket.poll(1000, zmq.POLLOUT)
        for payload in [b"not json", b'{"request_id":"a","request_id":"b"}', b"NaN", b"[]"]:
            client.socket.send(payload)
            receive_status(client, "rejected")
        send_when_connected(client, event())
        assert "executor unavailable" in receive_status(client, "rejected")["detail"]
    finally:
        client.close()
        channel.close()
    assert channel.error is None


def test_ports_remain_compatible_and_events_are_opt_in():
    config = SourcceyHostConfig()
    assert (config.port_zmq_cmd, config.port_zmq_observations) == (5555, 5556)
    assert config.port_zmq_text_in == 5557
    assert not hasattr(config, "port_zmq_text_out")
    assert not hasattr(config, "port_zmq_audio")
    assert config.port_zmq_events is None
    assert not config.events.enabled


def test_host_event_lifecycle_without_robot():
    from lerobot_robot_sourccey.robots.sourccey.sourccey_host import SourcceyHost

    config = SourcceyHostConfig(port_zmq_cmd=0, port_zmq_observations=0, port_zmq_events=0,
                               events=EventChannelConfig(enabled=True, session_id="session",
                                                         robot_id="robot", profile_id="profile",
                                                         speakers=("speaker",),
                                                         text_to_speech_speakers=("speaker",)))
    host = SourcceyHost(config)
    assert host.zmq_observation_socket.getsockopt(zmq.SNDHWM) == 1
    assert host.zmq_observation_socket.getsockopt(zmq.SNDBUF) == 64 * 1024
    assert host.zmq_observation_socket.getsockopt(zmq.CONFLATE) == 0
    channel = host.event_channel
    client = EventClient(channel.endpoint)
    try:
        send_when_connected(client, event())
        receive_status(client, "rejected")
    finally:
        client.close()
        host.disconnect()
    assert not channel.thread.is_alive()
    assert channel.error is None


@pytest.mark.parametrize('addresses', ['127.0.0.1', ['*'], ['127.0.0.0/8'], ['localhost'], [123]])
def test_event_peer_filter_requires_exact_addresses(addresses):
    with pytest.raises(ValueError):
        EventChannelConfig(allowed_peer_addresses=addresses)


def test_event_peer_filter_allows_only_the_configured_client():
    import socket

    config = EventChannelConfig(enabled=True, session_id='session', robot_id='robot', profile_id='profile',
                               allowed_peer_addresses=['127.0.0.1'])
    assert config.allowed_peer_addresses == ['127.0.0.1']
    channel = EventChannel('tcp://127.0.0.1:*', policy(), allowed_peer_addresses=config.allowed_peer_addresses)
    channel.start()
    client = EventClient(channel.endpoint)
    rejected_context = zmq.Context()
    rejected = rejected_context.socket(zmq.DEALER)
    rejected.setsockopt(zmq.LINGER, 0)
    rejected.setsockopt(zmq.IMMEDIATE, 1)
    # A second loopback source is reachable, but is outside the exact allowlist.
    port = int(channel.endpoint.rsplit(':', 1)[1])
    rejected.connect(f'tcp://127.0.0.2;127.0.0.1:{port}')
    try:
        send_when_connected(client, event())
        receive_status(client, 'rejected')  # Authorized transport, no executor configured.
        assert not rejected.poll(600, zmq.POLLOUT)
    finally:
        rejected.close(0)
        rejected_context.term()
        client.close()
        channel.close()
    assert channel.error is None
