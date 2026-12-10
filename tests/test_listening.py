"""Synthetic PCM only: no microphone, speaker, model or motor is opened."""

import base64
import json
from pathlib import Path
import struct
import sys
import time

import pytest
import zmq

from lerobot_robot_sourccey.robots.sourccey.modules.events import (
    AudioClient,
    AudioEventReceiver,
    AudioPolicy,
    EventChannel,
    LocalAudioConfig,
)
from lerobot_robot_sourccey.robots.sourccey.modules.events.devices import (
    AudioDevices,
    resolve_device,
)
from lerobot_robot_sourccey.robots.sourccey.modules.events.listening import (
    ListeningCapture,
)


def event(request, operation, **fields):
    return dict(
        schema_version=4,
        kind="audio_event",
        request_id=request,
        session_id="session",
        robot_id="robot",
        profile_id="profile",
        ttl_ms=2000,
        command=dict(operation=operation, **fields),
    )


def synthetic(tmp_path):
    utility = tmp_path / "synthetic-arecord"
    utility.write_text(
        f"#!{sys.executable}\n"
        + """
import os, struct, time
sequence = 0
while True:
    # Fragmented writes exercise exact chunk framing, with identifiable samples.
    data = struct.pack('<1600h', *[(sequence * 1600 + i) % 30000 for i in range(1600)])
    os.write(1, data[:314]); os.write(1, data[314:])
    sequence += 1
    time.sleep(.002)
"""
    )
    utility.chmod(0o700)
    return LocalAudioConfig(
        microphone_allowed=True,
        playback_allowed=True,
        speaker_devices={"speaker": "fake"},
        microphone_devices={"microphone": "fake"},
        arecord_binary=str(utility),
        recording_root=str(tmp_path),
    )


def wait_for(predicate):
    deadline = time.monotonic() + 4
    while time.monotonic() < deadline:
        if predicate():
            return
        time.sleep(0.005)
    pytest.fail("Synthetic worker timed out")


def make_receiver(tmp_path, listening):
    policy = AudioPolicy(
        "session",
        "robot",
        "profile",
        frozenset({"speaker"}),
        frozenset({"speaker"}),
        microphones=frozenset({"microphone"}),
    )
    return AudioEventReceiver(
        policy,
        microphone_allowed=True,
        playback_allowed=True,
        listening=listening,
        ledger_path=str(tmp_path / "ledger.sqlite"),
    )


def test_continuity_bounded_buffer_disable_and_retry(tmp_path):
    stream = ListeningCapture(synthetic(tmp_path))
    runtime = make_receiver(tmp_path, stream)
    try:
        assert not runtime.state()["capturing"]
        enable = event(
            "on", "set_audio_direction", direction="microphone", enabled=True
        )
        runtime.submit(enable)
        assert stream.process is None  # Permission does not start capture.
        start = event("listen", "start_listening", device_id="microphone")
        result = runtime.submit(start)
        assert result["status"] == "completed"
        pid = stream.process.pid
        runtime.submit(
            event(
                "speakers-off-during-capture",
                "set_audio_direction",
                direction="playback",
                enabled=False,
            )
        )
        assert stream.process.pid == pid and runtime.state()["microphone_enabled"]
        wait_for(lambda: stream.status()["next_sequence"] >= 5)
        assert runtime.submit(start) == result and stream.process.pid == pid
        stream_id = result["listening"]["stream_id"]
        first = runtime.submit(
            event("c0", "get_listening_chunk", stream_id=stream_id, after_sequence=-1)
        )["chunk"]
        second = runtime.submit(
            event("c1", "get_listening_chunk", stream_id=stream_id, after_sequence=0)
        )["chunk"]
        assert first["sequence"] == 0 and second["sequence"] == 1
        assert first["gap_chunks"] == second["gap_chunks"] == 0
        samples = struct.unpack(
            "<3200h", base64.b64decode(first["data"]) + base64.b64decode(second["data"])
        )
        assert samples == tuple(range(3200))
        assert (
            second["sample_timestamp_monotonic_ns"]
            - first["sample_timestamp_monotonic_ns"]
            == 100_000_000
        )
        assert (
            runtime.submit(
                event(
                    "speak",
                    "speak_text",
                    device_id="speaker",
                    text="hello",
                    max_duration_ms=1000,
                )
            )["status"]
            == "rejected"
        )
        wait_for(lambda: stream.status()["next_sequence"] > 80)
        assert stream.status()["buffered_chunks"] == 64
        chunk = stream.chunk(stream_id, -1)
        assert chunk["gap_chunks"] > 0 and chunk["dropped_chunks"] > 0
        runtime.submit(
            event("off", "set_audio_direction", direction="microphone", enabled=False)
        )
        assert stream.process is None and not runtime.state()["capturing"]
        assert stream.status()["buffered_chunks"] == 0
        assert (
            runtime.submit(
                event(
                    "c0", "get_listening_chunk", stream_id=stream_id, after_sequence=-1
                )
            )["status"]
            == "rejected"
        )
        runtime.submit(start)
        assert stream.process is None
        runtime.submit(enable)
        assert not runtime.state()[
            "microphone_enabled"
        ]  # Old enable cannot undo disable.
    finally:
        runtime.close()


def test_stop_repeat_stale_sessions_and_persistence(tmp_path):
    stream = ListeningCapture(synthetic(tmp_path))
    runtime = make_receiver(tmp_path, stream)
    try:
        runtime.submit(
            event("on", "set_audio_direction", direction="microphone", enabled=True)
        )
        assert runtime.state()["playback_enabled"]
        for i in range(3):
            start = event(f"start-{i}", "start_listening", device_id="microphone")
            stream_id = runtime.submit(start)["listening"]["stream_id"]
            wait_for(lambda: stream.status()["capturing"])
            stale = event(f"stale-{i}", "stop_listening", stream_id="retired")
            assert (
                runtime.submit(stale)["status"] == "rejected"
                and stream.process is not None
            )
            stale["session_id"] = "retired"
            assert runtime.submit(stale)["status"] == "rejected"
            stop = event(f"stop-{i}", "stop_listening", stream_id=stream_id)
            assert runtime.submit(stop)["status"] == "completed"
            assert runtime.submit(stop)["status"] == "completed"
            assert not runtime.state()["capturing"]
        runtime.submit(
            event(
                "speakers-off",
                "set_audio_direction",
                direction="playback",
                enabled=False,
            )
        )
        assert runtime.state()["microphone_enabled"]
    finally:
        runtime.close()
    restarted = make_receiver(tmp_path, ListeningCapture(synthetic(tmp_path)))
    try:
        assert (
            restarted.state()["microphone_enabled"]
            and not restarted.state()["playback_enabled"]
        )
        assert not restarted.state()["capturing"]
    finally:
        restarted.close()


def test_device_removal_and_shutdown(tmp_path):
    config = synthetic(tmp_path)
    Path(config.arecord_binary).write_text(f"#!{sys.executable}\nraise SystemExit(1)\n")
    stream = ListeningCapture(config)
    try:
        stream.start("microphone", "fake")
        wait_for(lambda: stream.status()["error"] is not None)
        assert not stream.status()["capturing"]
    finally:
        assert stream.stop()


def test_mapping_missing_ambiguous_and_stable_card(tmp_path):
    (tmp_path / "pcm").write_text("00-00: USB: capture 1\n01-00: HDMI: playback 1\n")
    for number, name in ((0, "USB"), (1, "HDMI")):
        (tmp_path / f"card{number}").mkdir()
        (tmp_path / f"card{number}" / "id").write_text(name)
    assert resolve_device("default", "capture", proc=tmp_path) == (
        "plughw:CARD=USB,DEV=0",
        None,
    )
    assert resolve_device("plughw:CARD=USB,DEV=0", "capture", proc=tmp_path)[0]
    assert resolve_device("hw:CARD=Missing,DEV=0", "capture", proc=tmp_path)[0] is None
    with (tmp_path / "pcm").open("a") as file:
        file.write("01-00: Another capture: capture 1\n")
    assert resolve_device("default", "capture", proc=tmp_path)[0] is None
    assert resolve_device("plughw:CARD=USB,DEV=0", "capture", proc=tmp_path)[0]


def test_volume_changes_playback_readback_and_survives_restart(tmp_path, monkeypatch):
    from lerobot_robot_sourccey.robots.sourccey.modules.events import devices

    config = synthetic(tmp_path)
    config.mixer_card, config.mixer_control = "USB", "PCM"
    actual = [52]
    writes = []

    def run(args, **_):
        if "sset" in args:
            actual[0] = int(args[-1][:-1]) // 2 * 2  # Hardware quantizes volume.
            writes.append(args)
        return type(
            "Result", (), {"stdout": f"Mono: Playback 50 [{actual[0]}%] [on]"}
        )()

    monkeypatch.setattr(devices.subprocess, "run", run)
    monkeypatch.setattr(
        devices, "resolve_device", lambda *_: ("plughw:CARD=USB,DEV=0", None)
    )
    monitor = AudioDevices(config)
    try:
        wait_for(lambda: monitor.state()["volume_supported"])
        monitor.volume("volume", "speaker", 75)
        wait_for(lambda: not monitor.state()["volume_pending"])
        assert monitor.result("volume") == "completed"
        assert monitor.state()["volume_percent"] == 74
        assert all("PCM" in args and "Capture" not in args for args in writes)
    finally:
        monitor.close()
    actual[0] = 10
    monitor = AudioDevices(config)
    try:
        wait_for(lambda: actual[0] == 74)
    finally:
        monitor.close()


def test_capture_only_mixer_is_never_written(tmp_path, monkeypatch):
    from lerobot_robot_sourccey.robots.sourccey.modules.events import devices

    config = synthetic(tmp_path)
    config.mixer_card, config.mixer_control = "USB", "Mic"
    commands = []

    def run(args, **_):
        commands.append(args)
        return type("Result", (), {"stdout": "Mono: Capture 50 [50%] [on]"})()

    monkeypatch.setattr(devices.subprocess, "run", run)
    monkeypatch.setattr(devices, "resolve_device", lambda *_: ("fake", None))
    monitor = AudioDevices(config)
    try:
        wait_for(lambda: monitor.state()["volume_error"] is not None)
        with pytest.raises(ValueError):
            monitor.volume("volume", "speaker", 100)
        assert all("sset" not in args for args in commands)
    finally:
        monitor.close()


def test_live_wire_reconnect_does_not_restart_capture(tmp_path):
    config = synthetic(tmp_path)
    stream = ListeningCapture(config)
    policy = AudioPolicy(
        "session", "robot", "profile", microphones=frozenset({"microphone"})
    )
    # Inject only the synthetic capture adapter; no ALSA discovery or real devices.
    from lerobot_robot_sourccey.robots.sourccey.modules.events import transport

    original = transport.AudioEventReceiver

    def receiver(**options):
        return original(
            **options,
            listening=stream,
            microphone_allowed=True,
            microphone_enabled=True,
        )

    transport.AudioEventReceiver = receiver
    channel = EventChannel(
        "tcp://127.0.0.1:*", policy, ledger_path=str(tmp_path / "wire.sqlite")
    )
    client = None
    try:
        channel.start()

        def connect():
            return AudioClient(
                channel.endpoint,
                session_id="session",
                robot_id="robot",
                profile_id="profile",
            )

        def request(event):
            assert client.socket.poll(1000, zmq.POLLOUT)
            client.send(event)
            reply = client.recv(1000)
            assert reply and reply["status"] == "completed"
            return reply

        client = connect()
        start = client.start_listening("start")
        stream_id = request(start)["listening"]["stream_id"]
        wait_for(lambda: stream.status()["next_sequence"] > 2)
        pid = stream.process.pid
        first = request(client.listening_chunk("first", stream_id))["chunk"]
        client.close()
        client = connect()
        request(start)
        assert stream.process.pid == pid
        second = request(
            client.listening_chunk("second", stream_id, first["sequence"])
        )["chunk"]
        assert second["sequence"] == first["sequence"] + 1
        request(client.stop_listening("stop", stream_id))
        assert not stream.status()["capturing"]
    finally:
        if client:
            client.close()
        channel.close()
        transport.AudioEventReceiver = original


def test_observation_status_carries_event_identity_without_raw_pcm():
    from unittest.mock import Mock
    from lerobot_robot_sourccey.robots.sourccey import host_runtime

    robot = Mock()
    robot._camera_health = {}
    audio = dict(
        enabled=True,
        session_id="current",
        robot_id="robot",
        profile_id="default",
        audio_state=dict(microphone_enabled=True, capturing=False),
    )
    sample = host_runtime.status_sample(
        robot,
        dict(
            events=audio,
            battery=dict(healthy=False),
            imu=dict(healthy=False),
            lidar=dict(healthy=False),
        ),
    )
    assert sample["events"] == audio
    assert "data" not in json.dumps(sample["events"])


def test_live_status_does_not_grow_ledger_and_rejects_stale_identity(tmp_path):
    runtime = make_receiver(tmp_path, ListeningCapture(synthetic(tmp_path)))
    try:
        for index in range(100):
            assert (
                runtime.submit(event(f"status-{index}", "audio_status"))["status"]
                == "completed"
            )
        assert (
            runtime.db.execute("SELECT COUNT(*) FROM audio_requests").fetchone()[0] == 0
        )
        stale = event("stale", "audio_status")
        stale["robot_id"] = "another-robot"
        assert runtime.submit(stale)["status"] == "rejected"
    finally:
        runtime.close()


def test_silent_input_is_reported_without_claiming_speech(tmp_path):
    config = synthetic(tmp_path)
    path = Path(config.arecord_binary)
    path.write_text(path.read_text().replace("(sequence * 1600 + i) % 30000", "0"))
    capture = ListeningCapture(config)
    try:
        capture.start("microphone", "fake")
        wait_for(lambda: capture.status()["silent_ms"] >= 2000)
        status = capture.status()
        assert status["capturing"] and status["rms_dbfs"] < -50
        assert status["error"] is None
    finally:
        capture.stop()
