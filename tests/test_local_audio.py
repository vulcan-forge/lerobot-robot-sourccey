"""Audio devices are never opened: every process launch is a test double."""

import base64
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import wave

import pytest
import zmq

from lerobot_robot_sourccey.robots.sourccey.modules.events import (
    AudioClient, AudioEventReceiver, AudioPolicy, EventChannel, LocalAudioConfig, LocalAudioExecutor,
)
from lerobot_robot_sourccey.robots.sourccey.modules.events.artifacts import AudioArtifacts
from lerobot_robot_sourccey.robots.sourccey.modules.events.service import load_config
from lerobot_robot_sourccey.robots.sourccey.modules.events.worker import execute


def wav(path, frames=1600, rate=16000):
    with wave.open(str(path), "wb") as output:
        output.setnchannels(1)
        output.setsampwidth(2)
        output.setframerate(rate)
        output.writeframes(b"\x00\x00" * frames)


def event(request, operation, **fields):
    return dict(schema_version=3, kind="audio_event", request_id=request, session_id="session",
                robot_id="robot", profile_id="profile", ttl_ms=2000,
                command=dict(operation=operation, **fields))


def record(request="record"):
    return event(request, "record_microphone", device_id="microphone", duration_ms=100, max_duration_ms=1000)


def switches(request="enable", playback=True, microphone=True):
    return event(request, "set_audio_enabled", playback=playback, microphone=microphone)


class Player:
    def __init__(self):
        self.commands = []
        self.cancellations = 0
        self.status = None
        self.metadata = None

    def start(self, command):
        self.commands.append(command)

    def poll(self):
        return self.status

    def result(self):
        return self.metadata

    def cancel(self):
        self.cancellations += 1
        return True


@pytest.fixture
def receiver(tmp_path):
    player = Player()
    artifacts = AudioArtifacts(tmp_path, "session")
    policy = AudioPolicy("session", "robot", "profile", frozenset({"speaker"}), frozenset({"speaker"}),
                         microphones=frozenset({"microphone"}))
    runtime = AudioEventReceiver(policy, executor=player, artifacts=artifacts, playback_allowed=True,
                                 microphone_allowed=True, playback_enabled=False, microphone_enabled=False)
    yield runtime, player, artifacts
    runtime.close()


def test_finish_repairs_unfinalized_wav(tmp_path):
    from types import SimpleNamespace
    source = tmp_path / "audio.wav"
    wav(source, frames=16000)
    # arecord still advertises the requested length. Ignore a trailing half sample.
    source.write_bytes(source.read_bytes()[:44 + 16001])
    clips = []
    def save(path):
        with wave.open(str(path), "rb") as recording:
            clips.append(recording.getnframes())
        return {"artifact_id": "clip"}
    player = SimpleNamespace(process=True, command={"operation": "record_microphone", "duration_ms": 1000},
                             directory=SimpleNamespace(name=str(tmp_path)), work_root=tmp_path,
                             cancel=lambda: True, artifacts=SimpleNamespace(save=save))
    assert LocalAudioExecutor.finish_recording(player)["artifact_id"] == "clip"
    assert clips == [8000]


def test_early_finish_scoped_to_active_request(receiver):
    runtime, player, _ = receiver
    runtime.submit(switches())
    runtime.submit(record())
    runtime.tick()
    player.finish_recording = lambda: {"artifact_id": "clip"}
    def finish(key, target):
        return runtime.submit(event(key, "stop_recording", device_id="microphone", finish_request_id=target))
    assert finish("wrong", "other")["status"] == "rejected"
    assert runtime.submit(record())["status"] == "recording"
    assert finish("done", "record")["status"] == "completed"
    assert runtime.submit(record())["audio"] == {"artifact_id": "clip"}
    assert not runtime.active
    assert finish("done", "record")["status"] == "completed"
    assert finish("late", "record")["status"] == "rejected"


def test_live_meter_only_reports_new_frames_for_pending_recording(receiver, tmp_path):
    runtime, player, _ = receiver
    updates = []
    runtime.emit = updates.append
    runtime.submit(switches())
    runtime.submit(record())
    runtime.tick()
    from types import SimpleNamespace
    player.process = object()
    player.command = record()["command"]
    player.directory = SimpleNamespace(name=str(tmp_path))
    player._meter_size = 0
    player.recording_levels = lambda: LocalAudioExecutor.recording_levels(player)
    assert player.recording_levels() == []
    with wave.open(str(tmp_path / "audio.wav"), "wb") as out:
        out.setparams((1, 2, 16000, 0, "NONE", ""))
        out.writeframes(bytes(800) + b"\x00\x40" * 400)
    runtime.tick()
    assert updates[-1]["levels_dbfs"] == [-90, -6]
    assert updates[-1]["request_id"] == "record"
    assert player.recording_levels() == []
    assert "levels_dbfs" not in runtime.submit(record())
    runtime.submit(switches("disable", microphone=False))
    assert runtime.submit(record())["status"] == "cancelled"


def test_explicit_enable_record_and_disable_cancels(receiver):
    runtime, player, _ = receiver
    assert runtime.submit(record())["status"] == "rejected"
    assert not player.commands
    result = runtime.submit(switches())
    assert result["audio_state"]["microphone_enabled"]
    assert runtime.submit(record("r2"))["status"] == "queued"
    runtime.tick()
    assert runtime.submit(record("r2"))["status"] == "recording"
    runtime.submit(record("r3"))
    runtime.submit(switches("disable", microphone=False))
    assert player.cancellations == 1
    assert runtime.submit(record("r2"))["status"] == "cancelled"
    assert runtime.submit(record("r3"))["status"] == "cancelled"
    assert runtime.submit(record("r4"))["status"] == "rejected"
    # An old enable request cannot reverse a subsequent disable.
    runtime.submit(switches())
    assert not runtime.state()["microphone_enabled"]


def test_host_permissions_cannot_be_elevated(receiver):
    runtime, _, _ = receiver
    runtime.microphone_allowed = False
    assert runtime.submit(switches())["status"] == "rejected"
    assert not runtime.microphone_enabled


def test_recording_transfer_integrity_and_disabled_retries(receiver, tmp_path):
    runtime, player, artifacts = receiver
    runtime.submit(switches())
    source = tmp_path / "source.wav"
    wav(source, frames=8000)
    metadata = artifacts.save(source)
    runtime.submit(record())
    runtime.tick()
    player.metadata, player.status = metadata, "completed"
    runtime.tick()
    result = runtime.submit(record())
    assert result["status"] == "completed" and result["audio"] == metadata
    downloaded = bytearray()
    offset = 0
    while True:
        chunk_request = event(f"chunk-{offset}", "get_audio", artifact_id=metadata["artifact_id"], offset=offset)
        response = runtime.submit(chunk_request)
        assert runtime.submit(chunk_request) == response
        chunk = response["chunk"]
        downloaded.extend(base64.b64decode(chunk["data"], validate=True))
        offset = chunk["next_offset"]
        if chunk["eof"]:
            break
    assert bytes(downloaded) == source.read_bytes()
    runtime.submit(switches("off", microphone=False))
    assert runtime.submit(chunk_request)["status"] == "rejected"
    assert "chunk" not in runtime.submit(chunk_request)
    # Other sessions cannot retrieve a recording, even if they know its opaque ID.
    other = AudioArtifacts(tmp_path, "other-session")
    with pytest.raises(ValueError):
        other.chunk(metadata["artifact_id"], 0)


def test_stop_playback_does_not_cancel_microphone(receiver):
    runtime, player, _ = receiver
    runtime.submit(switches())
    runtime.submit(record())
    runtime.tick()
    runtime.submit(event("stop-speaker", "stop_playback", device_id="speaker"))
    assert player.cancellations == 0
    runtime.submit(event("stop-mic", "stop_recording", device_id="microphone"))
    assert player.cancellations == 1


@pytest.mark.parametrize("changes", [
    {"duration_ms": 0}, {"duration_ms": True}, {"duration_ms": 10001},
    {"duration_ms": 1000}, {"device_id": "unconfigured"}, {"url": "http://example.com"},
])
def test_bad_capture_requests_do_not_open_devices(receiver, changes):
    runtime, player, _ = receiver
    runtime.submit(switches())
    invalid = record()
    invalid["command"].update(changes)
    assert runtime.submit(invalid)["status"] == "rejected"
    runtime.tick()
    assert not player.commands


def test_v2_contract_does_not_silently_gain_microphone_operations(receiver):
    runtime, _, _ = receiver
    invalid = record()
    invalid["schema_version"] = 2
    assert runtime.submit(invalid)["status"] == "rejected"


def test_storage_capacity_path_checks_and_bounded_chunk(tmp_path):
    source = tmp_path / "source.wav"
    wav(source, frames=8000)
    artifacts = AudioArtifacts(tmp_path / "store", "session", max_files=1)
    metadata = artifacts.save(source)
    assert len(base64.b64decode(artifacts.chunk(metadata["artifact_id"], 0)["data"])) == 4096
    with pytest.raises(ValueError, match="full"):
        artifacts.save(source)
    with pytest.raises(ValueError):
        artifacts.chunk("../../file", 0)
    with pytest.raises(ValueError):
        artifacts.chunk(metadata["artifact_id"], metadata["size_bytes"] + 1)


class Process:
    def __init__(self, code=0):
        self.code = code
        self.killed = False
        self.stdin = None
        self.pid = 123456789

    def poll(self):
        return self.code

    def kill(self):
        self.killed = True
        self.code = -9

    def wait(self, timeout):
        return self.code


def task(folder, operation="speak_text", **fields):
    command = dict(operation=operation, device_id="speaker", max_duration_ms=1000, **fields)
    (folder / "task.json").write_text(json.dumps(dict(command=command, device="trusted-device", voice="en-us",
        espeak="fake-espeak", aplay="fake-aplay", arecord="fake-arecord", lock_path=str(folder / "lock"))))


def test_tts_generates_wav_then_plays_without_shell_or_text_arguments(tmp_path):
    calls = []
    literal = 'hello; $(touch /tmp/never-created) <speak>plain text</speak>'
    task(tmp_path, text=literal)

    def launch(args, **kwargs):
        calls.append((args, kwargs))
        if args[0] == "fake-espeak":
            assert literal not in args
            assert Path(args[args.index("-f") + 1]).read_text() == literal
            assert "-m" not in args
            wav(Path(args[args.index("-w") + 1]))
        return Process()

    execute(tmp_path, popen=launch, clock=lambda: 0)
    assert [call[0][0] for call in calls] == ["fake-espeak", "fake-aplay"]
    assert all("shell" not in options for _, options in calls)
    assert json.loads((tmp_path / "result.json").read_text()) == {"completed": True}


def test_recording_worker_validates_exact_samples(tmp_path):
    task(tmp_path, "record_microphone", duration_ms=100)

    def launch(args, **kwargs):
        assert args[0] == "fake-arecord"
        assert args[args.index("-s") + 1] == "1600"
        wav(Path(args[-1]))
        return Process()

    execute(tmp_path, popen=launch, clock=lambda: 0)


@pytest.mark.parametrize("failure", ["utility", "truncated", "too-long"])
def test_worker_failures_do_not_claim_completion(tmp_path, failure):
    task(tmp_path, text="hello")
    calls = []

    def launch(args, **kwargs):
        calls.append(args)
        if failure == "truncated":
            (tmp_path / "audio.wav").write_bytes(b"broken")
        else:
            wav(tmp_path / "audio.wav", frames=32000 if failure == "too-long" else 1600)
        return Process(code=1 if failure == "utility" else 0)

    with pytest.raises((RuntimeError, ValueError, TimeoutError)):
        execute(tmp_path, popen=launch, clock=lambda: 0)
    assert len(calls) == 1
    assert not (tmp_path / "result.json").exists()


def test_parent_disconnect_never_starts_a_utility(tmp_path):
    task(tmp_path, text="hello")
    read_fd, write_fd = os.pipe()
    os.close(write_fd)
    with os.fdopen(read_fd, "rb") as parent:
        with pytest.raises(RuntimeError, match="disconnected"):
            execute(tmp_path, parent=parent, popen=lambda *_args, **_kwargs: pytest.fail("must not launch"))


def test_executor_supervision_and_cancellation_use_process_group(tmp_path, monkeypatch):
    launches, kills = [], []

    def launch(args, **kwargs):
        launches.append((args, kwargs))
        return Process(code=None)

    config = LocalAudioConfig(playback_allowed=True, speaker_devices={"speaker": "default"}, recording_root=str(tmp_path))
    executor = LocalAudioExecutor(config, "session", popen=launch)
    executor.start(dict(operation="speak_text", device_id="speaker", text="hello", max_duration_ms=1000))
    assert launches[0][1]["start_new_session"]
    assert executor.poll() is None
    monkeypatch.setattr(os, "killpg", lambda pid, sig: kills.append((pid, sig)))
    assert executor.cancel()
    assert kills == [(123456789, signal.SIGKILL)]
    assert executor.process is None


def test_executor_crash_kills_group_before_releasing_handle(tmp_path, monkeypatch):
    config = LocalAudioConfig(playback_allowed=True, speaker_devices={"speaker": "default"}, recording_root=str(tmp_path))
    executor = LocalAudioExecutor(config, "session", popen=lambda *_args, **_kwargs: Process(code=-9))
    executor.start(dict(operation="speak_text", device_id="speaker", text="hello", max_duration_ms=1000))
    kills = []
    monkeypatch.setattr(os, "killpg", lambda pid, sig: kills.append((pid, sig)))
    assert executor.poll() == "failed"
    assert kills


def test_configuration_default_off_and_rejects_motor_ports(tmp_path):
    assert not LocalAudioConfig().playback_allowed
    assert not LocalAudioConfig().microphone_allowed
    with pytest.raises(ValueError):
        LocalAudioConfig(microphone_allowed="false")
    path = tmp_path / "config.json"
    path.write_text(json.dumps(dict(port=5555)))
    with pytest.raises(ValueError):
        load_config(path)


def test_client_builder_retains_retry_payload_without_sending():
    client = AudioClient.__new__(AudioClient)
    client.identity = dict(session_id="session", robot_id="robot", profile_id="profile")
    speech = client.speak_text("speech-1", "hello")
    capture = client.record_microphone("mic-1", 100)
    assert speech["schema_version"] == 2
    assert capture["schema_version"] == 3
    assert speech["request_id"] == "speech-1"
    assert client.set_enabled("enable", playback=True, microphone=False)["command"]["microphone"] is False


def test_real_worker_with_fake_utilities_never_opens_audio_devices(tmp_path, monkeypatch):
    # Exercise the real process/pipe lifecycle with a synthetic WAV producer.
    # The same script stands in for espeak, aplay, and arecord; none is invoked.
    # Worker startup must not initialize the robotics package (and PyTorch).
    package = tmp_path / "lerobot_robot_sourccey"
    package.mkdir()
    (package / "__init__.py").write_text("raise RuntimeError('Robotics package imported by audio worker')\n")
    monkeypatch.setenv("PYTHONPATH", str(tmp_path))
    utility = tmp_path / "fake-audio"
    utility.write_text(f"#!{sys.executable}\n" + '''
import sys, wave
args = sys.argv[1:]
if 'raw' in args:
    sys.stdout.buffer.write(b'\\x00\\x10\\x00\\xf0' * 800)
elif '-w' in args or '-s' in args:
    path = args[args.index('-w') + 1] if '-w' in args else args[-1]
    frames = int(args[args.index('-s') + 1]) if '-s' in args else 1600
    with wave.open(path, 'wb') as out:
        out.setnchannels(1); out.setsampwidth(2); out.setframerate(16000)
        out.writeframes(b'\\x00\\x00' * frames)
''')
    utility.chmod(0o700)
    config = LocalAudioConfig(playback_allowed=True, microphone_allowed=True,
                             speaker_devices={"speaker": "fake"}, microphone_devices={"microphone": "fake"},
                             espeak_binary=str(utility), aplay_binary=str(utility), arecord_binary=str(utility),
                             recording_root=str(tmp_path / "store"))
    executor = LocalAudioExecutor(config, "session")
    try:
        for command in [dict(operation="test_speaker", device_id="speaker", max_duration_ms=5000),
                        dict(operation="record_microphone", device_id="microphone", level_only=True, duration_ms=100, max_duration_ms=5000),
                        dict(operation="speak_text", device_id="speaker", text="hello", max_duration_ms=5000),
                        dict(operation="record_microphone", device_id="microphone", duration_ms=100, max_duration_ms=5000)]:
            executor.start(command)
            deadline = time.monotonic() + 8
            while time.monotonic() < deadline:
                status = executor.poll()
                if status is not None:
                    break
                time.sleep(0.01)
            else:
                pytest.fail("Synthetic audio worker timed out")
            assert status == "completed"
            if command.get("level_only"):
                assert executor.result() == {"level_dbfs": -18}
                assert not list((tmp_path / "store").rglob("*.wav"))
        assert executor.result()["frames"] == 1600
        assert not list(executor.work_root.iterdir())
    finally:
        executor.cancel()


def test_bidirectional_wire_recording_download_and_switches(tmp_path, monkeypatch):
    from lerobot_robot_sourccey.robots.sourccey.modules.events import transport

    artifacts = AudioArtifacts(tmp_path / "store", "session")
    source = tmp_path / "synthetic.wav"
    wav(source)
    player = Player()
    player.artifacts = artifacts
    player.metadata = artifacts.save(source)
    monkeypatch.setattr(transport, "LocalAudioExecutor", lambda *_: player)
    local = LocalAudioConfig(playback_allowed=True, microphone_allowed=True,
                             microphone_devices={"microphone": "fake"})
    policy = AudioPolicy("session", "robot", "profile", microphones=frozenset({"microphone"}))
    channel = EventChannel("tcp://127.0.0.1:*", policy, local_audio=local,
                           ledger_path=str(tmp_path / "ledger.sqlite"))
    channel.start()
    client = AudioClient(channel.endpoint, session_id="session", robot_id="robot", profile_id="profile")

    def send_and_wait(event, status):
        assert client.socket.poll(1000, zmq.POLLOUT)
        client.send(event)
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline:
            reply = client.recv(50)
            if reply and reply["request_id"] == event["request_id"] and reply["status"] == status:
                return reply
        pytest.fail(f"Missing {status} acknowledgment")

    try:
        assert not send_and_wait(client.audio_status("status"), "completed")["audio_state"]["microphone_enabled"]
        send_and_wait(switches(), "completed")
        send_and_wait(record(), "recording")
        player.status = "completed"
        complete = send_and_wait(record(), "completed")
        chunk = client.get_audio("fetch", complete["audio"]["artifact_id"])
        assert base64.b64decode(send_and_wait(chunk, "completed")["chunk"]["data"]) == source.read_bytes()
        send_and_wait(switches("off", False, False), "completed")
        send_and_wait(chunk, "rejected")
        assert len(player.commands) == 1
    finally:
        client.close()
        channel.close()
    assert channel.error is None

def test_meter_and_chime_require_permission_and_never_return_audio(receiver):
    runtime, player, _ = receiver
    level = dict(record("level"), schema_version=4)
    level["command"]["level_only"] = True
    tone = dict(event("tone", "test_speaker", device_id="speaker", max_duration_ms=900), schema_version=4)
    for cmd in (level, tone):
        assert runtime.submit(cmd)["status"] == "rejected"
    runtime.submit(switches())
    level["request_id"] = "permitted-level"
    assert runtime.submit(level)["status"] == "queued"
    runtime.tick()
    player.status = "completed"
    player.metadata = {"level_dbfs": -30}
    runtime.tick()
    result = runtime.submit(level)
    assert result["level_dbfs"] == -30 and "audio" not in result
    tone["request_id"] = "permitted-tone"
    assert runtime.submit(tone)["status"] == "queued"
    runtime.tick()
    assert runtime.state()["playing"]


def test_replay_requires_both_directions_and_stops_with_speaker(receiver):
    runtime, player, _ = receiver
    def replay(name):
        return dict(event(name, "record_microphone", device_id="microphone", replay_device_id="speaker",
                          duration_ms=3000, max_duration_ms=8500), schema_version=4)
    runtime.submit(switches(playback=False))
    assert runtime.submit(replay("off"))["status"] == "rejected"
    runtime.submit(switches("on"))
    assert runtime.submit(replay("test"))["status"] == "queued"
    runtime.tick()
    runtime.submit(switches("disable", playback=False))
    assert player.cancellations == 1


def test_replay_uses_same_anonymous_pcm_and_keeps_no_clip(tmp_path, monkeypatch):
    from unittest.mock import Mock
    from lerobot_robot_sourccey.robots.sourccey.modules.events import worker
    import tempfile
    original = tempfile.TemporaryFile
    monkeypatch.setattr(worker.tempfile, "TemporaryFile", lambda **kw: original(dir=tmp_path))
    task_data = dict(lock_path=str(tmp_path / "lock"), arecord="capture", aplay="play",
                     device="input", speaker="output", command=dict(operation="record_microphone",
                     duration_ms=3000, max_duration_ms=8500, replay_device_id="speaker"))
    (tmp_path / "task.json").write_text(json.dumps(task_data))
    samples = bytes(range(256)) * 375
    calls = []
    def launch(args, **kw):
        calls.append(args[0])
        if args[0] == "capture":
            assert args[-1] == "48000"
            kw["stdout"].write(samples)
        else:
            assert args[3] == "output"
            assert kw["stdin"].read() == samples
        return Mock(poll=lambda: 0)
    execute(tmp_path, popen=launch)
    assert calls == ["capture", "play"]
    assert not (tmp_path / "audio.wav").exists()
    assert set(json.loads((tmp_path / "result.json").read_text())) == {"completed", "level_dbfs"}
