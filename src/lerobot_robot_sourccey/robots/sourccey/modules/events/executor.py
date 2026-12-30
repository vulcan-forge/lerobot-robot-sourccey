"""Linux audio adapter. Only explicit start() can launch the supervised worker."""

from dataclasses import dataclass, field
import json
import math
import struct
import os
from pathlib import Path
import signal
import shutil
import subprocess
import sys
import tempfile
import wave

from .artifacts import AudioArtifacts
from .runtime import _identifier


@dataclass
class LocalAudioConfig:
    playback_allowed: bool = False
    microphone_allowed: bool = False
    speaker_devices: dict[str, str] = field(default_factory=dict)
    microphone_devices: dict[str, str] = field(default_factory=dict)
    # Trusted artifact IDs to absolute PCM16 WAV filenames; never supplied by events.
    playback_files: dict[str, str] = field(default_factory=dict)
    tts_voice: str = "en-us"
    tts_words_per_minute: int = 115
    espeak_binary: str = "espeak-ng"
    aplay_binary: str = "aplay"
    arecord_binary: str = "arecord"
    recording_root: str = ""
    volume_device_id: str = "speaker"
    mixer_card: str = ""
    mixer_control: str = ""
    amixer_binary: str = "amixer"

    def __post_init__(self):
        if type(self.playback_allowed) is not bool or type(self.microphone_allowed) is not bool:
            raise ValueError("Host permissions must be booleans")
        for mapping in (self.speaker_devices, self.microphone_devices, self.playback_files):
            if not isinstance(mapping, dict) or any(not _identifier(k) or not isinstance(v, str) or not v or len(v) > 4096 for k, v in mapping.items()):
                raise ValueError("Invalid trusted audio device/artifact mapping")
        if not isinstance(self.tts_voice, str) or not self.tts_voice or self.tts_voice.startswith("-") or len(self.tts_voice) > 128:
            raise ValueError("Invalid TTS voice")
        if type(self.tts_words_per_minute) is not int or not 80 <= self.tts_words_per_minute <= 300:
            raise ValueError("TTS rate must be 80–300 words per minute")
        if any(not isinstance(value, str) or len(value) > 128 or value.startswith("-")
               for value in (self.mixer_card, self.mixer_control, self.volume_device_id)):
            raise ValueError("Invalid trusted playback mixer configuration")
        for binary in (self.espeak_binary, self.aplay_binary, self.arecord_binary, self.amixer_binary):
            if not isinstance(binary, str) or not binary or len(binary) > 4096:
                raise ValueError("Invalid audio executable")


class LocalAudioExecutor:
    """All synthesis/device I/O happens in a separate supervised process.

    The worker watches a parent-owned pipe, kills its player on EOF, and holds
    an exclusive file lock. Cancellation kills the entire worker process group.
    One recording_root must be shared by every adapter for these audio devices.
    """

    def __init__(self, config, session_id, *, popen=subprocess.Popen):
        if not sys.platform.startswith("linux"):
            raise ValueError("Local audio requires Linux/ALSA")
        if not config.recording_root or not Path(config.recording_root).is_absolute():
            raise ValueError("Configure an absolute private recording_root")
        for devices in (config.speaker_devices, config.microphone_devices):
            if any(not isinstance(v, str) or not v or len(v) > 128 for v in devices.values()):
                raise ValueError("Invalid trusted ALSA device")
        self.config = config
        self.devices = None
        self.artifacts = AudioArtifacts(config.recording_root, session_id)
        self.lock_path = self.artifacts.root / ".audio.lock"
        self.work_root = self.artifacts.root / ".work"
        if self.work_root.is_symlink():
            raise ValueError("Audio working directory cannot be a symlink")
        self.work_root.mkdir(exist_ok=True, mode=0o700)
        self.popen = popen
        self.process = None
        self.directory = None
        self.command = None
        self.completion = None
        if self._unlocked():
            # Exactly one service owns this root. Retired tasks are never replayed.
            for path in self.work_root.glob("task-*"):
                if path.is_dir() and not path.is_symlink():
                    shutil.rmtree(path)

    def _unlocked(self):
        import fcntl

        with self.lock_path.open("a+b") as lock:
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                return False
            return True

    def start(self, command):
        if self.process is not None:
            raise RuntimeError("Audio worker already active")
        operation = command["operation"]
        capture = operation == "record_microphone"
        if not (self.config.microphone_allowed if capture else self.config.playback_allowed):
            raise ValueError("Audio direction is disabled in host configuration")
        if capture and not (command.get("level_only") or command.get("replay_device_id")):
            self.artifacts.check_capacity()
        devices = self.config.microphone_devices if capture else self.config.speaker_devices
        device = (self.devices.device("capture" if capture else "playback", command["device_id"])
                  if self.devices is not None else devices[command["device_id"]])
        replay = command.get("replay_device_id")
        if replay:
            if not self.config.playback_allowed:
                raise ValueError("Speaker playback is disabled")
            speaker = (self.devices.device("playback", replay) if self.devices is not None
                       else self.config.speaker_devices[replay])
        self.directory = tempfile.TemporaryDirectory(prefix="task-", dir=self.work_root)
        folder = Path(self.directory.name)
        task = dict(command=command, device=device, voice=self.config.tts_voice,
                    words_per_minute=self.config.tts_words_per_minute,
                    espeak=self.config.espeak_binary, aplay=self.config.aplay_binary,
                    arecord=self.config.arecord_binary, lock_path=str(self.lock_path))
        if replay:
            task["speaker"] = speaker
        if operation == "play_audio":
            task["source"] = str(Path(self.config.playback_files[command["artifact_id"]]).resolve(strict=True))
        (folder / "task.json").write_text(json.dumps(task), encoding="utf-8")
        self._meter_size = 0
        self.command = dict(command)
        self.completion = None
        # No shell and no event text in argv. The open pipe is the parent's lease.
        # Launch the file directly so each utterance avoids robotics/PyTorch imports.
        self.process = self.popen([sys.executable, str(Path(__file__).with_name("worker.py")), str(folder)],
                                  stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                                  stderr=subprocess.DEVNULL, start_new_session=True)

    def finish_recording(self):
        """Keep only complete samples from the current private arecord file."""
        if (self.process is None or self.command["operation"] != "record_microphone"
                or self.command.get("level_only") or self.command.get("replay_device_id")):
            raise ValueError("No short recording")
        with (Path(self.directory.name) / "audio.wav").open("rb") as source:
            header = source.read(44)
            if (header[:4] != b"RIFF" or header[8:12] != b"WAVE" or header[36:40] != b"data"
                    or struct.unpack_from("<HHIIHH", header, 20) != (1, 1, 16000, 32000, 2, 16)):
                raise ValueError("Unexpected microphone format")
            data = source.read(self.command["duration_ms"] * 32)
        if len(data) < 9600:
            raise ValueError("Recording too short")
        if not self.cancel():
            raise RuntimeError("Could not stop recorder")
        with tempfile.TemporaryDirectory(dir=self.work_root) as folder:
            clip = Path(folder) / "partial.wav"
            with wave.open(str(clip), "wb") as out:
                out.setparams((1, 2, 16000, 0, "NONE", ""))
                out.writeframes(data[:len(data) // 2 * 2])
            return self.artifacts.save(clip)

    def recording_levels(self):
        """Read only new complete 25 ms windows from arecord's private mono WAV."""
        if (self.process is None or self.command["operation"] != "record_microphone"
                or self.command.get("level_only") or self.command.get("replay_device_id")):
            return []
        try:
            with (Path(self.directory.name) / "audio.wav").open("rb") as wav:
                header = wav.read(44)
                if header[:4] != b"RIFF" or header[8:12] != b"WAVE" or header[36:40] != b"data":
                    return []
                size = (os.fstat(wav.fileno()).st_size - 44) // 800
                if size <= self._meter_size:
                    return []
                start = max(self._meter_size, size - 10)
                wav.seek(44 + start * 800)
                data = wav.read((size - start) * 800)
        except OSError:
            return []
        levels = []
        for frame in range(len(data) // 800):
            samples = struct.unpack_from("<400h", data, frame * 800)
            rms = math.sqrt(sum(v * v for v in samples) / 400)
            levels.append(round(20 * math.log10(max(1, rms) / 32768)))
        self._meter_size = start + len(levels)
        return levels

    def poll(self):
        if self.process is None:
            raise RuntimeError("No active audio worker")
        code = self.process.poll()
        if code is None:
            return None
        if code != 0:
            # The worker itself might have crashed while a child was playing.
            # Kill the process group before releasing its handle.
            if not self.cancel():
                raise RuntimeError("Crashed audio worker could not be stopped")
            return "failed"
        folder = Path(self.directory.name)
        result = json.loads((folder / "result.json").read_text(encoding="utf-8"))
        if (self.command.get("level_only") or self.command.get("replay_device_id")):
            self.completion = {"level_dbfs": result.pop("level_dbfs")}
        if result != {"completed": True}:
            raise ValueError("Invalid audio worker completion")
        if self.command["operation"] == "record_microphone" and not (self.command.get("level_only") or self.command.get("replay_device_id")):
            self.completion = self.artifacts.save(folder / "audio.wav")
        self._cleanup()
        return "completed"

    def result(self):
        return self.completion

    def _cleanup(self):
        if self.process is not None and self.process.stdin:
            self.process.stdin.close()
        self.process = None
        if self.directory is not None:
            self.directory.cleanup()
            self.directory = None

    def cancel(self):
        if self.process is not None:
            try:
                os.killpg(self.process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            try:
                self.process.wait(timeout=0.2)
            except subprocess.TimeoutExpired:
                return False
        self._cleanup()
        # Also refuse to start if a prior worker still owns the device lease.
        return self._unlocked()
