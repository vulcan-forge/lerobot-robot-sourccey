"""ALSA discovery and output mixer I/O on a dedicated bounded worker."""

import json
from pathlib import Path
import queue
import re
import subprocess
import tempfile
import os
import threading


def resolve_device(mapping, direction, *, proc=Path("/proc/asound")):
    """Resolve only an unambiguous configured PCM; enumeration is not a sound test."""
    pcm = (proc / "pcm").read_text()
    candidates = []
    for line in pcm.splitlines():
        match = re.match(r"(\d+)-(\d+):", line)
        if match and re.search(rf"\b{direction}\s+[1-9]", line):
            card, device = map(int, match.groups())
            name = (proc / f"card{card}" / "id").read_text().strip()
            candidates.append((card, device, name))
    if mapping == "default":
        if len(candidates) != 1:
            return (
                None,
                "Select a stable ALSA device in the trusted audio profile"
                if candidates
                else "Device not connected",
            )
        _, device, name = candidates[0]
        return f"plughw:CARD={name},DEV={device}", None
    match = re.fullmatch(
        r"(?:plug)?hw:(?:CARD=)?([A-Za-z0-9_]+)(?:,(?:DEV=)?(\d+))?", mapping
    )
    if not match:
        return (
            None,
            "Use a stable hw/plughw CARD and DEV mapping in the trusted audio profile",
        )
    card, device = match.groups()
    device = int(device or 0)
    for number, dev, name in candidates:
        if card in (str(number), name) and device == dev:
            return f"plughw:CARD={name},DEV={dev}", None
    return None, "Configured device not connected"


class AudioDevices:
    def __init__(self, config):
        self.config = config
        self.guard = threading.Lock()
        self.values = {
            "microphone_connected": None,
            "speaker_connected": None,
            "volume_supported": False,
            "volume_percent": None,
            "volume_error": None,
            "volume_pending": False,
        }
        self.resolved = {}
        self.jobs = queue.Queue(maxsize=1)
        self.done = {}
        self.stopped = threading.Event()
        self.preferences = Path(config.recording_root) / "volume.json"
        self.thread = threading.Thread(
            target=self._run, name="sourccey-audio-devices", daemon=True
        )
        self.thread.start()

    def state(self):
        with self.guard:
            return dict(self.values)

    def device(self, direction, device_id):
        with self.guard:
            value = self.resolved.get((direction, device_id))
        if not value:
            raise ValueError("Configured audio device is unavailable or ambiguous")
        return value

    def volume(self, request_id, device_id, percent):
        if device_id != self.config.volume_device_id:
            raise ValueError("No mixer is configured for this speaker")
        if not self.state().get("volume_supported"):
            raise ValueError(
                "Speaker volume control unavailable; configure an ALSA playback mixer"
            )
        try:
            self.jobs.put_nowait((request_id, device_id, percent))
        except queue.Full as exc:
            raise ValueError("A volume change is already pending") from exc
        with self.guard:
            self.values["volume_pending"] = True

    def result(self, request_id):
        with self.guard:
            return self.done.pop(request_id, None)

    def _mixer(self, percent=None):
        if not self.config.mixer_card or not self.config.mixer_control:
            raise ValueError("No speaker mixer configured")
        if percent is not None:
            self._mixer()  # Verify playback capability before writing any mixer control.
        args = [
            self.config.amixer_binary,
            "-c",
            self.config.mixer_card,
            "sget" if percent is None else "sset",
            self.config.mixer_control,
        ]
        if percent is not None:
            args.append(f"{percent}%")
        result = subprocess.run(
            args,
            stdin=subprocess.DEVNULL,
            capture_output=True,
            text=True,
            timeout=0.4,
            check=True,
            env=dict(os.environ, LC_ALL="C"),
        )
        # Never accept capture gain as speaker volume.
        values = re.findall(r"Playback\s+\d+\s+\[(\d+)%\]", result.stdout)
        if not values:
            raise ValueError("Configured mixer has no playback volume control")
        if len(set(values)) != 1:
            raise ValueError("Speaker channels have different volumes")
        percent = int(values[0])
        if not 0 <= percent <= 100:
            raise ValueError("Invalid speaker volume readback")
        return percent

    def _refresh(self):
        changes, resolved = {}, {}
        for direction, key, mapping in (
            ("capture", "microphone", self.config.microphone_devices),
            ("playback", "speaker", self.config.speaker_devices),
        ):
            errors = []
            connected = []
            for device_id, device in mapping.items():
                try:
                    value, error = resolve_device(device, direction)
                except OSError:
                    value, error = None, "ALSA device discovery unavailable"
                if value:
                    resolved[(direction, device_id)] = value
                connected.append(bool(value))
                if error:
                    errors.append(error)
            changes[key + "_connected"] = bool(connected) and all(connected)
            changes[key + "_error"] = "; ".join(dict.fromkeys(errors)) or None
        try:
            if not changes["speaker_connected"]:
                raise ValueError("Speaker is unavailable")
            changes.update(
                volume_percent=self._mixer(), volume_supported=True, volume_error=None
            )
        except (ValueError, OSError, subprocess.SubprocessError) as exc:
            changes.update(
                volume_percent=None, volume_supported=False, volume_error=str(exc)
            )
        with self.guard:
            self.values.update(changes)
            self.resolved = resolved

    def _save_volume(self, percent):
        with tempfile.NamedTemporaryFile(
            mode="w", dir=self.preferences.parent, delete=False
        ) as file:
            json.dump(
                dict(
                    volume_percent=percent,
                    device_id=self.config.volume_device_id,
                    mixer_card=self.config.mixer_card,
                    mixer_control=self.config.mixer_control,
                ),
                file,
            )
            temporary = file.name
        os.replace(temporary, self.preferences)

    def _run(self):
        self._refresh()
        try:
            saved = json.loads(self.preferences.read_text())
            if (
                saved.get("device_id"),
                saved.get("mixer_card"),
                saved.get("mixer_control"),
            ) == (
                self.config.volume_device_id,
                self.config.mixer_card,
                self.config.mixer_control,
            ):
                percent = saved["volume_percent"]
                if type(percent) is int and 0 <= percent <= 100:
                    self._mixer(percent)
                    self._refresh()
        except (OSError, ValueError, KeyError, subprocess.SubprocessError):
            pass
        while not self.stopped.is_set():
            try:
                request, _, percent = self.jobs.get(timeout=0.5)
            except queue.Empty:
                self._refresh()
                continue
            error = None
            try:
                self._mixer(percent)
                actual = self._mixer()
                self._save_volume(actual)
            except (ValueError, OSError, subprocess.SubprocessError) as exc:
                error = str(exc)
            self._refresh()
            with self.guard:
                self.values.update(
                    volume_pending=False,
                    volume_error=error or self.values["volume_error"],
                )
                self.done[request] = error or "completed"

    def close(self):
        self.stopped.set()
        self.thread.join(timeout=2)
        if self.thread.is_alive():
            raise RuntimeError("Audio device monitor did not stop")
