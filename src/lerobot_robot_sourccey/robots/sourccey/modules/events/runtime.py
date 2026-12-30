"""Contract validation and a durable, single-owner audio scheduler.

No device I/O or model-supplied configuration is implemented in this scheduler.
Executor methods must return promptly, with synthesis/device I/O in a separate
process. Cancellation may briefly wait for confirmed process exit.
"""

from collections import deque
from dataclasses import dataclass
import json
from pathlib import Path
import re
import sqlite3
import time
from typing import Protocol


def _identifier(value):
    return isinstance(value, str) and re.fullmatch(r"[A-Za-z0-9._:-]{1,128}", value) is not None


def _budget(value, cap=60000):
    return type(value) is int and 1 <= value <= cap


@dataclass(frozen=True)
class AudioPolicy:
    session_id: str
    robot_id: str
    profile_id: str
    speakers: frozenset[str] = frozenset()
    text_to_speech_speakers: frozenset[str] = frozenset()
    artifact_ids: frozenset[str] = frozenset()
    max_duration_ms: int = 60000
    microphones: frozenset[str] = frozenset()
    max_recording_ms: int = 10000

    def __post_init__(self):
        if not all(_identifier(v) for v in (self.session_id, self.robot_id, self.profile_id)):
            raise ValueError("Configure trusted session, robot and profile IDs")
        if not self.text_to_speech_speakers <= self.speakers:
            raise ValueError("TTS speakers must be a subset of speakers")
        if not all(_identifier(v) for v in self.speakers | self.artifact_ids | self.microphones):
            raise ValueError("Invalid configured device or artifact ID")
        if not _budget(self.max_duration_ms):
            raise ValueError("Invalid configured processing budget")
        if not _budget(self.max_recording_ms):
            raise ValueError("Invalid recording duration limit")

    def validate(self, event):
        required = {"schema_version", "kind", "request_id", "session_id", "robot_id", "profile_id", "ttl_ms", "command"}
        if not isinstance(event, dict) or set(event) != required:
            raise ValueError("Invalid audio event envelope")
        if type(event["schema_version"]) is not int or event["schema_version"] not in (2, 3, 4) or event["kind"] != "audio_event":
            raise ValueError("Expected audio_event schema version 2, 3 or 4")
        if not all(_identifier(event[k]) for k in ("request_id", "session_id", "robot_id", "profile_id")):
            raise ValueError("Invalid identifier")
        if (event["session_id"], event["robot_id"], event["profile_id"]) != (self.session_id, self.robot_id, self.profile_id):
            raise ValueError("Inactive session or mismatched robot/profile")
        if not _budget(event["ttl_ms"]):
            raise ValueError("TTL must be 1–60000 ms")
        command = event["command"]
        if not isinstance(command, dict):
            raise ValueError("Invalid command")
        operation = command.get("operation")
        fields = {
            "speak_text": {"operation", "device_id", "text", "max_duration_ms"},
            "play_audio": {"operation", "device_id", "artifact_id", "max_duration_ms"},
            "stop_playback": {"operation", "device_id"},
        }
        if event["schema_version"] >= 3:
            fields.update({
                "record_microphone": {"operation", "device_id", "duration_ms", "max_duration_ms"},
                "stop_recording": {"operation", "device_id"},
                "set_audio_enabled": {"operation", "playback", "microphone"},
                "audio_status": {"operation"},
                "get_audio": {"operation", "artifact_id", "offset"},
            })
        if event["schema_version"] == 4:
            fields.update({
                "set_audio_direction": {"operation", "direction", "enabled"},
                "set_speaker_volume": {"operation", "device_id", "volume_percent"},
                "start_listening": {"operation", "device_id"},
                "stop_listening": {"operation", "stream_id"},
                "get_listening_chunk": {"operation", "stream_id", "after_sequence"},
                "test_speaker": {"operation", "device_id", "max_duration_ms"},
            })
        if event["schema_version"] == 4 and operation == "record_microphone" and "level_only" in command:
            if command["level_only"] is not True or not _budget(command.get("duration_ms"), 2000):
                raise ValueError("Invalid microphone test")
            fields[operation].add("level_only")
        elif event["schema_version"] == 4 and operation == "record_microphone" and "replay_device_id" in command:
            speaker = command["replay_device_id"]
            if not _identifier(speaker) or speaker not in self.speakers or command.get("duration_ms") != 3000:
                raise ValueError("Invalid microphone playback test")
            fields[operation].add("replay_device_id")
        if event["schema_version"] >= 3 and operation == "stop_recording" and "finish_request_id" in command:
            if not _identifier(command["finish_request_id"]):
                raise ValueError("Invalid recording request")
            fields[operation].add("finish_request_id")
        if not isinstance(operation, str) or operation not in fields or set(command) != fields[operation]:
            raise ValueError("Invalid operation or command fields")
        if operation == "set_audio_direction":
            if command["direction"] not in ("microphone", "playback") or type(command["enabled"]) is not bool:
                raise ValueError("Invalid audio direction or enable preference")
            return
        if operation == "set_speaker_volume":
            if not _identifier(command["device_id"]) or command["device_id"] not in self.speakers or type(command["volume_percent"]) is not int or not 0 <= command["volume_percent"] <= 100:
                raise ValueError("Invalid speaker or volume")
            return
        if operation == "start_listening":
            if not _identifier(command["device_id"]) or command["device_id"] not in self.microphones:
                raise ValueError("Microphone is not authorized")
            return
        if operation in ("stop_listening", "get_listening_chunk"):
            if not _identifier(command["stream_id"]):
                raise ValueError("Invalid listening stream ID")
            if operation == "get_listening_chunk" and (type(command["after_sequence"]) is not int or not -1 <= command["after_sequence"] < 2**53):
                raise ValueError("Invalid listening cursor")
            return
        if operation == "set_audio_enabled":
            if type(command["playback"]) is not bool or type(command["microphone"]) is not bool:
                raise ValueError("Enable switches must be booleans")
            return
        if operation == "audio_status":
            return
        if operation == "get_audio":
            if not _identifier(command["artifact_id"]) or type(command["offset"]) is not int or not 0 <= command["offset"] <= 2_000_000:
                raise ValueError("Invalid recording ID or offset")
            return
        device = command["device_id"]
        recording = operation in {"record_microphone", "stop_recording"}
        devices = self.microphones if recording else self.speakers
        if not _identifier(device) or device not in devices:
            raise ValueError("Microphone is not authorized" if recording else "Speaker is not authorized")
        if operation not in {"stop_playback", "stop_recording"} and not _budget(command["max_duration_ms"], self.max_duration_ms):
            raise ValueError("Invalid processing budget")
        if operation == "record_microphone":
            if not _budget(command["duration_ms"], self.max_recording_ms) or command["duration_ms"] >= command["max_duration_ms"]:
                raise ValueError("Recording duration needs a bounded processing margin")
        if operation == "speak_text":
            text = command["text"]
            if device not in self.text_to_speech_speakers:
                raise ValueError("TTS is not configured for this speaker")
            if not isinstance(text, str) or not text.strip() or len(text) > 500 or any(
                (ord(c) < 32 and c not in "\n\t") or 127 <= ord(c) <= 159 or 0xD800 <= ord(c) <= 0xDFFF for c in text
            ):
                raise ValueError("Speech requires 1–500 plain text characters without invalid controls")
        if operation == "play_audio" and (
            not _identifier(command["artifact_id"]) or command["artifact_id"] not in self.artifact_ids
        ):
            raise ValueError("Artifact is not authorized")


class PlaybackExecutor(Protocol):
    """Prompt trusted adapter. cancel() confirms the player has stopped.

    poll() returns None while working, or 'completed'/'failed'. A completed
    result must cover full synthesis and playback, never truncated output.
    """

    def start(self, command: dict) -> None: ...
    def poll(self) -> str | None: ...
    def cancel(self) -> bool: ...


class AudioEventReceiver:
    """Used only from its owning event thread; ledger survives client reconnects.

    A file-backed ledger also survives process restarts. Never evict request IDs
    from an active session. A restarted pending/playing request becomes unknown
    and is never automatically replayed.
    """

    def __init__(self, policy, *, executor=None, ledger_path=":memory:", queue_size=4,
                 clock=None, emit=None, playback_allowed=True, microphone_allowed=False,
                 playback_enabled=True, microphone_enabled=False, artifacts=None, listening=None, devices=None):
        if type(queue_size) is not int or queue_size < 1:
            raise ValueError("queue_size must be positive")
        self.policy = policy
        self.executor = executor
        self.clock = clock or (lambda: time.monotonic_ns() // 1_000_000)
        self.emit = emit or (lambda result: None)
        self.queue_size = queue_size
        self.pending = deque()
        self.active = None
        self.fenced = False
        self.playback_allowed = playback_allowed
        self.microphone_allowed = microphone_allowed
        self.playback_enabled = playback_enabled and playback_allowed
        self.microphone_enabled = microphone_enabled and microphone_allowed
        self.artifacts = artifacts
        self.listening = listening
        self.devices = devices
        self.volume_requests = {}
        self.last_transfer = None
        self.last_error = None
        if ledger_path != ":memory:":
            ledger_file = Path(ledger_path)
            if ledger_file.is_symlink():
                raise ValueError("Audio ledger cannot be a symlink")
            ledger_file.touch(mode=0o600, exist_ok=True)
            ledger_file.chmod(0o600)
        self.db = sqlite3.connect(ledger_path)
        # WAL keeps durable ledger commits from rewriting the main database on
        # every acknowledgment, which is costly on a busy robot SD card.
        self.db.execute("PRAGMA journal_mode=WAL")
        self.db.execute("PRAGMA synchronous=FULL")
        self.db.execute("CREATE TABLE IF NOT EXISTS audio_requests (session TEXT, request TEXT, payload TEXT, result TEXT, route BLOB, PRIMARY KEY(session, request))")
        self.db.execute("CREATE TABLE IF NOT EXISTS audio_preferences (direction TEXT PRIMARY KEY, enabled INTEGER)")
        for direction, enabled in self.db.execute("SELECT direction, enabled FROM audio_preferences"):
            if direction in ("playback", "microphone"):
                setattr(self, direction + "_enabled", bool(enabled) and getattr(self, direction + "_allowed"))
        for session, request, result in self.db.execute("SELECT session, request, result FROM audio_requests").fetchall():
            status = json.loads(result)["status"]
            if status in {"queued", "playing", "recording"}:
                self._record(session, request, "unknown", "Receiver restarted; outcome uncertain", notify=False)
            if status in {"queued", "playing", "recording", "unknown"}:
                self.fenced = True
        # Reconcile orphaned playback before allowing any new work. The adapter's
        # cancellation contract covers its previous process as well as this one.
        if self.fenced and self.executor is not None:
            try:
                self.fenced = self.executor.cancel() is not True
            except Exception:
                pass

    def _result(self, session, request, status, detail):
        return dict(request_id=request, session_id=session, status=status,
                    recorded_at_monotonic_ms=self.clock(), detail=detail)

    def _record(self, session, request, status, detail, *, notify=True, **extra):
        result = self._result(session, request, status, detail)
        if status in ("failed", "unknown"):
            self.last_error = detail
        result.update(extra)
        with self.db:
            self.db.execute("UPDATE audio_requests SET result=? WHERE session=? AND request=?",
                            (json.dumps(result), session, request))
        if notify:
            self.emit(result)
        return result

    def route(self, result):
        row = self.db.execute("SELECT route FROM audio_requests WHERE session=? AND request=?",
                              (result["session_id"], result["request_id"])).fetchone()
        return row[0] if row else None

    def submit(self, event, route=None):
        # Only the configured session can inspect or re-route existing results.
        session = event.get("session_id", "") if isinstance(event, dict) else ""
        request = event.get("request_id", "") if isinstance(event, dict) else ""
        if not _identifier(session) or not _identifier(request) or session != self.policy.session_id:
            return self._result("", "", "rejected", "Invalid request identity or inactive session")
        payload = json.dumps(event, sort_keys=True, ensure_ascii=True, separators=(",", ":"))
        event = json.loads(payload)  # Own the immutable retry payload, not caller dictionaries.
        # Live PCM is served from bounded RAM, never written to the durable ledger.
        command = event.get("command", {})
        if isinstance(command, dict) and event.get("schema_version") == 4 and command.get("operation") == "audio_status":
            try:
                self.policy.validate(event)
            except ValueError as exc:
                return self._result(session, request, "rejected", str(exc))
            result = self._result(session, request, "completed", "Audio state")
            result["audio_state"] = self.state()
            return result
        if isinstance(command, dict) and command.get("operation") == "get_listening_chunk":
            try:
                self.policy.validate(event)
                if not self.microphone_enabled or self.listening is None:
                    raise ValueError("Microphone transfer disabled")
                result = self._result(session, request, "completed", "Live PCM chunk")
                result["chunk"] = self.listening.chunk(command["stream_id"], command["after_sequence"])
                if "data" in result["chunk"]:
                    self.last_transfer = self.clock()
                return result
            except ValueError as exc:
                return self._result(session, request, "rejected", str(exc))
        row = self.db.execute("SELECT payload, result, route FROM audio_requests WHERE session=? AND request=?", (session, request)).fetchone()
        if row:
            if row[0] != payload:
                return self._result(session, request, "rejected", "Request ID reused with a different payload")
            command = event.get("command")
            if isinstance(command, dict) and command.get("operation") == "get_audio" and not self.microphone_enabled:
                return self._result(session, request, "rejected", "Microphone transfer disabled")
            if row[2] != route:
                with self.db:
                    self.db.execute("UPDATE audio_requests SET route=? WHERE session=? AND request=?", (route, session, request))
            return json.loads(row[1])
        first = self.clock()
        result = self._result(session, request, "rejected", "Invalid event")
        with self.db:
            self.db.execute("INSERT INTO audio_requests VALUES (?, ?, ?, ?, ?)", (session, request, payload, json.dumps(result), route))
        try:
            self.policy.validate(event)
        except ValueError as exc:
            return self._record(session, request, "rejected", str(exc), notify=False)
        if self.clock() - first >= event["ttl_ms"]:
            return self._record(session, request, "expired", "Latest start deadline exceeded", notify=False)
        command = event["command"]
        operation = command["operation"]
        if operation == "audio_status":
            return self._record(session, request, "completed", "Audio state", notify=False, audio_state=self.state())
        if operation == "set_audio_direction":
            direction = command["direction"]
            if command["enabled"] and not getattr(self, direction + "_allowed"):
                return self._record(session, request, "rejected", "Audio direction is not permitted by host configuration", notify=False)
            setattr(self, direction + "_enabled", command["enabled"])
            if not command["enabled"]:
                self._stop(category=direction)
            self._save_preferences()
            return self._record(session, request, "unknown" if self.fenced else "completed", "Audio preference updated", audio_state=self.state())
        if operation == "set_speaker_volume":
            try:
                if self.devices is None or self.volume_requests:
                    raise ValueError("Speaker mixer unavailable or busy")
                self.devices.volume(request, command["device_id"], command["volume_percent"])
            except ValueError as exc:
                return self._record(session, request, "rejected", str(exc), notify=False)
            self.volume_requests[request] = session
            return self._record(session, request, "queued", "Changing speaker output volume")
        if operation == "start_listening":
            try:
                if not self.microphone_enabled or self.listening is None or self.fenced:
                    raise ValueError("Continuous listening unavailable or disabled")
                if self.active or self.pending:
                    raise ValueError("Audio is busy; stop playback or recording first")
                device = self.devices.device("capture", command["device_id"]) if self.devices else self.listening.config.microphone_devices[command["device_id"]]
                stream = self.listening.start(command["device_id"], device)
                self.last_error = None
            except (ValueError, OSError) as exc:
                return self._record(session, request, "rejected", str(exc), notify=False)
            return self._record(session, request, "completed", "Listening started", listening=stream)
        if operation == "stop_listening":
            if self.listening is None or command["stream_id"] != self.listening.stream_id:
                return self._record(session, request, "rejected", "Listening stream changed or is unavailable", notify=False)
            self.fenced |= not self.listening.stop()
            return self._record(session, request, "unknown" if self.fenced else "completed", "Listening stopped", audio_state=self.state())
        if operation == "set_audio_enabled":
            if (command["playback"] and not self.playback_allowed) or (command["microphone"] and not self.microphone_allowed):
                return self._record(session, request, "rejected", "Audio direction is not permitted by host configuration", notify=False)
            self.playback_enabled, self.microphone_enabled = command["playback"], command["microphone"]
            if not self.playback_enabled:
                self._stop(category="playback")
            if not self.microphone_enabled:
                self._stop(category="microphone")
            self._save_preferences()
            return self._record(session, request, "unknown" if self.fenced else "completed", "Audio switches updated", audio_state=self.state())
        if operation == "get_audio":
            if not self.microphone_enabled or self.artifacts is None:
                return self._record(session, request, "rejected", "Microphone transfer disabled", notify=False)
            try:
                chunk = self.artifacts.chunk(command["artifact_id"], command["offset"])
            except (ValueError, OSError):
                return self._record(session, request, "rejected", "Recording unavailable or invalid offset", notify=False)
            self.last_transfer = self.clock()
            return self._record(session, request, "completed", "Recording chunk", notify=False, chunk=chunk)
        if operation == "stop_recording" and "finish_request_id" in command:
            target = command["finish_request_id"]
            active = self.active
            if (not active or active[:2] != (session, target) or not self.microphone_enabled
                    or active[2]["command"]["operation"] != "record_microphone"
                    or active[2]["command"]["device_id"] != command["device_id"]
                    or active[2]["command"].get("level_only") or active[2]["command"].get("replay_device_id")):
                return self._record(session, request, "rejected", "No matching recording", notify=False)
            try:
                audio = self.executor.finish_recording()
            except Exception:
                self._cancel_active("failed", "Could not finish recording")
                return self._record(session, request, "failed", "Could not finish recording", notify=False)
            self.active = None
            self._record(session, target, "completed", "Recording finished early", audio=audio)
            return self._record(session, request, "completed", "Recording finished", notify=False)
        if operation not in {"stop_playback", "stop_recording"}:
            if self.listening is not None and self.listening.process is not None:
                return self._record(session, request, "rejected", "Stop listening before playback or short recording (half duplex)", notify=False)
            enabled = self.microphone_enabled if operation == "record_microphone" else self.playback_enabled
            if not enabled or (command.get("replay_device_id") and not self.playback_enabled):
                return self._record(session, request, "rejected", "Audio direction is disabled", notify=False)
            if self.executor is None or self.fenced:
                return self._record(session, request, "rejected", "Playback executor unavailable", notify=False)
            if len(self.pending) >= self.queue_size:
                return self._record(session, request, "rejected", "Audio queue full", notify=False)
        item = (session, request, event, first)
        result = self._record(session, request, "queued", "Accepted")
        if operation in {"stop_playback", "stop_recording"}:
            self._stop(device=command["device_id"], category="microphone" if operation == "stop_recording" else "playback")
            return self._record(session, request, "unknown" if self.fenced else "completed",
                                "Player stop uncertain" if self.fenced else "Playback stopped")
        self.pending.append(item)
        return result

    def _save_preferences(self):
        with self.db:
            for direction in ("playback", "microphone"):
                self.db.execute("INSERT OR REPLACE INTO audio_preferences VALUES (?, ?)",
                                (direction, int(getattr(self, direction + "_enabled"))))

    def state(self):
        active_operation = self.active[2]["command"]["operation"] if self.active else None
        listening = self.listening.status() if self.listening else None
        return dict(playback_allowed=self.playback_allowed, microphone_allowed=self.microphone_allowed,
                    playback_enabled=self.playback_enabled, microphone_enabled=self.microphone_enabled,
                    executor_available=self.executor is not None, execution_fenced=self.fenced,
                    capturing=active_operation == "record_microphone" or bool(listening and listening["capturing"]),
                    playing=active_operation in ("speak_text", "play_audio", "test_speaker"), last_error=self.last_error,
                    transferring=self.microphone_enabled and self.last_transfer is not None and self.clock() - self.last_transfer < 250, listening=listening,
                    capabilities=dict(schema_versions=[2, 3, 4], continuous_listening=self.listening is not None,
                                      independent_switches=True, chunk_bytes=3200, buffer_chunks=64,
                                      echo_policy="half_duplex_reject_playback"),
                    **(self.devices.state() if self.devices is not None else {}))

    def _cancel_active(self, status, detail):
        session, request, _, _ = self.active
        try:
            stopped = self.executor.cancel() is True
        except Exception:
            stopped = False
        self.fenced |= not stopped
        self.active = None
        self._record(session, request, status if stopped else "unknown", detail)

    def _stop(self, device=None, category=None):
        if self.listening is not None and category in (None, "microphone") and (device is None or device == self.listening.device_id):
            self.fenced |= not self.listening.stop(discard=not self.microphone_enabled)
        def matches(item):
            command = item[2]["command"]
            if category == "playback" and command.get("replay_device_id"):
                return device is None or device == command["replay_device_id"]
            direction = "microphone" if command["operation"] == "record_microphone" else "playback"
            return (device is None or command["device_id"] == device) and (category is None or category == direction)

        # Stop output before ledger writes: disk failure must not prevent cancel.
        if self.active and matches(self.active):
            self._cancel_active("cancelled", "Stop requested")
        remaining = deque()
        for item in self.pending:
            session, request, event, _ = item
            if matches(item):
                self._record(session, request, "cancelled", "Cancelled before start")
            else:
                remaining.append(item)
        self.pending = remaining

    def tick(self):
        for request, session in list(self.volume_requests.items()):
            result = self.devices.result(request)
            if result is not None:
                del self.volume_requests[request]
                self._record(session, request, "completed" if result == "completed" else "failed",
                             "Speaker volume read back" if result == "completed" else result, audio_state=self.state())
        now = self.clock()
        if self.active:
            session, request, event, started = self.active
            if now - started >= event["command"]["max_duration_ms"]:
                self._cancel_active("failed", "Processing deadline exceeded")
            else:
                try:
                    status = self.executor.poll()
                    if status not in (None, "completed", "failed"):
                        raise ValueError("Invalid executor status")
                except Exception:
                    self._cancel_active("failed", "Executor failure")
                else:
                    if (status is None and event["command"]["operation"] == "record_microphone"
                            and now >= getattr(self, "_meter_due", 0)):
                        self._meter_due = now + 75
                        # Progress is ephemeral. Leave the durable result and deadline intact.
                        meter = getattr(self.executor, "recording_levels", None)
                        if meter:
                            try:
                                levels = meter()
                                if levels:
                                    progress = self._result(session, request, "recording", "Microphone level")
                                    self.emit(dict(progress, levels_dbfs=levels))
                            except Exception:
                                # Metering must never interrupt capture or its cancellation.
                                pass
                    if status:
                        extra = {}
                        if status == "completed" and event["command"]["operation"] == "record_microphone":
                            try:
                                audio = self.executor.result()
                                if event["command"].get("level_only") or event["command"].get("replay_device_id"):
                                    level = audio["level_dbfs"]
                                    if type(level) is not int or not -100 <= level <= 0:
                                        raise ValueError("Invalid microphone level")
                                    extra["level_dbfs"] = level
                                else:
                                    if not isinstance(audio, dict) or not _identifier(audio.get("artifact_id")):
                                        raise ValueError("Recording metadata unavailable")
                                    extra["audio"] = audio
                            except Exception:
                                status = "failed"
                        self.active = None
                        self._record(session, request, status, "Executor reported " + status, **extra)
        # Expire all pending work even while another event is playing.
        remaining = deque()
        for item in self.pending:
            session, request, event, first = item
            if now - first >= event["ttl_ms"]:
                self._record(session, request, "expired", "Latest start deadline exceeded")
            elif self.fenced:
                self._record(session, request, "failed", "Player state uncertain; execution disabled")
            else:
                remaining.append(item)
        self.pending = remaining
        if not self.active and self.pending:
            session, request, event, _ = self.pending.popleft()
            self.active = (session, request, event, self.clock())
            try:
                self.executor.start(dict(event["command"]))
            except Exception:
                self._cancel_active("failed", "Executor start failed")
            else:
                self.last_error = None
                recording = event["command"]["operation"] == "record_microphone"
                self._record(session, request, "recording" if recording else "playing",
                             "Recording started" if recording else "Processing started (includes synthesis)")

    def close(self):
        try:
            self._stop()
        finally:
            if self.devices is not None:
                self.devices.close()
            self.db.close()
