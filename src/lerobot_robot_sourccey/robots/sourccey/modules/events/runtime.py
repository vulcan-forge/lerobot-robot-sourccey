"""Contract validation and a durable, single-owner audio scheduler.

No TTS, file player, shell, device discovery, or model-supplied configuration.
All executor methods must be nonblocking: a production adapter must supervise
its own cancellable subprocess and include synthesis in the processing budget.
"""

from collections import deque
from dataclasses import dataclass
import json
import re
import sqlite3
import time
from typing import Callable, Protocol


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

    def __post_init__(self):
        if not all(_identifier(v) for v in (self.session_id, self.robot_id, self.profile_id)):
            raise ValueError("Configure trusted session, robot and profile IDs")
        if not self.text_to_speech_speakers <= self.speakers:
            raise ValueError("TTS speakers must be a subset of speakers")
        if not all(_identifier(v) for v in self.speakers | self.artifact_ids):
            raise ValueError("Invalid configured device or artifact ID")
        if not _budget(self.max_duration_ms):
            raise ValueError("Invalid configured processing budget")

    def validate(self, event):
        required = {"schema_version", "kind", "request_id", "session_id", "robot_id", "profile_id", "ttl_ms", "command"}
        if not isinstance(event, dict) or set(event) != required:
            raise ValueError("Invalid audio event envelope")
        if type(event["schema_version"]) is not int or event["schema_version"] != 2 or event["kind"] != "audio_event":
            raise ValueError("Expected audio_event schema version 2")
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
        if not isinstance(operation, str) or operation not in fields or set(command) != fields[operation]:
            raise ValueError("Invalid operation or command fields")
        device = command["device_id"]
        if not _identifier(device) or device not in self.speakers:
            raise ValueError("Speaker is not authorized")
        if operation != "stop_playback" and not _budget(command["max_duration_ms"], self.max_duration_ms):
            raise ValueError("Invalid processing budget")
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
    """Nonblocking trusted adapter. cancel() confirms the player has stopped.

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
                 clock=None, emit=None):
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
        self.db = sqlite3.connect(ledger_path)
        self.db.execute("CREATE TABLE IF NOT EXISTS audio_requests (session TEXT, request TEXT, payload TEXT, result TEXT, route BLOB, PRIMARY KEY(session, request))")
        for session, request, result in self.db.execute("SELECT session, request, result FROM audio_requests").fetchall():
            status = json.loads(result)["status"]
            if status in {"queued", "playing"}:
                self._record(session, request, "unknown", "Receiver restarted; outcome uncertain", notify=False)
            if status in {"queued", "playing", "unknown"}:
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

    def _record(self, session, request, status, detail, *, notify=True):
        result = self._result(session, request, status, detail)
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
        row = self.db.execute("SELECT payload, result FROM audio_requests WHERE session=? AND request=?", (session, request)).fetchone()
        if row:
            if row[0] != payload:
                return self._result(session, request, "rejected", "Request ID reused with a different payload")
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
        if command["operation"] != "stop_playback":
            if self.executor is None or self.fenced:
                return self._record(session, request, "rejected", "Playback executor unavailable", notify=False)
            if len(self.pending) >= self.queue_size:
                return self._record(session, request, "rejected", "Audio queue full", notify=False)
        item = (session, request, event, first)
        result = self._record(session, request, "queued", "Accepted")
        if command["operation"] == "stop_playback":
            self._stop(device=command["device_id"])
            return self._record(session, request, "unknown" if self.fenced else "completed",
                                "Player stop uncertain" if self.fenced else "Playback stopped")
        self.pending.append(item)
        return result

    def _cancel_active(self, status, detail):
        session, request, _, _ = self.active
        try:
            stopped = self.executor.cancel() is True
        except Exception:
            stopped = False
        self.fenced |= not stopped
        self.active = None
        self._record(session, request, status if stopped else "unknown", detail)

    def _stop(self, device=None):
        # Stop output before ledger writes: disk failure must not prevent cancel.
        if self.active and (device is None or self.active[2]["command"]["device_id"] == device):
            self._cancel_active("cancelled", "Stop requested")
        remaining = deque()
        for item in self.pending:
            session, request, event, _ = item
            if device is None or event["command"]["device_id"] == device:
                self._record(session, request, "cancelled", "Cancelled before start")
            else:
                remaining.append(item)
        self.pending = remaining

    def tick(self):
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
                    if status:
                        self.active = None
                        self._record(session, request, status, "Executor reported " + status)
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
                self._record(session, request, "playing", "Processing started (includes synthesis)")

    def close(self):
        try:
            self._stop()
        finally:
            self.db.close()
