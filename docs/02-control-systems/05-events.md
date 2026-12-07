# Independent audio events

The existing Protobuf motor PUSH/PULL path uses **5555**, and observations use
**5556**. Their framing, conflation and 30 Hz loop are unchanged. **5557** is now
an opt-in bidirectional JSON event channel. The unused 5558 and 5559 settings
have been removed; no text-output port or PCM stream is implemented.

The implementation was reviewed against `robot-harness/schemas/AUDIO_EVENTS.md`,
`audio-event.schema.json`, and `src/audio_events.rs` in the sibling `llm-test`
repository. A copy of the proposed
[event schema](../../src/lerobot_robot_sourccey/robots/sourccey/modules/events/audio-event.schema.json)
ships with this package. Results match the harness's `AudioEventResult` fields.
The runtime adds artifact authorization and rejects unpaired Unicode surrogates.

## Configuration and current limits

`SourcceyHostConfig.events.enabled` defaults to `False`; current host startup
continues to bind just the original two ports. To enable events in a configured
host, supply the trusted active session, robot and profile IDs, authorized
speakers, and optionally an explicit subset of TTS speakers. Set
`port_zmq_events` to override the event port; when it is `None`, the legacy
`port_zmq_text_in` value (default 5557) is used. This alias names the same
bidirectional channel; it does not open a second port.

`EventChannelConfig` also provides `artifact_ids`, `max_duration_ms`,
`queue_size` (four pending events by default), and `ledger_path`. Nothing in an
incoming event can change these trusted settings. Artifacts are opaque IDs,
never URLs or filesystem paths. Backend, voice, artifact resolution, and device
routing must be configured by a trusted executor.

**No production TTS or playback executor is included or wired into the host.**
An enabled host validates the contract and explicitly rejects `speak_text` and
`play_audio` as executor unavailable. It never acknowledges these as completed.
`stop_playback` cancels this channel's queued/active work for its named speaker;
with no work or executor, it completes as an idle stop. It does not claim to
control unrelated audio applications or capture a microphone.

The channel defaults to `127.0.0.1`. It supplies no authentication or encryption.
Remote deployment requires an authenticated tunnel or equivalent access control;
session IDs identify requests and are not credentials. The WebSocket relay still
carries only its existing motor/observation traffic; events are not implicitly
forwarded through it.

## Wire protocol

Use a ZeroMQ **DEALER** client connected to the host's **ROUTER** on 5557. Send
one UTF-8 JSON frame per event, without a REQ delimiter. The server returns one
JSON frame per result. Each socket has send/receive high-water marks of 32;
messages are limited to 16384 bytes and sockets never use `CONFLATE`. Malformed
JSON, duplicate JSON keys, unknown fields, and invalid policy values are rejected.
Oversized messages may be disconnected by ZeroMQ before application validation.

For example, send this complete event once, independently of motor updates:

```json
{
  "schema_version": 2,
  "kind": "audio_event",
  "request_id": "speech-0001",
  "session_id": "demo-session",
  "robot_id": "demo-robot",
  "profile_id": "synthetic-speech-v2",
  "ttl_ms": 2000,
  "command": {
    "operation": "speak_text",
    "device_id": "speaker",
    "text": "Hello world",
    "max_duration_ms": 3000
  }
}
```

`play_audio` replaces `text` with an authorized `artifact_id` and keeps
`max_duration_ms`. `stop_playback` has only `operation` and `device_id` in its
command. Every stop has its own request ID and the same envelope fields.

Results have exactly these fields:

```json
{
  "request_id": "speech-0001",
  "session_id": "demo-session",
  "status": "queued",
  "recorded_at_monotonic_ms": 123456,
  "detail": "Accepted"
}
```

The timestamp belongs to the receiver's monotonic clock. It is not wall time
and should not be compared across reboots. A malformed identity receives an
uncorrelated `rejected` result with empty request/session IDs.

The standalone `EventClient` exposes nonblocking `send(event)`,
`recv(timeout_ms)`, and `close()`. Keep it on its own caller thread, separate
from motor updates. A send can raise `zmq.Again` while disconnected or full;
the caller retains the event and request ID. There are no automatic retries.

## Receiver behavior

- The ledger keys requests by `(session_id, request_id)` before enqueueing.
  An identical retry returns the latest stored result; changed content with the
  same ID is rejected. JSON object key ordering does not affect identity.
- Accepted events report `queued`, then `playing` (processing, including
  synthesis), then `completed`, `failed`, `cancelled`, or `unknown`. Pending
  work can instead become `expired`. Acknowledgment is not completion, and
  completion is not proof of audibility.
- TTL is a latest-start budget measured from first receipt. Retries cannot
  renew it. Pending work expires even while other work is playing, and expiry
  is checked again before start. The processing deadline covers both synthesis
  and playback. Reaching it cancels execution and cannot produce completion.
- One event runs at a time across speakers. A full pending queue explicitly
  rejects additional playback. Stops bypass that queue and cancel pending work
  and current playback for the named speaker. Stops do not overlap another
  playback or restart it. Retrying an old stop does not cancel newer work.
- Failed or unconfirmed cancellation produces `unknown` and disables further
  execution. Pending work is failed or cancelled; it is never silently replayed.
- A dedicated worker owns the socket, ledger and scheduler, independent of the
  motor loop. Results are best effort on the socket. If disconnected or full,
  the authoritative latest result remains in the ledger; reconnect and retry
  the **entire original event with the same ID** to recover it. A retry changes
  the notification route to that client connection. Missing an acknowledgment
  does not prove playback failed.

The default in-memory ledger survives reconnects during one worker lifetime.
An `EventChannel` with an injected executor requires a file-backed SQLite
ledger. Use a private writable path and exactly one worker per ledger/device.
Keep the ledger across process restarts. Pending/playing entries become
`unknown` on startup and are never automatically replayed. Before new work
can execute, the adapter must confirm cancellation of any orphaned player;
otherwise execution stays disabled. Unknown results remain unknown even after
successful reconciliation. Cross-crash exactly-once playback is not guaranteed.

Do not evict IDs during an active session. Ledger retention and archiving are
operator responsibilities after a session is retired; disk errors stop the
event worker and are logged, without touching motor control. A caller must
treat a missing result as uncertain. Rotate sessions explicitly in trusted
configuration, never from a model-supplied event.

## Executor integration and offline validation

`PlaybackExecutor` is an injection interface, not an implemented player.
Its `start`, `poll`, and `cancel` methods must return promptly. A future adapter
must supervise a cancellable process, authorize artifact resolution, treat text
literally, enforce processing deadlines, report synthesis/playback errors, and
confirm that cancellation stops all output it owns, including orphaned players
after restart. `poll()` reports completion only for full successful output.
Blocking synthesis or playback in these methods would delay stops and deadlines
and violates the interface. The scheduler requests cancellation at the deadline;
the executor must enforce that deadline at its process/device boundary too.

`tests/test_audio_events.py` uses only fake executors, a fake clock, temporary
ledgers, and ephemeral loopback sockets. It does not start `sourccey-host`,
connect to a robot, synthesize speech, or play audio.

Return to [control systems](README.md).
