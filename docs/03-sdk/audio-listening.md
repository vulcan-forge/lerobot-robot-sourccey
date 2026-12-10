# Audio events, settings and continuous listening (0.2.18)

## Implementation and rollout

The kiosk has a full-screen Settings workspace: General, Network, Audio and
System. Categories sit on the left on the Pi, with content on the right and
Back to Home above the categories. Small portrait screens use a category row.
Developer settings and Logs remain under System; Kiosk Updates keeps its
existing maintenance screen.

Home lists Microphone and Speakers separately. Device presence comes from ALSA
capture/playback enumeration, independently of software permission. A connected
but disabled audio direction has a yellow indicator linking directly to Audio.
An unavailable event service never becomes a fabricated enabled/disabled state.
Presence alone does not verify audible speech or speaker output.

The shared-runtime source changes are in `lerobot-robot-sourccey`, prepared as
**0.2.18** on top of `98ff68aac947afb9deab8909d45df3914df40014` (0.2.17).
Require `audio_state.capabilities.schema_versions` to include 4, and
`continuous_listening: true` before offering Listen in Inkling.

**Release state:** 0.2.18 is the prepared source version. Source commits can be
pushed and pinned by the kiosk before a tag exists. No release tag or PyPI
publication is implied by the version field. The kiosk must pin the immutable
pushed commit containing this contract; see its `deploy/robot/runtime.json` for
the exact revision. UI-only updates still do not install the new runtime.

`deploy/runtime_setup.py` consumes the pin and installs the runtime with uv.
Full setup (`setup.py --build` or a release tag) and runtime repair use that path;
UI-only updates do not replace the Python runtime. The installer now also copies
`deploy/robot/audio.py` into `/opt/sourccey-host`. The existing systemd manager
hosts its bounded local settings socket at `/run/sourccey-host/audio-control`.
That adapter talks to the existing event owner on loopback 5557. It neither
opens an audio device nor launches a second host. Its network waits run outside
the motor/control supervisor lock.

No live robot install, restart, microphone recording or physical sound test was
performed while implementing these changes. Before commissioning, inspect for
active motion/capture, arrange a safe maintenance window, and request a specific
test phrase from the person who will speak.

## Trusted device configuration and persistence

`/etc/sourccey-kiosk/events.json` remains the root-managed device/policy profile.
Existing profiles are preserved. Relevant example fields (replace card IDs and
mixer control with inspected values; these are examples, not detected devices):

```json
{
  "enabled": true,
  "profile_id": "default",
  "speaker_devices": {"speaker": "plughw:CARD=Speaker,DEV=0"},
  "microphone_devices": {"microphone": "plughw:CARD=Microphone,DEV=0"},
  "playback_allowed": true,
  "microphone_allowed": true,
  "volume_device_id": "speaker",
  "mixer_card": "Speaker",
  "mixer_control": "PCM",
  "ledger_path": "/home/robot/.cache/sourccey/events.sqlite",
  "recording_root": "/home/robot/.cache/sourccey/audio"
}
```

The kiosk uses the logical IDs `speaker` and `microphone`. Stable ALSA CARD IDs
are resolved against actual playback/capture PCMs. `default` is accepted only
when exactly one PCM exists for that direction; multiple devices require an
explicit trusted mapping. Numeric card mappings are accepted for compatibility,
but stable names avoid USB enumeration changes. Discovery does not open a PCM.

Configure a **playback** volume control on the chosen speaker card. No mixer is
selected automatically. Capture-only controls, absent mixers, different channel
volumes and failed readbacks report unavailable/errors. `amixer sget` verifies
Playback capability before any `sset`; volume writes are followed by another
`sget`, and the kiosk shows that actual, potentially quantized value. Microphone
gain, boost and sidetone are never changed. Click Apply volume to commit the
slider's preview value.

Fresh installations start with both software switches **off**. Explicit local
or remote preferences are persisted in the existing ledger's
`audio_preferences` table. Restored preferences are intersected with trusted
host permissions. Volume readback is saved privately under
`recording_root/volume.json`, tied to speaker ID, mixer card and mixer control;
it is restored only for that same mixer. Device mappings live in the trusted
profile and survive updates. Existing explicit `microphone_allowed: false`
remains false until an operator changes the trusted profile.

An enabled microphone means permission to capture, never a request to start.
Capture sessions and PCM buffers are never restored after reboot/service
restart. Opening Settings, refreshing, and reconnecting never start capture or
motor actions. Disabling the microphone stops capture and denies both completed
WAV transfers and live PCM reads, including retries. Disabling Speakers cancels
playback independently. Preferences are shared with remote clients.

## Wire contract on TCP 5557

5555 stays motor actions; 5556 stays observations. 5557 is the existing ZMQ
ROUTER/DEALER JSON event channel, not an HTTP or raw WebSocket endpoint. The
existing authenticated cloud event bridge remains available. LAN access retains
its trusted-network policy: loopback by default; an explicit `bind_host` and
exact `allowed_peer_addresses` are required for remote LAN access. IP filtering
is not application authentication or encryption. Preserve Inkling workspace
authorization before exposing server-side audio operations.

Take the active `session_id`, `robot_id`, and `profile_id` from observation
`telemetry.events` (or local supervisor `sample.events`). Never cache identity
across a runtime restart. Observations now also carry lightweight
`events.audio_state`; raw PCM stays exclusively on 5557.

Every request has this envelope; the IDs below are illustrative:

```json
{
  "schema_version": 4,
  "kind": "audio_event",
  "request_id": "unique-request-id",
  "session_id": "current-session-from-observation",
  "robot_id": "sourccey",
  "profile_id": "default",
  "ttl_ms": 2000,
  "command": {"operation": "audio_status"}
}
```

Use these exact command shapes inside that envelope:

| Operation | Command |
| --- | --- |
| Read status | `{"operation":"audio_status"}` |
| Permit microphone | `{"operation":"set_audio_direction","direction":"microphone","enabled":true}` |
| Enable Speakers independently | `{"operation":"set_audio_direction","direction":"playback","enabled":true}` |
| Set actual output volume | `{"operation":"set_speaker_volume","device_id":"speaker","volume_percent":70}` |
| Start continuous capture | `{"operation":"start_listening","device_id":"microphone"}` |
| Read next chunk | `{"operation":"get_listening_chunk","stream_id":"returned-stream-id","after_sequence":-1}` |
| Stop continuous capture | `{"operation":"stop_listening","stream_id":"returned-stream-id"}` |

Results retain `request_id`, `session_id`, `status`,
`recorded_at_monotonic_ms`, and `detail`. Control requests use the durable request
ledger: retain the complete event and resend it unchanged after uncertain
acknowledgment. A changed payload with the same ID is rejected. Queued volume
changes have a later completed/failed response; do not treat queued as applied.
A completed start returns `listening.stream_id`. Confirm actual capture with
status (`starting` may precede the first PCM). Repeating Start returns its prior
result and never spawns another recorder, even after Stop. A new capture always
requires a new explicit Start request. A stale session or wrong stream ID cannot
start or stop the current capture.

`audio_state` includes `playback_allowed`, `microphone_allowed`, independent
`playback_enabled` and `microphone_enabled`, `executor_available`,
`execution_fenced`, `capturing`, `playing`, `transferring`, `last_error`,
`microphone_connected`, `speaker_connected`, per-device errors,
`volume_supported`, `volume_pending`, `volume_percent`, `volume_error`,
`capabilities`, and `listening`. `transferring` means a chunk was delivered in
the last 250 ms. `listening` includes starting/capturing/error, stream ID,
sequence, buffer counts, dropped chunks, partial frames discarded at Stop,
RMS dBFS and consecutive `silent_ms` (RMS below −50 dBFS). Silence detection is a
commissioning aid, not evidence of recognized speech.

Schema-4 status and PCM reads are live, bounded RAM snapshots, not durable
ledger entries. Status retries read current state. PCM retry semantics use the
stream/cursor: a retained chunk has identical bytes; an evicted chunk yields an
explicit gap. Allocate a fresh request ID per read/cursor. Schema-2 output and
schema-3 short recording, status, switches and artifact transfers are retained.
Legacy `set_audio_enabled` still changes both fields: Inkling must replace its
current hardcoded `microphone: false` builder with `set_audio_direction` for
speaker-only changes.

### Continuous PCM delivery

One `arecord` process captures until explicit Stop, microphone disable, service
shutdown, or a reported capture failure. Capture does not repeatedly start short
clips. A parent-owned pipe stops the isolated audio process group if its owner
dies. ALSA overruns are fatal (`--fatal-errors`) and become capture failures,
rather than silent repairs. No PCM for five seconds also ends capture with an
error. Recovery requires explicit Stop and a new Start, never automatic replay.

A successful live read with data returns an illustrative `chunk` like:

```json
{
  "stream_id": "returned-stream-id",
  "sequence": 0,
  "sample_start": 0,
  "sample_timestamp_monotonic_ns": 123456789000,
  "frames": 1600,
  "data": "base64-encoded-3200-bytes",
  "gap_chunks": 0,
  "dropped_chunks": 0,
  "encoding": "base64",
  "sample_format": "s16le",
  "sample_rate_hz": 16000,
  "channels": 1
}
```

Base64-decode `data` into **raw signed PCM16 little-endian**, 16 kHz, mono.
Each complete chunk is 3,200 bytes / 1,600 frames / 100 ms, without a WAV header.
For Python: `pcm = base64.b64decode(chunk["data"], validate=True)`; require
`len(pcm) == 3200`, then use `struct.unpack("<1600h", pcm)` or pass these bytes
to host transcription after wrapping as WAV. Require `sample_start == sequence *
1600`. Pass the last accepted `sequence` as the next `after_sequence`. Poll at
least 10 times/sec; drain ready chunks promptly. When caught up, the response has
`pending: true` and no data. After Stop/drain it has `eof: true`. A cursor ahead
of capture is rejected. Record errors and gaps in Inkling's transcript timeline.

Only 64 chunks (6.4 seconds, 204,800 PCM bytes) are retained. Queue and socket
high-water marks are bounded. `gap_chunks` is loss relative to this cursor;
`dropped_chunks` counts buffer overwrites before any reader received the chunk;
`buffer_evictions` also includes retired delivered history. Monotonic sample
timestamps are derived from a host-start estimate and sample offsets, **not**
ALSA hardware exposure timestamps or UTC. Use observation host clock estimates
for cross-device timelines, and account for capture startup latency.

Disconnecting a client leaves the one explicit stream running with bounded
storage. Reconnect to the same host session, inspect status, and continue the
same stream/cursor; report any gap. A new host session means the old stream is
gone. Do not automatically Start on reconnect. Explicit Stop retains the ring
for draining; microphone disable discards it and blocks all delivery.

Echo policy is **half duplex, reject playback while listening**. Stop listening
before Speak; use an explicit new Listen afterward. Starting while short capture
or playback is queued/active is rejected. There is no implicit pause/resume or
echo cancellation, and no hidden intentional gaps.

### Short-clip commissioning before continuous testing

Use existing schema-3 `record_microphone` with `duration_ms: 5000` and
`max_duration_ms: 7000`, on the selected `microphone`. Wait through queued and
recording until completed/failed; cancellation does not guarantee a valid WAV.
On completion use `audio.artifact_id` with `get_audio` at offset 0, then advance
by returned `next_offset`. Decode each bounded 4,096-byte base64 chunk, verify
its offset/size, assemble exactly the declared total size, and compare the
returned SHA-256 with a locally computed hash. Enforce file/time limits on the
Inkling host. Verify the WAV is PCM16, 16 kHz, mono, exactly 80,000 frames, and
listen to the requested phrase. All-zero or near-silent samples fail speech
commissioning even though enumeration and WAV integrity may pass.

The robot needs no ASR model. Inkling can later measure faster-whisper `base`
with CPU int8 on its host; no transcription engine was added here.

## Validation boundaries

Offline tests exercise synthetic fragmented PCM continuity, bounded buffers and
gaps, repeat starts/stops, retries, stale sessions, disconnect/reconnect,
shutdown/device failure, independent persisted preferences, stable/ambiguous
mappings, real playback mixer readback/quantization, and capture-only mixer
rejection. Existing runtime motor/camera/speaker tests also run. Browser tests
exercise the kiosk switches, yellow links, volume readback, errors, network and
pairing regressions, and screen layouts at 800×480, desktop and portrait sizes.

Real Pi capture quality, USB removal, mixer support, actual speaker loudness,
LAN latency, long-session sample continuity and Inkling transcription remain
physical integration checks. Desktop browser timings and asset budgets do not
measure native startup or physical Pi boot time.
