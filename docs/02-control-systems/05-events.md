# Independent audio events

Motor commands still use **5555** and Protobuf observations still use **5556**.
Their Protobuf framing and 30 Hz motor loop are unchanged. The observation
publisher bounds its message queue and TCP send buffer to limit video backlog
on slower links. **5557** carries
bidirectional audio events, acknowledgments, and recorded audio downloads. The
unused 5558 and 5559 settings have been removed.

## What is implemented

- `speak_text`: synthesize literal text locally with eSpeak NG, then play the
  generated PCM16 WAV through a configured ALSA speaker.
- `play_audio`: play a trusted, configured WAV artifact by opaque ID.
- `stop_playback`: cancel active and queued playback for a speaker.
- `record_microphone`: explicitly record a bounded PCM16 WAV clip at 16 kHz mono.
- `stop_recording`: cancel active and queued capture for a microphone, discarding
  partial audio. To retain a clip, let its requested duration complete.
- `get_audio`: retrieve a recording in resumable 4096-byte chunks over 5557.
- `set_audio_enabled`: independently enable/disable playback and microphone input.
- `audio_status`: read host permissions, switches, and executor availability.

There is no continuous listening, automatic speech detection, transcription,
cloud TTS, or implicit recording when the robot speaks. The computer can apply
speech recognition to the downloaded WAV. One playback or capture runs at a
time, preventing this service from recording its own concurrent speech.

The local backend uses documented [eSpeak NG file/WAV options](https://github.com/espeak-ng/espeak-ng/blob/master/src/espeak-ng.1.ronn)
and [ALSA recording/playback utilities](https://github.com/alsa-project/alsa-utils/blob/master/aplay/aplay.c).
The `PlaybackExecutor` interface remains available for another trusted local TTS
backend. No commands or voices are chosen by incoming events.

## Start an audio service without the motor host

The standalone `sourccey-audio` process opens no motor, camera, or sensor
connection. Install the package on Sourccey's Linux computer and prepare the
system utilities `alsa-utils` and `espeak-ng`.

`sourccey-setup robot --audio-only` installs these utilities and creates a disabled
per-user configuration at `~/.config/sourccey/audio-service.json`, preserving any
existing file. See [robot installation](../01-setup/robot/01-install.md) for the
source-checkout command and a dry-run preview. Edit the generated configuration
or a copy of [the example configuration](../../examples/audio-service.json) using
these steps:

1. Set the active `session_id`, `robot_id`, and `profile_id` used by the controller.
2. Replace both storage paths with private absolute paths writable by the service
   user. `ledger_path` must be persistent, never `:memory:` with a local executor.
3. Set the ALSA speaker and microphone mappings for this robot. `default` is only
   an example; it may refer to a different device on a particular machine.
4. Set `enabled` to true to open the channel. Set `playback_allowed` and/or
   `microphone_allowed` to true only for the directions this deployment permits.

```bash
sourccey-audio --config /absolute/path/audio-service.json
```

The example is disabled by default. Even with host permissions enabled,
**both runtime switches start off**. Enabling microphone input permits explicit
record requests; it does not start listening. Runtime switches survive client
reconnects, and reset to off on service restart. No recordings or speech replay
on startup.

Use exactly one audio service for a device and storage root. Alternatively,
configure `SourcceyHostConfig.events.local_audio` and let the existing host own
5557. Do not enable both listeners. The host still defaults to events disabled.
`port_zmq_events` overrides the port; when it is `None`, the legacy
`port_zmq_text_in` value (5557) names this same bidirectional channel.

Bindings default to loopback. For another computer, use an authenticated tunnel
or equivalent access control. This transport supplies no authentication or
encryption; session IDs are not credentials. The WebSocket motor relay does not
forward events. For example, a separately configured SSH tunnel can expose the
robot's loopback 5557 to the controller's loopback 5557.

For a trusted LAN deployment, the service can instead bind directly to the
robot's LAN IP, with `allowed_peer_addresses` set to exact controller IPv4
addresses. For example, `"bind_host": "192.168.1.81"` and
`"allowed_peer_addresses": ["192.168.1.194"]` restrict TCP acceptance to that
computer. The controller then uses `tcp://192.168.1.81:5557` directly. This
optional source-IP filter is not encryption or client authentication; update it
if the controller's DHCP address changes. Omitting the list preserves existing
behavior. Restarting the service resets the runtime audio switches to off.

## Controller usage

A client sends an operation name as the event code, with its arguments and a
stable request ID. Builders return an event without sending it, so the caller
can retain the exact payload for retries:

```python
from lerobot_robot_sourccey.robots.sourccey.modules.events import AudioClient

client = AudioClient("tcp://127.0.0.1:5557", session_id="demo-session",
                     robot_id="sourccey", profile_id="sourccey-audio-v3")
enable = client.set_enabled("enable-1", playback=True, microphone=True)
client.send(enable)
# Receive the completed acknowledgment before submitting work.

speech = client.speak_text("greeting-1", "Hello, I am Sourccey.")
client.send(speech)
# client.recv(timeout_ms) yields queued, playing, then a terminal result.

recording = client.record_microphone("capture-1", duration_ms=3000)
# Send after speech completes; retrieve result["audio"] on completion.
# Close the client when finished.
```

Keep this client on its own caller thread, separate from motor traffic.
`send()` is nonblocking and may raise `zmq.Again` while disconnected/full.
Timeouts are uncertain outcomes. Reconnect and retry the entire original event
with its original ID, not a new ID. The client does not retry automatically.

The [controller example](../../examples/audio_events.py) provides explicit CLI
commands, bounded waiting, safe retries during one invocation, and recording
integrity checks. For a configured service and tunnel:

```bash
python examples/audio_events.py --session demo-session status
python examples/audio_events.py --session demo-session enable --playback --microphone
python examples/audio_events.py --session demo-session speak "Hello, I am Sourccey."
python examples/audio_events.py --session demo-session record --duration-ms 3000 --output heard.wav
python examples/audio_events.py --session demo-session stop-playback
python examples/audio_events.py --session demo-session stop-recording
python examples/audio_events.py --session demo-session disable
```

Each `enable` command specifies both switches: omitting one turns that direction
off. A disable cancels its queued and active work immediately and prevents new
work. Disabling microphone input also prevents recording downloads, including
retries of previously successful chunk requests. It does not erase recordings
already saved or delivered to a computer. A retry of an old switch/status
request returns its original result snapshot; use a new ID to change/read current
state. Host permissions cannot be elevated by remote enable events.

## Contracts and transfer

The [schema-2 output contract](../../src/lerobot_robot_sourccey/robots/sourccey/modules/events/audio-event.schema.json)
was reviewed against `robot-harness/schemas/AUDIO_EVENTS.md`,
`audio-event.schema.json`, and `src/audio_events.rs` in the sibling `llm-test`
repository. Existing schema-2 output requests and result fields are preserved.
The new input/control/transfer operations use a separate local
[schema-3 extension](../../src/lerobot_robot_sourccey/robots/sourccey/modules/events/audio-event-v3.schema.json);
the harness has not been changed to emit or validate this extension.

Use a ZeroMQ DEALER connecting to the host's ROUTER. Each event and each result
is one UTF-8 JSON frame, without a REQ delimiter. Events have these fields:

```json
{
  "schema_version": 3,
  "kind": "audio_event",
  "request_id": "capture-1",
  "session_id": "demo-session",
  "robot_id": "sourccey",
  "profile_id": "sourccey-audio-v3",
  "ttl_ms": 2000,
  "command": {
    "operation": "record_microphone",
    "device_id": "microphone",
    "duration_ms": 3000,
    "max_duration_ms": 5000
  }
}
```

`ttl_ms` bounds latest start from first receipt, never renewed by retries.
`max_duration_ms` includes synthesis/capture, playback, and processing. Capture
must leave a processing margin above `duration_ms`. Recording duration defaults
to a 10-second policy cap; all processing budgets are at most 60 seconds.

Results retain `request_id`, `session_id`, `status`,
`recorded_at_monotonic_ms`, and `detail`. Output uses `queued`, `playing`, and
terminal statuses `completed`, `failed`, `cancelled`, `expired`, `rejected`, or
`unknown`. Capture uses `recording` in place of `playing`. Completion means a
successful utility exit and validated full output, not proof of audibility.
Receiver monotonic timestamps are not comparable across reboots.

A completed capture additionally includes `audio` with `artifact_id`,
`encoding` (`wav_pcm_s16le`), `sample_rate_hz`, `channels`, `frames`, `size_bytes`,
and `sha256`. Send `get_audio` with that `artifact_id` and an integer `offset`
starting at zero. Its completed result includes `chunk` with `artifact_id`,
`offset`, `next_offset`, `size_bytes`, `eof`, `encoding: "base64"`, and `data`.
Decode the chunk and continue at `next_offset` until `eof`; verify the final byte
count and SHA-256. Each distinct offset uses a distinct request ID; a lost reply
can be recovered by retrying the identical chunk request. Arbitrary filenames,
URLs, and recordings from other sessions cannot be downloaded.

State/control results additionally include `audio_state`, with host permissions,
runtime switches, executor availability, and the uncertainty fence. Without an
executor, output requests remain explicitly rejected.

## Bounds, cancellation, and recovery

The scheduler runs on its own thread; local synthesis and device I/O run in a
supervised subprocess. Queue size defaults to four pending jobs, with explicit
overflow rejection. Stops and switches bypass that queue. Pending expiry is
checked while another job is active and again at dequeue. One job runs at a time.

Socket send/receive high-water marks are 32 and messages are limited to 16384
bytes. No event socket uses conflation. Oversized messages may be disconnected
by ZeroMQ; other invalid frames/fields/identities receive rejection. Chunk replies
fit in the existing message limit and outgoing results never block motor work.

Request IDs are ledgered before execution. Identical retries return the latest
result without replaying sound or recording again. Conflicting payloads are
rejected. Notifications are best effort; recover the authoritative result through
an identical retry. A reconnect updates that request's notification route.

The worker bounds WAV files at 2 MB, checks PCM16 format and exact capture frame
counts, and includes synthesis in the deadline. It does not truncate long speech
and report success. Cancellation kills the worker process group and discards
partial capture. A parent-owned pipe lets an orphaned worker detect controller
exit and stop its child. A file lock prevents overlapping workers using the same
storage root. Unconfirmed cancellation disables further execution and reports
`unknown`; it never becomes a false success.

The persistent ledger marks interrupted queued/playing/recording requests
`unknown` after restart. They are never automatically replayed. Old unknown
outcomes remain unknown even after device reconciliation. Request IDs alone do
not guarantee cross-crash exactly-once playback. Use one service per ledger and
storage root; do not evict IDs during an active session.

Recordings are private files under their session directory. Storage defaults to
128 clips or 64 MB across sessions, reserves the maximum clip size before capture,
and rejects full storage without silently deleting clips. Retire old recordings
and ledger entries explicitly after retiring their sessions. Temporary task files
are cleaned on completion/cancellation and stale tasks on a subsequent startup
when no worker holds the device lock. Persistent disk errors stop the event worker
and are logged; they do not touch motor control.

Offline tests use fake processes, temporary files/ledgers, and ephemeral loopback
sockets. Hardware playback/capture still needs commissioning on the configured
robot before deployment.

Return to [control systems](README.md).
