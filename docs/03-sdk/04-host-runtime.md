# Shared host runtime

Sourccey 0.2.16 uses one `host_runtime.run_session()` implementation for the
standalone `sourccey-host` command and the robot kiosk. The package owns local
keyboard mapping, LAN sockets, the WebSocket adapter, telemetry and device
cleanup. The kiosk supervisor supplies an inherited control channel, status
path and exclusive hardware lock. It has no motor loop or WebSocket client.

The host defaults to remote mode. Local mode requires `--mode local --control-fd
FD`; it opens no cameras or cloud connection. Both modes use the existing
calibration without automatic calibration movement. Calibrate both arms before
enabling motor actions. Observation-only viewing needs neither motor power nor
arm calibration; see [Vulcan connections](../02-control-systems/vulcan-connection.md). Full kiosk setup creates `/run/sourccey-motion.lock` and
sets device permissions. For an isolated non-robot test environment, supply an
existing lock file with `--lock-path`; hosts sharing hardware must share that
same lock. `--lock-fd` is reserved for a supervisor holding that exact lock.

The startup ramp stays disabled by default. The desktop X/Y slew, speed levels,
mecanum conversion and motor driver remain unchanged. Local release still stops
hardware immediately. The mapper receives idle ticks without issuing movement,
so rapid direction changes do not clear smoothing state.

## Remote ownership and expiry

The kiosk's observation host supports simultaneous bounded inputs from Studio
Desktop over LAN and one paired web session. The first accepted input for
each part claims that part until release or expiry. The map in
`telemetry.control.drivers` identifies the current source of `base`, `lift`,
`left` and `right`. An occupied part rejects a conflicting command in full.
For example, Desktop can drive while the browser steps the right arm.
An explicit Stop from either client ends action acceptance for both.

The `owner` field still covers exclusive sessions, including kiosk driving and
legacy LAN commands without deadlines. Standalone hosts are exclusive too.
LAN commands use ZeroMQ PUSH to port 5555 and observations use PULL on 5556
by default. Observation frames are distributed among LAN readers. Use a
single Desktop on a trusted robot LAN. Peer addresses cannot authenticate
individual users. The paired browser uses the WebSocket relay.

Hosts advertising `persistent_actions: true` keep action acceptance enabled
between commands. Zero velocity is an ordinary base patch; there is no special
release message. A lift jog ends by targeting its current measured position.

The default watchdog is 500 ms. An arm-only command cannot refresh a previous
base/lift lease. Invalid messages and WebSocket heartbeats do not refresh motion.
Expiry stops the affected parts and releases their claims. Cloud connection loss
stops the cloud-controlled parts. Other drivers' independent commands keep their
original deadlines. A rejected packet is never replayed. A new authorized
connection must submit fresh input. Exclusive sessions retain their source on expiry.
Explicit `stop_motion: true` ends action acceptance and requires a new explicit
start operation. Hardware failures and shutdown also end the session.
Before any source claims control, the relay may retry without authorizing motion.

The shared runtime stops the robot before closing the relay, telemetry and
devices, including on initialization failure and termination. The supervisor and
standalone host use the same hardware lock. The supervisor may restart observation-only viewing after a service failure;
it never restarts motor actions. In `--mode observe`, explicit stop or hardware
errors disarm the motor controller while cameras and sensors continue. A motion
watchdog only stops movement; new input is still accepted.

The kiosk uses `--mode observe` with a local supervisor channel. It initializes
cameras and sensors without constructing a motor controller; read-only servo
discovery runs while actions are disabled. Explicit local enable
creates a motor controller without competing camera ownership. Stop/disarm or
missing motor readings closes that controller while viewing continues.

## WebSocket integration

`WebsocketRelayBridge` requires host callbacks and cannot forward cloud commands
into the LAN command socket. A bounded mailbox holds one command and one
observation; old snapshots are replaced. An observation worker serializes each snapshot once; the host gives independent copies to LAN and cloud, avoiding competing consumers.
Only the hardware thread dispatches motor commands.

Cloud `robot.command.v1` messages require a fresh positive integer
`command.expires_at_unix_ms` on the robot's wall clock, up to 500 ms ahead
(or the watchdog interval if shorter). For raw Protobuf, the existing deadline
field can be embedded in the payload. JSON actions retain the current schema;
only this deadline is newly required. For example, send `action: {"x.vel": 0.2}`
with an estimated robot-time deadline 250 ms ahead. Use observation `host_time_ms`
to estimate clock offset and account for network delay. Missing or expired
deadlines are rejected instead of silently assigning a new deadline on receipt.
Update existing cloud producers before using this version for cloud control.

The host validates protocol, action fields, expiry and connection identity before
dispatch. A command's lease lasts until its deadline or the watchdog, whichever
comes first. `robot.action_ack.v1` now includes `stage: "queued"`: receipt is not
execution or physical completion. The standalone relay entry supports `--once`
and `--ws-only` diagnostics only; run `sourccey-host` for control.

Regression tests exercise ownership, malformed/expired input, stale wheel
leases during arm commands, lock exclusion, teardown, a real local WebSocket
connection and relay cancellation. Physical Pi timing and cloud deployment
compatibility still require commissioning.

Local input also accepts `wa`, `wd`, `sa` and `sd` for diagonal driving. These use the same desktop keyboard mapper, slew and expiring press lease. An expired or released press cannot be renewed by a delayed UI packet.

## Touchscreen driving during action acceptance

The supervised observation host accepts expiring kiosk drive packets over its
inherited Unix datagram channel while actions are explicitly enabled. No second
hardware owner or LAN client is started. The touchscreen can claim exclusive
control when no remote driver has an active claim. Kiosk input uses the desktop keyboard
mapper, speeds and X/Y slew; lift-only input never sends wheel targets. Release
and the 300 ms deadman stop movement. An expired press cannot be renewed. Kiosk
ownership remains until action disable/enable, so queued workstation commands
cannot take over on release. Conversely, workstation ownership rejects kiosk
input. Enable/disable clears held input; observations remain available.

## Observation processing outside the motor loop

The shared host uses `host_observations.ObservationPipeline` in both remote and
supervised observation mode. The hardware thread still owns motor reads/writes,
command arbitration, slew, input expiry and watchdogs. It hands off read-only
snapshots; no JPEG encoding or Protobuf/JSON observation serialization runs on
that thread. Existing camera capture workers and the single hardware owner stay
in place. ZMQ sockets remain exclusively on the host thread.

Two independent daemon workers process JPEGs and serialize observations. Each
has one in-flight job and one replaceable pending slot; the output also has one
slot. Slow codecs discard intermediate raw snapshots instead of blocking motor
commands or delaying fresh joint/control telemetry. The publisher can send fresh
state without video, or reuse a recent encoded frame. Failed, unavailable, over
budget or stale images are omitted rather than represented as live video.

Protobuf and `robot.status.v1` formats are retained. `telemetry.video` reports
per-camera health, frame receipt time on the host clock, and age in milliseconds.
That receipt time describes when the host obtained a raw frame, not sensor
exposure time. Encoded frames and completed state packets expire after 500 ms;
serialization never refreshes their source timestamps. Camera capture health
remains separate from encoder availability. `telemetry.observations` reports
replaced pending snapshots and serialization/codec errors; changed errors also
appear in service logs. Images share a bounded transport budget so a large JPEG
cannot suppress fresh motor state.

Results carry the action request ID, enabled state and control owner. The host
drops a completed packet if that control generation changed, including disarm.
Worker shutdown is bounded and suppresses late results. Workers never retain
robot/controller objects, open devices or touch network sockets, so codec work
cannot keep a hardware lock alive. Raw frame providers must replace published
arrays rather than modify them in place, as the pinned OpenCV provider does.

Tests deliberately block JPEG encoding and serialization while the actual host
loop handles movement, release, press expiry and remote watchdog stops. Other
tests cover queue replacement, JPEG round-trip, timestamps, size budgets, failure
recovery, stale generations and bounded shutdown. The 30 Hz command cadence and
desktop wheel mapper are unchanged. Serial reads and camera snapshot retrieval
remain on the host thread; this is not a hard real-time guarantee or a measured
Pi latency improvement. Benchmark those remaining waits on hardware separately.

## Command-triggered host wakeups

The hardware thread waits in a `zmq.Poller` for the inherited kiosk channel,
LAN command socket, or a coalesced notification from the cloud mailbox. Cloud
commands and connection changes notify via a native socket pair; relay threads
never operate the host's ZMQ sockets or motor devices. Command arrival wakes the
host without waiting for the next periodic observation tick. The wait also ends
at the earliest kiosk press, command, moving-base or lift deadline. Closed
control channels end the host session. Notifications are bounded and late relay
callbacks after shutdown are harmless.

Periodic mapper ticks and observation reads retain their configured cadence
(30 Hz by default). A new kiosk direction/speed or release is applied immediately;
renewing the same held key only refreshes its existing deadman lease. The desktop
mapper still uses elapsed monotonic time, preserves X/Y slew across rapid changes,
and starts at the requested output from rest. No new startup ramp is enabled.
LAN/cloud command validation, exclusive source ownership, short deadlines and
explicit remote stop and motion watchdog behavior are retained. A renewal after
a kiosk press expires cannot restart it.

Extra command wakeups do not cause extra camera, joint-state or telemetry reads,
encoding submissions, or relay maintenance. Serial/device calls already running
on the owner thread can still delay processing; this is not a hard real-time
guarantee. Physical latency remains to be measured on the Pi. Real Unix/ZMQ tests
exercise arrival, release, cloud disconnect, all source deadlines and non-owner
input, with periodic observations deliberately slowed to prove independent
command handling. Regression tests compare irregular input timing directly with
the unchanged desktop mapper and keep stalled-codec coverage.

## Read-only servo health

Observation mode owns a bounded background worker that reads each configured
servo's model register without a follower/controller, calibration, torque or
configuration writes. IDs 1–6 and 7–12 use the configured left/right ports. A
missing servo or USB adapter does not prevent viewing cameras/sensors.

Before action enable, the worker must close both buses and finish. Failure to
release a port rejects enable. No discovery runs concurrently with the action
controller. During actions the status uses existing per-joint observations;
disarming restores discovery only after controller cleanup. The host status
sample includes `motors`, keyed by `left_shoulder_pan` etc., with `connected`
(true/false/null) and `age_s`. Probe results expire after 10 seconds; controller
observations after 2 seconds. UI reconnects never enable actions.
