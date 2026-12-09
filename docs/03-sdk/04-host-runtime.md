# Shared host runtime

Sourccey 0.2.13 uses one `host_runtime.run_session()` implementation for the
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

Standalone local and remote hosts are separate explicit sessions. The kiosk
shares its observation host with touchscreen and workstation control. The first
valid command claims the kiosk, existing LAN transport or a specific cloud connection.
The other source cannot take over or refresh its watchdog. LAN retains its
trusted-network protocol and zero-deadline compatibility; it does not provide
individual authentication for clients sharing that transport. Use one authorized
workstation on an isolated robot LAN.

The default watchdog is 500 ms. An arm-only command cannot refresh a previous
base/lift lease. Invalid messages and WebSocket heartbeats do not refresh motion.
Explicit stop, timeout, rejected hardware action or owning cloud connection loss
ends the session. Standalone remote mode requires a new `sourccey-host`
invocation; the kiosk disarms actions and requires an explicit start operation. Network reconnection cannot revive the old session.
Before any source claims control, the relay may retry without authorizing motion.

The shared runtime stops the robot before closing the relay, telemetry and
devices, including on initialization failure and termination. The supervisor and
standalone host use the same hardware lock. The supervisor may restart observation-only viewing after a service failure;
it never restarts motor actions. In `--mode observe`, watchdog/stop/error disarms
the motor controller while cameras and sensors continue. Explicitly enable
workstation actions again before sending new input.

The kiosk uses `--mode observe` with a local supervisor channel. It initializes
cameras and sensors without constructing motor devices. Explicit local enable
creates a motor controller without competing camera ownership. Stop/disarm or
missing motor readings closes that controller while viewing continues.

## WebSocket integration

`WebsocketRelayBridge` requires host callbacks and cannot forward cloud commands
into the LAN command socket. A bounded mailbox holds one command and one
observation; old snapshots are replaced. The host serializes observation data
once and gives independent copies to LAN and cloud, avoiding competing consumers.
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
hardware owner or LAN client is started. The first valid kiosk/LAN/cloud input
source owns that action session. Kiosk input uses the unchanged desktop keyboard
mapper, speeds and X/Y slew; lift-only input never sends wheel targets. Release
and the 300 ms deadman stop movement. An expired press cannot be renewed. Kiosk
ownership remains until action disable/enable, so queued workstation commands
cannot take over on release. Conversely, workstation ownership rejects kiosk
input. Enable/disable clears held input; observations remain available.
