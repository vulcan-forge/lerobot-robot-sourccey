# Vulcan app connection

Version 0.2.13 implements `vulcan-robot/v1` with separate actions, observations
and events WebSockets. The shared `sourccey-host` remains the only hardware owner;
the relay passes commands through its bounded mailbox and forwards snapshots and
requests to the existing event service.

Use matching Sourccey Kiosk and Vulcan app builds. Generate **Pair a robot** in the
app and enter the code on the kiosk. The kiosk stores its device capability in a
private `vulcan_app_credentials.json`; legacy desktop credentials remain separate.
Then connect from the browser to view the observation host. Full kiosk setup
starts it automatically after local startup, with only cameras and sensors.
Motor power and arm calibration are not required for viewing. Enable workstation
actions explicitly on the kiosk before sending fresh input; the same sockets
remain connected. HTTP lookup `/api/v1/robot/session/active` authenticates using the saved
device capability. Idle lookup cannot fall back to a saved session in this
protocol.

| Channel | Route | Payload |
| --- | --- | --- |
| actions | `/ws/robot/actions` | JSON `robot.command.v1` and queued acknowledgements |
| observations | `/ws/robot/observations` | JSON `robot.status.v1` followed by existing binary SourcceyRobotState |
| events | `/ws/robot/events` | JSON `robot.event.v1` and `robot.event_result.v1` |

All connections use the trusted saved service origin, WSS port 443, session ID
and role `robot`. Bearer authentication is a header, never a URL query. HTTPS/WSS
is required for hosted origins. Explicit Local / Custom pairing may opt into
HTTP/WS for a private numeric LAN host; public plaintext hosts and credential
URLs are still rejected. Loopback development remains supported. There is no saved-session
fallback after a new-protocol idle lookup. Redirects cannot forward credentials.

Manual commands carry `manual: {keys: ["w"], speed: 0}` plus
`expires_at_unix_ms` on the robot clock. Keys are the existing desktop mapper's
w/a/s/d/z/x; speed indices 0/1/2 preserve existing speed levels and translation
slew. An empty key list sends immediate zero while allowing mapper slew state to
settle. Explicit action patches remain supported by the shared host. The app
uses deadlines 250 ms ahead, bounded again on the host to 500 ms maximum. Clock
offset comes from current observations. Stale/rejected commands and heartbeats
cannot renew motion. The owning source losing its channel stops physical motion while action
acceptance stays enabled. Fresh input is required to move again; old motion is
never replayed. Standalone legacy remote sessions still exit on terminal control errors.

`robot.event.v1` contains the outer session ID and
`event: {request_id, ttl_ms, command}`. The bridge overwrites local session/robot/
profile identity with trusted host values. An authenticated observation connection can submit events independently of
motor ownership; standalone remote mode retains its cloud-lease requirement. Request parsing, deduplication, bounds, enable switches,
execution and results remain in the existing event channel. Remote traffic cannot
select device paths. Software speaker/microphone switches start disabled.

During a short microphone recording, optional progress results with status
`recording` carry `levels_dbfs` for the same request ID. Each batch contains
up to ten 25 ms mono RMS measurements, oldest first. They are transient and
may be dropped. Only a completed recording returns an artifact for download.
For early completion send a separate `stop_recording` command with the same
device and `finish_request_id` set to the active recording request ID. The
original request returns the artifact. An unmatched ID is rejected. Omitting
this field cancels the recording without keeping the partial clip.
Older hosts omit the measurements. Clients must still enforce the original deadline.

Pass `--events-config PATH` to enable a trusted local audio/event profile. Kiosk
full setup creates it at `/etc/sourccey-kiosk/events.json`. It specifies
`enabled`, `profile_id`, `recording_root`, `ledger_path`, `playback_allowed`,
`microphone_allowed`, and `speaker_devices`/`microphone_devices` alias maps.
The default binds 127.0.0.1:5557; LAN access requires explicit `bind_host` and
`allowed_peer_addresses` and an isolated trusted network. LAN telemetry includes
session/robot/profile event identity. The bridge itself always connects locally.
Local driving initializes neither audio nor cameras.

`--mode observe --control-fd FD` starts only the observation owner. Its inherited
local Unix datagram channel accepts `{ "actions": true }` or `{ "actions": false }`
from the kiosk supervisor. Enabling constructs a camera-free motor controller;
early/buffered actions are discarded. Explicit disabling, stop or motor read failure releases that controller while observations continue. A watchdog stops motion without releasing the controller. Unknown motor
positions are absent from the Protobuf instead of fabricated zero readings.
The profile `/etc/sourccey-kiosk/observations.json` controls automatic background
viewing (`enabled: true` by default). Stopping the whole job suspends automatic
viewing until the next service start or an explicit observation start.

The matching Vulcan app keeps its registry in memory for up to seven days;
restarts/redeployments or expiry require pairing again. AI/API/MCP credentials
remain read-only. This protocol replaces the previous single cloud socket;
upgrade the app and kiosk runtime together. Ordinary kiosk UI updates do not
replace the Python environment, so rerun full setup to install this revision.

Run the full pytest suite with `PYNPUT_BACKEND=dummy` for simulated hardware
checks, including real local WebSockets and ZMQ event requests. Physical Pi
commissioning is still required before customer deployment.
