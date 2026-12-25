# Remote control and telemetry

Sourccey 0.4.0rc1 uses the LeRobot ports. **5555** accepts presence-safe
Protobuf motor patches, **5556** sends Protobuf observations, and **5557** is the
independent bidirectional ZeroMQ DEALER/ROUTER event channel. No 5558/5559 service
is needed. A connection alone never requests movement or audio playback.

## Motion

Protocol 3 requires matching clients and hosts. Both grippers increase from 0 closed to 100 open. For normalized shoulder lifts,
−100 is down and +100 is up on both sides. Use the same sign for observations
and targets. Only run policies trained in these coordinates. Two action fields
support remote manual control.

- `stop_motion` (field 9), applied only when named in `update_fields`, stops base
  output, stops the lift position-controller thread, and loads current positions
  as holding goals on torqued arms. On the shared host it also ends action acceptance until an explicit Start.
  It does not release holding torque.
- `expires_at_unix_ms` (field 10) rejects motor packets that have expired or are
  more than five seconds in the future. Zero preserves existing LeRobot clients.
  New UI clients must advertise/check the capability and use short deadlines.

The host advertises capabilities and its wall clock through telemetry. Inkling
uses that sample plus elapsed local monotonic time for a 300 ms wire deadline.
It sends held base/lift input at approximately 30 Hz with a 350 ms server lease; buttons,
keyboard release, page blur/hiding, disconnect and stale observations cancel it.
A stopped or reconnected client never resumes an old lease. The host's independent
500 ms watchdog stops base/lift and holds active arm positions on command silence.
The watchdog is armed only after the first valid, unexpired command. Hosts
advertising `persistent_actions: true` keep accepting actions after that motion
stop. Normal release sends ordinary zero wheel velocities (and measured lift
position when ending a jog); only explicit Stop ends action acceptance.

Base X/Y/yaw are normalized motor commands, **not metres/second or radians/second**.
Positive X is forward, positive Y left, positive yaw left. A base with reversed
forward and backward motion and correct strafe and yaw can use the host option
`--invert-forward` or the robot service environment variable
`SOURCCEY_INVERT_FORWARD=1`. The default is off. The host applies the same
correction to wheel commands and measured velocity. Stop actions before
changing the setting and restart the host to apply it. Leave client bindings unchanged.

Manual Inkling controls
request magnitude 0.8; the model tool allows up to 0.8. The robot applies the
requested value immediately by default, with the startup ramp disabled. Lift position is calibrated −100 to +100; held jogging
keeps a target only two units ahead of fresh measured position. Joint positions
are −100 to +100, except grippers 0–100. Inkling servo tools accept relative steps
up to five units; UI buttons step by two. Host follower safety and calibration
checks still apply. Degree-mode arms are not supported by these normalized UI
controls. Enabling arm torque first preloads the measured positions of all joints.

A send result confirms serialization/transport, **not execution or physical
completion**. Observe the reported positions and cameras. The motion path uses
latest state rather than a discrete event queue; audio request IDs do not apply.
Use one observation consumer per robot: PUSH/PULL divides frames across consumers.

See [the shared host runtime](04-host-runtime.md) for local/LAN/cloud ownership,
command deadlines, disconnect behavior and the kiosk migration boundary.

## Wheel startup ramp

Version 0.2.10 disables the wheel startup ramp by default. Wheel commands
pass through immediately after mecanum mixing: a 100% request starts at 100%,
and smaller requests retain their requested values. Explicit stops and the
host watchdog remain active. The existing keyboard mapper still starts at its requested speed from rest and
slews X/Y changes while moving. Its speed levels, slew rates and mecanum
conversion match the desktop runtime (`0.2.4.dev12`); rotation retains the
original immediate mapping. Disabling this added startup ramp does not remove
that keyboard slew. This controls PWM output, not measured wheel speed.

The optional linear ramp is still available. When enabled, a full-output
request starts at **0%, reaches 50% after 250 ms and 100% after 500 ms** with
regular command traffic. A smaller target uses the same PWM increase rate:
10% takes 50 ms. All four wheel values are scaled together to preserve direction.
The following ramp timing and restart rules apply only when it is enabled.

Stopping, lower targets and watchdog stops take effect immediately. Stop/restart,
reversal, a newly starting wheel or a gap of 500 ms in wheel-command traffic
restarts the ramp from zero. Unused time at a low target is not banked for a
later jump. Only fresh wheel commands can increase output; arm-only/lift-only
commands cannot advance wheel acceleration. A delayed packet credits at most
100 ms of acceleration, so sparse traffic can take longer than 500 ms to reach
full output. Lift and servo commands are otherwise unchanged.

Configure the full-scale ramp duration in seconds (positive and finite):

```python
from lerobot_robot_sourccey import Sourccey, SourcceyConfig

robot = Sourccey(SourcceyConfig(
    id="sourccey", wheel_soft_start_enabled=True, wheel_soft_start_duration_s=0.5,
))
```

The standalone host exposes the same settings at startup:

```bash
sourccey-host                                      # immediate wheel targets
sourccey-host --wheel-soft-start                    # optional 0.5-second ramp
sourccey-host --wheel-soft-start --wheel-soft-start-duration-s 1.0
sourccey-host --no-wheel-soft-start                 # explicitly disabled
```

For LeRobot commands using the robot dataclass, set
`--robot.wheel_soft_start_enabled=true --robot.wheel_soft_start_duration_s=0.5`.
To bypass the ramp explicitly, use
`SourcceyConfig(wheel_soft_start_enabled=False)` or
`--robot.wheel_soft_start_enabled=false`. Restart the host to change its setting.
This is trusted robot/host configuration; remote motor packets cannot switch it.
Disabling bypasses the acceleration ramp, while target validation, explicit stop
and the host watchdog remain active. The deployed kiosk keeps the ramp **off**.

The limiter detects zero **commanded wheel output**, not physical motion: this
base has no wheel-speed feedback in this path. It is a PWM soft start, not a
current limiter or stall detector. It does not establish the cause of power loss
or guarantee that a power-system fault is fixed. Measure battery voltage and
current during starts and reversals on the physical robot before rollout.

## Observations

The five default camera keys are `front_left`, `front_right`, `wrist_left`,
`wrist_right`, and `front_bottom` (`/dev/cameraFrontBottom`). Missing cameras do
not prevent startup. Camera health distinguishes fallback black frames from live
images. The LD19 alias `/dev/lidarFront` supports the known CP2102 on hub port
1.2.2 or 1.2.3 in the packaged udev rules.

State field 7, `telemetry_json`, is an optional UTF-8 JSON object capped at 128 KiB.
Its `schema_version` is 1; old clients ignore the field. Existing camera and motor
fields are unchanged. The Python converter exposes this as `observation['telemetry']`.
The local robot's dataset feature definitions are unchanged.

- `lidar`: enabled/healthy/error/age_s and the latest `scan`, with timestamp_ns,
  sensor_timestamp_ms, rotation_hz and at most 720 `[angle_deg, distance_m,
  intensity]` returns. Angles are clockwise from the sensor's forward mark.
- `imu`: acceleration in m/s², angular velocity in rad/s, magnetic field in µT,
  temperature in °C, sample time and explicit health. No orientation estimate
  is fabricated. Healthy readings are sampled at 10 Hz.
- `battery`: gauge readings, sampled_at, age_s and explicit health, sampled every
  five seconds. Missing hardware reports unhealthy, never a synthetic percentage.
- `cameras`: per-camera health; `capabilities`: base/lift/arm readiness, units,
  torque state and support for expiring commands; `host_time_ms`: host wall clock.

LiDAR, IMU and battery use background workers. The motor loop only copies their
cached snapshots. Arm calibration readiness is verified once at connection;
capability snapshots do not read calibration registers. Sensor exceptions retry with backoff and do not disconnect the
robot. LiDAR becomes unhealthy after one second, IMU after two, battery after 15.
The host sends state keepalives even if no new camera frame arrives.

## Battery requests on 5557

This read-only event is independent of playback and microphone enable flags:

```json
{"schema_version":1,"kind":"telemetry_request","request_id":"battery-1","session_id":"configured-session","robot_id":"sourccey","profile_id":"configured-profile","ttl_ms":3000,"command":{"operation":"battery_status"}}
```

The envelope must contain exactly these keys, match the configured identities,
and use an ID of 1–128 allowed identifier characters and a TTL of 1–60000 ms.
A `telemetry_result` echoes identity/request fields, with `completed` and a dated
`battery` snapshot, `unavailable` for stale/missing samples, or `rejected` for an
invalid/conflicting request. No battery hardware is opened by the event thread.
It reads only the host's atomic, owner-readable cache at
`~/.cache/sourccey/battery.json` (`battery_cache_path` config, empty disables).
At most 128 request results are retained for two minutes; identical retries
return the original snapshot, conflicts reject, and overflow rejects explicitly.
Queries complete immediately rather than joining the audio queue. Restarting may
re-read a query because it has no side effect; audio retains its durable ledger.
Request a new ID to obtain a newer battery sample. Remaining runtime is not
estimated from percentage alone.

## Speech

Trusted `local_audio.tts_words_per_minute` defaults to **115** (about 66% of the
previous eSpeak default), accepts integer 80–300, and is passed as a fixed `-s`
argument. Event text cannot change engines or arguments. New setup files allow
60-second processing budgets, including synthesis, and existing files retain
permissions/device choices. For an existing 15-second profile, explicitly raise
`max_duration_ms` to 60000 when using longer/slower speech. Restarting the audio
service leaves playback and microphone disabled until explicitly enabled.

Inkling exposes owner-only move/servo/stop, speak/speaker-enable/stop-speech and
battery tools through the same bounded server paths as its UI. Authentication,
same-origin mutation checks and the configured 5557 peer allowlist are preserved.
