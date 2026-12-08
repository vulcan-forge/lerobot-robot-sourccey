# Remote control and telemetry

Sourccey 0.2.9 keeps the existing LeRobot ports: **5555** accepts presence-safe
Protobuf motor patches, **5556** sends Protobuf observations, and **5557** is the
independent bidirectional ZeroMQ DEALER/ROUTER event channel. No 5558/5559 service
is needed. A connection alone never requests movement or audio playback.

## Motion

Protocol version 1 and the existing motor field numbers remain unchanged. Two
additive action fields support remote manual control:

- `stop_motion` (field 9), applied only when named in `update_fields`, stops base
  output, stops the lift position-controller thread, and loads current positions
  as holding goals on torqued arms. It does not release holding torque.
- `expires_at_unix_ms` (field 10) rejects motor packets that have expired or are
  more than five seconds in the future. Zero preserves existing LeRobot clients.
  New UI clients must advertise/check the capability and use short deadlines.

The host advertises capabilities and its wall clock through telemetry. Inkling
uses that sample plus elapsed local monotonic time for a 300 ms wire deadline.
It sends held base/lift input at up to 20 Hz with a 350 ms server lease; buttons,
keyboard release, page blur/hiding, disconnect and stale observations cancel it.
A stopped or reconnected client never resumes an old lease. The host's independent
500 ms watchdog stops base/lift and holds active arm positions on command silence.
The watchdog is armed only after the first valid, unexpired command.

Base X/Y/yaw are normalized motor commands, **not metres/second or radians/second**.
Positive X is forward, positive Y left, positive yaw left. Manual Inkling controls
request magnitude 1.0; the model tool retains a 0.4 maximum. The robot applies the
wheel startup ramp below to every normal controller. Lift position is calibrated −100 to +100; held jogging
keeps a target only two units ahead of fresh measured position. Joint positions
are −100 to +100, except grippers 0–100. Inkling servo tools accept relative steps
up to five units; UI buttons step by two. Host follower safety and calibration
checks still apply. Degree-mode arms are not supported by these normalized UI
controls. Enabling arm torque first preloads the measured positions of all joints.

A send result confirms serialization/transport, **not execution or physical
completion**. Observe the reported positions and cameras. The motion path uses
latest state rather than a discrete event queue; audio request IDs do not apply.
Use one observation consumer per robot: PUSH/PULL divides frames across consumers.

## Wheel startup ramp

Version 0.2.9 enables a linear wheel startup ramp by default on the robot,
after mecanum mixing and before PWM output. With regular command traffic, a
full-output request starts at **0%, reaches 50% after 250 ms and 100% after
500 ms**. A smaller target uses the same PWM increase rate: 10% takes 50 ms.
All four wheel values are scaled together to preserve the requested direction.
This replaces the previous initial 20% jump and four-second staircase; the new
ramp reaches full output sooner, so battery behavior still needs measurement.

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

robot = Sourccey(SourcceyConfig(id="sourccey", wheel_soft_start_duration_s=0.5))
```

The standalone host exposes the same settings at startup:

```bash
sourccey-host                                      # enabled; 0.5 seconds
sourccey-host --wheel-soft-start-duration-s 1.0      # slower full-scale ramp
sourccey-host --no-wheel-soft-start                 # immediate wheel targets
```

For LeRobot commands using the robot dataclass, set
`--robot.wheel_soft_start_duration_s=0.5`. To bypass the ramp explicitly, use
`SourcceyConfig(wheel_soft_start_enabled=False)` or
`--robot.wheel_soft_start_enabled=false`. Restart the host to change its setting.
This is trusted robot/host configuration; remote motor packets cannot switch it.
Disabling bypasses the acceleration ramp, while target validation, explicit stop
and the host watchdog remain active. The deployed robot keeps the default **on**.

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
