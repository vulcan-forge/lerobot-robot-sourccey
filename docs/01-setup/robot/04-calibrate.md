# Calibrate Sourccey

## Shoulder coordinates

Both normalized shoulder lifts use −100 at the calibrated lower endpoint
and +100 at the upper endpoint. Positive deltas raise either arm. Zero is
mid-travel, not a rest command. Offsets and mechanical limits stay in raw ticks.
The arm orientation selects homing, search direction, and Feetech normalization.
Do not recalibrate hardware just to change the coordinate convention.

Both grippers use 0 closed and 100 open. The starting jig corresponds to the
original homing tick inside each measured range. It need not be exactly zero.
Protocol 2 left-gripper targets and datasets use the opposite direction.
Do not replay them without converting the left gripper in actions and observations
to `100 - old_value` and checking the resulting poses.

Use protocol 3 throughout the robot and workstation. Replace both together.
Use only poses, datasets and policies recorded for these shoulder coordinates.
There is no automatic conversion. Keep actions disabled during installation.

Run calibration on the robot computer with `sourccey-host` stopped. Soft
auto-calibration applies the packaged arm ranges and saves the current Z sensor
limits without moving Z:

```bash
uv run sourccey-calibrate
```

To redetect the physical arm limits and both Z endpoints, clear people and
obstacles from the robot's full workspace, then acknowledge the movement:

```bash
uv run sourccey-calibrate --full-reset --yes
```

One arm can be calibrated without connecting the other arm, base, or Z
actuator:

```bash
uv run sourccey-calibrate --arm left
uv run sourccey-calibrate --arm right --full-reset --yes
```

Use `--left-arm-port`, `--right-arm-port`, `--id`, or
`--calibration-dir` to override their configured values.

Next, [start the robot host](05-host.md), or return to the [robot setup
index](README.md).
