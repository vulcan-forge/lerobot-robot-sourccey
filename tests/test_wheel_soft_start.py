from __future__ import annotations

import pytest
from test_action_patch_protocol import _physical_robot_stub

from lerobot_robot_sourccey.motors.wheel_soft_start import WHEELS, WheelSoftStart


class Clock:
    now = 0.0

    def __call__(self):
        return self.now


def vector(magnitude=1.0):
    return {name: magnitude * sign for name, sign in zip(WHEELS, (1, -1, 1, -1))}


def held(ramp, clock, until, targets=None):
    targets = vector() if targets is None else targets
    while clock.now + 0.02 < until:
        clock.now = round(clock.now + 0.02, 8)
        ramp.apply(targets)
    clock.now = until
    return ramp.apply(targets)


@pytest.mark.parametrize("hz", [20, 30, 60])
def test_full_output_ramps_from_zero_to_full_in_half_a_second(hz):
    clock = Clock()
    ramp = WheelSoftStart(enabled=True, clock=clock)
    assert ramp.apply(vector()) == vector(0)
    for tick in range(1, hz + 1):
        clock.now = tick / hz
        assert ramp.apply(vector()) == pytest.approx(vector(min(1, clock.now / 0.5)))


def test_partial_targets_are_not_forced_up_and_ratios_are_preserved():
    clock = Clock()
    ramp = WheelSoftStart(enabled=True, clock=clock)
    requested = dict(zip(WHEELS, (1, -0.5, 0.25, 0)))
    assert ramp.apply(requested) == dict.fromkeys(WHEELS, 0)
    assert held(ramp, clock, 0.25, requested) == pytest.approx(
        dict(zip(WHEELS, (0.5, -0.25, 0.125, 0)))
    )
    assert held(ramp, clock, 0.5, requested) == pytest.approx(requested)
    ramp.reset()
    ramp.apply(vector(0.1))
    assert held(ramp, clock, 0.55, vector(0.1)) == pytest.approx(vector(0.1))


def test_stop_and_watchdog_reset_next_start_immediately():
    clock = Clock()
    robot = _physical_robot_stub()
    robot._wheel_soft_start = WheelSoftStart(enabled=True, clock=clock)
    robot.send_action({"x.vel": 1})
    for tick in range(1, 16):
        clock.now = tick / 30
        robot.send_action({"x.vel": 1})
    assert max(
        abs(v) for v in robot.dc_motors_controller.actions[-1].values()
    ) == pytest.approx(1)
    robot.z_actuator.stop_position_controller = lambda: None
    robot.stop_motion()
    assert robot.dc_motors_controller.actions[-1] == dict.fromkeys(WHEELS, 0)
    robot.send_action({"x.vel": 1})
    assert robot.dc_motors_controller.actions[-1] == dict.fromkeys(WHEELS, 0)
    clock.now += 0.1
    robot.send_action({"x.vel": 1})
    assert robot.dc_motors_controller.actions[-1] == pytest.approx(vector(0.2))


def test_lower_target_is_immediate_and_low_target_time_cannot_be_banked():
    clock = Clock()
    ramp = WheelSoftStart(enabled=True, clock=clock)
    ramp.apply(vector())
    held(ramp, clock, 0.5)
    assert ramp.apply(vector(0.1)) == pytest.approx(vector(0.1))
    held(ramp, clock, 5, vector(0.1))
    assert ramp.apply(vector()) == pytest.approx(vector(0.1))
    assert held(ramp, clock, 5.05) == pytest.approx(vector(0.2))


def test_reversal_and_a_newly_started_wheel_restart_at_zero():
    clock = Clock()
    ramp = WheelSoftStart(enabled=True, clock=clock)
    ramp.apply(vector())
    held(ramp, clock, 0.5)
    assert ramp.apply(vector(-1)) == vector(0)
    assert held(ramp, clock, 1, vector(-1)) == pytest.approx(vector(-1))
    ramp.reset()
    partial = dict(zip(WHEELS, (1, 0, 1, 0)))
    ramp.apply(partial)
    held(ramp, clock, 2, partial)
    assert ramp.apply(dict.fromkeys(WHEELS, 1)) == dict.fromkeys(WHEELS, 0)
    assert held(ramp, clock, 2.5, dict.fromkeys(WHEELS, 1)) == pytest.approx(
        dict.fromkeys(WHEELS, 1)
    )


def test_missing_packets_clock_rollback_and_delayed_packet_cannot_jump_to_full():
    clock = Clock()
    ramp = WheelSoftStart(enabled=True, clock=clock)
    ramp.apply(vector())
    clock.now = 0.4
    assert ramp.apply(vector()) == pytest.approx(vector(0.2))
    clock.now = 10
    assert ramp.apply(vector()) == vector(0)
    clock.now = 9
    assert ramp.apply(vector()) == vector(0)
    assert held(ramp, clock, 9.5) == pytest.approx(vector(1))


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), 1.1, True, "1"])
def test_invalid_targets_reset_the_ramp(bad):
    ramp = WheelSoftStart(enabled=True)
    with pytest.raises(ValueError):
        ramp.apply({**vector(), "front_left": bad})
    assert ramp.apply(vector()) == vector(0)


def test_lift_and_arm_patches_do_not_advance_wheel_acceleration():
    clock = Clock()
    robot = _physical_robot_stub()
    robot._wheel_soft_start = WheelSoftStart(enabled=True, clock=clock)
    robot.send_action({"x.vel": 1})
    count = len(robot.dc_motors_controller.actions)
    clock.now = 5
    robot.send_action({"z.pos": 10})
    robot.send_action({"left_shoulder_pan.pos": 12})
    assert len(robot.dc_motors_controller.actions) == count
    robot.send_action({"x.vel": 1})
    assert robot.dc_motors_controller.actions[-1] == dict.fromkeys(WHEELS, 0)


@pytest.mark.parametrize("kwargs", [{}, {"enabled": False}])
def test_disabled_ramp_passes_targets_but_still_validates_them(kwargs):
    ramp = WheelSoftStart(**kwargs)
    for requested in (vector(), vector(-1), vector(0.1), vector(0)):
        assert ramp.apply(requested) == requested
    with pytest.raises(ValueError):
        ramp.apply({**vector(), "front_left": float("nan")})


@pytest.mark.parametrize("enabled", [True, False])
def test_robot_config_reaches_limiter_without_hardware(tmp_path, monkeypatch, enabled):
    import lerobot_robot_sourccey.robots.sourccey_z_actuator.sourccey_z_actuator as z_module
    from lerobot_robot_sourccey import Sourccey, SourcceyConfig

    monkeypatch.setattr(z_module, "HF_LEROBOT_CALIBRATION", tmp_path)
    robot = Sourccey(
        SourcceyConfig(
            calibration_dir=tmp_path,
            cameras={},
            wheel_soft_start_enabled=enabled,
            wheel_soft_start_duration_s=1,
        )
    )
    assert robot._wheel_soft_start.enabled is enabled
    assert robot._wheel_soft_start.duration_s == 1
    assert robot._wheel_soft_start.apply(vector()) == pytest.approx(
        vector(0 if enabled else 1)
    )


def test_duration_override_and_cli_default():
    from lerobot_robot_sourccey import SourcceyConfig
    from lerobot_robot_sourccey.robots.sourccey.sourccey_host import build_parser

    clock = Clock()
    ramp = WheelSoftStart(enabled=True, duration_s=1, clock=clock)
    ramp.apply(vector())
    assert held(ramp, clock, 0.5) == pytest.approx(vector(0.5))
    parser = build_parser()
    assert parser.parse_args([]).wheel_soft_start is False
    assert SourcceyConfig().wheel_soft_start_duration_s == 0.5
    assert parser.parse_args([]).wheel_soft_start_duration_s == 0.5
    assert (
        parser.parse_args(
            ["--wheel-soft-start-duration-s", "1"]
        ).wheel_soft_start_duration_s
        == 1
    )
    assert parser.parse_args(["--no-wheel-soft-start"]).wheel_soft_start is False
    assert parser.parse_args(["--wheel-soft-start"]).wheel_soft_start is True
    assert SourcceyConfig().wheel_soft_start_enabled is False


@pytest.mark.parametrize(
    "value", [False, 0, -1, float("nan"), float("inf"), "0.5", None]
)
def test_duration_must_be_positive_and_finite(value):
    from lerobot_robot_sourccey import SourcceyConfig

    with pytest.raises(ValueError):
        SourcceyConfig(wheel_soft_start_duration_s=value)
    with pytest.raises(ValueError):
        WheelSoftStart(duration_s=value)


@pytest.mark.parametrize("enabled", ["false", 0, 1, None])
def test_enable_configuration_must_be_boolean(enabled):
    from lerobot_robot_sourccey import SourcceyConfig

    with pytest.raises(ValueError, match="boolean"):
        SourcceyConfig(wheel_soft_start_enabled=enabled)
    with pytest.raises(ValueError, match="boolean"):
        WheelSoftStart(enabled=enabled)


def test_default_wheel_output_and_watchdog_stop_without_ramp():
    robot = _physical_robot_stub()
    robot._wheel_soft_start = WheelSoftStart()
    robot.send_action({"x.vel": 1})
    assert robot.dc_motors_controller.actions[-1] == vector()
    robot.send_action({"x.vel": .8})
    assert robot.dc_motors_controller.actions[-1] == pytest.approx(vector(.8))
    robot.z_actuator.stop_position_controller = lambda: None
    robot.stop_motion()
    assert robot.dc_motors_controller.actions[-1] == dict.fromkeys(WHEELS, 0)
