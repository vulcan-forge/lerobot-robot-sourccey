from __future__ import annotations

import pytest

from lerobot_robot_sourccey.motors.wheel_soft_start import WHEELS, WheelSoftStart
from test_action_patch_protocol import _physical_robot_stub


class Clock:
    now = 0.0
    def __call__(self):
        return self.now


def vector(magnitude=1.0):
    return {name: magnitude * sign for name, sign in zip(WHEELS, (1, -1, 1, -1))}


def held(ramp, clock, until, targets=None):
    # Fresh 20 Hz traffic, independent of wall time or physical hardware.
    targets = vector() if targets is None else targets
    while clock.now + .05 < until:
        clock.now = round(clock.now + .05, 6)
        ramp.apply(targets)
    clock.now = until
    return ramp.apply(targets)


def test_full_output_starts_at_twenty_and_adds_twenty_each_second():
    clock = Clock()
    ramp = WheelSoftStart(clock=clock)
    assert ramp.apply(vector()) == pytest.approx(vector(.2))
    for second, output in ((.999, .2), (1, .4), (1.999, .4), (2, .6), (3, .8), (4, 1), (8, 1)):
        assert held(ramp, clock, second) == pytest.approx(vector(output))


def test_respects_partial_targets_and_preserves_wheel_ratios():
    clock = Clock()
    ramp = WheelSoftStart(clock=clock)
    requested = dict(zip(WHEELS, (1, -.5, .25, 0)))
    assert ramp.apply(requested) == pytest.approx(dict(zip(WHEELS, (.2, -.1, .05, 0))))
    assert held(ramp, clock, 1, requested) == pytest.approx(dict(zip(WHEELS, (.4, -.2, .1, 0))))
    ramp.reset()
    assert ramp.apply(vector(.1)) == pytest.approx(vector(.1))


def test_stop_and_watchdog_reset_next_start_and_never_ramp_down():
    clock = Clock()
    robot = _physical_robot_stub()
    robot._wheel_soft_start = WheelSoftStart(clock=clock)
    robot.send_action({'x.vel': 1})
    for tick in range(1, 81):
        clock.now = tick / 20
        robot.send_action({'x.vel': 1})
    assert max(abs(v) for v in robot.dc_motors_controller.actions[-1].values()) == 1
    robot.z_actuator.stop_position_controller = lambda: None
    robot.stop_motion()  # Same path used by explicit stop and host watchdog.
    assert robot.dc_motors_controller.actions[-1] == dict.fromkeys(WHEELS, 0)
    robot.send_action({'x.vel': 1})
    assert robot.dc_motors_controller.actions[-1] == pytest.approx(vector(.2))


def test_lower_target_is_immediate_and_increases_do_not_bank_idle_time():
    clock = Clock()
    ramp = WheelSoftStart(clock=clock)
    ramp.apply(vector())
    held(ramp, clock, 4)
    assert ramp.apply(vector(.1)) == pytest.approx(vector(.1))
    held(ramp, clock, 20, vector(.1))
    assert ramp.apply(vector()) == pytest.approx(vector(.2))
    assert held(ramp, clock, 21) == pytest.approx(vector(.4))


def test_reversal_and_newly_started_wheel_restart_the_ramp():
    clock = Clock()
    ramp = WheelSoftStart(clock=clock)
    ramp.apply(vector())
    held(ramp, clock, 4)
    assert ramp.apply(vector(-1)) == pytest.approx(vector(-.2))
    ramp.reset()
    partial = dict(zip(WHEELS, (1, 0, 1, 0)))
    ramp.apply(partial)
    held(ramp, clock, 8, partial)
    assert ramp.apply(dict.fromkeys(WHEELS, 1)) == dict.fromkeys(WHEELS, .2)


def test_missing_packets_or_clock_rollback_restart_at_twenty():
    clock = Clock()
    ramp = WheelSoftStart(clock=clock)
    ramp.apply(vector())
    held(ramp, clock, 3)
    clock.now = 10
    assert ramp.apply(vector()) == pytest.approx(vector(.2))
    clock.now = 9
    assert ramp.apply(vector()) == pytest.approx(vector(.2))


@pytest.mark.parametrize('bad', [float('nan'), float('inf'), 1.1, True, '1'])
def test_rejects_invalid_wheel_values(bad):
    ramp = WheelSoftStart()
    with pytest.raises(ValueError):
        ramp.apply({**vector(), 'front_left': bad})
    assert ramp.apply(vector()) == pytest.approx(vector(.2))


def test_low_target_never_forced_up_and_lift_bypasses_wheel_limiter():
    robot = _physical_robot_stub()
    robot.send_action({'x.vel': .05})
    assert robot.dc_motors_controller.actions[-1] == pytest.approx(vector(.05))
    count = len(robot.dc_motors_controller.actions)
    robot.send_action({'z.pos': 10})
    assert len(robot.dc_motors_controller.actions) == count


def test_disabled_ramp_passes_exact_targets_immediately_and_stops():
    ramp = WheelSoftStart(enabled=False)
    assert ramp.apply(vector()) == vector()
    assert ramp.apply(vector(-1)) == vector(-1)
    assert ramp.apply(vector(.1)) == vector(.1)
    assert ramp.apply(dict.fromkeys(WHEELS, 0)) == dict.fromkeys(WHEELS, 0)
    with pytest.raises(ValueError):
        ramp.apply({**vector(), 'front_left': float('nan')})


def test_disabled_ramp_still_uses_robot_stop_and_watchdog_path():
    robot = _physical_robot_stub()
    robot._wheel_soft_start = WheelSoftStart(enabled=False)
    robot.send_action({'x.vel': 1})
    assert robot.dc_motors_controller.actions[-1] == vector()
    robot.z_actuator.stop_position_controller = lambda: None
    robot.stop_motion()
    assert robot.dc_motors_controller.actions[-1] == dict.fromkeys(WHEELS, 0)


@pytest.mark.parametrize('enabled', [True, False])
def test_robot_config_reaches_the_limiter_without_connecting_hardware(tmp_path, monkeypatch, enabled):
    from lerobot_robot_sourccey import Sourccey, SourcceyConfig
    import lerobot_robot_sourccey.robots.sourccey_z_actuator.sourccey_z_actuator as z_module
    monkeypatch.setattr(z_module, 'HF_LEROBOT_CALIBRATION', tmp_path)
    robot = Sourccey(SourcceyConfig(calibration_dir=tmp_path, cameras={}, wheel_soft_start_enabled=enabled))
    assert robot._wheel_soft_start.enabled is enabled
    assert robot._wheel_soft_start.apply(vector()) == pytest.approx(vector(.2 if enabled else 1))


def test_cli_defaults_on_and_can_disable_explicitly():
    from lerobot_robot_sourccey.robots.sourccey.sourccey_host import build_parser
    parser = build_parser()
    assert parser.parse_args([]).wheel_soft_start is True
    assert parser.parse_args(['--wheel-soft-start']).wheel_soft_start is True
    assert parser.parse_args(['--no-wheel-soft-start']).wheel_soft_start is False
    assert '--no-wheel-soft-start' in parser.format_help()


@pytest.mark.parametrize('enabled', ['false', 0, 1, None])
def test_enable_configuration_must_be_boolean(enabled):
    from lerobot_robot_sourccey import SourcceyConfig
    with pytest.raises(ValueError, match='boolean'):
        SourcceyConfig(wheel_soft_start_enabled=enabled)
    with pytest.raises(ValueError, match='boolean'):
        WheelSoftStart(enabled=enabled)
