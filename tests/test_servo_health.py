from types import SimpleNamespace
from unittest.mock import Mock
import threading

import pytest

from lerobot_robot_sourccey.robots.sourccey import observations, host_runtime
from lerobot_robot_sourccey.robots.sourccey.config_sourccey import SourcceyConfig
from lerobot_robot_sourccey.robots.sourccey.servo_health import ServoProbe, MOTORS, make_bus, observation_connections


def test_individual_read_failures_and_reconnection_never_write_or_change_torque():
    buses = {side: Mock() for side in ("left", "right")}
    buses['left'].ping.side_effect = lambda name, **_: None if name == 'wrist_roll' else 777
    buses['right'].connect.side_effect = OSError('USB missing')
    now = [100.0]
    probe = ServoProbe(None, factory=lambda _, side: buses[side], clock=lambda: now[0])
    assert all(v['connected'] is None for v in probe.snapshot().values())
    probe._sweep()
    sample = probe.snapshot()
    assert len(sample) == 12
    assert sample['left_shoulder_pan']['connected'] is True
    assert sample['left_wrist_roll']['connected'] is False
    assert all(sample[f'right_{name}']['connected'] is False for name in MOTORS)
    for bus in buses.values():
        bus.connect.assert_called_with(handshake=False)
        bus.disconnect.assert_called_with(disable_torque=False)
        bus.write.assert_not_called()
        bus.disable_torque.assert_not_called()
        bus.enable_torque.assert_not_called()
    now[0] += 11
    assert all(v['connected'] is None for v in probe.snapshot().values())
    buses['right'].connect.side_effect = None
    buses['right'].ping.return_value = 777
    probe._sweep()
    assert probe.snapshot()['right_gripper']['connected'] is True
    probe.stop()
    assert all(v['connected'] is None for v in probe.snapshot().values())


def test_bus_factory_uses_production_ids_and_ports(monkeypatch):
    from lerobot.motors.feetech import feetech
    factory = Mock()
    monkeypatch.setattr(feetech, 'FeetechMotorsBus', factory)
    config = SourcceyConfig(cameras={})
    for side, start in [('left', 1), ('right', 7)]:
        make_bus(config, side)
        args = factory.call_args.kwargs
        assert args['port'] == getattr(config, f'{side}_arm_port')
        assert [m.id for m in args['motors'].values()] == list(range(start, start + 6))


def test_actual_probe_releases_ports_before_action_controller_is_constructed(monkeypatch):
    entered, release = threading.Event(), threading.Event()
    bus = Mock()
    def ping(*a, **kw):
        entered.set()
        assert release.wait(1)
        return 777
    bus.ping.side_effect = ping
    probe = ServoProbe(None, factory=lambda *_: bus)
    monkeypatch.setattr(observations, 'make_cameras_from_configs', lambda _: {})
    monkeypatch.setattr(observations, 'ServoProbe', lambda _: probe)
    controller = Mock()
    controller.control_capabilities.return_value = {'arms': {'left': {'ready': True}, 'right': {'ready': True}}}
    def construct(_):
        assert not probe._thread.is_alive()
        bus.disconnect.assert_called_with(disable_torque=False)
        return controller
    monkeypatch.setattr(observations, 'Sourccey', construct)
    robot = observations.ObservationRobot(SourcceyConfig(cameras={}))
    robot.connect()
    assert entered.wait(1)
    release.set()
    robot.enable_actions()
    assert robot.actions_enabled
    robot.disconnect()
    assert not probe._thread.is_alive()


def test_blocked_probe_cannot_enable_actions(monkeypatch):
    probe = ServoProbe(None)
    probe._thread = Mock(is_alive=lambda: True)
    monkeypatch.setattr(observations, 'ServoProbe', lambda _: probe)
    monkeypatch.setattr(observations, 'make_cameras_from_configs', lambda _: {})
    motor = Mock()
    monkeypatch.setattr(observations, 'Sourccey', motor)
    robot = observations.ObservationRobot(SourcceyConfig(cameras={}))
    with pytest.raises(RuntimeError, match='actions remain disabled'):
        robot.enable_actions()
    assert not robot.actions_enabled
    motor.assert_not_called()


def test_failed_close_blocks_control_handover():
    bus = Mock()
    bus.disconnect.side_effect = OSError('close failed')
    probe = ServoProbe(None, factory=lambda *_: bus)
    probe._sweep()
    with pytest.raises(RuntimeError, match='actions remain disabled'):
        probe.stop()
    assert all(v['connected'] is None for v in probe.snapshot().values())


def test_status_exposes_real_motor_results_and_live_controller_uses_observations():
    observed = observation_connections({'left_shoulder_pan.pos': 25.0, 'right_gripper.pos': float('nan')})
    assert observed['left_shoulder_pan']['connected'] is True
    assert observed['right_gripper']['connected'] is None
    robot = SimpleNamespace(servo_connections=lambda: observed, control_capabilities=lambda: {}, _camera_health={})
    sample = host_runtime.status_sample(robot, {'battery': {'healthy': False}, 'imu': {'healthy': True}, 'lidar': {'healthy': True}})
    assert sample['motors'] == observed


def test_controller_cache_expires_without_extra_device_reads(monkeypatch):
    from lerobot_robot_sourccey.robots.sourccey import sourccey
    robot = object.__new__(sourccey.Sourccey)
    robot._servo_observation = {'left_shoulder_pan.pos': 20.0}
    robot._servo_sample_at = 100.0
    monkeypatch.setattr(sourccey.time, 'monotonic', lambda: 101.0)
    assert robot.servo_connections()['left_shoulder_pan']['connected'] is True
    monkeypatch.setattr(sourccey.time, 'monotonic', lambda: 102.0)
    assert robot.servo_connections()['left_shoulder_pan']['connected'] is None
