from dataclasses import dataclass
import json
import time
from types import SimpleNamespace

import pytest

from lerobot_robot_sourccey.robots.protobuf.sourccey_protobuf import SourcceyProtobuf
from lerobot_robot_sourccey.robots.sourccey.config_sourccey import sourccey_cameras_config
from lerobot_robot_sourccey.robots.sourccey.modules.telemetry.monitor import TelemetryMonitor
from lerobot_robot_sourccey.robots.sourccey.modules.events.telemetry import TelemetryRequests
from lerobot_robot_sourccey.robots.sourccey.modules.events.executor import LocalAudioConfig


def test_fifth_camera_uses_existing_persistent_alias():
    cameras = sourccey_cameras_config()
    assert len(cameras) == 5
    assert cameras['front_bottom'].index_or_path == '/dev/cameraFrontBottom'


def test_telemetry_roundtrip_and_bounds():
    converter = SourcceyProtobuf()
    data = {'schema_version': 1, 'lidar': {'healthy': True, 'scan': {'points': [[90, 2.5, 100]]}}, 'imu': {'healthy': False}}
    packet = converter.observation_to_protobuf({'telemetry': data})
    assert converter.protobuf_to_observation(packet)['telemetry'] == data
    with pytest.raises(ValueError, match='128 KiB'):
        converter.observation_to_protobuf({'telemetry': {'text': 'a'*131073}})
    with pytest.raises(ValueError):
        converter.observation_to_protobuf({'telemetry': {'voltage': float('nan')}})


def test_background_failure_does_not_block_snapshot(tmp_path):
    def failing():
        raise RuntimeError('Sensor disconnected')
    monitor = TelemetryMonitor(lidar_enabled=False, imu_enabled=False, battery_reader=failing, cache_path=tmp_path/'battery.json')
    monitor.start()
    try:
        deadline = time.monotonic()+2
        while not (tmp_path/'battery.json').exists() and time.monotonic()<deadline:
            time.sleep(.01)
        snapshot = monitor.snapshot()
        assert snapshot['battery']['healthy'] is False
        assert snapshot['battery']['error'] == 'Sensor disconnected'
        assert json.loads((tmp_path/'battery.json').read_text())['healthy'] is False
        assert (tmp_path/'battery.json').stat().st_mode & 0o777 == 0o600
    finally:
        monitor.stop()


def request(request_id='battery-1'):
    return dict(schema_version=1, kind='telemetry_request', request_id=request_id,
                session_id='session', robot_id='robot', profile_id='profile', ttl_ms=2000,
                command={'operation': 'battery_status'})


def test_battery_read_only_dedup_identity_and_staleness(tmp_path):
    path=tmp_path/'battery.json'
    path.write_text(json.dumps({'healthy': True, 'sampled_at': 100, 'state_of_charge': 75, 'voltage': 12.6}))
    receiver=TelemetryRequests(SimpleNamespace(session_id='session', robot_id='robot', profile_id='profile'), path, wall_clock=lambda:101)
    first=receiver.submit(request())
    assert first['status']=='completed'
    path.unlink()
    assert receiver.submit(request())==first
    assert receiver.submit({**request(), 'ttl_ms': 3000})['status']=='rejected'
    assert receiver.submit({**request('wrong'), 'session_id':'wrong'})['status']=='rejected'
    assert receiver.submit(request('missing'))['status']=='unavailable'
    path.write_text(json.dumps({'healthy': True, 'sampled_at': 20, 'state_of_charge': 75}))
    assert receiver.submit(request('stale'))['status']=='unavailable'
    assert receiver.submit({**request('bad'), 'command':{'operation':'battery_status','bus':3}})['status']=='rejected'


def test_slower_voice_default_and_rate_validation():
    assert LocalAudioConfig().tts_words_per_minute == 115
    for rate in (True, 0, 301, 115.5):
        with pytest.raises(ValueError):
            LocalAudioConfig(tts_words_per_minute=rate)


def test_control_capabilities_do_not_read_servo_registers():
    from lerobot_robot_sourccey.robots.sourccey.sourccey import Sourccey
    class Arm:
        is_connected = True
        @property
        def is_calibrated(self):
            raise AssertionError("Telemetry must not query motor calibration registers")
    robot = object.__new__(Sourccey)
    robot.left_arm = Arm()
    robot.right_arm = Arm()
    robot._arm_control_ready = {"left": True, "right": False}
    robot._z_hardware_available = True
    robot.z_actuator = SimpleNamespace(use_z_actuator=True)
    robot.config = SimpleNamespace(left_arm_use_degrees=False, right_arm_use_degrees=False)
    robot.untorque_left_prev = robot.untorque_right_prev = True
    caps = robot.control_capabilities()
    assert caps['arms']['left']['ready'] is True
    assert caps['arms']['right']['ready'] is False
    assert caps['arms']['left']['torque_enabled'] is False
