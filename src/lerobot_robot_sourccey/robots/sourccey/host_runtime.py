"""Shared local/LAN/cloud host. Imported only when a hardware session starts."""

import fcntl
import json
import math
import os
import time
from contextlib import ExitStack, contextmanager
from pathlib import Path

import zmq

from .config_sourccey import SourcceyConfig, SourcceyHostConfig
from .host_control import CommandSession, LocalHold, RelayMailbox, SessionEnded
from .modules.host.transport import SourcceyHost
from .modules.relay import poll_relay, start_relay, stop_relay
from .modules.telemetry import TelemetryMonitor
from .sourccey import Sourccey


def local(robot, monitor, *, channel, publish=lambda *_: None):
    from lerobot_robot_sourccey.robots.sourccey.sourccey_client import (
        SourcceyClient,
        SourcceyClientConfig,
    )

    # Reuse the package's speed and lift mapping only. No network client connects.
    mapping = SourcceyClient(
        SourcceyClientConfig(id="sourccey", remote_ip="127.0.0.1", cameras={})
    )
    channel.setblocking(False)
    hold = LocalHold()
    previous = ""
    last_sample = 0.0
    while True:
        start = time.monotonic()
        if previous and not hold.current(start):
            robot.stop_motion()
            previous = ""
        for _ in range(32):
            try:
                packet = channel.recv(2048)
            except BlockingIOError:
                break
            if not packet:
                raise SessionEnded("Local control channel closed")
            hold.accept(json.loads(packet), time.monotonic())
        key = hold.current(time.monotonic())
        if (
            previous
            and previous != key
            and (not key or key in ("q", "e") or previous in ("q", "e"))
        ):
            robot.stop_motion()
        # Reuse the desktop mapper every tick, including while released. Its
        # virtual velocity decays normally while the hardware stop stays immediate.
        if previous != key:
            mapping._z_pos_cmd_initialized = False
        if key:
            mapping.speed_index = hold.speed
        lift = key in ("q", "e")
        if key:
            caps = robot.control_capabilities()
            if not caps["lift_ready" if lift else "base_ready"]:
                raise RuntimeError("Axis unavailable")
        position = float(robot.z_actuator.read_position()) if lift else None
        if lift and not math.isfinite(position):
            raise ValueError("No lift position")
        action = mapping._from_keyboard_to_base_action([key] if key else [], position)
        if key:
            command = {
                k: v
                for k, v in action.items()
                if (lift and k == "z.pos") or (not lift and k.endswith(".vel"))
            }
            if not hold.current(time.monotonic()) or not robot.send_action(command):
                raise RuntimeError("Drive input expired or failed")
            robot.update()
        previous = key
        if start - last_sample > 0.3:
            publish(robot, monitor.snapshot())
            last_sample = start
        time.sleep(max(0, 1 / 30 - (time.monotonic() - start)))


def remote(robot, config, monitor, stack, *, publish=lambda *_: None):
    host = SourcceyHost(config)
    stack.callback(host.disconnect)
    mailbox = RelayMailbox()
    relay = start_relay(config, mailbox=mailbox)
    stack.callback(stop_relay, relay)
    session = CommandSession(robot, config.watchdog_timeout_ms / 1000)
    last_sample = last_frame = 0.0
    frames = {}
    started = time.monotonic()
    while time.monotonic() - started < config.connection_time_s:
        start = time.monotonic()
        generation, cloud_command = mailbox.take_command()
        session.tick(generation)
        poll_relay(relay)
        try:
            raw = host.zmq_cmd_socket.recv(zmq.NOBLOCK)
        except zmq.Again:
            raw = None
        if raw is not None:
            session.accept(("lan", None), raw)
        if cloud_command is not None:
            connection, payload = cloud_command
            session.accept(
                ("cloud", connection),
                payload,
                authorized=lambda connection=connection: mailbox.is_current(connection),
            )
        generation = mailbox.connection()
        session.tick(generation)
        obs = robot.get_observation()
        generation = mailbox.connection()
        session.tick(generation)
        if not obs:
            raise SessionEnded("No robot observation")
        telemetry = monitor.snapshot()
        telemetry.update(
            cameras=dict(robot._camera_health),
            capabilities=robot.control_capabilities(),
            host_time_ms=int(time.time() * 1000),
            control={"owner": session.owner[0] if session.owner else None},
        )
        obs["telemetry"] = telemetry
        if start - last_sample > 0.3:
            publish(robot, telemetry)
            last_sample = start
        timestamps = {
            k: getattr(cam, "latest_timestamp", None)
            for k, cam in robot.cameras.items()
        }
        if timestamps != frames or start - last_frame >= 0.1:
            state = robot.protobuf_converter.observation_to_protobuf(obs)
            raw_state = state.SerializeToString()
            mailbox.observation(raw_state)
            if host.zmq_observation_socket.poll(0, zmq.POLLOUT):
                try:
                    host.zmq_observation_socket.send(raw_state, zmq.NOBLOCK)
                except zmq.Again:
                    pass
            frames, last_frame = timestamps, start
        time.sleep(max(0, 1 / config.max_loop_freq_hz - (time.monotonic() - start)))


def status_sample(robot, telemetry):
    battery = telemetry["battery"]
    return {
        "pid": os.getpid(),
        "at": time.monotonic(),
        "capabilities": robot.control_capabilities(),
        "cameras": {
            k: v.get("healthy", False) for k, v in robot._camera_health.items()
        },
        "imu": telemetry["imu"]["healthy"],
        "lidar": telemetry["lidar"]["healthy"],
        "battery": battery if battery["healthy"] else None,
    }


def status_writer(path):
    def publish(robot, telemetry):
        temp = path.with_suffix(".tmp")
        temp.write_text(json.dumps(status_sample(robot, telemetry), allow_nan=False))
        temp.replace(path)

    return publish


@contextmanager
def hardware_lock(path=Path("/run/sourccey-motion.lock"), inherited_fd=None):
    """Standalone hosts and supervised sessions share the same process-wide lock."""
    with path.open("rb") as lock:
        if inherited_fd is not None:
            expected, actual = os.fstat(lock.fileno()), os.fstat(inherited_fd)
            if (expected.st_dev, expected.st_ino) != (actual.st_dev, actual.st_ino):
                raise ValueError(
                    "Inherited hardware lock does not match the configured lock"
                )
            fd = inherited_fd
        else:
            fd = lock.fileno()
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        try:
            yield
        finally:
            # The supervisor owns an inherited lock until child exit, so never
            # unlock that shared open-file description from the child.
            if inherited_fd is None:
                fcntl.flock(fd, fcntl.LOCK_UN)


def _run_session(
    mode="remote",
    *,
    channel=None,
    robot_config=None,
    host_config=None,
    publish=lambda *_: None,
):
    """Own one hardware session, then stop before releasing any resources."""
    if mode not in ("local", "remote") or (mode == "local" and channel is None):
        raise ValueError("Local sessions require an explicit control channel")
    config = host_config or SourcceyHostConfig()
    config_robot = robot_config or SourcceyConfig(
        id="sourccey", **({"cameras": {}} if mode == "local" else {})
    )
    robot = Sourccey(config_robot)
    with ExitStack() as stack:
        stack.callback(robot.disconnect)
        try:
            robot.connect(calibrate=False)
            robot.stop_motion()
            caps = robot.control_capabilities()
            if not all(caps["arms"][side]["ready"] for side in ("left", "right")):
                raise RuntimeError("Verify calibration on both arms before starting")
            monitor = TelemetryMonitor(
                lidar_enabled=config.lidar_observations_enabled,
                imu_enabled=config.imu_observations_enabled,
                battery_enabled=config.battery_observations_enabled,
                lidar_device=config.lidar_device,
            )
            stack.callback(monitor.stop)
            monitor.start()
            if mode == "local":
                local(robot, monitor, channel=channel, publish=publish)
            else:
                remote(robot, config, monitor, stack, publish=publish)
        finally:
            robot.stop_motion()


def run_session(
    mode="remote",
    *,
    channel=None,
    robot_config=None,
    host_config=None,
    publish=lambda *_: None,
    lock_path=Path("/run/sourccey-motion.lock"),
    lock_fd=None,
):
    with hardware_lock(lock_path, lock_fd):
        _run_session(
            mode,
            channel=channel,
            robot_config=robot_config,
            host_config=host_config,
            publish=publish,
        )
