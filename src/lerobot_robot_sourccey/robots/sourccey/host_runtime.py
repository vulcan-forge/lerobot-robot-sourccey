"""Shared local/LAN/cloud host. Imported only when a hardware session starts."""

import fcntl
import json
import math
import os
import time
import uuid
from collections import deque
from contextlib import ExitStack, contextmanager
from pathlib import Path

import zmq

from .config_sourccey import SourcceyConfig, SourcceyHostConfig
from .host_control import CommandSession, LocalHold, RelayMailbox, SessionEnded
from .host_observations import ObservationPipeline
from .host_wake import Cadence, HostWake
from .modules.host.transport import SourcceyHost
from .modules.relay import poll_relay, start_relay, stop_relay
from .modules.telemetry import TelemetryMonitor
from .sourccey import Sourccey


class KioskDrive:
    """Desktop input mapping on the hardware thread, with an expiring deadman."""

    def __init__(self, robot):
        from .sourccey_client import SourcceyClient, SourcceyClientConfig

        self.robot = robot
        self.mapping = SourcceyClient(
            SourcceyClientConfig(id="sourccey", remote_ip="127.0.0.1", cameras={})
        )
        self.hold = LocalHold()
        self.previous = ""

    def expire(self):
        if self.previous and not self.hold.current(time.monotonic()):
            self.robot.stop_motion()
            self.previous = ""

    def changed(self):
        key = self.hold.current(time.monotonic())
        return key != self.previous or (
            bool(key) and self.hold.speed != self.mapping.speed_index
        )

    def tick(self):
        robot, mapping, hold = self.robot, self.mapping, self.hold
        key = hold.current(time.monotonic())
        previous = self.previous
        if (
            previous
            and previous != key
            and (not key or key in ("q", "e") or previous in ("q", "e"))
        ):
            robot.stop_motion()
        # Keep the original desktop slew, including its decay while released.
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
        action = mapping._from_keyboard_to_base_action(
            list(key) if key else [], position
        )
        if key:
            command = {
                k: v
                for k, v in action.items()
                if (lift and k == "z.pos") or (not lift and k.endswith(".vel"))
            }
            if not hold.current(time.monotonic()) or not robot.send_action(command):
                raise RuntimeError("Drive input expired or failed")
            robot.update()
        self.previous = key


def local(robot, monitor, *, channel, publish=lambda *_: None):
    channel.setblocking(False)
    drive = KioskDrive(robot)
    cadence = Cadence(30)
    last_sample = 0.0
    with ExitStack() as stack:
        wake = HostWake(channel=channel)
        stack.callback(wake.close)
        while True:
            start = time.monotonic()
            drive.expire()
            periodic = cadence.due(start)
            for _ in range(32):
                try:
                    packet = channel.recv(2048)
                except BlockingIOError:
                    break
                if not packet:
                    raise SessionEnded("Local control channel closed")
                drive.hold.accept(json.loads(packet), time.monotonic())
            if periodic or drive.changed():
                drive.tick()
            if start - last_sample > 0.3:
                publish(robot, monitor.snapshot())
                last_sample = start
            deadline = (
                drive.hold.until if drive.previous or drive.hold.key else math.inf
            )
            wake.wait(min(cadence.next, deadline))


class Activity:
    """Bounded host events. No command payloads, addresses or credentials."""

    def __init__(self):
        self.events = deque(maxlen=20)
        self.last = {}

    def record(self, key, value):
        if self.last.get(key) != value:
            self.last[key] = value
            self.events.append({"at": int(time.time() * 1000), "event": key + "." + value})


def remote(
    robot,
    config,
    monitor,
    stack,
    *,
    publish=lambda *_: None,
    control_channel=None,
    observation_only=False,
):
    # The supervisor owns persistent identity. Standalone hosts stay legacy
    # until provisioned, never using a model name or IP as a device ID.
    device = os.environ.get("VULCAN_DEVICE_ID")
    profile = {"version": 1, "device": device, "boot": uuid.uuid4().hex,
               "revision": "sourccey-p3-v1", "parts": ["base", "lift", "left", "right"]} if device else None
    host = SourcceyHost(config)
    stack.callback(host.disconnect)
    wake = HostWake(lan=host.zmq_cmd_socket, channel=control_channel)
    stack.callback(wake.close)
    mailbox = RelayMailbox(notify=wake.notify)
    relay = start_relay(
        config,
        mailbox=mailbox,
        event_endpoint=host.event_channel.endpoint.replace(
            "tcp://0.0.0.0:", "tcp://127.0.0.1:"
        )
        if host.event_channel
        else None,
        event_identity={
            "session_id": config.events.session_id,
            "robot_id": config.events.robot_id,
            "profile_id": config.events.profile_id,
        },
    )
    stack.callback(stop_relay, relay)
    pipeline = ObservationPipeline()
    stack.callback(pipeline.close)
    observing = observation_only
    receipts = {}  # Retain replay protection across disarm/re-enable.
    def new_session():
        session = CommandSession(robot, config.watchdog_timeout_ms / 1000, shared=observing)
        if profile:
            session.binding = ":".join(profile[key] for key in ("device", "boot", "revision"))
            session.receipts = receipts
            if observing:
                session.studio_parts = frozenset()
        return session

    session = new_session()
    drive = None
    control_request = None
    mailbox.viewing(observing)
    if control_channel is not None:
        control_channel.setblocking(False)
    last_sample = last_frame = 0.0
    frames = {}
    previous_control = None
    activity = Activity()
    drive_cadence = Cadence(config.max_loop_freq_hz)
    observation_cadence = Cadence(config.max_loop_freq_hz)
    started = time.monotonic()
    while observing or time.monotonic() - started < config.connection_time_s:
        start = time.monotonic()
        periodic = drive_cadence.due(start)
        changed = False
        manual_packet = None
        if observing and control_channel is not None:
            try:
                packet = control_channel.recv(2048)
            except BlockingIOError:
                packet = None
            if packet == b"":
                raise SessionEnded("Local control channel closed")
            if packet:
                request = json.loads(packet)
                action_request = (
                    isinstance(request, dict)
                    and set(request) <= {"actions", "request_id", "studio_parts"}
                    and isinstance(request.get("studio_parts", []), list)
                    and all(p in ("left", "right", "base", "lift") for p in request.get("studio_parts", []))
                    and type(request.get("actions")) is bool
                    and (
                        request.get("request_id") is None
                        or (
                            isinstance(request["request_id"], str)
                            and 1 <= len(request["request_id"]) <= 64
                        )
                    )
                )
                if action_request:
                    control_request = request.get("request_id")
                if action_request and request["actions"]:
                    try:
                        robot.enable_actions()
                    except Exception as exc:  # noqa: BLE001
                        robot.control_error = str(exc)[:200]
                elif action_request:
                    robot.disable_actions()
                elif isinstance(request, list):
                    manual_packet = request
                else:
                    raise ValueError("Invalid observation host control packet")
                if manual_packet is None:
                    drive = None
                    session = new_session()
                    if profile and observing and request["actions"]:
                        session.studio_parts = frozenset(request.get("studio_parts", []))
                    changed = True
        generation, cloud_command = mailbox.take_command()
        try:
            frame = host.zmq_cmd_socket.recv(zmq.NOBLOCK, False)
            peer = None
            if isinstance(frame, zmq.Frame):
                # Keep distinct LAN peers apart without trusting a caller-supplied ID.
                try:
                    peer = frame.get("Peer-Address")
                except zmq.ZMQError:
                    pass
                raw = frame.bytes
            else:
                raw = frame
        except zmq.Again:
            raw = None
        enabled = not observing or robot.actions_enabled
        # Commands received before explicit enable are discarded, never replayed.
        if enabled and not changed:
            try:
                session.tick(generation)
                if drive is not None:
                    drive.expire()
                if manual_packet is not None and not session.leases and session.owner in (
                    None,
                    ("kiosk", None),
                ):
                    if drive is None:
                        drive = KioskDrive(robot.controller)
                    drive.hold.accept(manual_packet, time.monotonic())
                    if drive.hold.current(time.monotonic()):
                        session.owner = ("kiosk", None)
                if (
                    session.owner == ("kiosk", None)
                    and drive is not None
                    and (periodic or drive.changed())
                ):
                    drive.tick()
                if raw is not None:
                    session.accept(("lan", peer), raw)
                if cloud_command is not None:
                    connection, payload = cloud_command
                    session.accept(
                        ("cloud", connection),
                        payload,
                        authorized=lambda connection=connection: mailbox.is_current(
                            connection
                        ),
                    )
                generation = mailbox.connection()
                session.tick(generation)
            except (SessionEnded, RuntimeError, ValueError) as exc:
                if not observing:
                    raise
                robot.disable_actions()
                drive = None
                robot.control_error = str(exc)[:200]
                session = new_session()
        if not enabled:
            drive = None
            session = new_session()
        mailbox.control(session.owner, session.command_deadline)
        action_state = (control_request, not observing or robot.actions_enabled)
        transitioned = previous_control is None or action_state != previous_control[:2]
        if observation_cadence.due(start):
            poll_relay(relay)
            obs = robot.get_observation()
            generation = mailbox.connection()
            if not observing:
                session.tick(generation)
            if not obs and not observing:
                raise SessionEnded("No robot observation")
            telemetry = monitor.snapshot()
            # Reuse the cached probe/controller snapshot for LAN, relay and kiosk.
            # No serial reads from the observation publishing loop.
            snapshot = getattr(robot, "servo_connections", None)
            motors = snapshot() if callable(snapshot) else None
            if isinstance(motors, dict):
                telemetry["motors"] = motors
            telemetry.update(
                cameras=dict(robot._camera_health),
                capabilities={**robot.control_capabilities(), "joint_feedback": True},
                host_time_ms=int(time.time() * 1000),
                control={
                    "owner": session.owner[0] if session.owner else None,
                    "drivers": session.drivers,
                    "request_id": control_request,
                    "actions_enabled": not observing or robot.actions_enabled,
                    "error": robot.control_error if observing else "",
                },
            )
            if profile:
                telemetry["capabilities"]["connector"] = profile
                if session.studio_parts is not None:
                    telemetry["control"]["studio_parts"] = sorted(session.studio_parts)
            activity.record("actions", "enabled" if action_state[1] else "disabled")
            activity.record("owner", session.owner[0] if session.owner else "none")
            activity.record("relay", getattr(relay, "state", "offline"))
            if observing and robot.control_error and transitioned:
                activity.record("control", "stopped" if robot.control_error.startswith("Explicit stop") else "error")
            elif observing and not robot.control_error and transitioned:
                activity.last.pop("control", None)
            telemetry["control"]["log"] = list(activity.events)
            telemetry["events"] = {
                "enabled": bool(host.event_channel),
                "session_id": config.events.session_id,
                "robot_id": config.events.robot_id,
                "profile_id": config.events.profile_id,
                "playback_allowed": bool(
                    config.events.local_audio
                    and config.events.local_audio.playback_allowed
                ),
                "microphone_allowed": bool(
                    config.events.local_audio
                    and config.events.local_audio.microphone_allowed
                ),
            }
            telemetry["events"]["audio_state"] = (
                getattr(host.event_channel, "audio_state", {}) if host.event_channel else {}
            )
            telemetry["observations"] = pipeline.health()
            obs["telemetry"] = telemetry
            if transitioned or start - last_sample > 0.3:
                publish(robot, telemetry)
                last_sample = start
            timestamps = {
                k: getattr(cam, "latest_timestamp", None)
                for k, cam in robot.cameras.items()
            }
            control = (
                control_request,
                not observing or robot.actions_enabled,
                session.owner,
                tuple(sorted(session.drivers.items())),
            )
            priority = session.joint_feedback is True and control[1]
            if priority:
                control += ("joint_feedback",)
            if (
                timestamps != frames
                or start - last_frame >= 0.1
                or control != previous_control
            ):
                pipeline.submit(
                    obs, timestamps, control, motor_fields=control[1], joint_feedback=priority
                )
                frames, last_frame, previous_control = timestamps, start, control
            packet = pipeline.take()
            if packet is not None and packet.tag == control:
                mailbox.observation(packet.raw, packet.status)
                sent = False
                if host.zmq_observation_socket.poll(0, zmq.POLLOUT):
                    try:
                        wire = packet.lan_raw if priority and packet.lan_raw else packet.raw
                        host.zmq_observation_socket.send(wire, zmq.NOBLOCK)
                        sent = True
                    except zmq.Again:
                        pass
                # Keep the full-stream budget so temporary savings don't
                # inflate JPEGs or cause a traffic spike on button release.
                pipeline.bandwidth.record(start, len(packet.raw), sent, control[1])
        hold_deadline = (
            drive.hold.until
            if drive and (drive.previous or drive.hold.key)
            else math.inf
        )
        wake.wait(
            min(
                drive_cadence.next,
                observation_cadence.next,
                session.deadline,
                hold_deadline,
                started + config.connection_time_s if not observing else math.inf,
            )
        )


def status_sample(robot, telemetry):
    battery = telemetry["battery"]
    return {
        "pid": os.getpid(),
        "at": time.monotonic(),
        "control": telemetry.get("control", {}),
        "motors": telemetry["motors"] if "motors" in telemetry else robot.servo_connections(),
        "events": telemetry.get("events", {}),
        "capabilities": telemetry["capabilities"] if "capabilities" in telemetry else robot.control_capabilities(),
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
    if mode not in ("local", "remote", "observe") or (
        mode == "local" and channel is None
    ):
        raise ValueError("Local sessions require an explicit control channel")
    config = host_config or SourcceyHostConfig()
    config_robot = robot_config or SourcceyConfig(
        id="sourccey", **({"cameras": {}} if mode == "local" else {})
    )
    if mode == "observe":
        from .observations import ObservationRobot

        robot = ObservationRobot(config_robot)
    else:
        robot = Sourccey(config_robot)
    with ExitStack() as stack:
        stack.callback(robot.disconnect)
        try:
            robot.connect(calibrate=False)
            robot.stop_motion()
            caps = robot.control_capabilities()
            if mode != "observe" and not all(
                caps["arms"][side]["ready"] for side in ("left", "right")
            ):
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
                remote(
                    robot,
                    config,
                    monitor,
                    stack,
                    publish=publish,
                    control_channel=channel if mode == "observe" else None,
                    observation_only=mode == "observe",
                )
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
