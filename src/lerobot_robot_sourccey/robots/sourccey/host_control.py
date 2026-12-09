"""Transport-independent control leases. Only the host thread touches hardware."""

from __future__ import annotations

import math
import threading
import time

from google.protobuf.message import DecodeError

from ..protobuf.generated import sourccey_pb2

MAX_COMMAND_BYTES = 64 * 1024


class SessionEnded(RuntimeError):
    """Terminal control session: a new host invocation is required."""


class LocalHold:
    """Expiry permanently closes a press; delayed renewals cannot revive it."""

    def __init__(self):
        self.last = 0
        self.until = 0.0
        self.key = ""
        self.speed = 0

    def current(self, now):
        if now >= self.until:
            self.key = ""
        return self.key

    def accept(self, packet, now):
        if not isinstance(packet, list) or len(packet) != 5:
            raise ValueError("Invalid local control packet")
        key, until, press, speed, begin = packet
        if (
            key
            not in ("", "w", "a", "s", "d", "q", "e", "z", "x", "wa", "wd", "sa", "sd")
            or type(press) is not int
            or press < 1
            or type(speed) is not int
            or speed not in (0, 1, 2)
            or type(begin) is not bool
            or isinstance(until, bool)
            or not isinstance(until, (float, int))
            or not math.isfinite(until)
        ):
            raise ValueError("Invalid local control packet")
        active = self.current(now)
        if not key:
            self.last = max(self.last, press)
            self.key = ""
        elif (
            (begin and press > self.last)
            or (not begin and press == self.last and active == key)
        ) and now < until <= now + 0.36:
            self.last, self.key, self.until, self.speed = press, key, until, speed


class RelayMailbox:
    """One pending cloud command and observation; no hardware access or backlog."""

    def __init__(self, *, notify=lambda: None):
        self._notify = notify
        self._lock = threading.Lock()
        self._connection = None
        self._command = None
        self._stop_pending = False
        self._observation = None
        self._viewing = False
        self._owner = self._deadline = None

    def state(self, connection, connected):
        with self._lock:
            if connected:
                self._connection = connection
                self._command = None
                self._stop_pending = False
            elif self._connection == connection:
                self._connection = None
                self._command = None
                self._stop_pending = False

        self._notify()

    def command(self, connection, payload):
        with self._lock:
            if (
                connection != self._connection
                or not 0 < len(payload) <= MAX_COMMAND_BYTES
            ):
                return False
            try:
                message = sourccey_pb2.SourcceyRobotAction.FromString(payload)
            except DecodeError:
                return False
            stop = "stop_motion" in message.update_fields and message.stop_motion
            if self._stop_pending and not stop:
                return False
            self._command = (connection, payload)
            self._stop_pending = bool(stop)
        self._notify()
        return True

    def take_command(self):
        with self._lock:
            command, self._command = self._command, None
            self._stop_pending = False
            return self._connection, command

    def connection(self):
        with self._lock:
            return self._connection

    def is_current(self, connection):
        with self._lock:
            return connection is not None and self._connection == connection

    def viewing(self, enabled):
        with self._lock:
            self._viewing = enabled

    def control(self, owner, deadline):
        with self._lock:
            self._owner, self._deadline = owner, deadline

    def events_authorized(self, connection):
        with self._lock:
            return self._connection == connection and (
                self._viewing
                or (
                    self._owner == ("cloud", connection)
                    and self._deadline is not None
                    and time.monotonic() < self._deadline
                )
            )

    def observation(self, payload, status=None):
        with self._lock:
            self._observation = (
                (payload if status is None else (payload, status))
                if len(payload) <= 4 * 1024 * 1024
                else None
            )

    def take_observation(self):
        with self._lock:
            observation, self._observation = self._observation, None
            return observation


class CommandSession:
    """First valid source owns this session until stop, loss or watchdog expiry."""

    def __init__(self, robot, timeout_s=0.5, *, clock=None, wall_clock=None):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("Command watchdog must be positive and finite")
        self.robot, self.timeout_s = robot, timeout_s
        self.clock, self.wall_clock = clock or time.monotonic, wall_clock or time.time
        self.owner = None
        self.last_command = self.last_motion = None
        self.command_deadline = self.motion_deadline = self.lift_deadline = None
        self._base_targets = dict.fromkeys(("x.vel", "y.vel", "theta.vel"), 0.0)
        self.closed = False

    @property
    def deadline(self):
        return min(
            (
                value
                for value in (
                    self.command_deadline,
                    self.motion_deadline,
                    self.lift_deadline,
                )
                if value is not None
            ),
            default=math.inf,
        )

    def end(self, reason):
        if not self.closed:
            self.closed = True
            self.robot.stop_motion()
        raise SessionEnded(reason + ". Start a new control session.")

    def tick(self, cloud_connection=None):
        if self.closed:
            raise SessionEnded("Control session has ended")
        if (
            self.owner
            and self.owner[0] == "cloud"
            and self.owner[1] != cloud_connection
        ):
            self.end("Cloud control connection changed")
        now = self.clock()
        for deadline in (
            self.command_deadline,
            self.motion_deadline,
            self.lift_deadline,
        ):
            if deadline is not None and now >= deadline:
                self.end("Control timed out")

    def accept(self, source, payload, *, authorized=lambda: True):
        if self.closed:
            raise SessionEnded("Control session has ended")
        if self.owner is not None and source != self.owner:
            return False
        if not isinstance(payload, bytes) or not 0 < len(payload) <= MAX_COMMAND_BYTES:
            return False
        try:
            msg = sourccey_pb2.SourcceyRobotAction.FromString(payload)
            cloud = source[0] == "cloud"
            remaining_ms = msg.expires_at_unix_ms - self.wall_clock() * 1000
            if cloud and not msg.expires_at_unix_ms:
                return False
            max_lease_ms = min(500, self.timeout_s * 1000) if cloud else 5000
            if msg.expires_at_unix_ms and not 0 < remaining_ms <= max_lease_ms:
                return False
            action = self.robot.protobuf_converter.protobuf_to_action(msg)
            if not action:
                return False
        except (DecodeError, ValueError, TypeError, OverflowError):
            return False
        # Recheck after decoding. A reconnect or slow decoder grants no new lease.
        if not authorized():
            return False
        self.tick(source[1] if cloud else None)
        if (
            msg.expires_at_unix_ms
            and self.wall_clock() * 1000 >= msg.expires_at_unix_ms
        ):
            return False
        if action.get("stop_motion"):
            self.end("Explicit stop received")
        # A complete, zero-only base patch is an intentional neutral release.
        # Stop lift/arms too, but retain source ownership and action acceptance.
        # Partial zeros or mixed joint targets must not cancel active deadlines.
        if set(action) == set(self._base_targets) and not any(action.values()):
            self.robot.stop_motion()
            self._base_targets = dict.fromkeys(self._base_targets, 0.0)
            self.command_deadline = self.motion_deadline = self.lift_deadline = None
            self.owner = source
            self.last_command = self.clock()
            return True
        if not self.robot.send_action(action):
            self.end("Robot rejected command")
        self.robot.update()
        self.owner = source
        self.last_command = self.clock()
        remaining = (
            (msg.expires_at_unix_ms - self.wall_clock() * 1000) / 1000
            if msg.expires_at_unix_ms
            else self.timeout_s
        )
        self.command_deadline = self.last_command + min(self.timeout_s, remaining)
        if any(key in action for key in self._base_targets):
            self._base_targets.update(
                {key: action[key] for key in self._base_targets if key in action}
            )
            self.motion_deadline = (
                self.command_deadline if any(self._base_targets.values()) else None
            )
        if "z.pos" in action:
            self.lift_deadline = self.command_deadline
        return True
