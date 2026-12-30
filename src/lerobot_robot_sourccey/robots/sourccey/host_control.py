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
    """Action acceptance persists; motion leases expire independently."""

    def __init__(self, robot, timeout_s=0.5, *, clock=None, wall_clock=None, shared=False):
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("Command watchdog must be positive and finite")
        self.robot, self.timeout_s = robot, timeout_s
        self.clock, self.wall_clock = clock or time.monotonic, wall_clock or time.time
        self.owner = None
        # Only the explicitly started observation host shares bounded commands.
        # Legacy streams and dedicated controllers retain exclusive ownership.
        self.shared = shared
        self.studio_parts = None
        self.binding = None
        self.receipts = {}
        self.leases = {}
        self._feedback_sides = set()
        self.last_command = self.last_motion = None
        self.command_deadline = self.motion_deadline = self.lift_deadline = None
        self._base_targets = dict.fromkeys(("x.vel", "y.vel", "theta.vel"), 0.0)
        self.closed = False

    @property
    def deadline(self):
        if self.leases:
            return min(deadline for _, deadline in self.leases.values())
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

    def halt(self):
        """Stop physical motion without closing action acceptance."""
        self.robot.stop_motion()
        self.leases.clear()
        self._feedback_sides.clear()
        self._base_targets = dict.fromkeys(self._base_targets, 0.0)
        self.command_deadline = self.motion_deadline = self.lift_deadline = None

    def end(self, reason):
        if not self.closed:
            self.closed = True
            self.halt()
        raise SessionEnded(reason + ". Start a new control session.")

    @property
    def drivers(self):
        return {part: source[0] for part, (source, _) in self.leases.items()}

    @property
    def joint_feedback(self):
        now = self.clock()
        return any(
            side in self._feedback_sides and now < until
            for side, (_, until) in self.leases.items()
        )

    def _expire(self, now, *, check_connection=False, connection=None):
        expired = {
            part for part, (source, deadline) in self.leases.items()
            if now >= deadline or (check_connection and source[0] == "cloud" and source[1] != connection)
        }
        if not expired:
            return
        for part in expired:
            del self.leases[part]
        if "base" in expired:
            self._base_targets = dict.fromkeys(self._base_targets, 0.0)
        if self.leases:
            self.robot.stop_components(expired)
        else:
            self.halt()

    def _accept_shared(self, source, action, deadline, authorized, prefer_feedback=False):
        parts = set()
        if any(key in action for key in self._base_targets):
            parts.add("base")
        if "z.pos" in action:
            parts.add("lift")
        for side in ("left", "right"):
            if "untorque_" + side in action or any(k.startswith(side + "_") for k in action):
                parts.add(side)
        if source[0] == "lan" and self.studio_parts is not None and not parts <= self.studio_parts:
            return False
        self._expire(self.clock())
        # Never apply a subset of a mixed command, even if it contains zeros.
        if not parts or any(p in self.leases and self.leases[p][0] != source for p in parts):
            return False
        remaining = (deadline - self.wall_clock() * 1000) / 1000
        if remaining <= 0 or not authorized():
            return False
        now = self.clock()
        until = now + min(remaining, self.timeout_s)
        # Only expiring single-joint presses from the shared observation host.
        # Never infer direct mode from a legacy or teleoperator stream.
        side = next(iter(parts))
        manual = (
            len(parts) == 1 and side in ("left", "right") and len(action) == 2
            and action.get("untorque_" + side) is False
        )
        sent = self.robot.send_action(action, manual_side=side) if manual else self.robot.send_action(action)
        if not sent:
            self.end("Robot rejected command")
        self.robot.update()
        self.last_command = now
        for part in parts:
            self.leases[part] = (source, until)
            self._feedback_sides.discard(part)
        if manual and prefer_feedback and source[0] == "lan":
            self._feedback_sides.add(side)
        if "base" in parts:
            self._base_targets.update({k: action[k] for k in self._base_targets if k in action})
            if not any(self._base_targets.values()):
                del self.leases["base"]
        return True

    def tick(self, cloud_connection=None):
        if self.closed:
            raise SessionEnded("Control session has ended")
        self._expire(self.clock(), check_connection=True, connection=cloud_connection)
        if (
            self.owner
            and self.owner[0] == "cloud"
            and self.owner[1] != cloud_connection
        ):
            self.halt()
            # The retired connection cannot resume through the authorized mailbox.
            # A fresh connection may claim control with a new, unexpired command.
            self.owner = None
            return
        if self.clock() >= self.deadline:
            self.halt()

    def accept(self, source, payload, *, authorized=lambda: True):
        if self.closed:
            raise SessionEnded("Control session has ended")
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
        if (
            msg.expires_at_unix_ms
            and self.wall_clock() * 1000 >= msg.expires_at_unix_ms
        ):
            return False
        if action.get("stop_motion"):
            self.end("Explicit stop received")
        if source[0] == "lan" and self.studio_parts is not None and not msg.connector_binding:
            return False
        if msg.connector_binding or msg.command_id:
            if (msg.connector_binding != self.binding or len(msg.command_id) != 16
                    or not msg.expires_at_unix_ms or remaining_ms > 500
                    or msg.command_id in self.receipts):
                return False
            # Bound memory even on a flooded link. Never evict a live ID.
            if len(self.receipts) >= 256:
                now = self.wall_clock() * 1000
                for key in [k for k, expiry in self.receipts.items() if expiry <= now]:
                    del self.receipts[key]
                if len(self.receipts) >= 256:
                    return False
            self.receipts[msg.command_id] = msg.expires_at_unix_ms
        if self.owner is not None and source != self.owner:
            return False
        if self.shared and self.owner is None and msg.expires_at_unix_ms:
            return self._accept_shared(
                source, action, msg.expires_at_unix_ms, authorized, msg.prefer_joint_feedback
            )
        if self.leases:
            return False
        self.tick(source[1] if cloud else None)
        if msg.expires_at_unix_ms and self.wall_clock() * 1000 >= msg.expires_at_unix_ms:
            return False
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
