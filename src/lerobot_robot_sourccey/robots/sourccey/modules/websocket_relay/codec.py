from __future__ import annotations

import base64
import binascii
import time

from google.protobuf.message import DecodeError

from ....protobuf.generated import sourccey_pb2
from ....protobuf.sourccey_protobuf import SourcceyProtobuf


class RelayCodec:
    def __init__(self) -> None:
        self._converter = SourcceyProtobuf()
        self._mapping = None

    def encode_action(
        self, command: dict[str, object]
    ) -> tuple[bytes | None, str | None]:
        try:
            raw_b64 = command.get("raw_protobuf_b64")
            if isinstance(raw_b64, str) and raw_b64:
                if len(raw_b64) > 90000:
                    return None, "command_too_large"
                payload = base64.b64decode(raw_b64, validate=True)
                if len(payload) > 64 * 1024:
                    return None, "command_too_large"
                proto = sourccey_pb2.SourcceyRobotAction.FromString(payload)
                self._converter.protobuf_to_action(proto)
            else:
                action = (
                    self._manual(command["manual"])
                    if "manual" in command
                    else _action_from_command(command)
                )
                if not action:
                    return None, "invalid_command_payload"
                proto = self._converter.action_to_protobuf(action)
            deadline = command.get("expires_at_unix_ms", proto.expires_at_unix_ms)
            if type(deadline) is not int or deadline <= 0:
                return None, "missing_command_deadline"
            if proto.expires_at_unix_ms and proto.expires_at_unix_ms != deadline:
                return None, "conflicting_command_deadline"
            if not 0 < deadline - time.time() * 1000 <= 500:
                return None, "expired_command"
            proto.expires_at_unix_ms = deadline
            return proto.SerializeToString(), None
        except (ValueError, TypeError, OverflowError, binascii.Error, DecodeError):
            return None, "invalid_command_payload"

    def _manual(self, manual):
        if not isinstance(manual, dict) or set(manual) != {"keys", "speed"}:
            raise ValueError("Invalid manual action")
        keys, speed = manual["keys"], manual["speed"]
        if (
            not isinstance(keys, list)
            or len(keys) > 4
            or any(k not in ("w", "a", "s", "d", "z", "x") for k in keys)
            or type(speed) is not int
            or speed not in (0, 1, 2)
        ):
            raise ValueError("Invalid manual controls")
        if self._mapping is None:
            from ...sourccey_client import SourcceyClient, SourcceyClientConfig

            self._mapping = SourcceyClient(
                SourcceyClientConfig(remote_ip="127.0.0.1", cameras={})
            )
        self._mapping.speed_index = speed
        action = self._mapping._from_keyboard_to_base_action(keys, None)
        # Release stops hardware immediately but retains the mapper's slew state.
        return {
            k: (v if keys else 0.0) for k, v in action.items() if k.endswith(".vel")
        }


def _action_from_command(command: dict[str, object]) -> dict[str, float | bool] | None:
    if "action" in command and isinstance(command["action"], dict):
        return dict(command["action"])

    if "input" in command and isinstance(command["input"], dict):
        input_payload = command["input"]
        axes = input_payload.get("axes") if isinstance(input_payload, dict) else {}
        if not isinstance(axes, dict):
            axes = {}
        action: dict[str, float | bool] = {
            "x.vel": float(axes.get("x", 0.0)),
            "y.vel": float(axes.get("y", 0.0)),
            "theta.vel": float(axes.get("theta", 0.0)),
            "untorque_left": False,
            "untorque_right": False,
        }
        if "z" in axes:
            action["z.pos"] = float(axes["z"])
        return action

    chunk = command.get("action_chunk")
    if isinstance(chunk, list) and chunk:
        first = chunk[0]
        if isinstance(first, list):
            values = first
            action = {
                "x.vel": float(values[0]) if len(values) > 0 else 0.0,
                "y.vel": float(values[1]) if len(values) > 1 else 0.0,
                "theta.vel": float(values[2]) if len(values) > 2 else 0.0,
                "untorque_left": False,
                "untorque_right": False,
            }
            if len(values) > 3:
                action["z.pos"] = float(values[3])
            return action

    return None
