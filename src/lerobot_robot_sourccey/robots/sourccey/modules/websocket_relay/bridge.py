"""Three independently buffered WSS channels; the host alone dispatches motors."""

from __future__ import annotations

import asyncio
import contextlib
import json
from datetime import UTC, datetime

import websockets
import zmq
import zmq.asyncio

from .codec import RelayCodec

CHANNELS = ("actions", "observations", "events")


class WebsocketRelayBridge:
    def __init__(
        self,
        config,
        *,
        forward_observations=True,
        forward_commands=True,
        on_connected=None,
        on_disconnected=None,
        on_command=None,
        observation_source=None,
        event_endpoint=None,
        event_identity=None,
        events_authorized=lambda: False,
    ):
        if forward_commands and on_command is None:
            raise ValueError("WebSocket commands require the shared host dispatcher")
        if forward_observations and observation_source is None:
            raise ValueError("WebSocket observations require the host snapshot source")
        self._config, self._on_command = config, on_command
        self._on_connected, self._on_disconnected = on_connected, on_disconnected
        self._forward_commands, self._forward_observations = (
            forward_commands,
            forward_observations,
        )
        self._observation_source = observation_source
        self._event_endpoint, self._event_identity = event_endpoint, event_identity
        self._events_authorized = events_authorized
        self._codec = RelayCodec()
        self._sockets, self._tasks = {}, []
        self._context = self._event_socket = None

    async def run_forever(self):
        try:
            # Sequential setup makes partially opened connections visible to close().
            for channel in CHANNELS:
                self._sockets[channel] = await websockets.connect(
                    self._config.channel_url(channel),
                    additional_headers={
                        "Authorization": "Bearer "
                        + self._config.websocket_relay_robot_token
                    },
                    max_size=128 * 1024,
                    max_queue=4,
                    write_limit=64 * 1024,
                    ping_interval=self._config.websocket_ping_interval_s or None,
                    ping_timeout=self._config.websocket_ping_timeout_s or None,
                )
            if self._event_endpoint:
                self._context = zmq.asyncio.Context()
                self._event_socket = self._context.socket(zmq.DEALER)
                self._event_socket.setsockopt(zmq.LINGER, 0)
                self._event_socket.setsockopt(zmq.SNDHWM, 4)
                self._event_socket.setsockopt(zmq.RCVHWM, 32)
                self._event_socket.setsockopt(zmq.IMMEDIATE, 1)
                self._event_socket.connect(self._event_endpoint)
            if self._on_connected:
                self._on_connected(self._config)
            self._tasks = [
                asyncio.create_task(self._heartbeat_loop()),
                asyncio.create_task(self._receive_events_loop()),
            ]
            if self._forward_observations:
                self._tasks.append(
                    asyncio.create_task(self._forward_observations_loop())
                )
            if self._forward_commands:
                self._tasks.append(asyncio.create_task(self._receive_actions_loop()))
            if self._event_socket is not None:
                self._tasks.append(asyncio.create_task(self._forward_events_loop()))
            done, _ = await asyncio.wait(
                self._tasks, return_when=asyncio.FIRST_COMPLETED
            )
            for task in done:
                task.result()
        finally:
            if self._on_disconnected:
                self._on_disconnected()

    async def close(self):
        for task in self._tasks:
            task.cancel()
        for task in self._tasks:
            with contextlib.suppress(asyncio.CancelledError, Exception):
                await task
        self._tasks.clear()
        for socket in self._sockets.values():
            with contextlib.suppress(Exception):
                await socket.close()
        self._sockets.clear()
        if self._event_socket is not None:
            self._event_socket.close(0)
            self._event_socket = None
        if self._context is not None:
            self._context.term()
            self._context = None

    async def _heartbeat_loop(self):
        while True:
            await asyncio.sleep(self._config.heartbeat_seconds)
            for socket in self._sockets.values():
                await socket.send('{"type":"heartbeat"}')

    async def _forward_observations_loop(self):
        while True:
            snapshot = self._observation_source()
            if snapshot is None:
                await asyncio.sleep(0.01)
                continue
            socket = self._sockets["observations"]
            if isinstance(snapshot, tuple):
                raw, status = snapshot
                await socket.send(status.decode("utf-8"))
            else:
                raw = snapshot
            await socket.send(raw)
            await asyncio.sleep(0)

    def _message(self, raw, kind):
        try:
            message = json.loads(raw)
        except (ValueError, TypeError, UnicodeDecodeError):
            return None
        if not isinstance(message, dict) or message.get("type") != kind:
            return None
        if message.get("session_id") != self._config.websocket_relay_session_id:
            return None
        return message

    async def _receive_actions_loop(self):
        async for raw in self._sockets["actions"]:
            message = self._message(raw, "robot.command.v1")
            if message is None:
                continue
            command = message.get("command")
            if not isinstance(command, dict):
                await self._error("actions", "invalid_command_payload")
                continue
            encoded, error = self._codec.encode_action(command)
            if encoded is None or not self._on_command(encoded):
                await self._error("actions", error or "control_unavailable")
                continue
            await self._sockets["actions"].send(
                json.dumps(
                    {
                        "type": "robot.action_ack.v1",
                        "stage": "queued",
                        "session_id": self._config.websocket_relay_session_id,
                        "robot_id": self._config.robot_id,
                        "ack_at_utc": datetime.now(UTC).isoformat(),
                    },
                    separators=(",", ":"),
                )
            )

    async def _receive_events_loop(self):
        async for raw in self._sockets["events"]:
            message = self._message(raw, "robot.event.v1")
            if message is None:
                continue
            event = message.get("event")
            request_id = event.get("request_id", "") if isinstance(event, dict) else ""
            if (
                not isinstance(event, dict)
                or not self._event_socket
                or not self._events_authorized()
            ):
                await self._event_result(
                    {
                        "request_id": request_id,
                        "status": "rejected",
                        "detail": "Events are unavailable or control is not owned",
                    }
                )
                continue
            if set(event) != {"request_id", "command", "ttl_ms"}:
                await self._event_result(
                    {
                        "request_id": request_id,
                        "status": "rejected",
                        "detail": "Invalid event envelope",
                    }
                )
                continue
            command = event["command"]
            telemetry = (
                isinstance(command, dict)
                and command.get("operation") == "battery_status"
            )
            local = {
                **event,
                **self._event_identity,
                "schema_version": 1 if telemetry else 3,
                "kind": "telemetry_request" if telemetry else "audio_event",
            }
            try:
                encoded = json.dumps(local, allow_nan=False).encode()
                if len(encoded) > 16384:
                    raise ValueError("Event is too large")
                await self._event_socket.send(encoded, flags=zmq.NOBLOCK)
            except (ValueError, TypeError, zmq.Again):
                await self._event_result(
                    {
                        "request_id": request_id,
                        "status": "rejected",
                        "detail": "Event service is busy or request is invalid",
                    }
                )

    async def _forward_events_loop(self):
        while True:
            result = await self._event_socket.recv_json()
            await self._event_result(result)

    async def _event_result(self, result):
        await self._sockets["events"].send(
            json.dumps(
                {
                    "type": "robot.event_result.v1",
                    "session_id": self._config.websocket_relay_session_id,
                    "result": result,
                },
                allow_nan=False,
                separators=(",", ":"),
            )
        )

    async def _error(self, channel, code):
        await self._sockets[channel].send(
            json.dumps(
                {
                    "type": "robot.error.v1",
                    "error": code,
                    "session_id": self._config.websocket_relay_session_id,
                    "message": "Command was not queued",
                },
                separators=(",", ":"),
            )
        )
