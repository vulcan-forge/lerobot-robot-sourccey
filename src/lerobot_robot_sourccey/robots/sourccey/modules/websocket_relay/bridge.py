"""WebSocket transport. Dispatch and hardware ownership belong to the host."""

from __future__ import annotations

import asyncio
import contextlib
import json
from collections.abc import Callable
from datetime import UTC, datetime
from typing import Any

import websockets

from .codec import RelayCodec
from .config import WebsocketRelayConfig


class WebsocketRelayBridge:
    def __init__(
        self,
        config: WebsocketRelayConfig,
        *,
        forward_observations: bool = True,
        forward_commands: bool = True,
        on_connected: Callable[[WebsocketRelayConfig], None] | None = None,
        on_disconnected: Callable[[], None] | None = None,
        on_command: Callable[[bytes], bool] | None = None,
        observation_source: Callable[[], bytes | None] | None = None,
    ):
        if forward_commands and on_command is None:
            raise ValueError("WebSocket commands require the shared host dispatcher")
        if forward_observations and observation_source is None:
            raise ValueError("WebSocket observations require the host snapshot source")
        self._config = config
        self._forward_observations, self._forward_commands = (
            forward_observations,
            forward_commands,
        )
        self._on_connected, self._on_disconnected = on_connected, on_disconnected
        self._on_command, self._observation_source = on_command, observation_source
        self._codec = RelayCodec()
        self._ws: Any = None
        self._tasks = []

    async def run_forever(self):
        self._ws = await websockets.connect(
            self._config.ws_url,
            max_size=128 * 1024,
            max_queue=4,
            write_limit=64 * 1024,
            ping_interval=self._config.websocket_ping_interval_s or None,
            ping_timeout=self._config.websocket_ping_timeout_s or None,
        )
        try:
            if self._on_connected is not None:
                self._on_connected(self._config)
            self._tasks = [asyncio.create_task(self._heartbeat_loop())]
            if self._forward_observations:
                self._tasks.append(
                    asyncio.create_task(self._forward_observations_loop())
                )
            if self._forward_commands:
                self._tasks.append(asyncio.create_task(self._receive_commands_loop()))
            done, _ = await asyncio.wait(
                self._tasks, return_when=asyncio.FIRST_COMPLETED
            )
            for task in done:
                task.result()
        finally:
            if self._on_disconnected is not None:
                self._on_disconnected()

    async def close(self):
        for task in self._tasks:
            task.cancel()
        for task in self._tasks:
            with contextlib.suppress(asyncio.CancelledError, Exception):
                await task
        self._tasks.clear()
        if self._ws is not None:
            with contextlib.suppress(Exception):
                await self._ws.close()
            self._ws = None

    async def _heartbeat_loop(self):
        while True:
            await asyncio.sleep(self._config.heartbeat_seconds)
            await self._ws.send('{"type":"heartbeat"}')

    async def _forward_observations_loop(self):
        while True:
            raw = self._observation_source()
            if raw is None:
                await asyncio.sleep(0.01)
                continue
            await self._ws.send(raw)
            # A completed send need not yield; keep control reception responsive.
            await asyncio.sleep(0)

    async def _receive_commands_loop(self):
        async for raw in self._ws:
            try:
                message = json.loads(raw)
            except (ValueError, TypeError, UnicodeDecodeError):
                continue
            if (
                not isinstance(message, dict)
                or message.get("type") != "robot.command.v1"
            ):
                continue
            if (
                message.get("session_id", self._config.websocket_relay_session_id)
                != self._config.websocket_relay_session_id
            ):
                await self._send_error("wrong_session")
                continue
            command = message.get("command")
            if not isinstance(command, dict):
                await self._send_error("invalid_command_payload")
                continue
            encoded, error = self._codec.encode_action(command)
            if encoded is None:
                await self._send_error(error)
                continue
            if not self._on_command(encoded):
                await self._send_error("control_unavailable")
                continue
            await self._ws.send(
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

    async def _send_error(self, code):
        await self._ws.send(
            json.dumps(
                {
                    "type": "robot.error.v1",
                    "error": code,
                    "session_id": self._config.websocket_relay_session_id,
                    "robot_id": self._config.robot_id,
                    "message": "Command was not queued",
                    "created_at_utc": datetime.now(UTC).isoformat(),
                },
                separators=(",", ":"),
            )
        )
