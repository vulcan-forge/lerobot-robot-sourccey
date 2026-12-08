from __future__ import annotations

import asyncio
import json
import time
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
import websockets

from lerobot_robot_sourccey.robots.protobuf.sourccey_protobuf import SourcceyProtobuf
from lerobot_robot_sourccey.robots.sourccey.host_control import (
    CommandSession,
    RelayMailbox,
    SessionEnded,
)
from lerobot_robot_sourccey.robots.sourccey.modules.websocket_relay.bridge import (
    WebsocketRelayBridge,
)


def test_websocket_transport_queues_commands_and_notifies_host_on_clean_disconnect():
    async def run():
        inbox = RelayMailbox()
        robot = Mock()
        robot.protobuf_converter = SourcceyProtobuf()
        gate = CommandSession(robot)
        complete = asyncio.Event()
        receipt = {}

        async def server(ws):
            # A connection heartbeat and a stale command must never reach hardware.
            await ws.send(json.dumps({"type": "heartbeat"}))
            await ws.send(
                json.dumps(
                    {"type": "robot.command.v1", "command": {"action": {"x.vel": 1}}}
                )
            )
            receipt["rejected"] = json.loads(await ws.recv())
            await ws.send(
                json.dumps(
                    {
                        "type": "robot.command.v1",
                        "session_id": "session",
                        "command": {
                            "action": {"x.vel": 0.5},
                            "expires_at_unix_ms": int(time.time() * 1000) + 400,
                        },
                    }
                )
            )
            receipt["ack"] = json.loads(await ws.recv())
            generation, command = inbox.take_command()
            assert generation == "connection" and command is not None
            robot.send_action.assert_not_called()
            assert gate.accept(
                ("cloud", generation),
                command[1],
                authorized=lambda: inbox.is_current(generation),
            )
            inbox.observation(b"observation-copy")
            receipt["observation"] = await ws.recv()
            await ws.close()
            complete.set()

        async with websockets.serve(server, "127.0.0.1", 0) as endpoint:
            config = SimpleNamespace(
                ws_url=f"ws://127.0.0.1:{endpoint.sockets[0].getsockname()[1]}",
                websocket_ping_interval_s=0,
                websocket_ping_timeout_s=0,
                heartbeat_seconds=60,
                websocket_relay_session_id="session",
                robot_id="robot",
            )
            bridge = WebsocketRelayBridge(
                config,
                on_connected=lambda _: inbox.state("connection", True),
                on_disconnected=lambda: inbox.state("connection", False),
                on_command=lambda payload: inbox.command("connection", payload),
                observation_source=inbox.take_observation,
            )
            task = asyncio.create_task(bridge.run_forever())
            try:
                await asyncio.wait_for(complete.wait(), 3)
                await asyncio.wait_for(task, 1)
                assert inbox.connection() is None
                with pytest.raises(SessionEnded, match="connection changed"):
                    gate.tick(inbox.connection())
                robot.stop_motion.assert_called_once()
                assert receipt["rejected"]["error"] == "missing_command_deadline"
                assert receipt["ack"]["stage"] == "queued"
                assert receipt["observation"] == b"observation-copy"
            finally:
                task.cancel()
                await bridge.close()

    asyncio.run(run())


def test_websocket_bridge_cannot_bypass_host_with_a_zmq_command_socket():
    with pytest.raises(ValueError, match="shared host"):
        WebsocketRelayBridge(Mock(), forward_observations=False)


def test_relay_manager_stop_cancels_its_async_connection(monkeypatch):
    import threading

    import lerobot_robot_sourccey.robots.sourccey.modules.websocket_relay.manager as manager_module

    started = threading.Event()
    closed = threading.Event()
    cfg = SimpleNamespace(
        websocket_relay_ws_base_url="wss://example.test",
        ws_url="wss://example.test/ws",
        websocket_relay_session_id="session",
        robot_id="robot",
    )

    class Bridge:
        def __init__(self, *_args, **_kwargs):
            pass

        async def run_forever(self):
            started.set()
            await asyncio.Event().wait()

        async def close(self):
            closed.set()

    monkeypatch.setattr(manager_module.WebsocketRelayConfig, "from_env", lambda: cfg)
    monkeypatch.setattr(manager_module, "WebsocketRelayBridge", Bridge)
    manager = manager_module.WebsocketRelayManager(
        SimpleNamespace(
            websocket_relay_autostart=True, websocket_relay_forward_observations=True
        ),
        mailbox=RelayMailbox(),
    )
    manager.start()
    thread = manager._thread
    try:
        assert started.wait(2)
    finally:
        manager.stop()
    assert not thread.is_alive()
    assert closed.is_set()
