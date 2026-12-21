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
)
from lerobot_robot_sourccey.robots.sourccey.modules.websocket_relay.bridge import (
    WebsocketRelayBridge,
)


def test_websocket_transport_queues_commands_and_notifies_host_on_clean_disconnect():
    async def run():
        from lerobot_robot_sourccey.robots.sourccey.modules.events.runtime import (
            AudioPolicy,
        )
        from lerobot_robot_sourccey.robots.sourccey.modules.events.transport import (
            EventChannel,
        )

        inbox = RelayMailbox()
        robot = Mock()
        robot.protobuf_converter = SourcceyProtobuf()
        gate = CommandSession(robot)
        controlled, observed, event_received = (
            asyncio.Event(),
            asyncio.Event(),
            asyncio.Event(),
        )
        receipt = {}
        endpoints = set()
        event_channel = EventChannel(
            "tcp://127.0.0.1:*", AudioPolicy("internal", "sourccey", "default")
        )
        event_channel.start()

        async def server(ws):
            channel = ws.request.path.split("?", 1)[0].split("/")[-1]
            endpoints.add(channel)
            assert ws.request.headers["Authorization"] == "Bearer private-test-token"
            assert "private-test-token" not in ws.request.path
            if channel == "actions":
                await ws.send(json.dumps({"type": "heartbeat"}))
                await ws.send(
                    json.dumps(
                        {
                            "type": "robot.command.v1",
                            "session_id": "session",
                            "command": {"action": {"x.vel": 1}},
                        }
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
                robot.send_action.assert_not_called()
                assert command is not None
                assert gate.accept(
                    ("cloud", generation),
                    command[1],
                    authorized=lambda: inbox.is_current(generation),
                )
                inbox.control(gate.owner, gate.command_deadline)
                controlled.set()
                await asyncio.wait_for(observed.wait(), 2)
                await asyncio.wait_for(event_received.wait(), 2)
                await ws.close()
            elif channel == "observations":
                await controlled.wait()
                inbox.observation(b"observation-copy")
                receipt["observation"] = await ws.recv()
                observed.set()
                await ws.wait_closed()
            elif channel == "events":
                await controlled.wait()
                await ws.send(
                    json.dumps(
                        {
                            "type": "robot.event.v1",
                            "session_id": "session",
                            "event": {
                                "request_id": "status",
                                "ttl_ms": 2000,
                                "command": {"operation": "audio_status"},
                            },
                        }
                    )
                )
                receipt["event"] = json.loads(await ws.recv())
                event_received.set()
                await ws.wait_closed()

        try:
            async with websockets.serve(server, "127.0.0.1", 0) as endpoint:
                port = endpoint.sockets[0].getsockname()[1]
                config = SimpleNamespace(
                    channel_url=lambda channel: (
                        f"ws://127.0.0.1:{port}/ws/robot/{channel}"
                    ),
                    websocket_relay_robot_token="private-test-token",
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
                    event_endpoint=event_channel.endpoint,
                    event_identity={
                        "session_id": "internal",
                        "robot_id": "sourccey",
                        "profile_id": "default",
                    },
                    events_authorized=lambda: inbox.events_authorized("connection"),
                )
                task = asyncio.create_task(bridge.run_forever())
                try:
                    await asyncio.wait_for(task, 4)
                    assert endpoints == {"actions", "observations", "events"}
                    assert inbox.connection() is None
                    gate.tick(inbox.connection())
                    assert not gate.closed
                    robot.stop_motion.assert_called_once()
                    assert receipt["rejected"]["error"] == "missing_command_deadline"
                    assert receipt["ack"]["stage"] == "queued"
                    assert receipt["observation"] == b"observation-copy"
                    assert receipt["event"]["result"]["request_id"] == "status"
                    assert receipt["event"]["result"]["status"] == "completed"
                finally:
                    task.cancel()
                    await bridge.close()
        finally:
            event_channel.close()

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


def test_manual_actions_reuse_desktop_slew_and_release_immediately(monkeypatch):
    import lerobot_robot_sourccey.robots.sourccey.modules.websocket_relay.codec as codec_module
    from lerobot_robot_sourccey.robots.sourccey.modules.websocket_relay.codec import (
        RelayCodec,
    )

    clock = [0.0]
    monkeypatch.setattr(codec_module.time, "time", lambda: 100)
    monkeypatch.setattr(codec_module.time, "monotonic", lambda: clock[0])
    codec = RelayCodec()

    def action(keys):
        encoded, error = codec.encode_action(
            {"manual": {"keys": keys, "speed": 0}, "expires_at_unix_ms": 100300}
        )
        assert error is None
        return codec._converter.protobuf_to_action(
            __import__(
                "lerobot_robot_sourccey.robots.protobuf.generated.sourccey_pb2",
                fromlist=["SourcceyRobotAction"],
            ).SourcceyRobotAction.FromString(encoded)
        )

    assert action(["w"])["x.vel"] == pytest.approx(0.8)
    clock[0] += 1 / 30
    assert 0 < action(["s"])["x.vel"] < 0.8
    clock[0] += 1 / 30
    assert action([])["x.vel"] == 0


def test_pairing_after_observation_start_enables_the_relay_without_restarting_host(
    monkeypatch,
):
    from lerobot_robot_sourccey.robots.sourccey.modules.websocket_relay.manager import (
        WebsocketRelayManager,
    )

    manager = WebsocketRelayManager(
        SimpleNamespace(websocket_relay_autostart=False), mailbox=RelayMailbox()
    )
    assert not manager.start_if_configured()
    start = Mock()
    monkeypatch.setattr(manager, "start", start)
    manager.poll()
    start.assert_not_called()
    manager.set_force_autostart(True)
    manager.poll()
    start.assert_called_once()


def test_custom_private_http_requires_explicit_local_pairing_opt_in(
    monkeypatch, tmp_path
):
    from lerobot_robot_sourccey.robots.sourccey.modules.websocket_relay import (
        config as module,
    )

    active = {
        "websocket_relay_ws_base_url": "ws://192.168.1.220:3000",
        "websocket_relay_session_id": "session",
        "websocket_relay_robot_token": "test-token",
        "robot_id": "robot",
    }
    lookup = Mock(return_value=active)
    monkeypatch.setattr(module, "_fetch_active_robot_session", lookup)
    path = tmp_path / "credentials.json"
    monkeypatch.setenv("VULCAN_DEVICE_CREDENTIALS_PATH", str(path))
    credentials = {
        "protocol": "vulcan-robot/v1",
        "relay_http_base_url": "http://192.168.1.220:3000",
        "device_auth_token": "test-token",
    }
    path.write_text(json.dumps(credentials))
    with pytest.raises(ValueError):
        module.WebsocketRelayConfig.from_env()
    credentials["allow_insecure_local"] = True
    path.write_text(json.dumps(credentials))
    cfg = module.WebsocketRelayConfig.from_env()
    assert cfg.channel_url("observations").startswith(
        "ws://192.168.1.220:3000/ws/robot/observations?"
    )
    assert lookup.call_args.kwargs["allow_insecure_local"] is True
    cfg.websocket_relay_ws_base_url = "ws://example.com"
    with pytest.raises(ValueError):
        cfg.validate()


@pytest.mark.parametrize(
    "origin",
    [
        "http://example.com",
        "http://0.0.0.0",
        "http://224.0.0.1",
        "https://user:password@example.com",
    ],
)
def test_even_explicit_local_pairing_cannot_forward_a_token_to_public_http_or_embedded_credentials(
    origin,
):
    from lerobot_robot_sourccey.robots.sourccey.modules.websocket_relay.config import (
        _fetch_active_robot_session,
    )

    with pytest.raises(ValueError):
        _fetch_active_robot_session(origin, "test-token", allow_insecure_local=True)


def test_manual_speed_presets_and_release():
    from lerobot_robot_sourccey.robots.sourccey.modules.websocket_relay.codec import RelayCodec

    for level, expected in enumerate((0.8, 0.9, 1.0)):
        for key, axis in (("w", "x.vel"), ("a", "y.vel"), ("z", "theta.vel")):
            codec = RelayCodec()
            assert codec._manual({"keys": [key], "speed": level})[axis] == expected
            assert codec._manual({"keys": [], "speed": level})[axis] == 0
