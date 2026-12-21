from __future__ import annotations

import asyncio
import logging
import secrets
import threading
import time
from datetime import UTC, datetime
from typing import Protocol
from urllib.parse import urlparse

import websockets

from .bridge import WebsocketRelayBridge
from .config import NoActiveRobotSessionError, WebsocketRelayConfig

logger = logging.getLogger(__name__)

INITIAL_CONNECT_RETRY_DELAY_S = 15.0
SESSION_RECOVERY_RETRY_DELAY_S = 15.0
SESSION_RECOVERY_CLOSE_REASONS = {"session_not_found"}


def _emit(message: str) -> None:
    print(message)
    logger.info(message)


class LookupFailures:
    """Bound outage traffic and keep one useful report per minute."""

    def __init__(self):
        self.attempts = 0
        self.next_report = 0.0

    def failed(self, now):
        self.attempts += 1
        report = now >= self.next_report
        if report:
            self.next_report = now + 60
        # A five-second lookup plus the retry interval must fit Studio startup.
        return min(12, 2 ** min(self.attempts, 4)), report

    def recovered(self):
        attempts = self.attempts
        self.attempts = 0
        self.next_report = 0.0
        return attempts


class HostWebsocketRelayConfig(Protocol):
    websocket_relay_autostart: bool
    websocket_relay_forward_observations: bool


class WebsocketRelayManager:
    def __init__(
        self,
        config: HostWebsocketRelayConfig,
        *,
        mailbox=None,
        event_endpoint=None,
        event_identity=None,
    ):
        if mailbox is None:
            raise ValueError("Start WebSocket control through the shared Sourccey host")
        self._loop = self._runner_task = None
        self.state = "offline"
        self.config = config
        self.mailbox = mailbox
        self.event_endpoint, self.event_identity = event_endpoint, event_identity
        self._thread: threading.Thread | None = None
        self._stop_event = threading.Event()
        self._started = False
        self._force_autostart = False

    def set_force_autostart(self, force: bool) -> None:
        self._force_autostart = force

    def _should_autostart(self) -> bool:
        return self.config.websocket_relay_autostart or self._force_autostart

    def start_if_configured(self) -> bool:
        if not self._should_autostart():
            logger.info("Websocket relay autostart disabled.")
            return False

        mode = (
            "full_bridge"
            if self.config.websocket_relay_forward_observations
            else "commands_only"
        )
        print(
            f"[{datetime.now(UTC).isoformat()}] websocket_relay.autostart_enabled "
            f"mode={mode}"
        )
        logger.info("Websocket relay autostart enabled (mode=%s).", mode)
        try:
            self.start()
            return True
        except Exception as exc:  # noqa: BLE001
            logger.warning(
                "Websocket relay failed to start (continuing without relay): %s", exc
            )
            return False

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        self._thread = threading.Thread(
            target=self._thread_main,
            daemon=True,
            name="sourccey_websocket_relay",
        )
        self._thread.start()
        self._started = True

    def poll(self) -> None:
        try:
            if not self._should_autostart():
                return
            if self._thread is not None and self._thread.is_alive():
                return
            self.start()
        except Exception as exc:  # noqa: BLE001
            logger.warning(
                "Websocket relay poll failed (continuing host loop): %s", exc
            )

    def stop(self) -> None:
        try:
            self._stop_event.set()
            if self._loop is not None and self._runner_task is not None:
                try:
                    self._loop.call_soon_threadsafe(self._runner_task.cancel)
                except RuntimeError:
                    pass
            thread = self._thread
            self._thread = None
            if thread is not None:
                thread.join(timeout=3.0)
        except Exception as exc:  # noqa: BLE001
            logger.warning("Websocket relay stop failed: %s", exc)

    def _thread_main(self) -> None:
        def _utc_now() -> str:
            return datetime.now(UTC).isoformat()

        _emit(f"[{_utc_now()}] websocket_relay.thread_started")

        async def _runner() -> None:
            self._loop = asyncio.get_running_loop()
            self._runner_task = asyncio.current_task()
            mode = (
                "full_bridge"
                if self.config.websocket_relay_forward_observations
                else "commands_only"
            )
            waiting_for_session_logged = False
            connecting_logged = False
            localhost_warning_logged = False
            logged_connected_session_id: str | None = None
            failures = LookupFailures()

            def recovered():
                attempts = failures.recovered()
                if attempts:
                    _emit(f"[{_utc_now()}] websocket_relay.lookup_recovered attempts={attempts}")

            stale_session_wait_logged_for: str | None = None

            while not self._stop_event.is_set():
                try:
                    cfg = await asyncio.to_thread(WebsocketRelayConfig.from_env)
                    recovered()
                    waiting_for_session_logged = False
                except NoActiveRobotSessionError as exc:
                    recovered()
                    self.state = "idle"
                    stale_session_wait_logged_for = None
                    logged_connected_session_id = None
                    if not waiting_for_session_logged:
                        _emit(
                            f"[{_utc_now()}] websocket_relay.waiting_for_active_session "
                            f"reason={exc}"
                        )
                        waiting_for_session_logged = True
                    await asyncio.sleep(2.0)
                    continue
                except Exception as exc:  # noqa: BLE001
                    waiting_for_session_logged = False
                    stale_session_wait_logged_for = None
                    logged_connected_session_id = None
                    delay, report = failures.failed(time.monotonic())
                    reason = str(exc).lower()
                    self.state = (
                        "unauthorized" if "unauthorized" in reason
                        else "timeout" if "timed out" in reason
                        else "unavailable"
                    )
                    if report:
                        _emit(
                            f"[{_utc_now()}] websocket_relay.lookup_failed "
                            f"reason={self.state} attempts={failures.attempts} retry_in_s={delay}"
                        )
                    await asyncio.sleep(delay)
                    continue

                if stale_session_wait_logged_for != cfg.websocket_relay_session_id:
                    stale_session_wait_logged_for = None

                if (
                    is_localhost_ws_url(cfg.websocket_relay_ws_base_url)
                    and not localhost_warning_logged
                ):
                    _emit(
                        f"[{_utc_now()}] websocket_relay.warn using localhost relay base URL "
                        f"({cfg.websocket_relay_ws_base_url}). If relay runs on another host, "
                        "set VULCAN_WEBSOCKET_RELAY_WS_BASE_URL (or legacy "
                        "VULCAN_RELAY_WS_BASE_URL) to that host/IP."
                    )
                    localhost_warning_logged = True

                self.state = "connecting"

                connection = secrets.token_hex(16)

                def _on_connected(
                    active_cfg: WebsocketRelayConfig, connection=connection
                ) -> None:
                    nonlocal logged_connected_session_id
                    self.state = "connected"
                    if self.mailbox is not None:
                        self.mailbox.state(connection, True)
                    if (
                        logged_connected_session_id
                        == active_cfg.websocket_relay_session_id
                    ):
                        return
                    _emit(f"[{_utc_now()}] websocket_relay.connected")
                    logged_connected_session_id = active_cfg.websocket_relay_session_id

                bridge = WebsocketRelayBridge(
                    cfg,
                    forward_observations=self.config.websocket_relay_forward_observations,
                    forward_commands=True,
                    on_connected=_on_connected,
                    on_disconnected=(
                        lambda connection=connection: self.mailbox.state(
                            connection, False
                        )
                    )
                    if self.mailbox is not None
                    else None,
                    on_command=(
                        lambda payload, connection=connection: self.mailbox.command(
                            connection, payload
                        )
                    )
                    if self.mailbox is not None
                    else None,
                    observation_source=self.mailbox.take_observation
                    if self.mailbox is not None
                    else None,
                    event_endpoint=self.event_endpoint,
                    event_identity=self.event_identity,
                    events_authorized=lambda connection=connection: (
                        self.mailbox.events_authorized(connection)
                    ),
                )
                try:
                    if not connecting_logged:
                        _emit(
                            f"[{_utc_now()}] websocket_relay.connecting "
                            f"mode={mode} "
                            f"retry_in_s={INITIAL_CONNECT_RETRY_DELAY_S:.1f} "
                            "retry_logging=silent_until_connected"
                        )
                        connecting_logged = True
                    await bridge.run_forever()
                except websockets.ConnectionClosed as exc:
                    self.state = "disconnected"
                    logged_connected_session_id = None
                    retry_delay_s = _disconnect_retry_delay(exc)
                    if _is_stale_session_disconnect(exc):
                        stale_session_wait_logged_for = cfg.websocket_relay_session_id
                    else:
                        stale_session_wait_logged_for = None
                        _emit(
                            f"[{_utc_now()}] websocket_relay.disconnected "
                            f"code={exc.code} reconnect_in_s={retry_delay_s:.1f}"
                        )
                    if self._stop_event.is_set():
                        break
                    await asyncio.sleep(retry_delay_s)
                except asyncio.CancelledError:
                    raise
                except Exception:  # noqa: BLE001
                    self.state = "unavailable"
                    logged_connected_session_id = None
                    stale_session_wait_logged_for = None
                    if self._stop_event.is_set():
                        break
                    await asyncio.sleep(INITIAL_CONNECT_RETRY_DELAY_S)
                finally:
                    await bridge.close()

        try:
            asyncio.run(_runner())
        except asyncio.CancelledError:
            if not self._stop_event.is_set():
                raise
        except Exception as exc:  # noqa: BLE001
            _emit(
                f"[{_utc_now()}] websocket_relay.thread_failed "
                f"error_type={type(exc).__name__} error={exc!r}"
            )
            logger.warning("Websocket relay thread exited: %s", exc)
        finally:
            self.state = "offline"
            self._loop = self._runner_task = None


def is_localhost_ws_url(ws_base_url: str) -> bool:
    try:
        host = (urlparse(ws_base_url).hostname or "").strip().lower()
    except ValueError:
        return False
    return host in {"127.0.0.1", "localhost", "::1"}


def _disconnect_reason(exc: websockets.ConnectionClosed) -> str:
    return (exc.reason or "").strip().lower()


def _is_stale_session_disconnect(exc: websockets.ConnectionClosed) -> bool:
    return (
        exc.code == 1008 and _disconnect_reason(exc) in SESSION_RECOVERY_CLOSE_REASONS
    )


def _disconnect_retry_delay(exc: websockets.ConnectionClosed) -> float:
    if _is_stale_session_disconnect(exc):
        return SESSION_RECOVERY_RETRY_DELAY_S
    return 1.0
