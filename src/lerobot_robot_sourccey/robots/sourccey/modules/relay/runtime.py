from __future__ import annotations

import logging
from typing import TYPE_CHECKING

from ...config_sourccey import SourcceyHostConfig
from ..websocket_relay.config import (
    cloud_credentials_exist,
    cloud_credentials_path_from_env,
)

if TYPE_CHECKING:
    from ..websocket_relay.manager import WebsocketRelayManager

logger = logging.getLogger(__name__)


def start_relay(
    host_config: SourcceyHostConfig,
    *,
    mailbox=None,
    event_endpoint=None,
    event_identity=None,
) -> WebsocketRelayManager | None:
    try:
        from ..websocket_relay.manager import WebsocketRelayManager

        relay = WebsocketRelayManager(
            host_config,
            mailbox=mailbox,
            event_endpoint=event_endpoint,
            event_identity=event_identity,
        )
        force_autostart = cloud_credentials_exist()
        relay.set_force_autostart(force_autostart)
        if force_autostart:
            credentials_path = cloud_credentials_path_from_env()
            print(
                f"websocket_relay.credentials_detected path={credentials_path} "
                "forcing_autostart=true"
            )
        if relay.start_if_configured():
            print("Relay started.")
        else:
            print("Relay disabled.")
        return relay
    except Exception as exc:  # noqa: BLE001
        logger.info("Relay unavailable: %s", exc)
        print(f"Relay unavailable: {exc}")
        print("Relay disabled.")
        return None


def poll_relay(relay: WebsocketRelayManager | None) -> None:
    if relay is not None:
        relay.set_force_autostart(cloud_credentials_exist())
        relay.poll()


def stop_relay(relay: WebsocketRelayManager | None) -> None:
    if relay is not None:
        relay.stop()
