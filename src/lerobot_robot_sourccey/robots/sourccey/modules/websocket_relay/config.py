from __future__ import annotations

import ipaddress
import json
import os
from dataclasses import dataclass
from pathlib import Path
from urllib import error as urllib_error
from urllib.parse import quote, urlparse
from urllib.request import HTTPRedirectHandler, Request, build_opener


class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self, *args):
        return None


class NoActiveRobotSessionError(RuntimeError):
    """Raised when the paired robot has no active relay session yet."""


def _env_str_alias(names: tuple[str, ...], default: str) -> str:
    for name in names:
        value = os.getenv(name)
        if value is None:
            continue
        value = value.strip()
        if value:
            return value
    return default


def _env_float_alias(names: tuple[str, ...], default: float) -> float:
    for name in names:
        value = os.getenv(name)
        if value is None:
            continue
        try:
            return float(value)
        except (TypeError, ValueError):
            continue
    return default


def _env_bool_alias(names: tuple[str, ...], default: bool) -> bool:
    for name in names:
        value = os.getenv(name)
        if value is None:
            continue
        return value.strip().lower() in {"1", "true", "yes", "on"}
    return default


def _env_path_alias(names: tuple[str, ...]) -> Path | None:
    for name in names:
        value = os.getenv(name)
        if value is None:
            continue
        value = value.strip()
        if value:
            return Path(value)
    return None


def cloud_credentials_path_from_env() -> Path | None:
    return _env_path_alias(
        ("VULCAN_DEVICE_CREDENTIALS_PATH", "SOURCCEY_CLOUD_CREDENTIALS_PATH")
    )


def cloud_credentials_exist() -> bool:
    credentials_path = cloud_credentials_path_from_env()
    return credentials_path is not None and credentials_path.exists()


def _json_str(value: object) -> str:
    if not isinstance(value, str):
        return ""
    return value.strip()


def _load_json_dict(path: Path) -> dict[str, object]:
    try:
        content = path.read_text(encoding="utf-8")
    except OSError:
        return {}

    try:
        parsed = json.loads(content)
    except json.JSONDecodeError:
        return {}

    if not isinstance(parsed, dict):
        return {}

    return parsed


def _load_cloud_relay_defaults() -> dict[str, str]:
    credentials_path = cloud_credentials_path_from_env()
    if credentials_path is None:
        return {}

    credentials = _load_json_dict(credentials_path)
    if not credentials:
        return {}

    relay_http_base_url = _json_str(credentials.get("relay_http_base_url"))
    device_auth_token = _json_str(credentials.get("device_auth_token"))
    saved_ws_base_url = _json_str(credentials.get("relay_ws_base_url"))
    saved_robot_token = device_auth_token
    saved_session_id = _json_str(credentials.get("active_session_id"))

    try:
        active_session = _fetch_active_robot_session(
            relay_http_base_url,
            device_auth_token,
            allow_insecure_local=credentials.get("allow_insecure_local") is True,
        )
    except NoActiveRobotSessionError:
        if credentials.get("protocol") == "vulcan-robot/v1":
            raise
        # Fall back to the last persisted session info only when we have enough
        # data to form a concrete websocket connection attempt. Otherwise let
        # the caller know that the robot is still waiting for a relay session.
        if not (saved_ws_base_url and saved_robot_token and saved_session_id):
            raise
        active_session = {}

    return {
        "websocket_relay_ws_base_url": _json_str(
            active_session.get("websocket_relay_ws_base_url") or saved_ws_base_url
        ),
        "websocket_relay_robot_token": _json_str(
            active_session.get("websocket_relay_robot_token") or saved_robot_token
        ),
        "websocket_relay_session_id": _json_str(
            active_session.get("websocket_relay_session_id") or saved_session_id
        ),
        "allow_insecure_local": "true"
        if credentials.get("allow_insecure_local") is True
        else "false",
        "robot_id": _json_str(
            active_session.get("robot_id") or credentials.get("owned_robot_id")
        ),
    }


def _fetch_active_robot_session(
    relay_http_base_url: str, device_auth_token: str, *, allow_insecure_local=False
) -> dict[str, str]:
    if not relay_http_base_url:
        return {}
    if not device_auth_token:
        return {}

    origin = urlparse(relay_http_base_url)
    if (
        origin.username
        or origin.password
        or origin.query
        or origin.fragment
        or origin.path not in ("", "/")
        or not origin.hostname
        or not (
            origin.scheme == "https"
            or origin.scheme == "http"
            and (
                origin.hostname in ("localhost", "127.0.0.1", "::1")
                or allow_insecure_local
                and private_host(origin.hostname)
            )
        )
    ):
        raise ValueError("Use an HTTPS robot service or HTTP loopback for development")

    request = Request(
        f"{relay_http_base_url.rstrip('/')}/api/v1/robot/session/active",
        headers={
            "Authorization": f"Bearer {device_auth_token}",
            "Accept": "application/json",
        },
        method="GET",
    )

    try:
        with build_opener(NoRedirect).open(request, timeout=5) as response:
            raw = response.read(65537)
            if len(raw) > 65536:
                raise RuntimeError("Robot session response is too large")
            payload = json.loads(raw.decode("utf-8"))
    except urllib_error.HTTPError as exc:
        if exc.code in {401, 403}:
            raise RuntimeError("robot session lookup unauthorized") from exc
        raise RuntimeError(f"robot session lookup failed with http {exc.code}") from exc
    except urllib_error.URLError as exc:
        raise RuntimeError(f"robot session lookup failed: {exc.reason}") from exc
    except TimeoutError as exc:
        raise RuntimeError("robot session lookup timed out") from exc
    except json.JSONDecodeError as exc:
        raise RuntimeError("robot session lookup returned invalid JSON") from exc

    if not isinstance(payload, dict):
        raise TypeError("robot session lookup returned invalid payload")

    status = _json_str(payload.get("status")).lower()
    if status == "idle":
        raise NoActiveRobotSessionError("paired robot has no active cloud session")
    if status != "ready":
        raise RuntimeError(
            f"robot session lookup returned unexpected status '{status or 'unknown'}'"
        )

    if payload.get("protocol") == "vulcan-robot/v1":
        session_id = _json_str(payload.get("session_id"))
        robot_id = _json_str(payload.get("robot_id"))
        if not session_id or not robot_id:
            raise RuntimeError("Robot session is incomplete")
        base = urlparse(relay_http_base_url)
        return {
            "websocket_relay_ws_base_url": ("wss" if base.scheme == "https" else "ws")
            + "://"
            + base.netloc,
            "websocket_relay_session_id": session_id,
            "websocket_relay_robot_token": device_auth_token,
            "robot_id": robot_id,
        }

    relay = payload.get("relay")
    if not isinstance(relay, dict):
        raise TypeError("robot session lookup missing relay payload")

    session_id = _json_str(payload.get("session_id"))
    ws_base_url = _json_str(relay.get("ws_base_url"))
    robot_join_token = _json_str(relay.get("robot_join_token"))

    if not session_id:
        raise RuntimeError("robot session lookup missing session_id")
    if not ws_base_url:
        raise RuntimeError("robot session lookup missing relay.ws_base_url")
    if not robot_join_token:
        raise RuntimeError("robot session lookup missing relay.robot_join_token")

    return {
        "websocket_relay_ws_base_url": ws_base_url,
        "websocket_relay_session_id": session_id,
        "websocket_relay_robot_token": robot_join_token,
    }


def private_host(host):
    try:
        value = ipaddress.ip_address(host)
        return value.is_private and not value.is_unspecified and not value.is_multicast
    except ValueError:
        return False


@dataclass(slots=True)
class WebsocketRelayConfig:
    websocket_relay_ws_base_url: str
    websocket_relay_session_id: str
    websocket_relay_robot_token: str
    robot_id: str
    zmq_cmd_endpoint: str
    zmq_obs_endpoint: str
    heartbeat_seconds: int
    connect_retry_backoff_s: float
    connect_retry_max_backoff_s: float
    websocket_ping_interval_s: float
    websocket_ping_timeout_s: float
    log_actions: bool
    log_actions_interval_s: float
    allow_insecure_local: bool = False

    @classmethod
    def from_env(cls) -> WebsocketRelayConfig:
        cloud_defaults = _load_cloud_relay_defaults()
        cfg = cls(
            websocket_relay_ws_base_url=(
                _env_str_alias(
                    ("VULCAN_WEBSOCKET_RELAY_WS_BASE_URL", "VULCAN_RELAY_WS_BASE_URL"),
                    "",
                )
                or cloud_defaults.get("websocket_relay_ws_base_url", "")
                or "ws://127.0.0.1:5100"
            ),
            websocket_relay_session_id=_env_str_alias(
                ("VULCAN_WEBSOCKET_RELAY_SESSION_ID", "VULCAN_RELAY_SESSION_ID"),
                "",
            ),
            websocket_relay_robot_token=(
                _env_str_alias(
                    ("VULCAN_WEBSOCKET_RELAY_ROBOT_TOKEN", "VULCAN_RELAY_ROBOT_TOKEN"),
                    "",
                )
                or cloud_defaults.get("websocket_relay_robot_token", "")
            ),
            robot_id=cloud_defaults.get("robot_id")
            or os.getenv("VULCAN_ROBOT_ID", "sourccey").strip(),
            zmq_cmd_endpoint=os.getenv(
                "VULCAN_ZMQ_CMD_ENDPOINT", "tcp://127.0.0.1:5555"
            ).strip(),
            zmq_obs_endpoint=os.getenv(
                "VULCAN_ZMQ_OBS_ENDPOINT", "tcp://127.0.0.1:5556"
            ).strip(),
            heartbeat_seconds=max(1, int(os.getenv("VULCAN_HEARTBEAT_SECONDS", "5"))),
            connect_retry_backoff_s=max(
                0.5,
                _env_float_alias(
                    (
                        "VULCAN_WEBSOCKET_RELAY_CONNECT_RETRY_BACKOFF_S",
                        "VULCAN_RELAY_CONNECT_RETRY_BACKOFF_S",
                    ),
                    2.0,
                ),
            ),
            connect_retry_max_backoff_s=max(
                1.0,
                _env_float_alias(
                    (
                        "VULCAN_WEBSOCKET_RELAY_CONNECT_RETRY_MAX_BACKOFF_S",
                        "VULCAN_RELAY_CONNECT_RETRY_MAX_BACKOFF_S",
                    ),
                    30.0,
                ),
            ),
            websocket_ping_interval_s=_env_float_alias(
                (
                    "VULCAN_WEBSOCKET_RELAY_WS_PING_INTERVAL_S",
                    "VULCAN_RELAY_WS_PING_INTERVAL_S",
                ),
                0.0,
            ),
            websocket_ping_timeout_s=_env_float_alias(
                (
                    "VULCAN_WEBSOCKET_RELAY_WS_PING_TIMEOUT_S",
                    "VULCAN_RELAY_WS_PING_TIMEOUT_S",
                ),
                0.0,
            ),
            log_actions=_env_bool_alias(
                ("VULCAN_WEBSOCKET_RELAY_LOG_ACTIONS", "VULCAN_RELAY_LOG_ACTIONS"), True
            ),
            log_actions_interval_s=max(
                1.0,
                _env_float_alias(
                    (
                        "VULCAN_WEBSOCKET_RELAY_LOG_ACTIONS_INTERVAL_S",
                        "VULCAN_RELAY_LOG_ACTIONS_INTERVAL_S",
                    ),
                    30.0,
                ),
            ),
        )
        if not cfg.websocket_relay_session_id:
            cfg.websocket_relay_session_id = cloud_defaults.get(
                "websocket_relay_session_id", ""
            )
        cfg.allow_insecure_local = cloud_defaults.get("allow_insecure_local") == "true"
        cfg.validate()
        return cfg

    def validate(self) -> None:
        origin = urlparse(self.websocket_relay_ws_base_url)
        if (
            origin.username
            or origin.password
            or origin.query
            or origin.fragment
            or origin.path not in ("", "/")
            or not origin.hostname
            or not (
                origin.scheme == "wss"
                or origin.scheme == "ws"
                and (
                    origin.hostname in ("localhost", "127.0.0.1", "::1")
                    or self.allow_insecure_local
                    and private_host(origin.hostname)
                )
            )
        ):
            raise ValueError("Use a WSS origin or WS loopback for development")
        if not self.websocket_relay_session_id:
            raise RuntimeError(
                "VULCAN_WEBSOCKET_RELAY_SESSION_ID (or legacy VULCAN_RELAY_SESSION_ID) is required."
            )
        if not self.websocket_relay_robot_token:
            raise RuntimeError(
                "VULCAN_WEBSOCKET_RELAY_ROBOT_TOKEN (or legacy VULCAN_RELAY_ROBOT_TOKEN) is required."
            )

    def channel_url(self, channel: str) -> str:
        if channel not in ("actions", "observations", "events"):
            raise ValueError("Unknown robot channel")
        return (
            f"{self.websocket_relay_ws_base_url.rstrip('/')}/ws/robot/{channel}"
            f"?session_id={quote(self.websocket_relay_session_id)}&role=robot"
        )

    @property
    def ws_url(self) -> str:
        return self.channel_url("actions")
