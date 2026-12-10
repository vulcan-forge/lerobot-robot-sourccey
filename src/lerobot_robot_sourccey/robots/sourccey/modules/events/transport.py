"""Bounded ROUTER/DEALER JSON transport, separate from motor/observation sockets."""

from dataclasses import dataclass
import ipaddress
import json
import logging
import threading

import zmq

from .runtime import AudioEventReceiver, AudioPolicy
from .executor import LocalAudioConfig, LocalAudioExecutor
from .telemetry import TelemetryRequests
from .devices import AudioDevices
from .listening import ListeningCapture


@dataclass
class EventChannelConfig:
    enabled: bool = False
    bind_host: str = "127.0.0.1"
    session_id: str = ""
    robot_id: str = ""
    profile_id: str = ""
    speakers: tuple[str, ...] = ()
    text_to_speech_speakers: tuple[str, ...] = ()
    artifact_ids: tuple[str, ...] = ()
    max_duration_ms: int = 60000
    queue_size: int = 4
    ledger_path: str = ":memory:"
    microphones: tuple[str, ...] = ()
    max_recording_ms: int = 10000
    local_audio: LocalAudioConfig | None = None
    allowed_peer_addresses: tuple[str, ...] = ()
    battery_cache_path: str = "~/.cache/sourccey/battery.json"

    def __post_init__(self):
        if type(self.enabled) is not bool:
            raise ValueError("Event enable setting must be a boolean")
        if not isinstance(self.bind_host, str) or not self.bind_host:
            raise ValueError("Configure an event bind host")
        if type(self.queue_size) is not int or not 1 <= self.queue_size <= 64:
            raise ValueError("Audio queue size must be between 1 and 64")
        if not isinstance(self.ledger_path, str) or not self.ledger_path:
            raise ValueError("Configure an audio ledger path")
        _peer_addresses(self.allowed_peer_addresses)

    def policy(self):
        audio = self.local_audio or LocalAudioConfig()
        return AudioPolicy(self.session_id, self.robot_id, self.profile_id,
                           frozenset(self.speakers or audio.speaker_devices), frozenset(self.text_to_speech_speakers),
                           frozenset(self.artifact_ids or audio.playback_files), self.max_duration_ms,
                           frozenset(self.microphones or audio.microphone_devices), self.max_recording_ms)

    def channel(self, port=5557):
        return EventChannel(f"tcp://{self.bind_host}:{port}", self.policy(),
                            ledger_path=self.ledger_path, queue_size=self.queue_size,
                            local_audio=self.local_audio, allowed_peer_addresses=self.allowed_peer_addresses,
                            battery_cache_path=self.battery_cache_path)


def _peer_addresses(addresses):
    if not isinstance(addresses, (tuple, list)) or len(addresses) > 16:
        raise ValueError("Configure at most 16 exact peer IPv4 addresses")
    for address in addresses:
        if not isinstance(address, str):
            raise ValueError("Configure exact peer IPv4 addresses")
        parsed = ipaddress.IPv4Address(address)
        if str(parsed) != address:
            raise ValueError("Configure exact peer IPv4 addresses")
    return tuple(addresses)


def _socket(context, kind):
    socket = context.socket(kind)
    socket.setsockopt(zmq.LINGER, 0)
    socket.setsockopt(zmq.SNDHWM, 32)
    socket.setsockopt(zmq.RCVHWM, 32)
    socket.setsockopt(zmq.MAXMSGSIZE, 16384)
    return socket


def _object(pairs):
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError("Duplicate JSON key")
        result[key] = value
    return result


class EventChannel:
    """Own socket, ledger, and scheduler on one thread; no motor-loop callbacks.

    Default binding is loopback. Exact peer IP filtering can restrict a trusted
    LAN deployment; it does not supply encryption or client authentication.
    """

    def __init__(self, endpoint, policy, *, executor=None, ledger_path=":memory:", queue_size=4, local_audio=None,
                 allowed_peer_addresses=(), battery_cache_path="~/.cache/sourccey/battery.json"):
        if (executor is not None or local_audio is not None) and ledger_path == ":memory:":
            raise ValueError("An event channel with an executor requires a persistent ledger")
        if executor is not None and local_audio is not None:
            raise ValueError("Configure one executor")
        self.telemetry = TelemetryRequests(policy, battery_cache_path)
        self.endpoint = endpoint
        self.local_audio = local_audio
        self.allowed_peer_addresses = _peer_addresses(allowed_peer_addresses)
        self.options = dict(policy=policy, executor=executor, ledger_path=ledger_path, queue_size=queue_size)
        self._stop = threading.Event()
        self._ready = threading.Event()
        self.error = None
        self.audio_state = {}
        self.thread = threading.Thread(target=self._run, name="sourccey-events", daemon=True)

    def start(self):
        self.thread.start()
        if not self._ready.wait(5):
            self._stop.set()
            raise RuntimeError("Event channel startup timed out")
        if self.error:
            raise RuntimeError("Event channel startup failed") from self.error

    def _run(self):
        context = zmq.Context()
        socket = _socket(context, zmq.ROUTER)
        receiver = None
        last_emitted = None

        def send(route, result):
            if route is not None:
                try:
                    socket.send_multipart([route, json.dumps(result).encode()], flags=zmq.NOBLOCK)
                except zmq.Again:
                    pass  # Result remains in ledger. Retry the same full event to recover it.

        def emit(result):
            nonlocal last_emitted
            last_emitted = result
            send(receiver.route(result), result)

        try:
            for address in self.allowed_peer_addresses:
                socket.setsockopt(zmq.TCP_ACCEPT_FILTER, address.encode("ascii"))
            options = dict(self.options)
            if self.local_audio is not None:
                policy = options["policy"]
                if (not policy.speakers <= self.local_audio.speaker_devices.keys()
                        or not policy.microphones <= self.local_audio.microphone_devices.keys()
                        or not policy.artifact_ids <= self.local_audio.playback_files.keys()):
                    raise ValueError("Audio policy references unconfigured device/artifact mappings")
                executor = LocalAudioExecutor(self.local_audio, options["policy"].session_id)
                devices = AudioDevices(self.local_audio)
                executor.devices = devices
                options.update(listening=ListeningCapture(self.local_audio), devices=devices,
                               executor=executor, artifacts=executor.artifacts,
                               playback_allowed=self.local_audio.playback_allowed,
                               microphone_allowed=self.local_audio.microphone_allowed,
                               playback_enabled=False, microphone_enabled=False)
                if not executor.cancel():
                    raise RuntimeError("Audio devices are owned by another worker")
            receiver = AudioEventReceiver(**options, emit=emit)
            socket.bind(self.endpoint)
            self.endpoint = socket.getsockopt(zmq.LAST_ENDPOINT).decode()
            self._ready.set()
            while not self._stop.is_set():
                if socket.poll(5, zmq.POLLIN):
                    frames = socket.recv_multipart()
                    route = frames[0]
                    try:
                        if len(frames) != 2 or len(frames[1]) > 16384:
                            raise ValueError("Expected one bounded JSON frame from a DEALER")
                        event = json.loads(frames[1].decode("utf-8"), object_pairs_hook=_object,
                                           parse_constant=lambda _: (_ for _ in ()).throw(ValueError("Invalid JSON number")))
                        if isinstance(event, dict) and event.get("kind") == "telemetry_request":
                            result = self.telemetry.submit(event)
                        else:
                            result = receiver.submit(event, route)
                    except (ValueError, UnicodeError, RecursionError, TypeError):
                        result = receiver._result("", "", "rejected", "Invalid event JSON or framing")
                    if result is not last_emitted:
                        send(route, result)
                receiver.tick()
                self.audio_state = receiver.state()
        except Exception as exc:
            self.error = exc
            logging.exception("Event channel stopped")
        finally:
            self._ready.set()
            try:
                if receiver:
                    receiver.close()
            finally:
                socket.close(0)
                context.term()

    def close(self):
        self._stop.set()
        self.thread.join(timeout=5)
        if self.thread.is_alive():
            raise RuntimeError("Event worker did not stop; executor must be nonblocking")


class EventClient:
    """Use on one caller thread, independently of SourcceyClient motor traffic.

    send() never retries automatically. recv() yields queued and later results;
    a timeout is not evidence of failure. Reconnect and resend the same event.
    """

    def __init__(self, endpoint):
        self.context = zmq.Context()
        self.socket = _socket(self.context, zmq.DEALER)
        self.socket.setsockopt(zmq.IMMEDIATE, 1)
        self.socket.connect(endpoint)

    def send(self, event):
        payload = json.dumps(event, allow_nan=False).encode()
        if len(payload) > 16384:
            raise ValueError("Event exceeds 16384 bytes")
        self.socket.send(payload, flags=zmq.NOBLOCK)

    def recv(self, timeout_ms=0):
        if self.socket.poll(timeout_ms, zmq.POLLIN):
            return self.socket.recv_json()
        return None

    def close(self):
        self.socket.close(0)
        self.context.term()
