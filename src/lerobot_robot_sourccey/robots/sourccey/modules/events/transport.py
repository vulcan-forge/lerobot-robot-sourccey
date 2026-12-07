"""Bounded ROUTER/DEALER JSON transport, separate from motor/observation sockets."""

from dataclasses import dataclass
import json
import logging
import threading

import zmq

from .runtime import AudioEventReceiver, AudioPolicy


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

    def policy(self):
        return AudioPolicy(self.session_id, self.robot_id, self.profile_id,
                           frozenset(self.speakers), frozenset(self.text_to_speech_speakers),
                           frozenset(self.artifact_ids), self.max_duration_ms)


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

    No authentication is supplied here. Default binding is loopback; remote use
    requires a trusted authenticated tunnel and server-owned session policy.
    """

    def __init__(self, endpoint, policy, *, executor=None, ledger_path=":memory:", queue_size=4):
        if executor is not None and ledger_path == ":memory:":
            raise ValueError("An event channel with an executor requires a persistent ledger")
        self.endpoint = endpoint
        self.options = dict(policy=policy, executor=executor, ledger_path=ledger_path, queue_size=queue_size)
        self._stop = threading.Event()
        self._ready = threading.Event()
        self.error = None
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
            receiver = AudioEventReceiver(**self.options, emit=emit)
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
                        result = receiver.submit(event, route)
                    except (ValueError, UnicodeError, RecursionError, TypeError):
                        result = receiver._result("", "", "rejected", "Invalid event JSON or framing")
                    if result is not last_emitted:
                        send(route, result)
                receiver.tick()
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
