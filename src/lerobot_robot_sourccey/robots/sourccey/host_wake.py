"""Interruptible host waits. No device access or cross-thread ZMQ socket use."""

from __future__ import annotations

import math
import socket
import threading
import time

import zmq


class Cadence:
    """Run periodic work once when due; input wakes never reset its schedule."""

    def __init__(self, hz):
        if not math.isfinite(hz) or hz <= 0:
            raise ValueError("Host frequency must be positive and finite")
        self.interval = 1 / hz
        self.next = time.monotonic()

    def due(self, now):
        if now + 1e-9 < self.next:
            return False
        self.next = now + self.interval
        return True


class HostWake:
    """Poll native input, LAN input, or one coalesced cloud notification.

    Only notify() is called from relay threads. ZMQ sockets and the poller stay
    on the hardware thread. The socket pair never carries commands or secrets.
    """

    def __init__(self, *, lan=None, channel=None):
        self._reader, self._writer = socket.socketpair()
        self._reader.setblocking(False)
        self._writer.setblocking(False)
        self._lock = threading.Lock()
        self._pending = self._closed = False
        self._poller = zmq.Poller()
        self._poller.register(self._reader, zmq.POLLIN)
        if lan is not None:
            self._poller.register(lan, zmq.POLLIN)
        if channel is not None:
            self._poller.register(channel, zmq.POLLIN)

    def notify(self):
        with self._lock:
            if self._closed or self._pending:
                return
            try:
                self._writer.send(b"1")
            except BlockingIOError:
                pass  # Already readable; no additional wake token is necessary.
            self._pending = True

    def wait(self, deadline):
        timeout_ms = math.ceil(max(0, deadline - time.monotonic()) * 1000)
        self._poller.poll(timeout_ms)
        with self._lock:
            while True:
                try:
                    if not self._reader.recv(4096):
                        break
                except BlockingIOError:
                    break
            self._pending = False

    def close(self):
        with self._lock:
            if not self._closed:
                self._closed = True
                self._reader.close()
                self._writer.close()
