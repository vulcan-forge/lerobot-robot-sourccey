"""One persistent ALSA stream, with bounded PCM storage and explicit cursors."""

import base64
from collections import deque
import json
import os
from pathlib import Path
import signal
import select
import subprocess
import sys
import struct
import math
import tempfile
import threading
import time
import uuid


class ListeningCapture:
    chunk_bytes = 3200  # 100 ms, 16 kHz mono signed PCM16 little-endian.
    capacity = 64

    def __init__(self, config, *, popen=subprocess.Popen):
        self.config = config
        self.popen = popen
        self.guard = threading.Lock()
        self.process = None
        self.reader = None
        self.folder = None
        self.stream_id = None
        self.device_id = None
        self.chunks = deque(maxlen=self.capacity)
        self.sequence = 0
        self.dropped = 0
        self.delivered_sequence = -1
        self.partial_frames_discarded = 0
        self.buffer_evictions = 0
        self.error = None
        self.capturing = False
        self.stopping = False
        self.started_ns = 0
        self.rms_dbfs = None
        self.silent_chunks = 0

    def start(self, device_id, device):
        if self.process is not None:
            raise ValueError(
                "Stop the current listening stream before starting another"
            )
        self.folder = tempfile.TemporaryDirectory(
            prefix="listen-", dir=self.config.recording_root
        )
        root = Path(self.folder.name)
        task = dict(
            command={"operation": "start_listening"},
            device=device,
            arecord=self.config.arecord_binary,
            lock_path=str(Path(self.config.recording_root) / ".audio.lock"),
        )
        (root / "task.json").write_text(json.dumps(task))
        self.stream_id = uuid.uuid4().hex
        self.device_id = device_id
        self.chunks.clear()
        self.sequence = self.dropped = self.partial_frames_discarded = (
            self.buffer_evictions
        ) = 0
        self.delivered_sequence = -1
        self.error = None
        self.rms_dbfs = None
        self.silent_chunks = 0
        self.stopping = False
        self.started_ns = time.monotonic_ns()
        self.process = self.popen(
            [sys.executable, str(Path(__file__).with_name("worker.py")), str(root)],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
            start_new_session=True,
        )
        self.capturing = False
        self.reader = threading.Thread(
            target=self._read, name="sourccey-pcm", daemon=True
        )
        self.reader.start()
        return self.status()

    def _read(self):
        pending = bytearray()
        process = self.process
        last_data = time.monotonic()
        try:
            while True:
                if not select.select([process.stdout], [], [], 0.2)[0]:
                    if self.stopping:
                        break
                    if time.monotonic() - last_data >= 5:
                        raise RuntimeError(
                            "No PCM received for five seconds; capture stopped"
                        )
                    continue
                data = os.read(process.stdout.fileno(), self.chunk_bytes - len(pending))
                if not data:
                    if not self.stopping:
                        raise RuntimeError("Capture device stopped or was removed")
                    break
                last_data = time.monotonic()
                pending.extend(data)
                if len(pending) == self.chunk_bytes:
                    samples = struct.unpack("<1600h", pending)
                    rms = math.sqrt(sum(sample * sample for sample in samples) / 1600)
                    with self.guard:
                        self.capturing = True
                        self.rms_dbfs = round(20 * math.log10(max(rms, 1) / 32768), 1)
                        self.silent_chunks = (
                            self.silent_chunks + 1 if self.rms_dbfs < -50 else 0
                        )
                        if len(self.chunks) == self.capacity:
                            self.buffer_evictions += 1
                            if self.chunks[0][0] > self.delivered_sequence:
                                self.dropped += 1
                        self.chunks.append((self.sequence, bytes(pending)))
                        self.sequence += 1
                    pending.clear()
        except Exception as exc:
            try:
                os.killpg(process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            with self.guard:
                self.error = str(exc)
        finally:
            with self.guard:
                self.capturing = False
                self.partial_frames_discarded = len(pending) // 2

    def status(self):
        with self.guard:
            return dict(
                stream_id=self.stream_id,
                device_id=self.device_id,
                capturing=self.capturing,
                error=self.error,
                rms_dbfs=self.rms_dbfs,
                silent_ms=self.silent_chunks * 100,
                starting=self.process is not None
                and self.sequence == 0
                and self.error is None,
                next_sequence=self.sequence,
                dropped_chunks=self.dropped,
                buffer_evictions=self.buffer_evictions,
                partial_frames_discarded=self.partial_frames_discarded,
                buffered_chunks=len(self.chunks),
                chunk_bytes=self.chunk_bytes,
                encoding="base64",
                sample_format="s16le",
                sample_rate_hz=16000,
                channels=1,
                frames_per_chunk=1600,
                started_at_monotonic_ns=self.started_ns,
                echo_policy="half_duplex_reject_playback",
                timestamp_origin="host_capture_start_estimate",
            )

    def chunk(self, stream_id, after_sequence):
        with self.guard:
            if stream_id != self.stream_id:
                raise ValueError("Listening stream changed or is unavailable")
            if after_sequence >= self.sequence:
                raise ValueError("Cursor is ahead of captured audio")
            item = next(
                (item for item in self.chunks if item[0] > after_sequence), None
            )
            if item is None:
                return dict(
                    stream_id=stream_id,
                    pending=self.process is not None
                    and not self.stopping
                    and self.error is None,
                    eof=self.stopping or self.error is not None,
                    error=self.error,
                    dropped_chunks=self.dropped,
                )
            sequence, pcm = item
            self.delivered_sequence = max(self.delivered_sequence, sequence)
            return dict(
                stream_id=stream_id,
                sequence=sequence,
                sample_start=sequence * 1600,
                sample_timestamp_monotonic_ns=self.started_ns + sequence * 100_000_000,
                frames=1600,
                data=base64.b64encode(pcm).decode("ascii"),
                gap_chunks=sequence - after_sequence - 1,
                dropped_chunks=self.dropped,
                encoding="base64",
                sample_format="s16le",
                sample_rate_hz=16000,
                channels=1,
            )

    def stop(self, *, discard=False):
        with self.guard:
            self.stopping = True
            self.capturing = False
        if self.process is not None:
            try:
                os.killpg(self.process.pid, signal.SIGKILL)
            except ProcessLookupError:
                pass
            try:
                self.process.wait(timeout=0.2)
            except subprocess.TimeoutExpired:
                return False
            if self.process.stdin:
                self.process.stdin.close()
            if self.reader:
                self.reader.join(timeout=0.2)
                if self.reader.is_alive():
                    return False
            self.process.stdout.close()
            self.process = None
        if self.folder:
            self.folder.cleanup()
            self.folder = None
        if discard:
            with self.guard:
                self.chunks.clear()
        return True
