"""Bounded observation processing. Workers receive snapshots, never robot devices.

Camera providers must replace published frame arrays rather than mutate them.
The pinned OpenCV provider follows this contract; retaining a frame reference
keeps its buffer alive without copying full images on the hardware thread.
"""

from __future__ import annotations

import json
import logging
import threading
import time
from dataclasses import dataclass
from typing import Any

import cv2
import numpy as np

from ..protobuf.sourccey_protobuf import SourcceyProtobuf

logger = logging.getLogger(__name__)

MAX_AGE_S = 0.5
MAX_PACKET_BYTES = 4 * 1024 * 1024
_MOTOR_FIELDS = (
    "left_arm_joints",
    "right_arm_joints",
    "base_velocity",
    "base_position",
)


class CameraBandwidth:
    """Host-thread feedback for the next JPEG batch. No socket or device I/O.

    Budget the entire offered stream, including telemetry and packets that
    did not fit the PUSH queue. Measuring only successful sends would raise
    quality precisely when a slow reader was falling behind.
    """

    # Below the normal floor only when the LAN queue is under pressure.
    MIN_QUALITY = 12
    NORMAL_FLOOR = 24
    MAX_QUALITY = 80
    WINDOW = 0.5

    def __init__(self):
        self.quality = 44
        self.offered_mbps = 0.0
        self.budget_mbps = 14.0
        self._start = self._last_sent = None
        self._bytes = self._sent = self._missed = self._clear = 0
        self._penalty = 0
        self.congested_windows = 0

    def record(self, now, size, sent, enabled):
        # A smaller budget reserves more headroom while the controller is on.
        ceiling = 11.0 if enabled else 14.0
        self.budget_mbps = max(8.0, ceiling - self._penalty)
        if self._start is None or now - self._start > 2.0:
            self._start = now
            self._bytes = self._sent = self._missed = self._clear = 0
        self._bytes += size
        if sent:
            self._sent += 1
            self._last_sent = now
        elif self._last_sent is not None and now - self._last_sent < 1.0:
            self._missed += 1
        elapsed = now - self._start
        if elapsed < self.WINDOW:
            return
        self.offered_mbps = self._bytes * 8 / elapsed / 1e6
        # PUSH is also unwritable with zero subscribers. Do not continuously
        # degrade the web relay on a robot with no LAN viewer.
        congested = self._missed >= 2 and self._missed * 5 >= self._sent
        if congested:
            self._penalty = min(6, self._penalty + 2)
            self.congested_windows += 1
            self.quality = max(self.MIN_QUALITY, self.quality - 10)
            self._clear = 0
        else:
            # A clear send queue must recover its budget even if the current
            # scene cannot fit the penalized budget at the quality floor.
            self._clear += 1
            floor = self.MIN_QUALITY if self._penalty else self.NORMAL_FLOOR
            if self.offered_mbps > self.budget_mbps * 1.05:
                excess = self.offered_mbps / self.budget_mbps - 1
                drop = min(12, max(2, round(30 * excess)))
                self.quality = max(min(floor, self.quality), self.quality - drop)
            if self._clear >= 6:
                if self.quality < floor or self.offered_mbps < self.budget_mbps * 0.9:
                    self.quality = min(self.MAX_QUALITY, self.quality + 3)
                self._penalty = max(0, self._penalty - 1)
                self._clear = 0
        self._start = now
        self._bytes = self._sent = self._missed = 0


def encode_jpeg(frame, quality):
    success, encoded = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not success:
        raise ValueError("JPEG encoding failed")
    return encoded.tobytes()


@dataclass(frozen=True)
class Snapshot:
    values: dict[str, Any]
    cameras: tuple[str, ...]
    tag: Any
    motor_fields: bool
    sampled_at: float
    host_time_ms: int
    camera_slot: int | None = None


@dataclass(frozen=True)
class Video:
    image: bytes | None
    sampled_at: float
    host_time_ms: int
    error: str = ""


@dataclass(frozen=True)
class Packet:
    tag: Any
    sampled_at: float
    raw: bytes
    status: bytes
    lan_raw: bytes | None = None


def serialize_snapshot(converter, snapshot, video, now):
    # The motor snapshot's time stays unchanged. Camera ages refer to the host's
    # receipt of each raw frame, not the time its JPEG finished encoding.
    values = dict(snapshot.values)
    telemetry = dict(values.get("telemetry", {}))
    telemetry["video"] = {}
    images = []
    video_budget = MAX_PACKET_BYTES - 256 * 1024
    for name in snapshot.cameras:
        frame = video.get(name)
        age = max(0.0, now - frame.sampled_at) if frame else None
        healthy = bool(frame and frame.image is not None and age < MAX_AGE_S)
        error = frame.error if frame else "No encoded frame available"
        if frame and frame.image is not None and age >= MAX_AGE_S:
            error = "Encoded frame is stale"
        if telemetry.get("cameras", {}).get(name, {}).get("healthy") is False:
            healthy = False
            error = "Camera capture unavailable"
        if healthy and len(frame.image) > video_budget:
            healthy = False
            error = "Encoded frame exceeds observation budget"
        telemetry["video"][name] = {
            "healthy": healthy,
            "age_ms": round(age * 1000, 1) if age is not None else None,
            "frame_received_at_host_ms": frame.host_time_ms if frame else None,
            "error": error,
        }
        if healthy:
            images.append((name, frame.image))
            video_budget -= len(frame.image)
    values["telemetry"] = telemetry
    state = converter.observation_to_protobuf(values)
    for name, image in images:
        state.cameras.add(name=name, image_data=image)
    if not snapshot.motor_fields:
        for field in _MOTOR_FIELDS:
            state.ClearField(field)
    raw = state.SerializeToString()
    status = json.dumps(
        {
            "type": "robot.status.v1",
            "host_time_ms": snapshot.host_time_ms,
            "telemetry": telemetry,
        },
        allow_nan=False,
        separators=(",", ":"),
    ).encode()
    if len(raw) > MAX_PACKET_BYTES or len(status) > 131072:
        raise ValueError("Observation exceeds transport limit")
    # The relay always gets a self-contained frame. On the opted-in LAN
    # stream retain every joint and all sensor health, rotating just JPEGs.
    lan_raw = None
    if snapshot.camera_slot is not None and len(images) > 2:
        state.ClearField("cameras")
        state.interleaved_video = True
        for offset in range(2):
            name, image = images[(snapshot.camera_slot + offset) % len(images)]
            state.cameras.add(name=name, image_data=image)
        lan_raw = state.SerializeToString()
    return Packet(snapshot.tag, snapshot.sampled_at, raw, status, lan_raw)


class ObservationPipeline:
    """One in-flight and one replaceable pending job per worker; one result slot.

    JPEG encoding and Protobuf/JSON serialization run independently, so slow
    video does not block fresh motor observations. ZMQ stays on the host thread.
    """

    def __init__(self, *, encode=None, serialize=None, clock=None, wall_clock=None):
        self._encode = encode
        self.bandwidth = CameraBandwidth()
        self._serialize = serialize or serialize_snapshot
        self._clock = clock or time.monotonic
        self._wall_clock = wall_clock or time.time
        self._condition = threading.Condition()
        self._closed = False
        self._video_pending = self._snapshot_pending = self._result = None
        self._video = {}
        self._signatures = {}
        self._camera_slot = 0
        self._dropped_video = self._dropped_snapshots = 0
        self._serialization_error = ""
        self._threads = [
            threading.Thread(
                target=self._video_loop, name="sourccey-jpeg", daemon=True
            ),
            threading.Thread(
                target=self._snapshot_loop, name="sourccey-observations", daemon=True
            ),
        ]
        for thread in self._threads:
            thread.start()

    def submit(self, observation, timestamps, tag, *, motor_fields, joint_feedback=False):
        # Snapshot dictionaries become read-only after submission. Raw frame
        # references are immutable by provider contract; workers never change them.
        all_frames = {k: v for k, v in observation.items() if isinstance(v, np.ndarray)}
        camera_health = observation.get("telemetry", {}).get("cameras", {})
        frames = {
            k: v
            for k, v in all_frames.items()
            if camera_health.get(k, {}).get("healthy") is not False
        }
        values = {k: v for k, v in observation.items() if k not in all_frames}
        now = self._clock()
        host_time_ms = int(
            values.get("telemetry", {}).get("host_time_ms", self._wall_clock() * 1000)
        )
        signatures = {
            name: (timestamps.get(name), id(frame)) for name, frame in frames.items()
        }
        with self._condition:
            if self._closed:
                return
            if self._snapshot_pending is not None:
                self._dropped_snapshots += 1
            self._snapshot_pending = Snapshot(
                values, tuple(all_frames), tag, motor_fields, now, host_time_ms,
                self._camera_slot if joint_feedback and motor_fields else None,
            )
            if joint_feedback and motor_fields:
                self._camera_slot += 2
            if signatures != self._signatures:
                if self._video_pending is not None:
                    self._dropped_video += 1
                self._video_pending = (frames, now, host_time_ms, self.bandwidth.quality)
                self._signatures = signatures
            self._condition.notify_all()

    def take(self):
        with self._condition:
            result, self._result = self._result, None
        if result is not None and self._clock() - result.sampled_at < MAX_AGE_S:
            return result
        return None

    def health(self):
        with self._condition:
            return {
                "jpeg_quality": self.bandwidth.quality,
                "budget_mbps": self.bandwidth.budget_mbps,
                "offered_mbps": round(self.bandwidth.offered_mbps, 2),
                "congested_windows": self.bandwidth.congested_windows,
                "serialization_error": self._serialization_error,
                "video_errors": {
                    name: frame.error
                    for name, frame in self._video.items()
                    if frame.error
                },
                "dropped_video_snapshots": self._dropped_video,
                "dropped_observation_snapshots": self._dropped_snapshots,
            }

    def _video_loop(self):
        while True:
            with self._condition:
                self._condition.wait_for(
                    lambda: self._closed or self._video_pending is not None
                )
                if self._closed:
                    return
                frames, sampled_at, host_time_ms, quality = self._video_pending
                self._video_pending = None
            video = {}
            for name, frame in frames.items():
                with self._condition:
                    if self._closed:
                        return
                try:
                    image = self._encode(frame) if self._encode else encode_jpeg(frame, quality)
                    if not image or len(image) > MAX_PACKET_BYTES:
                        raise ValueError("Invalid encoded camera frame size")
                    video[name] = Video(image, sampled_at, host_time_ms)
                except Exception as exc:  # noqa: BLE001
                    video[name] = Video(None, sampled_at, host_time_ms, str(exc)[:200])
            with self._condition:
                if self._closed:
                    return
                previous = self._video
                self._video = video
            for name, frame in video.items():
                if frame.error and (
                    name not in previous or previous[name].error != frame.error
                ):
                    logger.warning("Camera %s encoding failed: %s", name, frame.error)

    def _snapshot_loop(self):
        converter = SourcceyProtobuf()
        while True:
            with self._condition:
                self._condition.wait_for(
                    lambda: self._closed or self._snapshot_pending is not None
                )
                if self._closed:
                    return
                snapshot, self._snapshot_pending = self._snapshot_pending, None
                video = dict(self._video)
            try:
                result = self._serialize(converter, snapshot, video, self._clock())
                error = ""
            except Exception as exc:  # noqa: BLE001
                result, error = None, str(exc)[:200]
            with self._condition:
                if self._closed:
                    return
                changed_error = error and self._serialization_error != error
                self._serialization_error = error
                # A slow serializer cannot publish stale motor state as fresh.
                if result is not None and self._clock() - result.sampled_at < MAX_AGE_S:
                    self._result = result
            if changed_error:
                logger.warning("Observation serialization failed: %s", error)

    def close(self):
        with self._condition:
            self._closed = True
            self._video_pending = self._snapshot_pending = self._result = None
            self._condition.notify_all()
        # Workers hold snapshots only. A blocked codec must not delay hardware
        # shutdown indefinitely; late results are suppressed by _closed.
        for thread in self._threads:
            thread.join(timeout=0.2)
