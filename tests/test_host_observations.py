"""Observation CPU stalls must not become hardware-thread stalls."""

import json
import threading
import time

import cv2
import numpy as np
import pytest

from lerobot_robot_sourccey.robots.protobuf.generated import sourccey_pb2
from lerobot_robot_sourccey.robots.sourccey.host_observations import (
    CameraBandwidth,
    ObservationPipeline,
    serialize_snapshot,
)


def test_offered_bitrate_accounts_for_queued_drops_and_control_reserve():
    idle, active = CameraBandwidth(), CameraBandwidth()
    for policy, enabled in [(idle, False), (active, True)]:
        for n in range(16):
            policy.record(n / 30, 50_000, True, enabled)
        assert policy.offered_mbps == pytest.approx(12.8)
    assert active.budget_mbps < idle.budget_mbps
    assert active.quality < idle.quality
    before = idle.quality
    for n in range(16, 31):
        idle.record(n / 30, 50_000, n % 2 == 0, False)
    assert idle.offered_mbps == pytest.approx(12)
    assert idle.quality < before and idle.congested_windows == 1


def test_bandwidth_reacts_quickly_but_recovers_gradually_without_a_lan_viewer():
    policy = CameraBandwidth()
    initial = policy.quality
    # A busy PUSH queue is different from having only a web viewer.
    for n in range(16):
        policy.record(n / 30, 10_000, n == 0, False)
    reduced = policy.quality
    assert reduced < initial
    for n in range(16, 181):
        policy.record(n / 30, 10_000, False, False)
    assert policy.congested_windows <= 2
    assert policy.MIN_QUALITY < policy.quality < initial
    for n in range(181, 4000):
        policy.record(n / 30, 10_000, True, False)
    assert policy.quality == policy.MAX_QUALITY
    for n in range(4000, 4300):
        policy.record(n / 30, 250_000, True, True)
    assert policy.quality == policy.NORMAL_FLOOR


def test_clear_link_recovers_even_when_all_five_jpegs_exceed_penalized_budget():
    policy = CameraBandwidth()
    # Reproduce the sustained 48 KB batches seen in the LAN test.
    for n in range(91):
        policy.record(n / 30, 48_000, n % 2 == 0, False)
    assert policy.quality == policy.MIN_QUALITY
    assert policy.budget_mbps == 8
    for n in range(91, 1000):
        policy.record(n / 30, 48_000, True, False)
    assert policy.budget_mbps == 14
    assert policy.quality > policy.NORMAL_FLOOR


def test_five_live_jpegs_retain_shape_and_motor_feedback_at_minimum_quality():
    rng = np.random.default_rng(123)
    cameras = {
        name: rng.integers(0, 256, (240, 320, 3), dtype=np.uint8)
        for name in ("front_left", "front_right", "front_bottom", "wrist_left", "wrist_right")
    }
    pipeline = ObservationPipeline()
    try:
        for n in range(91):
            pipeline.bandwidth.record(n / 30, 220_000, n % 2 == 0, True)
        assert pipeline.health()["jpeg_quality"] == CameraBandwidth.MIN_QUALITY

        def submit():
            pipeline.submit({**observation(value=0.75), **cameras}, {}, 1, motor_fields=True)

        submit()
        packet = wait_packet(
            pipeline, 1, predicate=lambda p: len(state(p).cameras) == 5, submit=submit
        )
        decoded = state(packet)
        assert decoded.base_velocity.x_vel == pytest.approx(0.75)
        assert {c.name for c in decoded.cameras} == cameras.keys()
        for c in decoded.cameras:
            original = cameras[c.name]
            assert cv2.imdecode(np.frombuffer(c.image_data, np.uint8), 1).shape == original.shape
            assert len(c.image_data) < len(cv2.imencode(".jpg", original)[1]) / 2
    finally:
        pipeline.close()


def observation(frame=None, value=1, host_time=1000):
    result = {
        "x.vel": value,
        "left_shoulder_pan.pos": value,
        "telemetry": {"host_time_ms": host_time, "control": {"actions_enabled": True}},
    }
    if frame is not None:
        result["front"] = frame
    return result


def wait_packet(pipeline, tag, *, predicate=lambda _: True, submit=None):
    deadline = time.monotonic() + 2
    pause = threading.Event()
    while time.monotonic() < deadline:
        packet = pipeline.take()
        if packet is not None and packet.tag == tag and predicate(packet):
            return packet
        if submit is not None:
            submit()
        pause.wait(0.002)
    raise AssertionError(f"No matching observation packet: {tag}")


def state(packet):
    return sourccey_pb2.SourcceyRobotState.FromString(packet.raw)


def test_joint_priority_rotates_all_five_images_and_preserves_complete_relay():
    cameras = {str(i): np.zeros((240, 320, 3), dtype=np.uint8) for i in range(5)}
    pipeline = ObservationPipeline()
    try:
        def submit(tag=0):
            pipeline.submit({**observation(value=tag), **cameras}, {}, tag,
                            motor_fields=True, joint_feedback=0 < tag < 4)

        submit()
        first = wait_packet(pipeline, 0, predicate=lambda p: len(state(p).cameras) == 5, submit=submit)
        assert first.lan_raw is None
        seen = set()
        for i in (1, 2, 3):
            submit(i)
            packet = wait_packet(pipeline, i)
            full = state(packet)
            lan = sourccey_pb2.SourcceyRobotState.FromString(packet.lan_raw)
            assert len(full.cameras) == 5 and not full.interleaved_video
            assert len(lan.cameras) == 2 and lan.interleaved_video
            assert len(packet.lan_raw) < len(packet.raw) * .55
            assert lan.telemetry_json == full.telemetry_json
            assert lan.left_arm_joints.shoulder_pan == i
            seen.update(c.name for c in lan.cameras)
        assert seen == cameras.keys()
        submit(4)
        assert wait_packet(pipeline, 4).lan_raw is None
    finally:
        pipeline.close()


def test_blocked_jpeg_does_not_block_fresh_motor_status_and_runs_off_owner_thread():
    entered, release = threading.Event(), threading.Event()
    owner = threading.get_ident()
    encoded_on, serialized_on = [], []

    def encode(_):
        encoded_on.append(threading.get_ident())
        entered.set()
        assert release.wait(3)
        return b"jpeg"

    def serialize(*args):
        serialized_on.append(threading.get_ident())
        return serialize_snapshot(*args)

    pipeline = ObservationPipeline(encode=encode, serialize=serialize)
    try:
        frame = np.zeros((2, 2, 3), dtype=np.uint8)
        pipeline.submit(observation(frame), {}, "first", motor_fields=True)
        assert entered.wait(2)
        pipeline.submit(observation(frame, 2, 2000), {}, "fresh", motor_fields=True)
        packet = wait_packet(pipeline, "fresh")
        assert state(packet).base_velocity.x_vel == pytest.approx(2)
        assert not state(packet).cameras
        status = json.loads(packet.status)
        assert status["host_time_ms"] == 2000
        assert status["telemetry"]["control"]["actions_enabled"]
        assert not status["telemetry"]["video"]["front"]["healthy"]
        assert status["telemetry"]["video"]["front"]["age_ms"] is None
        assert owner not in encoded_on + serialized_on
        assert set(encoded_on).isdisjoint(serialized_on)
    finally:
        release.set()
        pipeline.close()


def test_slow_encoder_coalesces_video_and_does_not_mutate_frames():
    entered, release, third = threading.Event(), threading.Event(), threading.Event()
    encoded = []

    def encode(frame):
        value = int(frame[0, 0, 0])
        encoded.append(value)
        if value == 1:
            entered.set()
            assert release.wait(3)
        if value == 3:
            third.set()
        return f"jpeg-{value}".encode()

    pipeline = ObservationPipeline(encode=encode)
    frames = [np.full((2, 2, 3), n, dtype=np.uint8) for n in (1, 2, 3)]
    try:
        pipeline.submit(observation(frames[0]), {}, 1, motor_fields=True)
        assert entered.wait(2)
        for index in (1, 2):
            pipeline.submit(
                observation(frames[index]), {}, index + 1, motor_fields=True
            )
        assert pipeline.health()["dropped_video_snapshots"] == 1
        release.set()
        assert third.wait(2)
        submit = lambda: pipeline.submit(
            observation(frames[2]), {}, 4, motor_fields=True
        )
        submit()
        packet = wait_packet(
            pipeline,
            4,
            predicate=lambda p: (
                bool(state(p).cameras) and state(p).cameras[0].image_data == b"jpeg-3"
            ),
            submit=submit,
        )
        assert state(packet).cameras[0].image_data == b"jpeg-3"
        assert encoded == [1, 3]
        for value, frame in enumerate(frames, 1):
            assert np.all(frame == value)
    finally:
        release.set()
        pipeline.close()


def test_real_jpeg_round_trip_and_video_age_and_disabled_motor_fields():
    now = [100.0]
    pipeline = ObservationPipeline(clock=lambda: now[0])
    frame = np.full((4, 4, 3), 100, dtype=np.uint8)
    try:
        submit = lambda: pipeline.submit(
            observation(frame), {}, "image", motor_fields=True
        )
        submit()
        packet = wait_packet(
            pipeline, "image", predicate=lambda p: bool(state(p).cameras), submit=submit
        )
        decoded = cv2.imdecode(
            np.frombuffer(state(packet).cameras[0].image_data, np.uint8),
            cv2.IMREAD_COLOR,
        )
        assert decoded.shape == frame.shape
        np.testing.assert_allclose(decoded, frame, atol=2)
        now[0] += 0.6
        pipeline.submit(observation(frame, 4, 1600), {}, "off", motor_fields=False)
        packet = wait_packet(pipeline, "off")
        assert not state(
            packet
        ).cameras  # expired video is omitted, not refreshed by serialization
        assert not state(packet).HasField("left_arm_joints")
        assert not state(packet).HasField("base_velocity")
        assert not state(packet).HasField("base_position")
        video = json.loads(packet.status)["telemetry"]["video"]["front"]
        assert not video["healthy"]
        assert video["age_ms"] == 600
        assert video["frame_received_at_host_ms"] == 1000
    finally:
        pipeline.close()


def test_blocked_serializer_keeps_only_latest_pending_snapshot():
    entered, release = threading.Event(), threading.Event()
    seen = []

    def serialize(converter, snapshot, video, now):
        seen.append(snapshot.tag)
        if snapshot.tag == 0:
            entered.set()
            assert release.wait(3)
        return serialize_snapshot(converter, snapshot, video, now)

    pipeline = ObservationPipeline(serialize=serialize)
    try:
        pipeline.submit(observation(), {}, 0, motor_fields=True)
        assert entered.wait(2)
        for tag in range(1, 101):
            pipeline.submit(observation(value=tag), {}, tag, motor_fields=True)
        assert pipeline.health()["dropped_observation_snapshots"] == 99
        release.set()
        packet = wait_packet(pipeline, 100)
        assert seen == [0, 100]
        assert state(packet).base_velocity.x_vel == 100
    finally:
        release.set()
        pipeline.close()


def test_codec_failure_is_reported_and_new_frames_recover():
    def encode(frame):
        if frame[0, 0, 0] == 0:
            raise RuntimeError("camera codec failed")
        return b"jpeg"

    pipeline = ObservationPipeline(encode=encode)
    failed = np.zeros((2, 2, 3), dtype=np.uint8)
    good = failed + 1
    try:

        def submit_failed():
            pipeline.submit(observation(failed), {}, 0, motor_fields=True)

        submit_failed()
        packet = wait_packet(
            pipeline,
            0,
            predicate=lambda p: (
                json.loads(p.status)["telemetry"]["video"]["front"]["error"]
                == "camera codec failed"
            ),
            submit=submit_failed,
        )
        assert not state(packet).cameras

        def submit_good():
            pipeline.submit(observation(good), {}, 1, motor_fields=True)

        submit_good()
        packet = wait_packet(
            pipeline, 1, predicate=lambda p: bool(state(p).cameras), submit=submit_good
        )
        assert json.loads(packet.status)["telemetry"]["video"]["front"]["healthy"]
    finally:
        pipeline.close()


def test_shutdown_does_not_wait_for_a_blocked_codec_or_emit_late_results():
    entered, release = threading.Event(), threading.Event()

    def encode(_):
        entered.set()
        assert release.wait(3)
        return b"jpeg"

    pipeline = ObservationPipeline(encode=encode)
    try:
        pipeline.submit(
            observation(np.zeros((2, 2, 3), dtype=np.uint8)), {}, 0, motor_fields=True
        )
        assert entered.wait(2)
        start = time.monotonic()
        pipeline.close()
        assert time.monotonic() - start < 1
        release.set()
        pipeline.close()
        assert pipeline.take() is None
        pipeline.submit(observation(), {}, 1, motor_fields=True)
        assert pipeline.take() is None
    finally:
        release.set()
        pipeline.close()


def test_stale_serialization_is_discarded_and_errors_recover():
    now = [100.0]
    done = threading.Event()

    def serialize(converter, snapshot, video, started):
        if snapshot.tag == "old":
            now[0] += 1
        if snapshot.tag == "fail":
            done.set()
            raise RuntimeError("serialization failed")
        packet = serialize_snapshot(converter, snapshot, video, started)
        done.set()
        return packet

    pipeline = ObservationPipeline(serialize=serialize, clock=lambda: now[0])
    try:
        pipeline.submit(observation(), {}, "old", motor_fields=True)
        assert done.wait(2)
        done.clear()
        pipeline.submit(observation(), {}, "fail", motor_fields=True)
        assert done.wait(2)
        assert pipeline.take() is None
        pipeline.submit(observation(), {}, "fresh", motor_fields=True)
        assert wait_packet(pipeline, "fresh")
        assert not pipeline.health()["serialization_error"]
    finally:
        pipeline.close()


def test_video_budget_preserves_motor_observations_and_reports_omitted_images():
    image = b"j" * (2 * 1024 * 1024)
    pipeline = ObservationPipeline(encode=lambda _: image)
    frames = {
        name: np.zeros((2, 2, 3), dtype=np.uint8) for name in ("front", "rear", "wrist")
    }
    values = {**observation(), **frames}
    try:
        submit = lambda: pipeline.submit(values, {}, "budget", motor_fields=True)
        submit()
        packet = wait_packet(
            pipeline,
            "budget",
            predicate=lambda p: bool(state(p).cameras),
            submit=submit,
        )
        assert state(packet).base_velocity.x_vel == 1
        assert len(state(packet).cameras) == 1
        assert len(packet.raw) < 4 * 1024 * 1024
        video = json.loads(packet.status)["telemetry"]["video"]
        assert sum(v["healthy"] for v in video.values()) == 1
        assert video["rear"]["error"] == "Encoded frame exceeds observation budget"
    finally:
        pipeline.close()


def test_failed_capture_does_not_publish_placeholder_arrays_as_live_video():
    encoded = []
    pipeline = ObservationPipeline(
        encode=lambda frame: encoded.append(frame) or b"jpeg"
    )
    values = observation(np.zeros((2, 2, 3), dtype=np.uint8))
    values["telemetry"]["cameras"] = {"front": {"healthy": False}}
    try:
        pipeline.submit(values, {}, "unavailable", motor_fields=True)
        packet = wait_packet(pipeline, "unavailable")
        assert not state(packet).cameras
        assert not encoded
        video = json.loads(packet.status)["telemetry"]["video"]["front"]
        assert not video["healthy"]
        assert video["error"] == "Camera capture unavailable"
    finally:
        pipeline.close()
