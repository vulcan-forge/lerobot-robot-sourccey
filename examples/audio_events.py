"""Explicit controller commands. Run only after configuring a real audio service.

Each invocation uses one outstanding request at a time. Microphone capture is
bounded, never automatic; no motor connection or speech recognition is used.
"""

import argparse
import base64
import hashlib
from pathlib import Path
import time
import uuid

import zmq

from lerobot_robot_sourccey.robots.sourccey.modules.events import AudioClient


def exchange(client, event, timeout_s=20):
    """Retry the exact event to recover its latest result after a lost message."""
    deadline = time.monotonic() + timeout_s
    next_send = 0
    while time.monotonic() < deadline:
        now = time.monotonic()
        if now >= next_send:
            try:
                client.send(event)
            except zmq.Again:
                pass
            next_send = now + 0.5
        result = client.recv(50)
        if result and result["request_id"] == event["request_id"] and result["status"] not in {"queued", "playing", "recording"}:
            if result["status"] != "completed":
                raise RuntimeError(f"{result['status']}: {result['detail']}")
            return result
    raise TimeoutError(f"Outcome uncertain; retry the original event: {event!r}")


def download(client, metadata, destination, prefix):
    data = bytearray()
    offset = 0
    while True:
        response = exchange(client, client.get_audio(f"{prefix}-{offset}", metadata["artifact_id"], offset))
        chunk = response["chunk"]
        raw = base64.b64decode(chunk["data"], validate=True)
        if chunk["offset"] != offset or chunk["next_offset"] != offset + len(raw) or chunk["size_bytes"] != metadata["size_bytes"]:
            raise ValueError("Invalid recording chunk")
        data.extend(raw)
        offset += len(raw)
        if offset > metadata["size_bytes"] or (not raw and not chunk["eof"]):
            raise ValueError("Invalid recording transfer size")
        if chunk["eof"]:
            break
    if len(data) != metadata["size_bytes"] or hashlib.sha256(data).hexdigest() != metadata["sha256"]:
        raise ValueError("Recording integrity check failed")
    with Path(destination).open("xb") as output:
        output.write(data)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--endpoint", default="tcp://127.0.0.1:5557")
    parser.add_argument("--session", required=True)
    parser.add_argument("--robot", default="sourccey")
    parser.add_argument("--profile", default="sourccey-audio-v3")
    commands = parser.add_subparsers(dest="operation", required=True)
    commands.add_parser("status")
    enable = commands.add_parser("enable")
    enable.add_argument("--playback", action="store_true")
    enable.add_argument("--microphone", action="store_true")
    commands.add_parser("disable")
    speak = commands.add_parser("speak")
    speak.add_argument("text")
    record = commands.add_parser("record")
    record.add_argument("--duration-ms", type=int, default=3000)
    record.add_argument("--output", required=True)
    commands.add_parser("stop-playback")
    commands.add_parser("stop-recording")
    args = parser.parse_args()
    client = AudioClient(args.endpoint, session_id=args.session, robot_id=args.robot, profile_id=args.profile)
    request = uuid.uuid4().hex
    try:
        if args.operation == "status":
            event = client.audio_status(request)
        elif args.operation in {"enable", "disable"}:
            event = client.set_enabled(request, playback=getattr(args, "playback", False), microphone=getattr(args, "microphone", False))
        elif args.operation == "speak":
            event = client.speak_text(request, args.text)
        elif args.operation == "record":
            event = client.record_microphone(request, args.duration_ms)
        else:
            event = client.event(request, args.operation.replace("-", "_"), device_id="speaker" if args.operation == "stop-playback" else "microphone")
        result = exchange(client, event)
        print(result)
        if args.operation == "record":
            download(client, result["audio"], args.output, request)
            print(f"Saved recording to {args.output}")
    finally:
        client.close()


if __name__ == "__main__":
    main()
