"""Run the audio event service without connecting to any motors or sensors."""

import argparse
import json
import signal
import threading

from .executor import LocalAudioConfig
from .transport import EventChannelConfig


def load_config(path):
    with open(path, encoding="utf-8") as source:
        data = json.load(source)
    if not isinstance(data, dict):
        raise ValueError("Expected an event configuration object")
    port = data.pop("port", 5557)
    if type(port) is not int or not 1 <= port <= 65535 or port in (5555, 5556):
        raise ValueError("Configure a valid event port separate from motors/observations")
    if "local_audio" in data and data["local_audio"] is not None:
        data["local_audio"] = LocalAudioConfig(**data["local_audio"])
    config = EventChannelConfig(**data)
    config.policy()  # Validate before opening the network channel.
    return config, port


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, help="Trusted JSON event/audio configuration")
    args = parser.parse_args()
    config, port = load_config(args.config)
    if not config.enabled:
        print("Audio events disabled in configuration; no channel opened.")
        return
    stopped = threading.Event()
    for signum in (signal.SIGINT, signal.SIGTERM):
        signal.signal(signum, lambda *_: stopped.set())
    channel = config.channel(port)
    channel.start()
    print(f"Audio events ready at {channel.endpoint}; playback and microphone start disabled.")
    try:
        while not stopped.wait(0.2):
            if channel.error is not None:
                raise RuntimeError("Audio event worker stopped") from channel.error
    finally:
        channel.close()


if __name__ == "__main__":
    main()
