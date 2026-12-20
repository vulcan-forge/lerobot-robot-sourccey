"""Private subprocess entry point; never invoked by importing the package."""

import fcntl
import math
import struct
import wave
import json
import os
from pathlib import Path
import selectors
import signal
import subprocess
import sys
import tempfile
import time

if __package__:
    from .audio_formats import wav_info
else:
    from audio_formats import wav_info


def microphone_level(raw):
    # Remove DC bias, then report the loudest 100 ms window in dBFS.
    samples = [n for (n,) in struct.iter_unpack("<h", raw)]
    peak = 0.0
    for start in range(0, len(samples), 1600):
        window = samples[start:start + 1600]
        mean = sum(window) / len(window)
        peak = max(peak, math.sqrt(sum((n - mean)**2 for n in window) / len(window)))
    return max(-100, round(20 * math.log10(max(peak, 0.001) / 32768)))


def chime(path):
    with wave.open(str(path), "wb") as output:
        output.setparams((1, 2, 16000, 0, "NONE", ""))
        for hz in (523, 659):
            output.writeframes(b"".join(
                struct.pack("<h", round(4000 * math.sin(2 * math.pi * hz * i / 16000)
                                         * math.sin(math.pi * i / 4800)**2))
                for i in range(4800)
            ))


def execute(folder, *, popen=subprocess.Popen, clock=time.monotonic, parent=None):
    folder = Path(folder)
    task = json.loads((folder / "task.json").read_text(encoding="utf-8"))
    command = task["command"]
    deadline = clock() + command.get("max_duration_ms", 60000) / 1000
    output = folder / "audio.wav"
    with open(task["lock_path"], "a+b") as lock, selectors.DefaultSelector() as selector:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        if parent is not None:
            selector.register(parent, selectors.EVENT_READ)

        if command["operation"] == "start_listening":
            process = popen([task["arecord"], "-q", "--fatal-errors", "-D", task["device"], "-t", "raw",
                             "-f", "S16_LE", "-r", "16000", "-c", "1"],
                            stdin=subprocess.DEVNULL, stdout=sys.stdout.buffer,
                            stderr=subprocess.DEVNULL)
            try:
                while process.poll() is None:
                    if parent is not None and selector.select(0.02):
                        raise RuntimeError("Audio controller disconnected")
                    if parent is None:
                        time.sleep(0.02)
                raise RuntimeError("Capture device stopped")
            finally:
                if process.poll() is None:
                    process.kill()
                process.wait(timeout=1)

        def run(args, stdout=subprocess.DEVNULL, stdin=subprocess.DEVNULL):
            if clock() >= deadline or (parent is not None and selector.select(0)):
                raise RuntimeError("Audio controller disconnected or deadline elapsed")
            process = popen(args, stdin=stdin, stdout=stdout, stderr=subprocess.DEVNULL)
            try:
                while True:
                    if clock() >= deadline:
                        raise TimeoutError("Audio processing deadline exceeded")
                    if output.exists() and output.stat().st_size > 2_000_000:
                        raise ValueError("Audio output exceeds file limit")
                    if parent is not None and selector.select(0):
                        raise RuntimeError("Audio controller disconnected")
                    code = process.poll()
                    if code is not None:
                        if code != 0:
                            raise RuntimeError("Audio utility failed")
                        return
                    time.sleep(0.01)
            finally:
                if process.poll() is None:
                    process.kill()
                process.wait(timeout=1)

        operation = command["operation"]
        result = {"completed": True}
        if operation == "record_microphone" and (command.get("level_only") or command.get("replay_device_id")):
            # Anonymous RAM file. No saved WAV, stream or retrievable audio artifact.
            frames = command["duration_ms"] * 16
            with tempfile.TemporaryFile(dir="/dev/shm") as pcm:
                run([task["arecord"], "-q", "-D", task["device"], "-t", "raw", "-f", "S16_LE",
                     "-r", "16000", "-c", "1", "-s", str(frames)], stdout=pcm)
                pcm.seek(0)
                raw = pcm.read(frames * 2 + 1)
                if len(raw) != frames * 2:
                    raise ValueError("Incomplete microphone test")
                result["level_dbfs"] = microphone_level(raw)
                if command.get("replay_device_id"):
                    pcm.seek(0)
                    run([task["aplay"], "-q", "-D", task["speaker"], "-t", "raw", "-f", "S16_LE",
                         "-r", "16000", "-c", "1"], stdin=pcm)
        elif operation == "record_microphone":
            frames = command["duration_ms"] * 16
            run([task["arecord"], "-q", "-D", task["device"], "-t", "wav", "-f", "S16_LE",
                 "-r", "16000", "-c", "1", "-s", str(frames), str(output)])
            info = wav_info(output)
            if (info["sample_rate_hz"], info["channels"], info["frames"]) != (16000, 1, frames):
                raise ValueError("Recording is incomplete or has an unexpected format")
        else:
            if operation == "test_speaker":
                chime(output)
                source = output
            elif operation == "speak_text":
                text_file = folder / "speech.txt"
                text_file.write_text(command["text"], encoding="utf-8")
                run([task["espeak"], "-b", "1", "-v", task["voice"], "-s", str(task.get("words_per_minute", 115)), "-f", str(text_file), "-w", str(output)])
                source = output
            elif operation == "play_audio":
                source = Path(task["source"])
            else:
                raise ValueError("Unsupported audio operation")
            info = wav_info(source)
            # Do not begin a clip that cannot finish within the remaining budget.
            if info["frames"] / info["sample_rate_hz"] > deadline - clock():
                raise TimeoutError("Full clip cannot fit in remaining processing budget")
            run([task["aplay"], "-q", "-D", task["device"], str(source)])
        (folder / "result.json").write_text(json.dumps(result), encoding="utf-8")


def main():
    try:
        execute(sys.argv[1], parent=sys.stdin.buffer)
    except Exception:
        # A departed parent cannot perform its normal group cancellation. Kill
        # every utility descendant as well, but only in our isolated session.
        if os.getpgrp() == os.getpid():
            os.killpg(os.getpgrp(), signal.SIGKILL)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
