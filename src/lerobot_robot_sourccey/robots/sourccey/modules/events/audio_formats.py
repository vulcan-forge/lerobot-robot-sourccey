"""Bounded WAV inspection, usable by the isolated worker without LeRobot imports."""

import hashlib
from pathlib import Path
import wave


def wav_info(path, max_bytes=2_000_000):
    path = Path(path)
    size = path.stat().st_size
    if not 44 <= size <= max_bytes:
        raise ValueError("WAV size exceeds configured bounds")
    with wave.open(str(path), "rb") as audio:
        rate, channels, frames = audio.getframerate(), audio.getnchannels(), audio.getnframes()
        if audio.getsampwidth() != 2 or audio.getcomptype() != "NONE" or not 8000 <= rate <= 96000 or channels not in (1, 2) or frames < 1:
            raise ValueError("Expected PCM16 WAV")
        if len(audio.readframes(frames)) != frames * channels * 2:
            raise ValueError("Truncated WAV")
    return dict(encoding="wav_pcm_s16le", sample_rate_hz=rate, channels=channels,
                frames=frames, size_bytes=size, sha256=hashlib.sha256(path.read_bytes()).hexdigest())
