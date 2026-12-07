"""Private, bounded recording storage and resumable transfer on the event port."""

import base64
import hashlib
import os
from pathlib import Path
import uuid
import wave

from .runtime import _identifier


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


class AudioArtifacts:
    def __init__(self, root, session_id, *, max_files=128, max_total_bytes=64_000_000):
        if not _identifier(session_id) or type(max_files) is not int or max_files < 1 or type(max_total_bytes) is not int or max_total_bytes < 2_000_000:
            raise ValueError("Invalid recording storage configuration")
        self.root = Path(root).resolve()
        self.root.mkdir(parents=True, exist_ok=True, mode=0o700)
        self.session = self.root / session_id
        if self.session.is_symlink():
            raise ValueError("Recording session directory cannot be a symlink")
        self.session.mkdir(exist_ok=True, mode=0o700)
        self.max_files, self.max_total_bytes = max_files, max_total_bytes

    def check_capacity(self):
        files = list(self.root.glob("*/*.wav"))
        # Reserve the maximum clip size before opening a microphone.
        if len(files) >= self.max_files or sum(p.stat().st_size for p in files) + 2_000_000 > self.max_total_bytes:
            raise ValueError("Recording storage full; retire old recordings explicitly")

    def save(self, source):
        self.check_capacity()
        info = wav_info(source)
        artifact_id = uuid.uuid4().hex
        target = self.session / (artifact_id + ".wav")
        with target.open("xb") as output:
            output.write(Path(source).read_bytes())
            output.flush()
            os.fsync(output.fileno())
        target.chmod(0o600)
        # Persist the directory entry before committing a completed capture.
        directory_fd = os.open(self.session, os.O_RDONLY | os.O_DIRECTORY)
        try:
            os.fsync(directory_fd)
        finally:
            os.close(directory_fd)
        return dict(artifact_id=artifact_id, **info)

    def chunk(self, artifact_id, offset):
        if not _identifier(artifact_id) or type(offset) is not int or offset < 0:
            raise ValueError("Invalid artifact ID or offset")
        path = self.session / (artifact_id + ".wav")
        if path.is_symlink() or not path.is_file():
            raise ValueError("Recording unavailable for this session")
        size = path.stat().st_size
        if size > 2_000_000 or offset > size:
            raise ValueError("Invalid recording size or offset")
        with path.open("rb") as source:
            source.seek(offset)
            data = source.read(4096)
        return dict(artifact_id=artifact_id, offset=offset, next_offset=offset + len(data),
                    size_bytes=size, eof=offset + len(data) == size,
                    encoding="base64", data=base64.b64encode(data).decode("ascii"))
