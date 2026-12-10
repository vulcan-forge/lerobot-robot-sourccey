"""Controller-side builders. The caller keeps the full event for safe retries."""

from .transport import EventClient


class AudioClient(EventClient):
    def __init__(self, endpoint, *, session_id, robot_id, profile_id):
        super().__init__(endpoint)
        self.identity = dict(session_id=session_id, robot_id=robot_id, profile_id=profile_id)

    def event(self, request_id, operation, *, ttl_ms=2000, **fields):
        """Build without sending; retain this exact object on timeout or Again."""
        version = 2 if operation in {"speak_text", "play_audio", "stop_playback"} else 3
        if operation in {"set_audio_direction", "set_speaker_volume", "start_listening", "stop_listening", "get_listening_chunk"}:
            version = 4
        return dict(schema_version=version, kind="audio_event", request_id=request_id,
                    **self.identity, ttl_ms=ttl_ms, command=dict(operation=operation, **fields))

    def speak_text(self, request_id, text, *, device_id="speaker", max_duration_ms=10000):
        return self.event(request_id, "speak_text", device_id=device_id, text=text,
                          max_duration_ms=max_duration_ms)

    def record_microphone(self, request_id, duration_ms, *, device_id="microphone", max_duration_ms=None):
        return self.event(request_id, "record_microphone", device_id=device_id, duration_ms=duration_ms,
                          max_duration_ms=max_duration_ms if max_duration_ms is not None else duration_ms + 2000)

    def set_enabled(self, request_id, *, playback, microphone):
        return self.event(request_id, "set_audio_enabled", playback=playback, microphone=microphone)

    def audio_status(self, request_id):
        return self.event(request_id, "audio_status")

    def get_audio(self, request_id, artifact_id, offset=0):
        return self.event(request_id, "get_audio", artifact_id=artifact_id, offset=offset)

    def set_direction(self, request_id, direction, enabled):
        return self.event(request_id, "set_audio_direction", direction=direction, enabled=enabled)

    def set_volume(self, request_id, volume_percent, *, device_id="speaker"):
        return self.event(request_id, "set_speaker_volume", device_id=device_id, volume_percent=volume_percent)

    def start_listening(self, request_id, *, device_id="microphone"):
        return self.event(request_id, "start_listening", device_id=device_id)

    def stop_listening(self, request_id, stream_id):
        return self.event(request_id, "stop_listening", stream_id=stream_id)

    def listening_chunk(self, request_id, stream_id, after_sequence=-1):
        return self.event(request_id, "get_listening_chunk", stream_id=stream_id, after_sequence=after_sequence)
