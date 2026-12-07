"""Read-only battery requests on the existing 5557 DEALER/ROUTER channel.

No I2C or motor access. A bounded host-written cache is the only data source.
Read-only duplicate results are retained for two minutes; no durable side effect
is possible, and audio's durable execution ledger remains independent.
"""
import json
import os
import stat
from pathlib import Path
import time
from .runtime import _identifier


class TelemetryRequests:
    def __init__(self, policy, cache_path, *, clock=time.monotonic, wall_clock=time.time):
        self.policy = policy
        self.cache = Path(cache_path).expanduser() if cache_path else None
        self.clock, self.wall_clock = clock, wall_clock
        self.results = {}

    def submit(self, event):
        request_id = event.get("request_id", "") if isinstance(event, dict) else ""
        result = {"schema_version": 1, "kind": "telemetry_result", "request_id": request_id if _identifier(request_id) else "",
                  "session_id": self.policy.session_id, "robot_id": self.policy.robot_id,
                  "profile_id": self.policy.profile_id, "status": "rejected"}
        required = {"schema_version", "kind", "request_id", "session_id", "robot_id", "profile_id", "ttl_ms", "command"}
        if (not isinstance(event, dict) or set(event) != required or type(event["schema_version"]) is not int
                or event["schema_version"] != 1 or event["kind"] != "telemetry_request"
                or not _identifier(request_id) or type(event["ttl_ms"]) is not int or not 1 <= event["ttl_ms"] <= 60000
                or event["command"] != {"operation": "battery_status"}
                or any(event[k] != getattr(self.policy, k) for k in ("session_id", "robot_id", "profile_id"))):
            return {**result, "detail": "Invalid telemetry request or inactive identity"}
        now = self.clock()
        self.results = {key: value for key, value in self.results.items() if now - value[0] < 120}
        canonical = json.dumps(event, sort_keys=True, separators=(",", ":"))
        old = self.results.get(request_id)
        if old:
            return old[2] if old[1] == canonical else {**result, "detail": "Request ID reused with different payload"}
        if len(self.results) >= 128:
            return {**result, "detail": "Telemetry request cache is full; retry later"}
        try:
            if self.cache is None:
                raise ValueError("Battery telemetry disabled")
            descriptor = os.open(self.cache, os.O_RDONLY | os.O_NONBLOCK | os.O_NOFOLLOW)
            with os.fdopen(descriptor, "rb") as source:
                if not stat.S_ISREG(os.fstat(source.fileno()).st_mode):
                    raise ValueError("Invalid battery cache")
                raw = source.read(16385)
            if len(raw) > 16384:
                raise ValueError("Invalid battery cache")
            battery = json.loads(raw, parse_constant=lambda _: (_ for _ in ()).throw(ValueError("Nonfinite sample")))
            sampled_at = battery.get("sampled_at") if isinstance(battery, dict) else None
            age = self.wall_clock() - sampled_at if type(sampled_at) in (int, float) else None
            if age is None or not 0 <= age < 15 or battery.get("healthy") is not True:
                raise ValueError("Battery sample unavailable or stale; check the robot host")
            result.update(status="completed", detail="Cached battery sample", battery={**battery, "age_s": age})
        except (OSError, ValueError, TypeError) as exc:
            result.update(status="unavailable", detail=str(exc)[:200] if not isinstance(exc, OSError) else "No battery sample; check the robot host")
        self.results[request_id] = (now, canonical, result)
        return result
