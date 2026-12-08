"""Time-based soft start for Sourccey's four open-loop wheel outputs.

This limits PWM commands, not measured wheel speed or current. All four wheel
ratios are scaled together to preserve the requested mecanum direction. Stops
are immediate and only fresh commands can increase output.
"""
from __future__ import annotations

import math
import time
from collections.abc import Callable, Mapping

WHEELS = ("front_left", "front_right", "rear_left", "rear_right")


class WheelSoftStart:
    def __init__(self, *, enabled: bool = True, start: float = 0.2, step: float = 0.2,
                 interval_s: float = 1.0, idle_timeout_s: float = 0.5,
                 clock: Callable[[], float] = time.monotonic):
        if type(enabled) is not bool:
            raise ValueError("Wheel soft-start enabled setting must be boolean")
        self.enabled = enabled
        for name, value in (("start", start), ("step", step)):
            if isinstance(value, bool) or not math.isfinite(value) or not 0 < value <= 1:
                raise ValueError(f"Wheel {name} must be in (0, 1]")
        for name, value in (("interval_s", interval_s), ("idle_timeout_s", idle_timeout_s)):
            if isinstance(value, bool) or not math.isfinite(value) or value <= 0:
                raise ValueError(f"Wheel {name} must be positive and finite")
        self.start, self.step = float(start), float(step)
        self.interval_s, self.idle_timeout_s = float(interval_s), float(idle_timeout_s)
        self.clock = clock
        self.reset()

    def reset(self) -> None:
        self._ceiling = 0.0
        self._last_step: float | None = None
        self._last_seen: float | None = None
        self._output = dict.fromkeys(WHEELS, 0.0)

    def apply(self, targets: Mapping[str, float]) -> dict[str, float]:
        try:
            if set(targets) != set(WHEELS):
                raise ValueError("Supply exactly the four wheel outputs")
            if any(isinstance(value, bool) or not math.isfinite(value) or abs(value) > 1
                   for value in targets.values()):
                raise ValueError("Wheel output must be finite and in [-1, 1]")
        except (TypeError, ValueError):
            self.reset()
            raise ValueError("Invalid wheel targets") from None
        if not self.enabled:
            self.reset()
            return {name: float(value) for name, value in targets.items()}
        now = self.clock()
        if self._last_seen is not None and (now < self._last_seen or now - self._last_seen >= self.idle_timeout_s):
            self.reset()  # Do not bank acceleration during missing command traffic.
        peak = max(abs(value) for value in targets.values())
        if peak <= 1e-8:
            self.reset()
            return dict(self._output)

        # A reversing or newly starting wheel must not inherit a full-output cap.
        changed = self._last_seen is not None and any(
            self._output[name] * targets[name] < 0
            or (abs(self._output[name]) <= 1e-8 and abs(targets[name]) > 1e-8)
            for name in WHEELS
        )
        if self._last_seen is None or changed:
            self._ceiling = self.start
            self._last_step = now
        elif peak <= self._ceiling:
            # Lower output immediately; unused headroom/time is never accumulated.
            self._ceiling = max(self.start, peak)
            self._last_step = now
        elif now - self._last_step >= self.interval_s:
            # At most one step per call, even after an unexpected scheduler delay.
            self._ceiling = min(1.0, self._ceiling + self.step)
            self._last_step = now
        scale = min(1.0, self._ceiling / peak)
        self._output = {name: float(value * scale) for name, value in targets.items()}
        self._last_seen = now
        return dict(self._output)
