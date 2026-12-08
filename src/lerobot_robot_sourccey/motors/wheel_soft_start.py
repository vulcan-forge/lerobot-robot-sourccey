"""Time-based PWM soft start for Sourccey's four open-loop wheel outputs.

Disabled by default: commands pass through immediately. When enabled, a fresh
start begins at zero and reaches full commanded output in 0.5 seconds
with regular command traffic. This does not measure wheel speed or current.
Stops are immediate; the four target ratios remain proportional.
"""

from __future__ import annotations

import math
import time
from collections.abc import Callable, Mapping

WHEELS = ("front_left", "front_right", "rear_left", "rear_right")


class WheelSoftStart:
    def __init__(
        self,
        *,
        enabled: bool = False,
        duration_s: float = 0.5,
        idle_timeout_s: float = 0.5,
        clock: Callable[[], float] = time.monotonic,
    ):
        if type(enabled) is not bool:
            raise ValueError("Wheel soft-start enabled setting must be boolean")
        self.enabled = enabled
        for name, value in (
            ("duration_s", duration_s),
            ("idle_timeout_s", idle_timeout_s),
        ):
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
                or value <= 0
            ):
                raise ValueError(f"Wheel {name} must be positive and finite")
        self.duration_s = float(duration_s)
        self.idle_timeout_s = float(idle_timeout_s)
        self.clock = clock
        self.reset()

    def reset(self) -> None:
        self._ceiling = 0.0
        self._last_seen: float | None = None
        self._targets = dict.fromkeys(WHEELS, 0.0)
        self._output = dict.fromkeys(WHEELS, 0.0)

    def apply(self, targets: Mapping[str, float]) -> dict[str, float]:
        try:
            if set(targets) != set(WHEELS):
                raise ValueError("Supply exactly the four wheel outputs")
            if any(
                isinstance(value, bool) or not math.isfinite(value) or abs(value) > 1
                for value in targets.values()
            ):
                raise ValueError("Wheel output must be finite and in [-1, 1]")
        except (TypeError, ValueError):
            self.reset()
            raise ValueError("Invalid wheel targets") from None
        if not self.enabled:
            self.reset()
            return {name: float(value) for name, value in targets.items()}
        now = self.clock()
        if self._last_seen is not None and (
            now < self._last_seen or now - self._last_seen >= self.idle_timeout_s
        ):
            self.reset()
        peak = max(abs(value) for value in targets.values())
        if peak <= 1e-8:
            self.reset()
            return dict(self._output)

        # Use requested targets, since a just-started ramp has zero actual output.
        changed = self._last_seen is not None and any(
            self._targets[name] * targets[name] < 0
            or (abs(self._targets[name]) <= 1e-8 and abs(targets[name]) > 1e-8)
            for name in WHEELS
        )
        if self._last_seen is None or changed:
            self._ceiling = 0.0
        else:
            # Never catch up by jumping to high output after a delayed packet.
            dt = min(now - self._last_seen, 0.1)
            self._ceiling = min(peak, self._ceiling + dt / self.duration_s)
        scale = min(1.0, self._ceiling / peak)
        self._output = {name: float(value * scale) for name, value in targets.items()}
        self._targets = dict(targets)
        self._last_seen = now
        return dict(self._output)
