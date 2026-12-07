"""Bounded sensor snapshots, sampled independently of the motor loop.

Only the host owns hardware. Port 5557 reads the atomic battery cache, never I2C.
Missing/stale sensors are explicit; old samples are not reported as healthy.
"""
from dataclasses import asdict
import json
import math
import os
from pathlib import Path
import tempfile
import threading
import time

DEFAULT_CACHE = "~/.cache/sourccey/battery.json"


class TelemetryMonitor:
    def __init__(self, *, lidar_enabled=True, imu_enabled=True, battery_enabled=True,
                 lidar_device="/dev/lidarFront", cache_path=DEFAULT_CACHE,
                 imu_factory=None, battery_reader=None, lidar_factory=None):
        self.enabled = dict(lidar=lidar_enabled, imu=imu_enabled, battery=battery_enabled)
        self.lidar_device = lidar_device
        self.cache_path = Path(cache_path).expanduser()
        self.imu_factory, self.battery_reader, self.lidar_factory = imu_factory, battery_reader, lidar_factory
        self._stop = threading.Event()
        self._lock = threading.Lock()
        self._samples = {}
        self._threads = []
        self._lidar = None

    def start(self):
        if self.enabled["lidar"]:
            if self.lidar_factory is None:
                from lerobot_robot_sourccey.sensors.lidar.monitor import LidarMonitor
                self.lidar_factory = LidarMonitor
            self._lidar = self.lidar_factory(self.lidar_device)
            self._lidar.start()
        for name, interval, read in (("imu", .1, self._read_imu), ("battery", 5., self._read_battery)):
            if self.enabled[name]:
                thread = threading.Thread(target=self._run, args=(name, interval, read), daemon=True, name=f"telemetry-{name}")
                self._threads.append(thread)
                thread.start()

    def _run(self, name, interval, read):
        while not self._stop.is_set():
            try:
                data = read()
                # Enforce finite, bounded JSON before exposing any driver output.
                json.dumps(data, allow_nan=False)
                sample = {"healthy": True, "sampled_at": time.time(), **data}
            except Exception as exc:
                sample = {"healthy": False, "sampled_at": time.time(), "error": str(exc)[:300]}
            with self._lock:
                self._samples[name] = sample
            if name == "battery":
                try:
                    self.cache_path.parent.mkdir(parents=True, exist_ok=True, mode=0o700)
                    with tempfile.NamedTemporaryFile(mode="w", encoding="utf-8", dir=self.cache_path.parent, delete=False) as output:
                        temp = output.name
                        json.dump(sample, output, allow_nan=False)
                    os.replace(temp, self.cache_path)
                except OSError:
                    pass  # Observations remain available when the cache is unwritable.
            self._stop.wait(interval if sample["healthy"] else max(interval, 5.))

    def _read_imu(self):
        if not hasattr(self, "_imu"):
            if self.imu_factory is None:
                from lerobot_robot_sourccey.sensors.imu import AdafruitLSM6DSOXLIS3MDLIMU, IMUConfig
                self.imu_factory = lambda: AdafruitLSM6DSOXLIS3MDLIMU(IMUConfig())
            self._imu = self.imu_factory()
        if not self._imu.is_connected:
            self._imu.connect()
        sample = asdict(self._imu.read())
        if not sample.pop("valid"):
            raise RuntimeError(sample.get("error") or "Invalid IMU sample")
        return sample

    def _read_battery(self):
        if self.battery_reader is None:
            from lerobot_robot_sourccey.battery.battery import get_battery_data
            self.battery_reader = get_battery_data
        data = asdict(self.battery_reader())
        if data.get("error"):
            raise RuntimeError(data["error"])
        voltage = data.get("voltage")
        if voltage is None or not math.isfinite(voltage) or voltage <= 0:
            raise ValueError("Invalid battery voltage")
        return data

    def snapshot(self):
        now = time.time()
        result = {"schema_version": 1}
        with self._lock:
            for name in ("imu", "battery"):
                data = dict(self._samples.get(name, {}))
                age = max(0., now - data["sampled_at"]) if data else None
                result[name] = {**data, "enabled": self.enabled[name], "age_s": age,
                                "healthy": bool(data.get("healthy") and age is not None and age < (2 if name == "imu" else 15))}
        if self._lidar:
            health = self._lidar.snapshot()
            scan = self._lidar.scan_payload().get("scan")
            if scan:
                scan["points"] = scan["points"][:720]
            result["lidar"] = {"enabled": True, "healthy": health["healthy"], "age_s": health["data_age_s"],
                               "error": health["error"], "scan": scan}
        else:
            result["lidar"] = {"enabled": self.enabled["lidar"], "healthy": False, "scan": None}
        return result

    def stop(self):
        self._stop.set()
        if self._lidar:
            self._lidar.stop()
        for thread in self._threads:
            thread.join(timeout=2)
        # Only disconnect after the reader exits; never close under a blocked I2C read.
        if hasattr(self, "_imu") and not any(t.is_alive() and t.name == "telemetry-imu" for t in self._threads):
            self._imu.disconnect()
