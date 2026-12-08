# Copyright 2025 The HuggingFace Inc. team. All rights reserved.
# Copyright 2025 Vulcan Robotics, Inc. All rights reserved.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Host command entry point. Local and workstation modes use one runtime."""

import argparse
import logging
import signal
import socket
from pathlib import Path

from ..protobuf.generated import sourccey_pb2

# Keep these imports compatible for existing integrations.
from .config_sourccey import SourcceyConfig, SourcceyHostConfig
from .host_control import SessionEnded
from .host_runtime import run_session, status_writer
from .modules.host import silence_camera_warnings_for_host
from .modules.host.transport import SourcceyHost
from .modules.telemetry import TelemetryMonitor
from .sourccey import Sourccey

logger = logging.getLogger(__name__)

__all__ = [
    "Sourccey",
    "SourcceyConfig",
    "SourcceyHost",
    "SourcceyHostConfig",
    "TelemetryMonitor",
    "build_parser",
    "main",
    "sourccey_pb2",
]


def build_parser():
    parser = argparse.ArgumentParser(
        description="Run one explicit Sourccey hardware session"
    )
    parser.add_argument("--mode", choices=("local", "remote"), default="remote")
    parser.add_argument(
        "--control-fd",
        type=int,
        help="Inherited Unix datagram channel for local control",
    )
    parser.add_argument(
        "--lock-fd", type=int, help="Inherited supervisor hardware lock"
    )
    parser.add_argument(
        "--lock-path", type=Path, default=Path("/run/sourccey-motion.lock")
    )
    parser.add_argument(
        "--status-path", type=Path, help="Optional atomic local status snapshot"
    )
    parser.add_argument(
        "--wheel-soft-start",
        action=argparse.BooleanOptionalAction,
        default=False,
        help="Enable the optional startup ramp (default: disabled; desktop X/Y slew remains)",
    )
    parser.add_argument("--wheel-soft-start-duration-s", type=float, default=0.5)
    return parser


def main(argv=None):
    parser = build_parser()
    args = parser.parse_args(argv)
    if args.mode == "local" and args.control_fd is None:
        parser.error("--mode local requires --control-fd")

    def terminate(*_args):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, terminate)
    silence_camera_warnings_for_host()
    robot_config = SourcceyConfig(
        id="sourccey",
        wheel_soft_start_enabled=args.wheel_soft_start,
        wheel_soft_start_duration_s=args.wheel_soft_start_duration_s,
        **({"cameras": {}} if args.mode == "local" else {}),
    )
    channel = socket.socket(fileno=args.control_fd) if args.mode == "local" else None
    try:
        run_session(
            args.mode,
            channel=channel,
            robot_config=robot_config,
            publish=status_writer(args.status_path)
            if args.status_path
            else lambda *_: None,
            lock_path=args.lock_path,
            lock_fd=args.lock_fd,
        )
    except KeyboardInterrupt:
        logger.info("Sourccey host stopped")
    except SessionEnded as exc:
        logger.error("%s", exc)
        raise SystemExit(1) from exc
    finally:
        if channel is not None:
            channel.close()


if __name__ == "__main__":
    main()
