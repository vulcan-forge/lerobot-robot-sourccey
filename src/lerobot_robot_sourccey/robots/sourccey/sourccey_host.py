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

import argparse
import logging
import signal
import time

import zmq

from .config_sourccey import SourcceyConfig, SourcceyHostConfig
from .modules.host import silence_camera_warnings_for_host
from .modules.imu import IMUReporter
from .modules.telemetry import TelemetryMonitor
from .modules.relay import poll_relay, start_relay, stop_relay
from .sourccey import Sourccey

from ..protobuf.generated import sourccey_pb2


class SourcceyHost:
    def __init__(self, config: SourcceyHostConfig):
        self.zmq_context = zmq.Context()
        self.zmq_cmd_socket = self.zmq_context.socket(zmq.PULL)
        self.zmq_cmd_socket.setsockopt(zmq.CONFLATE, 1)
        self.zmq_cmd_socket.bind(f"tcp://*:{config.port_zmq_cmd}")

        self.zmq_observation_socket = self.zmq_context.socket(zmq.PUSH)
        # Bound complete camera messages and the TCP backlog. A large automatic
        # send buffer can otherwise retain seconds of old video on a slower LAN.
        self.zmq_observation_socket.setsockopt(zmq.SNDHWM, 1)
        self.zmq_observation_socket.setsockopt(zmq.SNDBUF, 64 * 1024)
        self.zmq_observation_socket.bind(f"tcp://*:{config.port_zmq_observations}")

        self.connection_time_s = config.connection_time_s
        self.watchdog_timeout_ms = config.watchdog_timeout_ms
        self.max_loop_freq_hz = config.max_loop_freq_hz
        self.event_channel = None
        if config.events.enabled:
            port = config.port_zmq_events if config.port_zmq_events is not None else config.port_zmq_text_in
            try:
                self.event_channel = config.events.channel(port)
                self.event_channel.start()
            except Exception:
                self.disconnect()
                raise

    def disconnect(self):
        if self.event_channel is not None:
            self.event_channel.close()
            self.event_channel = None
        self.zmq_observation_socket.close()
        self.zmq_cmd_socket.close()
        self.zmq_context.term()


def build_parser():
    parser = argparse.ArgumentParser(description="Run the Sourccey motor/observation host")
    parser.add_argument("--wheel-soft-start", action=argparse.BooleanOptionalAction, default=True,
                        help="Smooth wheel startup over 0.5 seconds at full requested output (default: enabled). "
                             "Use --no-wheel-soft-start for immediate wheel targets.")
    parser.add_argument(
        "--wheel-soft-start-duration-s", type=float, default=0.5,
        help="Time for a zero-to-full PWM request (default: 0.5 seconds)",
    )
    return parser


def main(argv=None):
    args = build_parser().parse_args(argv)

    def _handle_termination_signal(signum, _frame):
        logging.info(f"Received signal {signum}. Shutting down Sourccey Host.")
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _handle_termination_signal)
    silence_camera_warnings_for_host()

    logging.info("Configuring Sourccey")
    robot_config = SourcceyConfig(
        id="sourccey", wheel_soft_start_enabled=args.wheel_soft_start,
        wheel_soft_start_duration_s=args.wheel_soft_start_duration_s,
    )
    robot = Sourccey(robot_config)

    logging.info("Connecting Sourccey")
    robot.connect()
    # Establish a known-safe base state before accepting the first client command.
    robot.stop_base()

    logging.info("Starting Host")
    host_config = SourcceyHostConfig()
    host = SourcceyHost(host_config)
    telemetry = TelemetryMonitor(lidar_enabled=host_config.lidar_observations_enabled,
                                 imu_enabled=host_config.imu_observations_enabled,
                                 battery_enabled=host_config.battery_observations_enabled,
                                 lidar_device=host_config.lidar_device)
    telemetry.start()
    # The observation monitor owns the IMU when enabled.
    if host_config.imu_observations_enabled:
        host_config.imu_print_enabled = False
    imu_reporter = IMUReporter(host_config)
    imu_reporter.start()
    relay = start_relay(host_config)

    print("Waiting for commands...")

    # The watchdog is armed by the first valid command. Until then the base is
    # already stopped and an idle host should remain quietly ready for a client.
    last_cmd_time: float | None = None
    watchdog_active = False

    try:
        # Business logic
        start = time.perf_counter()
        duration = 0

        observation = None
        last_sent_camera_timestamps: dict[str, float | None] = {}
        last_state_sent = 0.0
        while duration < host.connection_time_s:
            loop_start_time = time.time()
            poll_relay(relay)
            try:
                # Receive protobuf message instead of JSON
                msg_bytes = host.zmq_cmd_socket.recv(zmq.NOBLOCK)

                # Convert protobuf to action dictionary using existing method
                robot_action = sourccey_pb2.SourcceyRobotAction()
                robot_action.ParseFromString(msg_bytes)

                if robot_action.expires_at_unix_ms:
                    remaining_ms = robot_action.expires_at_unix_ms - time.time() * 1000
                    if not 0 < remaining_ms <= 5000:
                        raise ValueError("Expired motor command")
                data = robot.protobuf_converter.protobuf_to_action(robot_action)

                # Send action to robot
                _action_sent = robot.send_action(data)

                # Update the robot
                robot.update()

                last_cmd_time = time.monotonic()
                watchdog_active = False
            except zmq.Again:
                if not watchdog_active:
                    # logging.warning("No command available")
                    pass
            except Exception as e:
                logging.error("Message fetching failed: %s", e)

            now = time.monotonic()
            if (
                last_cmd_time is not None
                and now - last_cmd_time > host.watchdog_timeout_ms / 1000
                and not watchdog_active
            ):
                logging.warning(
                    "Command not received for more than %d milliseconds. Stopping the base and lift.",
                    host.watchdog_timeout_ms,
                )
                robot.stop_motion()
                watchdog_active = True

            observation = robot.get_observation()
            if observation:
                observation["telemetry"] = telemetry.snapshot()
                observation["telemetry"]["cameras"] = dict(robot._camera_health)
                observation["telemetry"]["capabilities"] = robot.control_capabilities()
                observation["telemetry"]["host_time_ms"] = int(time.time() * 1000)

            # Send the observation to the remote agent
            try:
                if observation is not None and observation != {}:
                    current_camera_timestamps = {
                        cam_key: getattr(robot.cameras[cam_key], "latest_timestamp", None)
                        for cam_key in robot.cameras.keys()
                    }
                    has_new_camera_frame = (
                        len(current_camera_timestamps) == 0
                        or any(
                            timestamp is not None
                            and timestamp != last_sent_camera_timestamps.get(cam_key)
                            for cam_key, timestamp in current_camera_timestamps.items()
                        )
                    )
                    if not has_new_camera_frame and time.monotonic() - last_state_sent < .1:
                        logging.debug("Skipping observation send: no new camera frame timestamps.")
                        elapsed = time.time() - loop_start_time
                        time.sleep(max(1 / host.max_loop_freq_hz - elapsed, 0))
                        duration = time.perf_counter() - start
                        continue

                    # Convert observation to protobuf using existing method
                    robot_state = robot.protobuf_converter.observation_to_protobuf(observation)

                    # Send protobuf message instead of JSON
                    host.zmq_observation_socket.send(robot_state.SerializeToString(), flags=zmq.NOBLOCK)
                    last_sent_camera_timestamps = current_camera_timestamps
                    last_state_sent = time.monotonic()
            except zmq.Again:
                logging.info("Dropping observation, no client connected")
            except Exception as e:
                logging.error(f"Failed to send observation: {e}")

            # Ensure a short sleep to avoid overloading the CPU.
            elapsed = time.time() - loop_start_time

            time.sleep(max(1 / host.max_loop_freq_hz - elapsed, 0))
            duration = time.perf_counter() - start
        print("Cycle time reached.")

    except KeyboardInterrupt:
        print("Keyboard interrupt received. Exiting...")
    finally:
        print("Shutting down Sourccey Host.")
        stop_relay(relay)
        imu_reporter.stop()
        telemetry.stop()
        robot.disconnect()
        host.disconnect()

    logging.info("Finished Sourccey cleanly")


if __name__ == "__main__":
    main()
