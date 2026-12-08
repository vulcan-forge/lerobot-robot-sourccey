"""LAN transport lifecycle; no device ownership or control loop."""

import zmq

from ...config_sourccey import SourcceyHostConfig


class SourcceyHost:
    def __init__(self, config: SourcceyHostConfig):
        self.event_channel = None
        self.zmq_context = zmq.Context()
        self.zmq_cmd_socket = self.zmq_context.socket(zmq.PULL)
        self.zmq_observation_socket = self.zmq_context.socket(zmq.PUSH)
        self.connection_time_s = config.connection_time_s
        self.watchdog_timeout_ms = config.watchdog_timeout_ms
        self.max_loop_freq_hz = config.max_loop_freq_hz
        try:
            self.zmq_cmd_socket.setsockopt(zmq.CONFLATE, 1)
            self.zmq_cmd_socket.setsockopt(zmq.LINGER, 0)
            self.zmq_cmd_socket.setsockopt(zmq.MAXMSGSIZE, 64 * 1024)
            self.zmq_cmd_socket.bind(f"tcp://*:{config.port_zmq_cmd}")
            self.zmq_observation_socket.setsockopt(zmq.LINGER, 0)
            self.zmq_observation_socket.setsockopt(zmq.SNDHWM, 1)
            self.zmq_observation_socket.setsockopt(zmq.SNDBUF, 64 * 1024)
            self.zmq_observation_socket.bind(f"tcp://*:{config.port_zmq_observations}")
            if config.events.enabled:
                port = (
                    config.port_zmq_events
                    if config.port_zmq_events is not None
                    else config.port_zmq_text_in
                )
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
