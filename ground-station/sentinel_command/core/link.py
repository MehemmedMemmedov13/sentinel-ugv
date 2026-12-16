"""Link: UDP control out (the 30 Hz heartbeat) and telemetry in.

Two threads share one UDP socket bound to the telemetry port:
 * TX: every 1/30 s asks ``CommandBus.build_packet()`` and sends it to the
   vehicle. ``None`` (UI frozen) means nothing is sent, so the vehicle's 400 ms
   failsafe stops the motors.
 * RX: receives telemetry, validates it, writes it to the ``StateStore``;
   bad packets (length / magic / CRC) are dropped and counted.

The real ESP32-S3 drops in by changing only ``vehicle_ip``.
"""

from __future__ import annotations

import socket
import sys
import threading
import time

from sentinel_command import settings
from sentinel_command.core import protocol as p
from sentinel_command.core.commands import CommandBus
from sentinel_command.core.events import EventLog
from sentinel_command.core.state import StateStore


def _no_connreset(sock: socket.socket) -> None:
    """Windows: ignore ICMP 'port unreachable' so recvfrom() keeps working."""
    if sys.platform == "win32" and hasattr(socket, "SIO_UDP_CONNRESET"):
        sock.ioctl(socket.SIO_UDP_CONNRESET, False)  # type: ignore[attr-defined]


class Link:
    def __init__(self, store: StateStore, commands: CommandBus, events: EventLog, *,
                 vehicle_ip: str = settings.VEHICLE_IP,
                 control_port: int = settings.CONTROL_PORT,
                 telemetry_port: int = settings.TELEMETRY_PORT,
                 rate_hz: float = settings.CONTROL_HZ) -> None:
        self.store = store
        self.commands = commands
        self.events = events
        self.vehicle_ip = vehicle_ip
        self.control_port = control_port
        self.telemetry_port = telemetry_port
        self.period = 1.0 / rate_hz
        self.sock: socket.socket | None = None
        self._send_lock = threading.Lock()
        self._stop = threading.Event()
        self._threads: list[threading.Thread] = []

    @property
    def running(self) -> bool:
        return self.sock is not None

    def start(self) -> None:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        _no_connreset(sock)
        sock.bind(("0.0.0.0", self.telemetry_port))
        sock.settimeout(0.1)
        self.telemetry_port = sock.getsockname()[1]
        self.sock = sock
        self._stop.clear()
        self.commands.attach_sender(self.send)
        self._threads = [
            threading.Thread(target=self._tx_loop, name="link-tx", daemon=True),
            threading.Thread(target=self._rx_loop, name="link-rx", daemon=True),
        ]
        for t in self._threads:
            t.start()
        self.events.info("link", f"started: control -> {self.vehicle_ip}:{self.control_port}, "
                                 f"telemetry <- :{self.telemetry_port}")

    def stop(self) -> None:
        """Rule 6: stop the heartbeat, send three explicit stop packets, close."""
        if self.sock is None:
            return
        self._stop.set()
        for t in self._threads:
            if t.name == "link-tx":
                t.join(timeout=1)
        for _ in range(settings.EXIT_STOP_PACKETS):
            self.send(self.commands.stop_packet())
        self.commands.attach_sender(None)
        with self._send_lock:
            sock, self.sock = self.sock, None
            sock.close()
        for t in self._threads:
            t.join(timeout=1)
        self.events.info("link", "stopped (stop packets sent)")

    def send(self, pkt: p.ControlPacket) -> None:
        data = p.pack_control(pkt)
        with self._send_lock:
            if self.sock is None:
                return
            try:
                self.sock.sendto(data, (self.vehicle_ip, self.control_port))
            except OSError:
                return
        self.store.count_tx()

    def _tx_loop(self) -> None:
        next_t = time.monotonic()
        while not self._stop.is_set():
            pkt = self.commands.build_packet()
            if pkt is not None:
                self.send(pkt)
            next_t += self.period
            delay = next_t - time.monotonic()
            if delay < -self.period:          # fell behind (e.g. laptop asleep): resync
                next_t = time.monotonic()
                delay = 0
            self._stop.wait(max(0.0, delay))

    def _rx_loop(self) -> None:
        while not self._stop.is_set():
            sock = self.sock
            if sock is None:
                return
            try:
                data, _addr = sock.recvfrom(512)
            except socket.timeout:
                continue
            except OSError:
                if self._stop.is_set():
                    return
                continue
            try:
                pkt = p.unpack_telemetry(data)
            except p.PacketError:
                self.store.count_bad()
                continue
            self.store.update_telemetry(pkt)
