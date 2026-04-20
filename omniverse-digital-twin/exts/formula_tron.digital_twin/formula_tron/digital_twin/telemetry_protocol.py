"""Wire-compatible Python codec and UDP receiver for the C++ ROS 2 telemetry streamer."""

from __future__ import annotations

import json
import math
import socket
import struct
import threading
import zlib
from dataclasses import dataclass
from typing import Callable, Optional

PACKET_MAGIC = 0x54445446  # "FTDT" little-endian
PROTOCOL_VERSION = 1
PACKET_STRUCT = struct.Struct("<IBBHIQfffffffI")
PACKET_PAYLOAD_STRUCT = struct.Struct("<IBBHIQfffffff")
PACKET_SIZE_BYTES = PACKET_STRUCT.size  # 52 bytes

SAFETY_OK = 0x00
SAFETY_WATCHDOG_TIMEOUT = 0x01
SAFETY_OBSTACLE_STOP = 0x02
SAFETY_MANUAL_OVERRIDE = 0x04
SAFETY_LATENCY_EXCEEDED = 0x08

LATENCY_BUDGET_MS = 33.3


@dataclass(frozen=True)
class TelemetrySample:
    """Single vehicle telemetry sample mirrored onto the OpenUSD stage."""

    sequence: int
    timestamp_ns: int
    x_m: float
    y_m: float
    yaw_rad: float
    speed_mps: float
    steering_rad: float
    latency_ms: float
    lateral_error_m: float = 0.0
    safety_flags: int = SAFETY_OK

    @property
    def latency_exceeded(self) -> bool:
        return self.latency_ms > LATENCY_BUDGET_MS or bool(
            self.safety_flags & SAFETY_LATENCY_EXCEEDED
        )


def encode_binary_packet(sample: TelemetrySample) -> bytes:
    """Pack a TelemetrySample into the 52-byte C++ wire format with IEEE 802.3 CRC-32."""
    flags = int(sample.safety_flags) & 0xFF
    if sample.latency_ms > LATENCY_BUDGET_MS:
        flags |= SAFETY_LATENCY_EXCEEDED

    header_and_body = PACKET_PAYLOAD_STRUCT.pack(
        PACKET_MAGIC,
        PROTOCOL_VERSION,
        flags,
        0,
        sample.sequence & 0xFFFFFFFF,
        sample.timestamp_ns & 0xFFFFFFFFFFFFFFFF,
        float(sample.x_m),
        float(sample.y_m),
        float(sample.yaw_rad),
        float(sample.speed_mps),
        float(sample.steering_rad),
        float(sample.latency_ms),
        float(sample.lateral_error_m),
    )
    crc = zlib.crc32(header_and_body) & 0xFFFFFFFF
    return header_and_body + struct.pack("<I", crc)


def encode_compact_json(sample: TelemetrySample) -> bytes:
    """Encode a compact JSON datagram matching the C++ streamer's JSON wire mode."""
    flags = int(sample.safety_flags) & 0xFF
    if sample.latency_ms > LATENCY_BUDGET_MS:
        flags |= SAFETY_LATENCY_EXCEEDED
    payload = {
        "seq": sample.sequence,
        "t_ns": sample.timestamp_ns,
        "x": round(sample.x_m, 4),
        "y": round(sample.y_m, 4),
        "yaw": round(sample.yaw_rad, 4),
        "v": round(sample.speed_mps, 4),
        "steer": round(sample.steering_rad, 4),
        "lat_ms": round(sample.latency_ms, 2),
        "cte_m": round(sample.lateral_error_m, 4),
        "flags": flags,
    }
    return json.dumps(payload, separators=(",", ":")).encode("utf-8")


def decode_telemetry_datagram(raw: bytes) -> Optional[TelemetrySample]:
    """Decode either a 52-byte binary packet or a compact JSON datagram from the C++ node."""
    if not raw:
        return None

    if len(raw) == PACKET_SIZE_BYTES and struct.unpack_from("<I", raw, 0)[0] == PACKET_MAGIC:
        (
            magic,
            version,
            flags,
            _reserved,
            seq,
            t_ns,
            x_m,
            y_m,
            yaw_rad,
            speed_mps,
            steering_rad,
            latency_ms,
            cte_m,
            crc32_wire,
        ) = PACKET_STRUCT.unpack(raw)
        if magic != PACKET_MAGIC or version != PROTOCOL_VERSION:
            return None
        expected_crc = zlib.crc32(raw[:-4]) & 0xFFFFFFFF
        if crc32_wire != expected_crc:
            return None
        floats = (x_m, y_m, yaw_rad, speed_mps, steering_rad, latency_ms, cte_m)
        if not all(math.isfinite(val) for val in floats):
            return None
        return TelemetrySample(
            sequence=seq,
            timestamp_ns=t_ns,
            x_m=x_m,
            y_m=y_m,
            yaw_rad=yaw_rad,
            speed_mps=speed_mps,
            steering_rad=steering_rad,
            latency_ms=latency_ms,
            lateral_error_m=cte_m,
            safety_flags=flags,
        )

    if raw[:1] == b"{":
        try:
            obj = json.loads(raw.decode("utf-8"))
            sample = TelemetrySample(
                sequence=int(obj["seq"]),
                timestamp_ns=int(obj["t_ns"]),
                x_m=float(obj["x"]),
                y_m=float(obj["y"]),
                yaw_rad=float(obj["yaw"]),
                speed_mps=float(obj["v"]),
                steering_rad=float(obj["steer"]),
                latency_ms=float(obj["lat_ms"]),
                lateral_error_m=float(obj.get("cte_m", 0.0)),
                safety_flags=int(obj.get("flags", SAFETY_OK)),
            )
        except (KeyError, TypeError, ValueError, UnicodeDecodeError):
            return None

        floats = (
            sample.x_m,
            sample.y_m,
            sample.yaw_rad,
            sample.speed_mps,
            sample.steering_rad,
            sample.latency_ms,
            sample.lateral_error_m,
        )
        if not all(math.isfinite(val) for val in floats):
            return None
        return sample

    return None


class UdpTelemetryReceiver:
    """Non-blocking background UDP listener that feeds live ROS 2 telemetry into Omniverse."""

    def __init__(
        self,
        host: str = "127.0.0.1",
        port: int = 9870,
        on_sample: Optional[Callable[[TelemetrySample], None]] = None,
    ) -> None:
        self.host = host
        self.port = port
        self._on_sample = on_sample
        self._sock: Optional[socket.socket] = None
        self._thread: Optional[threading.Thread] = None
        self._stop_event = threading.Event()
        self._latest: Optional[TelemetrySample] = None
        self._packets_received = 0
        self._packets_dropped = 0
        self._lock = threading.Lock()

    @property
    def bound_port(self) -> int:
        if self._sock is None:
            return self.port
        return int(self._sock.getsockname()[1])

    @property
    def latest_sample(self) -> Optional[TelemetrySample]:
        with self._lock:
            return self._latest

    @property
    def stats(self) -> dict[str, int]:
        with self._lock:
            return {
                "packets_received": self._packets_received,
                "packets_dropped": self._packets_dropped,
            }

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._stop_event.clear()
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        sock.bind((self.host, self.port))
        sock.settimeout(0.05)
        self._sock = sock
        self._thread = threading.Thread(
            target=self._run_loop, name="FormulaTronUdpReceiver", daemon=True
        )
        self._thread.start()

    def stop(self) -> None:
        self._stop_event.set()
        if self._thread is not None:
            self._thread.join(timeout=1.5)
            self._thread = None
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    def _run_loop(self) -> None:
        assert self._sock is not None
        while not self._stop_event.is_set():
            try:
                datagram, _addr = self._sock.recvfrom(2048)
            except socket.timeout:
                continue
            except OSError:
                break

            sample = decode_telemetry_datagram(datagram)
            with self._lock:
                if sample is None:
                    self._packets_dropped += 1
                    continue
                self._packets_received += 1
                self._latest = sample

            if self._on_sample is not None:
                self._on_sample(sample)
