"""Tests for the 52-byte C++/Python telemetry wire protocol and UDP receiver."""

from __future__ import annotations

import math
import os
import shutil
import socket
import subprocess
import sys
import time
from pathlib import Path

import pytest

from formula_tron.digital_twin.telemetry_protocol import (
    PACKET_SIZE_BYTES,
    SAFETY_LATENCY_EXCEEDED,
    SAFETY_OK,
    TelemetrySample,
    UdpTelemetryReceiver,
    decode_telemetry_datagram,
    encode_binary_packet,
    encode_compact_json,
)


def test_binary_packet_roundtrip_and_wire_size() -> None:
    sample = TelemetrySample(
        sequence=42,
        timestamp_ns=1_740_000_000_123_456_789,
        x_m=3.25,
        y_m=-1.10,
        yaw_rad=0.52,
        speed_mps=1.85,
        steering_rad=-0.18,
        latency_ms=12.6,
        lateral_error_m=0.035,
        safety_flags=SAFETY_OK,
    )
    raw = encode_binary_packet(sample)
    assert len(raw) == PACKET_SIZE_BYTES == 52

    decoded = decode_telemetry_datagram(raw)
    assert decoded is not None
    assert decoded.sequence == 42
    assert decoded.timestamp_ns == sample.timestamp_ns
    assert decoded.x_m == pytest.approx(3.25, abs=1e-4)
    assert decoded.y_m == pytest.approx(-1.10, abs=1e-4)
    assert decoded.yaw_rad == pytest.approx(0.52, abs=1e-4)
    assert decoded.speed_mps == pytest.approx(1.85, abs=1e-4)
    assert decoded.steering_rad == pytest.approx(-0.18, abs=1e-4)
    assert decoded.latency_ms == pytest.approx(12.6, abs=1e-4)
    assert decoded.lateral_error_m == pytest.approx(0.035, abs=1e-4)
    assert not decoded.latency_exceeded


def test_crc_corruption_and_non_finite_rejected() -> None:
    sample = TelemetrySample(
        sequence=1,
        timestamp_ns=100,
        x_m=1.0,
        y_m=2.0,
        yaw_rad=0.0,
        speed_mps=1.5,
        steering_rad=0.0,
        latency_ms=11.0,
    )
    corrupted = bytearray(encode_binary_packet(sample))
    corrupted[18] ^= 0x04
    assert decode_telemetry_datagram(bytes(corrupted)) is None
    assert decode_telemetry_datagram(b"short") is None
    assert decode_telemetry_datagram(b"") is None

    nan_pkt = encode_binary_packet(
        TelemetrySample(
            sequence=2,
            timestamp_ns=200,
            x_m=math.nan,
            y_m=0.0,
            yaw_rad=0.0,
            speed_mps=1.0,
            steering_rad=0.0,
            latency_ms=10.0,
        )
    )
    assert decode_telemetry_datagram(nan_pkt) is None


def test_latency_budget_flag_and_compact_json() -> None:
    over_budget = TelemetrySample(
        sequence=9,
        timestamp_ns=999,
        x_m=0.5,
        y_m=-0.2,
        yaw_rad=0.1,
        speed_mps=2.1,
        steering_rad=0.05,
        latency_ms=38.2,
    )
    decoded_bin = decode_telemetry_datagram(encode_binary_packet(over_budget))
    assert decoded_bin is not None
    assert decoded_bin.safety_flags & SAFETY_LATENCY_EXCEEDED
    assert decoded_bin.latency_exceeded

    decoded_json = decode_telemetry_datagram(encode_compact_json(over_budget))
    assert decoded_json is not None
    assert decoded_json.sequence == 9
    assert decoded_json.latency_exceeded


def test_udp_receiver_streams_valid_and_drops_corrupt() -> None:
    received: list[TelemetrySample] = []
    receiver = UdpTelemetryReceiver(host="127.0.0.1", port=0, on_sample=received.append)
    receiver.start()
    try:
        port = receiver.bound_port
        sender = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s1 = TelemetrySample(1, 1000, 1.2, -0.4, 0.3, 1.8, 0.12, 12.6, 0.02)
            s2 = TelemetrySample(2, 2000, 1.3, -0.3, 0.31, 1.9, 0.10, 13.1, 0.03)
            sender.sendto(encode_binary_packet(s1), ("127.0.0.1", port))
            sender.sendto(b"garbage_corrupt_payload", ("127.0.0.1", port))
            sender.sendto(encode_compact_json(s2), ("127.0.0.1", port))

            deadline = time.time() + 1.5
            while len(received) < 2 and time.time() < deadline:
                time.sleep(0.02)
        finally:
            sender.close()

        assert [r.sequence for r in received] == [1, 2]
        assert receiver.latest_sample is not None
        assert receiver.latest_sample.sequence == 2
        assert receiver.stats["packets_received"] == 2
        assert receiver.stats["packets_dropped"] == 1
    finally:
        receiver.stop()


def test_cross_language_cpp_binary_fixture_compatibility(
    repo_root: Path, tmp_path: Path
) -> None:
    compiler = os.environ.get("CXX") or shutil.which("g++") or shutil.which("clang++")
    if compiler is None:
        pytest.skip("C++17 compiler not found on PATH")

    cpp_pkg = (
        repo_root
        / "omniverse-digital-twin"
        / "ros2_telemetry_ws"
        / "src"
        / "formula_tron_telemetry_cpp"
    )
    suffix = ".exe" if sys.platform == "win32" else ""
    exe_path = tmp_path / f"cpp_packet_emit{suffix}"
    bin_path = tmp_path / "cpp_sample.bin"

    env = dict(os.environ)
    compiler_dir = str(Path(compiler).resolve().parent)
    env["PATH"] = f"{compiler_dir}{os.pathsep}{env.get('PATH', '')}"

    subprocess.run(
        [
            compiler,
            "-std=c++17",
            f"-I{cpp_pkg / 'include'}",
            str(cpp_pkg / "src" / "telemetry_packet.cpp"),
            str(cpp_pkg / "test" / "test_telemetry_packet.cpp"),
            "-o",
            str(exe_path),
        ],
        check=True,
        env=env,
    )
    subprocess.run([str(exe_path), "--emit-sample", str(bin_path)], check=True, env=env)

    raw_cpp_bytes = bin_path.read_bytes()
    assert len(raw_cpp_bytes) == 52
    decoded = decode_telemetry_datagram(raw_cpp_bytes)
    assert decoded is not None
    assert decoded.sequence == 101
    assert decoded.timestamp_ns == 1_740_000_000_123_456_789
    assert decoded.x_m == pytest.approx(4.5, abs=1e-4)
    assert decoded.y_m == pytest.approx(-2.25, abs=1e-4)
    assert decoded.speed_mps == pytest.approx(2.15, abs=1e-4)
    assert decoded.steering_rad == pytest.approx(-0.22, abs=1e-4)
    assert decoded.latency_ms == pytest.approx(12.6, abs=1e-4)
