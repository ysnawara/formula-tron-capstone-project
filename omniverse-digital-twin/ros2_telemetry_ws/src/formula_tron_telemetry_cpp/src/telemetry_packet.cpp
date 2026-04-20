#include "formula_tron_telemetry_cpp/telemetry_packet.hpp"

#include <cmath>
#include <cstring>
#include <iomanip>
#include <sstream>

namespace formula_tron::telemetry {

std::uint32_t compute_crc32(const std::uint8_t* data, std::size_t length) noexcept {
  std::uint32_t crc = 0xFFFFFFFFU;
  for (std::size_t i = 0; i < length; ++i) {
    crc ^= static_cast<std::uint32_t>(data[i]);
    for (int bit = 0; bit < 8; ++bit) {
      const std::uint32_t mask = -(crc & 1U);
      crc = (crc >> 1U) ^ (0xEDB88320U & mask);
    }
  }
  return ~crc;
}

double erpm_to_speed_mps(double erpm) noexcept {
  return (erpm - kVescSpeedToErpmOffset) / kVescSpeedToErpmGain;
}

double servo_to_steering_rad(double servo_position) noexcept {
  return (servo_position - kVescSteeringToServoOffset) / kVescSteeringToServoGain;
}

std::array<std::uint8_t, sizeof(CompactTelemetryPacket)> encode_binary(
    const TelemetrySample& sample) noexcept {
  CompactTelemetryPacket pkt{};
  pkt.magic = kPacketMagic;
  pkt.version = kProtocolVersion;
  pkt.safety_flags = sample.safety_flags;
  if (sample.latency_ms > kLatencyBudgetMs) {
    pkt.safety_flags = static_cast<std::uint8_t>(pkt.safety_flags | kSafetyLatencyBudgetExceeded);
  }
  pkt.reserved = 0U;
  pkt.sequence = sample.sequence;
  pkt.timestamp_ns = sample.timestamp_ns;
  pkt.x_m = sample.x_m;
  pkt.y_m = sample.y_m;
  pkt.yaw_rad = sample.yaw_rad;
  pkt.speed_mps = sample.speed_mps;
  pkt.steering_rad = sample.steering_rad;
  pkt.latency_ms = sample.latency_ms;
  pkt.lateral_error_m = sample.lateral_error_m;

  const auto* raw = reinterpret_cast<const std::uint8_t*>(&pkt);
  pkt.crc32 = compute_crc32(raw, sizeof(CompactTelemetryPacket) - sizeof(std::uint32_t));

  std::array<std::uint8_t, sizeof(CompactTelemetryPacket)> out{};
  std::memcpy(out.data(), &pkt, sizeof(CompactTelemetryPacket));
  return out;
}

std::optional<TelemetrySample> decode_binary(const std::uint8_t* buffer,
                                             std::size_t length) noexcept {
  if (buffer == nullptr || length != sizeof(CompactTelemetryPacket)) {
    return std::nullopt;
  }

  CompactTelemetryPacket pkt{};
  std::memcpy(&pkt, buffer, sizeof(CompactTelemetryPacket));

  if (pkt.magic != kPacketMagic || pkt.version != kProtocolVersion) {
    return std::nullopt;
  }

  const std::uint32_t expected_crc =
      compute_crc32(buffer, sizeof(CompactTelemetryPacket) - sizeof(std::uint32_t));
  if (pkt.crc32 != expected_crc) {
    return std::nullopt;
  }

  if (!std::isfinite(pkt.x_m) || !std::isfinite(pkt.y_m) || !std::isfinite(pkt.yaw_rad) ||
      !std::isfinite(pkt.speed_mps) || !std::isfinite(pkt.steering_rad) ||
      !std::isfinite(pkt.latency_ms) || !std::isfinite(pkt.lateral_error_m)) {
    return std::nullopt;
  }

  TelemetrySample sample{};
  sample.sequence = pkt.sequence;
  sample.timestamp_ns = pkt.timestamp_ns;
  sample.x_m = pkt.x_m;
  sample.y_m = pkt.y_m;
  sample.yaw_rad = pkt.yaw_rad;
  sample.speed_mps = pkt.speed_mps;
  sample.steering_rad = pkt.steering_rad;
  sample.latency_ms = pkt.latency_ms;
  sample.lateral_error_m = pkt.lateral_error_m;
  sample.safety_flags = pkt.safety_flags;
  return sample;
}

std::string encode_compact_json(const TelemetrySample& sample) {
  std::uint8_t flags = sample.safety_flags;
  if (sample.latency_ms > kLatencyBudgetMs) {
    flags = static_cast<std::uint8_t>(flags | kSafetyLatencyBudgetExceeded);
  }
  std::ostringstream oss;
  oss << std::fixed << std::setprecision(4)
      << "{\"seq\":" << sample.sequence
      << ",\"t_ns\":" << sample.timestamp_ns
      << ",\"x\":" << sample.x_m
      << ",\"y\":" << sample.y_m
      << ",\"yaw\":" << sample.yaw_rad
      << ",\"v\":" << sample.speed_mps
      << ",\"steer\":" << sample.steering_rad
      << ",\"lat_ms\":" << std::setprecision(2) << sample.latency_ms
      << ",\"cte_m\":" << std::setprecision(4) << sample.lateral_error_m
      << ",\"flags\":" << static_cast<unsigned>(flags)
      << "}";
  return oss.str();
}

}  // namespace formula_tron::telemetry
