#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string>

namespace formula_tron::telemetry {

// Magic bytes "FTDT" (Formula-Tron Digital Twin) in little-endian: 0x54445446
inline constexpr std::uint32_t kPacketMagic = 0x54445446U;
inline constexpr std::uint8_t kProtocolVersion = 1U;

// Safety state bitmask flags
inline constexpr std::uint8_t kSafetyOk = 0x00U;
inline constexpr std::uint8_t kSafetyWatchdogTimeout = 0x01U;
inline constexpr std::uint8_t kSafetyObstacleStop = 0x02U;
inline constexpr std::uint8_t kSafetyManualOverride = 0x04U;
inline constexpr std::uint8_t kSafetyLatencyBudgetExceeded = 0x08U;

// Calibration constants mirrored from car-stack/formula_tron/formula_tron/config.py
inline constexpr double kVescSpeedToErpmGain = 4614.0;
inline constexpr double kVescSpeedToErpmOffset = 0.0;
inline constexpr double kVescSteeringToServoGain = -1.2135;
inline constexpr double kVescSteeringToServoOffset = 0.5304;
inline constexpr double kWheelbaseMeters = 0.324;
inline constexpr float kLatencyBudgetMs = 33.3f;  // 30 Hz control loop budget

#pragma pack(push, 1)
struct CompactTelemetryPacket {
  std::uint32_t magic{kPacketMagic};
  std::uint8_t version{kProtocolVersion};
  std::uint8_t safety_flags{kSafetyOk};
  std::uint16_t reserved{0U};
  std::uint32_t sequence{0U};
  std::uint64_t timestamp_ns{0ULL};
  float x_m{0.0f};
  float y_m{0.0f};
  float yaw_rad{0.0f};
  float speed_mps{0.0f};
  float steering_rad{0.0f};
  float latency_ms{0.0f};
  float lateral_error_m{0.0f};
  std::uint32_t crc32{0U};
};
#pragma pack(pop)

static_assert(sizeof(CompactTelemetryPacket) == 52,
              "CompactTelemetryPacket wire size must remain 52 bytes");

struct TelemetrySample {
  std::uint32_t sequence{0U};
  std::uint64_t timestamp_ns{0ULL};
  float x_m{0.0f};
  float y_m{0.0f};
  float yaw_rad{0.0f};
  float speed_mps{0.0f};
  float steering_rad{0.0f};
  float latency_ms{0.0f};
  float lateral_error_m{0.0f};
  std::uint8_t safety_flags{kSafetyOk};
};

std::uint32_t compute_crc32(const std::uint8_t* data, std::size_t length) noexcept;

double erpm_to_speed_mps(double erpm) noexcept;
double servo_to_steering_rad(double servo_position) noexcept;

std::array<std::uint8_t, sizeof(CompactTelemetryPacket)> encode_binary(
    const TelemetrySample& sample) noexcept;

std::optional<TelemetrySample> decode_binary(const std::uint8_t* buffer,
                                             std::size_t length) noexcept;

std::string encode_compact_json(const TelemetrySample& sample);

}  // namespace formula_tron::telemetry
