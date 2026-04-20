#include "formula_tron_telemetry_cpp/telemetry_packet.hpp"

#include <cassert>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>

using namespace formula_tron::telemetry;

namespace {

bool approx_equal(double a, double b, double tol = 1e-4) {
  return std::fabs(a - b) <= tol;
}

void test_roundtrip_nominal() {
  TelemetrySample in{};
  in.sequence = 42U;
  in.timestamp_ns = 1712345678000000000ULL;
  in.x_m = 3.25f;
  in.y_m = -1.10f;
  in.yaw_rad = 0.52f;
  in.speed_mps = 1.85f;
  in.steering_rad = -0.18f;
  in.latency_ms = 12.6f;
  in.lateral_error_m = 0.035f;
  in.safety_flags = kSafetyOk;

  const auto bytes = encode_binary(in);
  assert(bytes.size() == 52U);

  const auto out = decode_binary(bytes.data(), bytes.size());
  assert(out.has_value());
  assert(out->sequence == 42U);
  assert(out->timestamp_ns == in.timestamp_ns);
  assert(approx_equal(out->x_m, in.x_m));
  assert(approx_equal(out->y_m, in.y_m));
  assert(approx_equal(out->yaw_rad, in.yaw_rad));
  assert(approx_equal(out->speed_mps, in.speed_mps));
  assert(approx_equal(out->steering_rad, in.steering_rad));
  assert(approx_equal(out->latency_ms, in.latency_ms));
  assert(approx_equal(out->lateral_error_m, in.lateral_error_m));
  assert(out->safety_flags == kSafetyOk);
}

void test_latency_budget_flag_and_crc_rejection() {
  TelemetrySample slow{};
  slow.sequence = 7U;
  slow.latency_ms = 38.5f;  // Exceeds 33.3 ms 30 Hz budget

  auto bytes = encode_binary(slow);
  const auto decoded = decode_binary(bytes.data(), bytes.size());
  assert(decoded.has_value());
  assert((decoded->safety_flags & kSafetyLatencyBudgetExceeded) != 0U);

  // Flip one payload bit -> CRC must reject corrupted datagram
  bytes[20] ^= 0x01U;
  const auto corrupted = decode_binary(bytes.data(), bytes.size());
  assert(!corrupted.has_value());
}

void test_non_finite_rejected() {
  TelemetrySample nan_sample{};
  nan_sample.x_m = std::numeric_limits<float>::quiet_NaN();
  const auto bytes = encode_binary(nan_sample);
  assert(!decode_binary(bytes.data(), bytes.size()).has_value());
}

void test_vesc_conversions_match_car_stack() {
  assert(approx_equal(erpm_to_speed_mps(4614.0), 1.0));
  assert(approx_equal(erpm_to_speed_mps(6921.0), 1.5));
  assert(approx_equal(servo_to_steering_rad(0.5304), 0.0));
  assert(approx_equal(servo_to_steering_rad(0.5304 + (-1.2135 * 0.25)), 0.25));
}

void test_compact_json() {
  TelemetrySample s{};
  s.sequence = 9U;
  s.timestamp_ns = 1000ULL;
  s.x_m = 1.5f;
  s.y_m = -0.5f;
  s.yaw_rad = 0.1f;
  s.speed_mps = 2.0f;
  s.steering_rad = 0.05f;
  s.latency_ms = 12.6f;
  s.lateral_error_m = 0.02f;

  const std::string js = encode_compact_json(s);
  assert(js.find("\"seq\":9") != std::string::npos);
  assert(js.find("\"lat_ms\":12.60") != std::string::npos);
}

}  // namespace

int main(int argc, char** argv) {
  test_roundtrip_nominal();
  test_latency_budget_flag_and_crc_rejection();
  test_non_finite_rejected();
  test_vesc_conversions_match_car_stack();
  test_compact_json();

  // Optional CLI fixture dump for cross-language C++ -> Python verification
  if (argc == 3 && std::string(argv[1]) == "--emit-sample") {
    TelemetrySample sample{};
    sample.sequence = 101U;
    sample.timestamp_ns = 1740000000123456789ULL;
    sample.x_m = 4.5f;
    sample.y_m = -2.25f;
    sample.yaw_rad = 1.05f;
    sample.speed_mps = 2.15f;
    sample.steering_rad = -0.22f;
    sample.latency_ms = 12.6f;
    sample.lateral_error_m = 0.041f;
    sample.safety_flags = kSafetyOk;

    const auto bytes = encode_binary(sample);
    std::ofstream ofs(argv[2], std::ios::binary);
    ofs.write(reinterpret_cast<const char*>(bytes.data()),
              static_cast<std::streamsize>(bytes.size()));
    return ofs.good() ? 0 : 1;
  }

  std::cout << "All C++ telemetry_packet tests passed (52-byte wire format verified).\n";
  return 0;
}
