#include "formula_tron_telemetry_cpp/telemetry_packet.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float32.hpp"
#include "std_msgs/msg/float64.hpp"
#include "std_msgs/msg/u_int8.hpp"

namespace formula_tron::telemetry {

namespace {

double quaternion_to_yaw(double x, double y, double z, double w) noexcept {
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  return std::atan2(siny_cosp, cosy_cosp);
}

}  // namespace

class TelemetryStreamerNode final : public rclcpp::Node {
 public:
  TelemetryStreamerNode() : rclcpp::Node("formula_tron_telemetry_streamer") {
    host_ = this->declare_parameter<std::string>("omniverse_host", "127.0.0.1");
    port_ = this->declare_parameter<int>("omniverse_port", 9870);
    rate_hz_ = this->declare_parameter<double>("stream_rate_hz", 30.0);
    wire_format_ = this->declare_parameter<std::string>("wire_format", "binary");

    sock_fd_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_fd_ < 0) {
      RCLCPP_ERROR(this->get_logger(), "Failed to create UDP socket for Omniverse telemetry");
    } else {
      std::memset(&dest_addr_, 0, sizeof(dest_addr_));
      dest_addr_.sin_family = AF_INET;
      dest_addr_.sin_port = htons(static_cast<std::uint16_t>(port_));
      ::inet_pton(AF_INET, host_.c_str(), &dest_addr_.sin_addr);
    }

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10, [this](const nav_msgs::msg::Odometry::SharedPtr msg) {
          latest_.x_m = static_cast<float>(msg->pose.pose.position.x);
          latest_.y_m = static_cast<float>(msg->pose.pose.position.y);
          const auto& q = msg->pose.pose.orientation;
          latest_.yaw_rad = static_cast<float>(quaternion_to_yaw(q.x, q.y, q.z, q.w));
          latest_.speed_mps = static_cast<float>(msg->twist.twist.linear.x);
          have_odom_ = true;
        });

    motor_sub_ = this->create_subscription<std_msgs::msg::Float64>(
        "/commands/motor/speed", 10, [this](const std_msgs::msg::Float64::SharedPtr msg) {
          if (!have_odom_) {
            latest_.speed_mps = static_cast<float>(erpm_to_speed_mps(msg->data));
          }
        });

    servo_sub_ = this->create_subscription<std_msgs::msg::Float64>(
        "/commands/servo/position", 10, [this](const std_msgs::msg::Float64::SharedPtr msg) {
          latest_.steering_rad = static_cast<float>(servo_to_steering_rad(msg->data));
        });

    latency_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        "/formula_tron/pipeline_latency_ms", 10,
        [this](const std_msgs::msg::Float32::SharedPtr msg) { latest_.latency_ms = msg->data; });

    cte_sub_ = this->create_subscription<std_msgs::msg::Float32>(
        "/formula_tron/lateral_error_m", 10,
        [this](const std_msgs::msg::Float32::SharedPtr msg) {
          latest_.lateral_error_m = msg->data;
        });

    safety_sub_ = this->create_subscription<std_msgs::msg::UInt8>(
        "/formula_tron/safety_flags", 10,
        [this](const std_msgs::msg::UInt8::SharedPtr msg) { latest_.safety_flags = msg->data; });

    const auto period = std::chrono::duration<double>(1.0 / std::max(1.0, rate_hz_));
    timer_ = this->create_wall_timer(
        std::chrono::duration_cast<std::chrono::nanoseconds>(period),
        [this]() { this->publish_frame(); });

    RCLCPP_INFO(this->get_logger(),
                "Streaming compact telemetry to %s:%d at %.1f Hz (format=%s)",
                host_.c_str(), port_, rate_hz_, wire_format_.c_str());
  }

  ~TelemetryStreamerNode() override {
    if (sock_fd_ >= 0) {
      ::close(sock_fd_);
    }
  }

 private:
  void publish_frame() {
    if (sock_fd_ < 0) {
      return;
    }
    latest_.sequence = seq_++;
    latest_.timestamp_ns = static_cast<std::uint64_t>(this->now().nanoseconds());

    if (wire_format_ == "json") {
      const std::string payload = encode_compact_json(latest_);
      ::sendto(sock_fd_, payload.data(), payload.size(), 0,
               reinterpret_cast<const sockaddr*>(&dest_addr_), sizeof(dest_addr_));
    } else {
      const auto packet = encode_binary(latest_);
      ::sendto(sock_fd_, packet.data(), packet.size(), 0,
               reinterpret_cast<const sockaddr*>(&dest_addr_), sizeof(dest_addr_));
    }
  }

  std::string host_;
  int port_{9870};
  double rate_hz_{30.0};
  std::string wire_format_{"binary"};
  int sock_fd_{-1};
  sockaddr_in dest_addr_{};

  TelemetrySample latest_{};
  std::uint32_t seq_{0U};
  bool have_odom_{false};

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr motor_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr servo_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr latency_sub_;
  rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr cte_sub_;
  rclcpp::Subscription<std_msgs::msg::UInt8>::SharedPtr safety_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace formula_tron::telemetry

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<formula_tron::telemetry::TelemetryStreamerNode>());
  rclcpp::shutdown();
  return 0;
}
