#include "utils/basic_nav_packet.hpp"

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/u_int8_multi_array.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <stdexcept>

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Pdo = std_msgs::msg::UInt8MultiArray;
constexpr std::size_t kPdoSize = 256;
constexpr auto kTimeout = 100ms;

class EcatNavBridge final : public rclcpp::Node
{
public:
  EcatNavBridge()
  : Node("ecat_nav_bridge"), max_speed_(declare_parameter("max_speed_mps", 0.0))
  {
    if (!std::isfinite(max_speed_) || max_speed_ < 0.0 ||
      max_speed_ > std::numeric_limits<float>::max())
    {
      throw std::invalid_argument("max_speed_mps must be finite, nonnegative and float32 representable");
    }

    const auto qos = rclcpp::QoS(1).best_effort().durability_volatile();
    tx_ = create_publisher<Pdo>("/ecat/tx_pdo", qos);
    status_valid_ = create_publisher<std_msgs::msg::Bool>("/ecat/status_valid", qos);
    rx_ = create_subscription<Pdo>(
      "/ecat/rx_pdo", qos, [this](Pdo::ConstSharedPtr message) {
        const auto & data = message->data;
        if (data.size() == kPdoSize && data[0] == 0x6D &&
          ns_com::dustSerialCrc(data.data(), 18) == (data[18] | (data[19] << 8)))
        {
          status_at_ = Clock::now();
        } else {
          status_at_ = {};
        }
      });
    command_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel_mpc", qos, [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
        const double x = message->linear.x;
        const double y = message->linear.y;
        const double speed = std::hypot(x, y);
        if (!std::isfinite(speed) || !std::isfinite(message->angular.z)) {
          command_at_ = {};
          return;
        }
        const double scale = speed > max_speed_ ? max_speed_ / speed : 1.0;
        x_ = static_cast<float>(x * scale);
        y_ = static_cast<float>(y * scale);
        command_at_ = Clock::now();
      });

    output_.data.resize(kPdoSize, 0);
    timer_ = create_wall_timer(20ms, [this]() {
      const auto now = Clock::now();
      std_msgs::msg::Bool valid;
      valid.data = status_at_ != Clock::time_point{} && now - status_at_ < kTimeout;
      const bool active = valid.data && command_at_ != Clock::time_point{} &&
        now - command_at_ < kTimeout;
      const auto frame = ns_com::basic_nav::encodeFixedHeadingCommand(
        active ? x_ : 0.0F, active ? y_ : 0.0F);
      std::copy(frame.begin(), frame.end(), output_.data.begin());
      tx_->publish(output_);
      status_valid_->publish(valid);
    });
  }

private:
  const double max_speed_;
  float x_ = 0.0F;
  float y_ = 0.0F;
  Clock::time_point command_at_{};
  Clock::time_point status_at_{};
  Pdo output_;
  rclcpp::Publisher<Pdo>::SharedPtr tx_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr status_valid_;
  rclcpp::Subscription<Pdo>::SharedPtr rx_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EcatNavBridge>());
  rclcpp::shutdown();
  return 0;
}
