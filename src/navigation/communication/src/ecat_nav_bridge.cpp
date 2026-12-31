#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/msg/speed_limit.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <ros_interfaces/msg/behavior.hpp>
#include <std_msgs/msg/bool.hpp>

#include <sys/socket.h>
#include <sys/time.h>
#include <sys/un.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Behavior = ros_interfaces::msg::Behavior;
constexpr auto kTimeout = 100ms;
constexpr auto kOdomTimeout = 500ms;
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;
constexpr auto kReconnectInterval = 500ms;
constexpr const char * kSocketPath = "/tmp/dust.sock";
constexpr const char * kClientName = "ds_nav";
// Aligned with qingyu modules/gimbal/gimbal.hpp (GimbalManager::Cmd)
constexpr std::uint8_t kQingyuGimbalCmdLiftUp = 2;    // 抬升（下 pitch → 45°）
constexpr std::uint8_t kQingyuGimbalCmdLiftDown = 3;  // 下降（下 pitch → 0°）

constexpr double kCalibWindowSec = 0.35;
constexpr double kCalibMaxWindowSec = 0.8;
constexpr auto kCalibSettleDuration = 300ms;
constexpr double kCalibMinCmdSpeed = 0.10;
constexpr double kCalibMinActSpeed = 0.06;
constexpr double kCalibMinSpeedRatio = 0.25;
constexpr double kCalibMaxSpeedRatio = 2.5;
constexpr double kCalibMaxCmdAngleSpreadRad = 20.0 * kDegToRad;
constexpr double kCalibConvergeErrRad = 12.0 * kDegToRad;
constexpr double kCalibGain = 0.35;
constexpr double kCalibMaxStepDeg = 20.0;
constexpr int kCalibRequiredStableWindows = 3;
constexpr int kSpeedLimitPublishDivisor = 50;  // 50 * 20ms = 1.0s

double wrapPi(double rad)
{
  return std::atan2(std::sin(rad), std::cos(rad));
}

double wrapDeg(double deg)
{
  return wrapPi(deg * kDegToRad) * kRadToDeg;
}

class DustIpcClient final
{
public:
  ~DustIpcClient()
  {
    shutdown();
  }

  bool setVelocity(float vx, float vy)
  {
    if (fd_ < 0) {
      const auto now = Clock::now();
      if (last_connect_try_ != Clock::time_point{} && now - last_connect_try_ < kReconnectInterval) {
        return false;
      }
      last_connect_try_ = now;
      if (!connectAndGrant()) {
        return false;
      }
    }

    char cmd_x[64];
    char cmd_y[64];
    const int nx = std::snprintf(cmd_x, sizeof(cmd_x), "var set chassis_nav_vx %.4f\n", vx);
    const int ny = std::snprintf(cmd_y, sizeof(cmd_y), "var set chassis_nav_vy %.4f\n", vy);
    if (nx <= 0 || static_cast<std::size_t>(nx) >= sizeof(cmd_x) ||
      ny <= 0 || static_cast<std::size_t>(ny) >= sizeof(cmd_y))
    {
      disconnect();
      return false;
    }

    if (!sendCommandExpectOk(cmd_x, static_cast<std::size_t>(nx)) ||
      !sendCommandExpectOk(cmd_y, static_cast<std::size_t>(ny)))
    {
      disconnect();
      return false;
    }
    return true;
  }

  bool setGimbalCmd(std::uint8_t cmd)
  {
    if (fd_ < 0) {
      return false;
    }
    char buf[64];
    const int n = std::snprintf(buf, sizeof(buf), "var set gimbal_cmd_ %u\n",
      static_cast<unsigned>(cmd));
    if (n <= 0 || static_cast<std::size_t>(n) >= sizeof(buf)) {
      disconnect();
      return false;
    }
    if (!sendCommandExpectOk(buf, static_cast<std::size_t>(n))) {
      disconnect();
      return false;
    }
    return true;
  }

  bool setGimbalTargetUpDeg(double deg)
  {
    if (fd_ < 0) {
      return false;
    }
    char buf[64];
    const int n = std::snprintf(buf, sizeof(buf), "var set gimbal_target_up %.2f\n", deg);
    if (n <= 0 || static_cast<std::size_t>(n) >= sizeof(buf)) {
      disconnect();
      return false;
    }
    if (!sendCommandExpectOk(buf, static_cast<std::size_t>(n))) {
      disconnect();
      return false;
    }
    return true;
  }

  void shutdown()
  {
    if (fd_ < 0) {
      return;
    }
    static constexpr const char kZeroX[] = "var set chassis_nav_vx 0\n";
    static constexpr const char kZeroY[] = "var set chassis_nav_vy 0\n";
    static constexpr const char kBye[] = "bye\n";
    (void)sendCommandExpectOk(kZeroX, sizeof(kZeroX) - 1);
    (void)sendCommandExpectOk(kZeroY, sizeof(kZeroY) - 1);
    (void)sendAll(kBye, sizeof(kBye) - 1);
    std::string reply;
    (void)recvLine(reply);
    disconnect();
  }

private:
  bool connectAndGrant()
  {
    const int fd = ::socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd < 0) {
      return false;
    }

    timeval tv{};
    tv.tv_sec = 0;
    tv.tv_usec = 50000;  // 50 ms 超时，避免阻塞 ROS 定时回调
    (void)::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    (void)::setsockopt(fd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    sockaddr_un addr{};
    addr.sun_family = AF_UNIX;
    std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", kSocketPath);

    if (::connect(fd, reinterpret_cast<const sockaddr *>(&addr), sizeof(addr)) < 0) {
      ::close(fd);
      return false;
    }

    fd_ = fd;
    rx_buf_.clear();

    char req[64];
    const int n = std::snprintf(req, sizeof(req), "req %s\n", kClientName);
    if (n <= 0 || static_cast<std::size_t>(n) >= sizeof(req) ||
      !sendAll(req, static_cast<std::size_t>(n)))
    {
      disconnect();
      return false;
    }

    std::string ack;
    if (!recvLine(ack) || ack.rfind("OK granted", 0) != 0) {
      disconnect();
      return false;
    }
    return true;
  }

  bool sendCommandExpectOk(const char * data, std::size_t len)
  {
    if (!sendAll(data, len)) {
      return false;
    }
    std::string reply;
    if (!recvLine(reply)) {
      return false;
    }
    return reply.rfind("ERR:", 0) != 0;
  }

  bool sendAll(const char * data, std::size_t len)
  {
    std::size_t sent = 0;
    while (sent < len) {
      const ssize_t n = ::send(fd_, data + sent, len - sent, MSG_NOSIGNAL);
      if (n <= 0) {
        return false;
      }
      sent += static_cast<std::size_t>(n);
    }
    return true;
  }

  bool recvLine(std::string & line)
  {
    for (;;) {
      const auto pos = rx_buf_.find('\n');
      if (pos != std::string::npos) {
        line = rx_buf_.substr(0, pos);
        if (!line.empty() && line.back() == '\r') {
          line.pop_back();
        }
        rx_buf_.erase(0, pos + 1);
        return true;
      }
      if (rx_buf_.size() > 1024) {
        return false;
      }
      char chunk[256];
      const ssize_t n = ::recv(fd_, chunk, sizeof(chunk), 0);
      if (n <= 0) {
        return false;
      }
      rx_buf_.append(chunk, static_cast<std::size_t>(n));
    }
  }

  void disconnect()
  {
    if (fd_ >= 0) {
      ::close(fd_);
      fd_ = -1;
    }
    rx_buf_.clear();
  }

  int fd_ = -1;
  std::string rx_buf_;
  Clock::time_point last_connect_try_{};
};

class EcatNavBridge final : public rclcpp::Node
{
public:
  EcatNavBridge()
  : Node("ecat_nav_bridge"),
    max_speed_(declare_parameter("max_speed_mps", 0.0)),
    heading_offset_deg_(declare_parameter("heading_offset_deg", 76.0)),
    auto_heading_calib_(declare_parameter("auto_heading_calib", true)),
    probe_speed_(declare_parameter("auto_heading_probe_speed_mps", 0.2)),
    max_accel_(declare_parameter("max_accel_mps2", 2.0)),
    enable_lifter_control_(declare_parameter("enable_lifter_control", true)),
    lifter_down_up_pitch_deg_(declare_parameter("lifter_down_up_pitch_deg", 10.0)),
    heading_locked_(!auto_heading_calib_)
  {
    if (!std::isfinite(max_accel_) || max_accel_ < 0.0) {
      throw std::invalid_argument("max_accel_mps2 must be finite and nonnegative");
    }
    if (!std::isfinite(lifter_down_up_pitch_deg_)) {
      throw std::invalid_argument("lifter_down_up_pitch_deg must be finite");
    }
    if (!std::isfinite(max_speed_) || max_speed_ < 0.0 ||
      max_speed_ > std::numeric_limits<float>::max())
    {
      throw std::invalid_argument("max_speed_mps must be finite, nonnegative and float32 representable");
    }

    if (!std::isfinite(heading_offset_deg_)) {
      throw std::invalid_argument("heading_offset_deg must be finite");
    }
    if (!std::isfinite(probe_speed_) || probe_speed_ < 0.0) {
      throw std::invalid_argument("auto_heading_probe_speed_mps must be finite and nonnegative");
    }

    param_cb_handle_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & parameters) {
        rcl_interfaces::msg::SetParametersResult result;
        double offset = heading_offset_deg_;
        bool offset_updated = false;
        for (const auto & param : parameters) {
          if (param.get_name() == "heading_offset_deg") {
            if (param.get_type() != rclcpp::ParameterType::PARAMETER_DOUBLE ||
              !std::isfinite(param.as_double()))
            {
              result.successful = false;
              result.reason = "heading_offset_deg must be a finite double";
              return result;
            }
            offset = param.as_double();
            offset_updated = true;
          }
        }
        if (offset_updated) {
          heading_offset_deg_ = offset;
          heading_locked_ = true;
          resetCalibWindow();
        }
        result.successful = true;
        return result;
      });

    const auto qos = rclcpp::QoS(1).best_effort().durability_volatile();
    status_valid_ = create_publisher<std_msgs::msg::Bool>("/ecat/status_valid", qos);
    speed_limit_pub_ = create_publisher<nav2_msgs::msg::SpeedLimit>(
      "/speed_limit", rclcpp::QoS(1).reliable().transient_local());
    publishSpeedLimit();

    odom_ = create_subscription<nav_msgs::msg::Odometry>(
      "/aft_mapped_to_init", qos, [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {
        const auto & p = message->pose.pose.position;
        const auto & q = message->pose.pose.orientation;
        const double norm = std::hypot(std::hypot(q.x, q.y), std::hypot(q.z, q.w));
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(norm) || norm <= 1e-6) {
          return;
        }
        const double x = q.x / norm;
        const double y = q.y / norm;
        const double z = q.z / norm;
        const double w = q.w / norm;
        odom_yaw_ = std::atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z));
        const auto now = Clock::now();
        odom_at_ = now;

        if (!heading_locked_) {
          const double stamp =
            static_cast<double>(message->header.stamp.sec) +
            static_cast<double>(message->header.stamp.nanosec) * 1.0e-9;
          if (std::isfinite(stamp)) {
            updateAutoHeadingCalib(p.x, p.y, stamp, now);
          }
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
        wx_ = x * scale;
        wy_ = y * scale;
        command_at_ = Clock::now();
      });

    if (enable_lifter_control_) {
      behavior_ = create_subscription<Behavior>(
        "/sentry/behaivor_send", rclcpp::QoS(1),
        [this](Behavior::ConstSharedPtr message) {
          if (message->desire_lifter_pos == Behavior::LIFTER_TOP) {
            desired_lifter_cmd_ = kQingyuGimbalCmdLiftUp;
            tunnel_hold_active_ = false;
          } else if (message->desire_lifter_pos == Behavior::LIFTER_BOTTOM) {
            desired_lifter_cmd_ = kQingyuGimbalCmdLiftDown;
            tunnel_hold_active_ = message->tunnel_prepare_active && !message->tunnel_ready;
          }
        });
    }

    if (auto_heading_calib_) {
      RCLCPP_INFO(
        get_logger(),
        "Auto heading calibration enabled (init=%.2f deg, probe_speed=%.2f m/s)",
        heading_offset_deg_, probe_speed_);
    }

    timer_ = create_wall_timer(20ms, [this]() {
      const auto now = Clock::now();
      const bool cmd_active = command_at_ != Clock::time_point{} && now - command_at_ < kTimeout;
      const bool odom_active = odom_at_ != Clock::time_point{} && now - odom_at_ < kOdomTimeout;
      float out_x = 0.0F;
      float out_y = 0.0F;
      sent_wx_ = 0.0;
      sent_wy_ = 0.0;
      if (cmd_active && odom_active && !tunnel_hold_active_) {
        double eff_wx = wx_;
        double eff_wy = wy_;
        if (!heading_locked_ && probe_speed_ > 0.0) {
          const double speed = std::hypot(eff_wx, eff_wy);
          if (speed > probe_speed_) {
            const double scale = probe_speed_ / speed;
            eff_wx *= scale;
            eff_wy *= scale;
          }
        }
        sent_wx_ = eff_wx;
        sent_wy_ = eff_wy;
        const double angle = -(odom_yaw_ + heading_offset_deg_ * kDegToRad);
        out_x = static_cast<float>(eff_wx * std::cos(angle) - eff_wy * std::sin(angle));
        out_y = static_cast<float>(eff_wx * std::sin(angle) + eff_wy * std::cos(angle));
        if (max_accel_ > 0.0) {
          const double max_delta = max_accel_ * 0.02;  // 20 ms timer period
          const double dx = static_cast<double>(out_x) - static_cast<double>(last_out_x_);
          const double dy = static_cast<double>(out_y) - static_cast<double>(last_out_y_);
          const double delta = std::hypot(dx, dy);
          if (delta > max_delta) {
            const double scale = max_delta / delta;
            out_x = static_cast<float>(static_cast<double>(last_out_x_) + dx * scale);
            out_y = static_cast<float>(static_cast<double>(last_out_y_) + dy * scale);
          }
        }
        last_out_x_ = out_x;
        last_out_y_ = out_y;
      } else {
        // Immediate zero on stop/timeout/missing odom for safety.
        last_out_x_ = 0.0F;
        last_out_y_ = 0.0F;
      }

      bool ok = ipc_.setVelocity(out_x, out_y);
      if (ok && enable_lifter_control_ && desired_lifter_cmd_.has_value() &&
        last_sent_lifter_cmd_ != desired_lifter_cmd_)
      {
        const double up_pitch_deg =
          *desired_lifter_cmd_ == kQingyuGimbalCmdLiftDown ? lifter_down_up_pitch_deg_ : 0.0;
        if (ipc_.setGimbalTargetUpDeg(up_pitch_deg) && ipc_.setGimbalCmd(*desired_lifter_cmd_)) {
          last_sent_lifter_cmd_ = desired_lifter_cmd_;
          RCLCPP_INFO(
            get_logger(), "Sent qingyu gimbal_target_up=%.2f deg, gimbal_cmd_=%u (%s)",
            up_pitch_deg,
            static_cast<unsigned>(*desired_lifter_cmd_),
            *desired_lifter_cmd_ == kQingyuGimbalCmdLiftUp ? "LiftUp" : "LiftDown");
        } else {
          ok = false;
        }
      }
      if (!ok) {
        last_sent_lifter_cmd_.reset();
        last_out_x_ = 0.0F;
        last_out_y_ = 0.0F;
      }
      if (ok != last_ipc_ok_) {
        if (ok) {
          RCLCPP_INFO(get_logger(), "Connected to %s as '%s'", kSocketPath, kClientName);
        } else {
          RCLCPP_WARN(get_logger(), "Disconnected from %s; waiting to reconnect", kSocketPath);
        }
        last_ipc_ok_ = ok;
      }

      if (++speed_limit_tick_ >= kSpeedLimitPublishDivisor) {
        speed_limit_tick_ = 0;
        publishSpeedLimit();
      }

      std_msgs::msg::Bool valid;
      valid.data = ok;
      status_valid_->publish(valid);
    });
  }

  ~EcatNavBridge() override
  {
    ipc_.shutdown();
  }

private:
  void publishSpeedLimit()
  {
    if (!speed_limit_pub_ || max_speed_ <= 0.0) {
      return;
    }
    nav2_msgs::msg::SpeedLimit msg;
    msg.header.stamp = now();
    msg.percentage = false;
    msg.speed_limit = max_speed_;
    speed_limit_pub_->publish(msg);
  }

  void resetCalibWindow()
  {
    has_calib_anchor_ = false;
    cmd_sum_x_ = 0.0;
    cmd_sum_y_ = 0.0;
    cmd_samples_ = 0;
    cmd_steady_ = true;
  }

  void updateAutoHeadingCalib(double x, double y, double stamp, Clock::time_point now)
  {
    const bool cmd_active = command_at_ != Clock::time_point{} && now - command_at_ < kTimeout;
    const double sent_speed = std::hypot(sent_wx_, sent_wy_);
    if (!last_ipc_ok_ || !cmd_active || sent_speed < kCalibMinCmdSpeed || now < calib_settle_until_) {
      resetCalibWindow();
      return;
    }

    const double cmd_angle = std::atan2(sent_wy_, sent_wx_);
    if (!has_calib_anchor_) {
      anchor_x_ = x;
      anchor_y_ = y;
      anchor_stamp_ = stamp;
      cmd_sum_x_ = sent_wx_;
      cmd_sum_y_ = sent_wy_;
      cmd_samples_ = 1;
      cmd_ref_angle_ = cmd_angle;
      cmd_steady_ = true;
      has_calib_anchor_ = true;
      return;
    }

    cmd_sum_x_ += sent_wx_;
    cmd_sum_y_ += sent_wy_;
    ++cmd_samples_;
    if (std::abs(wrapPi(cmd_angle - cmd_ref_angle_)) > kCalibMaxCmdAngleSpreadRad) {
      cmd_steady_ = false;
    }

    const double dt = stamp - anchor_stamp_;
    if (dt < 0.0 || dt > kCalibMaxWindowSec) {
      resetCalibWindow();
      return;
    }
    if (dt < kCalibWindowSec) {
      return;
    }

    const double vx_act = (x - anchor_x_) / dt;
    const double vy_act = (y - anchor_y_) / dt;
    const double v_act = std::hypot(vx_act, vy_act);
    const double vx_cmd = cmd_sum_x_ / static_cast<double>(cmd_samples_);
    const double vy_cmd = cmd_sum_y_ / static_cast<double>(cmd_samples_);
    const double v_cmd = std::hypot(vx_cmd, vy_cmd);
    const bool steady = cmd_steady_;

    anchor_x_ = x;
    anchor_y_ = y;
    anchor_stamp_ = stamp;
    cmd_sum_x_ = sent_wx_;
    cmd_sum_y_ = sent_wy_;
    cmd_samples_ = 1;
    cmd_ref_angle_ = cmd_angle;
    cmd_steady_ = true;

    if (!steady || v_cmd < kCalibMinCmdSpeed || v_act < kCalibMinActSpeed) {
      return;
    }
    const double ratio = v_act / v_cmd;
    if (ratio < kCalibMinSpeedRatio || ratio > kCalibMaxSpeedRatio) {
      return;
    }

    const double err_rad = wrapPi(std::atan2(vy_act, vx_act) - std::atan2(vy_cmd, vx_cmd));
    const double step_deg = std::clamp(
      kCalibGain * err_rad * kRadToDeg, -kCalibMaxStepDeg, kCalibMaxStepDeg);
    heading_offset_deg_ = wrapDeg(heading_offset_deg_ + step_deg);
    calib_settle_until_ = now + kCalibSettleDuration;
    resetCalibWindow();

    if (std::abs(err_rad) < kCalibConvergeErrRad) {
      ++stable_converged_count_;
      if (stable_converged_count_ >= kCalibRequiredStableWindows) {
        heading_locked_ = true;
        RCLCPP_INFO(
          get_logger(),
          "Auto heading locked at %.2f deg (final err=%.2f deg)",
          heading_offset_deg_, err_rad * kRadToDeg);
      }
    } else {
      stable_converged_count_ = 0;
      if (last_calib_log_at_ == Clock::time_point{} || now - last_calib_log_at_ >= 500ms) {
        last_calib_log_at_ = now;
        RCLCPP_INFO(
          get_logger(),
          "Auto heading adjusting: offset=%.2f deg (err=%.2f deg)",
          heading_offset_deg_, err_rad * kRadToDeg);
      }
    }
  }

  const double max_speed_;
  double heading_offset_deg_;
  const bool auto_heading_calib_;
  const double probe_speed_;
  const double max_accel_;
  const bool enable_lifter_control_;
  const double lifter_down_up_pitch_deg_;
  bool heading_locked_;
  bool tunnel_hold_active_ = false;
  float last_out_x_ = 0.0F;
  float last_out_y_ = 0.0F;
  std::optional<std::uint8_t> desired_lifter_cmd_;
  std::optional<std::uint8_t> last_sent_lifter_cmd_;
  double wx_ = 0.0;
  double wy_ = 0.0;
  double sent_wx_ = 0.0;
  double sent_wy_ = 0.0;
  double odom_yaw_ = 0.0;
  bool last_ipc_ok_ = false;
  bool has_calib_anchor_ = false;
  double anchor_x_ = 0.0;
  double anchor_y_ = 0.0;
  double anchor_stamp_ = 0.0;
  double cmd_sum_x_ = 0.0;
  double cmd_sum_y_ = 0.0;
  int cmd_samples_ = 0;
  double cmd_ref_angle_ = 0.0;
  bool cmd_steady_ = true;
  int stable_converged_count_ = 0;
  int speed_limit_tick_ = 0;
  Clock::time_point command_at_{};
  Clock::time_point odom_at_{};
  Clock::time_point calib_settle_until_{};
  Clock::time_point last_calib_log_at_{};
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_;
  DustIpcClient ipc_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr status_valid_;
  rclcpp::Publisher<nav2_msgs::msg::SpeedLimit>::SharedPtr speed_limit_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr command_;
  rclcpp::Subscription<Behavior>::SharedPtr behavior_;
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
