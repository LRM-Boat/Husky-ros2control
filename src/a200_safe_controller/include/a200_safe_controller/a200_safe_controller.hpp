#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>

#include "controller_interface/controller_interface.hpp"
#include "realtime_tools/realtime_buffer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace a200_safe_controller {

class A200SafeController : public controller_interface::ControllerInterface {
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::return_type update(const rclcpp::Time &, const rclcpp::Duration &) override;

private:
  using Clock = std::chrono::steady_clock;
  struct Command {
    double left = 0.0;
    double right = 0.0;
    double ramp_seconds = 0.0;
    Clock::time_point received_at{};
    std::uint64_t sequence = 0;
    bool valid = false;
  };

  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr subscription_;
  realtime_tools::RealtimeBuffer<Command> commands_;
  std::atomic<bool> accepting_{false};
  std::atomic<std::uint64_t> next_sequence_{0};

  double timeout_s_ = 1.0;
  double max_percent_ = 5.0;
  double max_ramp_s_ = 30.0;

  std::uint64_t last_sequence_ = 0;
  double current_left_ = 0.0;
  double current_right_ = 0.0;
  double start_left_ = 0.0;
  double start_right_ = 0.0;
  double target_left_ = 0.0;
  double target_right_ = 0.0;
  double ramp_duration_s_ = 0.0;
  double ramp_elapsed_s_ = 0.0;
  bool have_live_command_ = false;

  bool write_zero() noexcept;
};

}  // namespace a200_safe_controller
