#include "a200_safe_controller/a200_safe_controller.hpp"

#include <algorithm>
#include <cmath>
#include <functional>
#include <string>

#include "pluginlib/class_list_macros.hpp"

namespace a200_safe_controller {

controller_interface::CallbackReturn A200SafeController::on_init() {
  try {
    auto_declare<double>("command_timeout", 1.0);
    auto_declare<double>("max_output_percent", 5.0);
    auto_declare<double>("max_ramp_seconds", 30.0);
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Parameter declaration failed: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn A200SafeController::on_configure(
    const rclcpp_lifecycle::State &) {
  try {
    timeout_s_ = get_node()->get_parameter("command_timeout").as_double();
    max_percent_ = get_node()->get_parameter("max_output_percent").as_double();
    max_ramp_s_ = get_node()->get_parameter("max_ramp_seconds").as_double();
    if (!std::isfinite(timeout_s_) || timeout_s_ <= 0.0 ||
        !std::isfinite(max_percent_) || max_percent_ <= 0.0 || max_percent_ > 100.0 ||
        !std::isfinite(max_ramp_s_) || max_ramp_s_ <= 0.0) {
      RCLCPP_ERROR(get_node()->get_logger(), "Invalid controller safety parameters");
      return controller_interface::CallbackReturn::ERROR;
    }

    subscription_ = get_node()->create_subscription<std_msgs::msg::Float64MultiArray>(
      "~/commands", rclcpp::QoS(10),
      [this](std_msgs::msg::Float64MultiArray::ConstSharedPtr msg) {
        if (!accepting_.load(std::memory_order_relaxed)) { return; }
        if (msg->data.size() != 3 ||
            !std::isfinite(msg->data[0]) || !std::isfinite(msg->data[1]) ||
            !std::isfinite(msg->data[2]) || msg->data[2] < 0.0 ||
            msg->data[2] > max_ramp_s_) {
          RCLCPP_WARN_THROTTLE(get_node()->get_logger(), *get_node()->get_clock(),
                              1000, "Rejected command: need [left_pct,right_pct,ramp_sec]");
          return;  // Invalid messages do not refresh the watchdog.
        }
        Command cmd;
        cmd.left = std::clamp(msg->data[0], -max_percent_, max_percent_);
        cmd.right = std::clamp(msg->data[1], -max_percent_, max_percent_);
        cmd.ramp_seconds = msg->data[2];
        cmd.received_at = Clock::now();
        cmd.sequence = next_sequence_.fetch_add(1, std::memory_order_relaxed) + 1;
        cmd.valid = true;
        commands_.writeFromNonRT(cmd);
      });
    accepting_.store(false, std::memory_order_relaxed);
    commands_.writeFromNonRT(Command{});
    return controller_interface::CallbackReturn::SUCCESS;
  } catch (const std::exception & e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Configuration failed: %s", e.what());
    return controller_interface::CallbackReturn::ERROR;
  }
}

controller_interface::InterfaceConfiguration
A200SafeController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  cfg.names = {"left_track_joint/output_percent", "right_track_joint/output_percent"};
  return cfg;
}

controller_interface::InterfaceConfiguration
A200SafeController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration cfg;
  cfg.type = controller_interface::interface_configuration_type::NONE;
  return cfg;
}

bool A200SafeController::write_zero() noexcept {
    if (command_interfaces_.size() != 2) {
        return false;
    }

    const bool left_ok = command_interfaces_[0].set_value(0.0);
    const bool right_ok = command_interfaces_[1].set_value(0.0);

    return left_ok && right_ok;
}

controller_interface::CallbackReturn A200SafeController::on_activate(
    const rclcpp_lifecycle::State &) {
  accepting_.store(false, std::memory_order_relaxed);
  if (command_interfaces_.size() != 2) {
    RCLCPP_ERROR(get_node()->get_logger(), "Expected 2 command interfaces");
    return controller_interface::CallbackReturn::ERROR;
  }
  commands_.writeFromNonRT(Command{});
  last_sequence_ = next_sequence_.load(std::memory_order_relaxed);
  current_left_ = current_right_ = 0.0;
  start_left_ = start_right_ = 0.0;
  target_left_ = target_right_ = 0.0;
  ramp_duration_s_ = ramp_elapsed_s_ = 0.0;
  have_live_command_ = false;
  write_zero();
  accepting_.store(true, std::memory_order_relaxed);
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::CallbackReturn A200SafeController::on_deactivate(
    const rclcpp_lifecycle::State &) {
  accepting_.store(false, std::memory_order_relaxed);
  have_live_command_ = false;
  current_left_ = current_right_ = 0.0;
  write_zero();
  return controller_interface::CallbackReturn::SUCCESS;
}

controller_interface::return_type A200SafeController::update(
    const rclcpp::Time &, const rclcpp::Duration & period) {
  if (command_interfaces_.size() != 2) {
    return controller_interface::return_type::ERROR;
  }
  const auto now = Clock::now();
  const Command cmd = *commands_.readFromRT();
  const bool fresh = cmd.valid && cmd.received_at <= now &&
      std::chrono::duration<double>(now - cmd.received_at).count() < timeout_s_;

  if (!fresh) {
    // Watchdog: немедленно сбрасываем команды.
    have_live_command_ = false;

    current_left_ = 0.0;
    current_right_ = 0.0;

    start_left_ = 0.0;
    start_right_ = 0.0;

    target_left_ = 0.0;
    target_right_ = 0.0;

    ramp_duration_s_ = 0.0;
    ramp_elapsed_s_ = 0.0;

    if (!write_zero()) {
        return controller_interface::return_type::ERROR;
    }

    return controller_interface::return_type::OK;
}

  if (cmd.sequence != last_sequence_) {
    last_sequence_ = cmd.sequence;
    have_live_command_ = true;
    // Repeated identical commands are heartbeats, not new ramps.
    if (cmd.left != target_left_ || cmd.right != target_right_ ||
        cmd.ramp_seconds != ramp_duration_s_) {
      start_left_ = current_left_;
      start_right_ = current_right_;
      target_left_ = cmd.left;
      target_right_ = cmd.right;
      ramp_duration_s_ = cmd.ramp_seconds;
      ramp_elapsed_s_ = 0.0;
    }
  }

  if (have_live_command_) {
    const double dt = std::max(0.0, period.seconds());
    ramp_elapsed_s_ += dt;
    const double alpha = ramp_duration_s_ <= 0.0
      ? 1.0 : std::clamp(ramp_elapsed_s_ / ramp_duration_s_, 0.0, 1.0);
    current_left_ = start_left_ + alpha * (target_left_ - start_left_);
    current_right_ = start_right_ + alpha * (target_right_ - start_right_);
    const bool left_ok =
    command_interfaces_[0].set_value(current_left_);

    const bool right_ok =
        command_interfaces_[1].set_value(current_right_);

    if (!left_ok || !right_ok) {
        RCLCPP_ERROR(
            get_node()->get_logger(),
            "Failed to write commands to hardware interfaces"
        );

        write_zero();
        return controller_interface::return_type::ERROR;
    }
  }
  return controller_interface::return_type::OK;
}

}  // namespace a200_safe_controller

PLUGINLIB_EXPORT_CLASS(a200_safe_controller::A200SafeController,
                       controller_interface::ControllerInterface)
