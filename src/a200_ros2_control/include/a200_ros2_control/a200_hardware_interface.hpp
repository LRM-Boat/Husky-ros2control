#pragma once

#include "a200/horizon_session.hpp"

#include <chrono>
#include <memory>
#include <string>
#include <limits>


#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace a200_ros2_control {

class A200HardwareInterface : public hardware_interface::SystemInterface {
public:
    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareComponentInterfaceParams& params) override;
    hardware_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State& previous_state) override;
    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State& previous_state) override;
    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State& previous_state) override;
    hardware_interface::CallbackReturn on_cleanup(
        const rclcpp_lifecycle::State& previous_state) override;
    hardware_interface::CallbackReturn on_shutdown(
        const rclcpp_lifecycle::State& previous_state) override;
    hardware_interface::CallbackReturn on_error(
        const rclcpp_lifecycle::State& previous_state) override;
    hardware_interface::return_type read(
        const rclcpp::Time& time, const rclcpp::Duration& period) override;
    hardware_interface::return_type write(
        const rclcpp::Time& time, const rclcpp::Duration& period) override;

private:
    void sendZero() noexcept;

    std::unique_ptr<a200::HorizonSession> session_;
    std::string port_ = "/dev/clearpath/prolific";
    bool enable_motion_ = false;
    bool encoder0_is_left_ = true;  // Must be verified physically.
    double max_output_percent_ = 20.0;


    double left_current_ =
        std::numeric_limits<double>::quiet_NaN();

    double right_current_ =
        std::numeric_limits<double>::quiet_NaN();

    using Clock = std::chrono::steady_clock;

    Clock::time_point next_encoder_request_{};
    Clock::time_point next_status_request_{};
    Clock::time_point activated_at_{};
};

} // namespace a200_ros2_control
