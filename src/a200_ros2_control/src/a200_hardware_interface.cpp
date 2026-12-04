#include "a200_ros2_control/a200_hardware_interface.hpp"

#include <algorithm>
#include <cmath>
#include <exception>
#include <limits>
#include <stdexcept>
#include <string>

#include "pluginlib/class_list_macros.hpp"

namespace a200_ros2_control {
namespace {
constexpr const char* LEFT = "left_track_joint";
constexpr const char* RIGHT = "right_track_joint";

std::string paramOr(const hardware_interface::HardwareInfo& info,
                    const std::string& key,
                    const std::string& fallback) {
    auto it = info.hardware_parameters.find(key);
    return it == info.hardware_parameters.end() ? fallback : it->second;
}
} // namespace

hardware_interface::CallbackReturn A200HardwareInterface::on_init(
    const hardware_interface::HardwareComponentInterfaceParams& params) {
    if (hardware_interface::SystemInterface::on_init(params) !=
        hardware_interface::CallbackReturn::SUCCESS) {
        return hardware_interface::CallbackReturn::ERROR;
    }

    try {
        port_ = paramOr(info_, "port", port_);
        enable_motion_ = paramOr(info_, "enable_motion", "false") == "true";
        encoder0_is_left_ = paramOr(info_, "encoder0_is_left", "true") == "true";
        max_output_percent_ = std::stod(paramOr(info_, "max_output_percent", "20"));
        if (!std::isfinite(max_output_percent_) || max_output_percent_ <= 0.0 ||
            max_output_percent_ > 100.0) {
            throw std::invalid_argument("max_output_percent must be in (0,100]");
        }
        if (info_.joints.size() != 2 ||
            info_.joints[0].name != LEFT || info_.joints[1].name != RIGHT) {
            throw std::invalid_argument("Expected left_track_joint and right_track_joint");
        }
        for (const auto& joint : info_.joints) {
            if (joint.command_interfaces.size() != 1 ||
                joint.command_interfaces[0].name != "output_percent" ||
                joint.state_interfaces.size() != 3 ||
                joint.state_interfaces[0].name != "encoder_travel" ||
                joint.state_interfaces[1].name != "encoder_speed" ||
                joint.state_interfaces[2].name != "current") {
                throw std::invalid_argument("Unexpected command/state interfaces on " + joint.name);
            }
        }
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "Hardware initialization failed: %s", e.what());
        return hardware_interface::CallbackReturn::ERROR;
    }

    RCLCPP_INFO(get_logger(), "A200 Horizon device: %s; enable_motion=%s",
                port_.c_str(), enable_motion_ ? "true" : "false");
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn A200HardwareInterface::on_configure(
    const rclcpp_lifecycle::State&) {
    try {
        set_command(std::string(LEFT) + "/output_percent", 0.0);
        set_command(std::string(RIGHT) + "/output_percent", 0.0);
        for (const auto* joint : {LEFT, RIGHT}) {
            set_state(std::string(joint) + "/encoder_travel", 0.0);
            set_state(std::string(joint) + "/encoder_speed", 0.0);
        }

        left_current_ = std::numeric_limits<double>::quiet_NaN();
        right_current_ = std::numeric_limits<double>::quiet_NaN();
        set_state(std::string(LEFT) + "/current", left_current_);
        set_state(std::string(RIGHT) + "/current", right_current_);

        session_ = std::make_unique<a200::HorizonSession>(port_);
        session_->connect();
        if (!session_->echo(1000)) {
            throw std::runtime_error("Horizon Echo did not complete");
        }
        session_->setDifferentialOutput(0.0, 0.0);

        activated_at_ = Clock::now();
        next_encoder_request_ = activated_at_ + std::chrono::milliseconds(100);
        next_status_request_ = activated_at_ + std::chrono::milliseconds(100);

        session_->requestEncoders();

        RCLCPP_INFO(get_logger(), "Horizon connected; Echo OK");
        return hardware_interface::CallbackReturn::SUCCESS;
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "Configuration failed: %s", e.what());
        sendZero();
        if (session_) session_->disconnect();
        session_.reset();
        return hardware_interface::CallbackReturn::ERROR;
    }
}

hardware_interface::CallbackReturn A200HardwareInterface::on_activate(
    const rclcpp_lifecycle::State&) {
    if (!session_ || !session_->isConnected()) {
        RCLCPP_ERROR(get_logger(), "HorizonSession is not connected");
        return hardware_interface::CallbackReturn::ERROR;
    }
    set_command(std::string(LEFT) + "/output_percent", 0.0);
    set_command(std::string(RIGHT) + "/output_percent", 0.0);
    sendZero();
    activated_at_ = Clock::now();

    next_encoder_request_ = activated_at_;
    next_status_request_ = activated_at_;
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn A200HardwareInterface::on_deactivate(
    const rclcpp_lifecycle::State&) {
    sendZero();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn A200HardwareInterface::on_cleanup(
    const rclcpp_lifecycle::State&) {
    sendZero();
    if (session_) session_->disconnect();
    session_.reset();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn A200HardwareInterface::on_shutdown(
    const rclcpp_lifecycle::State&) {
    sendZero();
    if (session_) session_->disconnect();
    session_.reset();
    return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn A200HardwareInterface::on_error(
    const rclcpp_lifecycle::State&) {
    sendZero();
    if (session_) session_->disconnect();
    session_.reset();
    return hardware_interface::CallbackReturn::SUCCESS;
}

void A200HardwareInterface::sendZero() noexcept {
    if (session_ && session_->isConnected()) {
        try {
            session_->setDifferentialOutput(0.0, 0.0);
        } catch (...) {
            // A failed serial transport cannot guarantee a hardware stop.
        }
    }
}

hardware_interface::return_type A200HardwareInterface::read(
    const rclcpp::Time&, const rclcpp::Duration&) {
    if (!session_ || !session_->isConnected()) {
        return hardware_interface::return_type::ERROR;
    }

    try {
        const auto now = Clock::now();

        // Request encoders at 10 Hz. Responses are received asynchronously.
        if (now >= next_encoder_request_) {
            session_->requestEncoders();
            next_encoder_request_ = now + std::chrono::milliseconds(100);
        }

        // Request Horizon System Status (including currents) at 10 Hz.
        if (now >= next_status_request_) {
            session_->requestSystemStatus();
            next_status_request_ = now + std::chrono::milliseconds(100);
        }

        // Current channels: I[1] = left drive, I[2] = right drive.
        // These readings are not yet verified as motor armature currents.
        const auto status = session_->getLatestSystemStatus();
        const auto status_now = Clock::now();
        if (status && status->currents.size() >= 3 &&
            status_now - status->received_at < std::chrono::milliseconds(500)) {
            left_current_ = status->currents[1];
            right_current_ = status->currents[2];

            // Report a zero returned by the decoded Horizon telemetry.
            // Throttle to keep logging from blocking the control loop.
            if (left_current_ == 0.0 || right_current_ == 0.0) {
                const auto age_ms =
                    std::chrono::duration_cast<std::chrono::milliseconds>(
                        status_now - status->received_at).count();

                RCLCPP_WARN_THROTTLE(
                    get_logger(), *get_node()->get_clock(), 1000,
                    "ZERO CURRENT FROM HORIZON: age=%lld ms | "
                    "I[0]=%.2f A | I[1]=%.2f A | I[2]=%.2f A",
                    static_cast<long long>(age_ms),
                    status->currents[0],
                    status->currents[1],
                    status->currents[2]);
            }
        } else {
            // Do not replace missing or stale measurements with zero.
            left_current_ = std::numeric_limits<double>::quiet_NaN();
            right_current_ = std::numeric_limits<double>::quiet_NaN();
        }

        set_state(std::string(LEFT) + "/current", left_current_);
        set_state(std::string(RIGHT) + "/current", right_current_);

        // Encoder telemetry is necessary for the existing safety checks.
        const auto sample = session_->getLatestEncoders();
        if (sample) {
            if (sample->values.size() != 2 ||
                Clock::now() - sample->received_at > std::chrono::seconds(1)) {
                RCLCPP_ERROR(get_logger(), "Invalid or stale encoder telemetry");
                sendZero();
                return hardware_interface::return_type::ERROR;
            }

            const auto& left = sample->values[encoder0_is_left_ ? 0 : 1];
            const auto& right = sample->values[encoder0_is_left_ ? 1 : 0];

            set_state(std::string(LEFT) + "/encoder_travel", left.travel);
            set_state(std::string(LEFT) + "/encoder_speed", left.speed);
            set_state(std::string(RIGHT) + "/encoder_travel", right.travel);
            set_state(std::string(RIGHT) + "/encoder_speed", right.speed);

            const auto age_ms =
                std::chrono::duration_cast<std::chrono::milliseconds>(
                    Clock::now() - sample->received_at).count();

            RCLCPP_INFO_THROTTLE(
                get_logger(), *get_node()->get_clock(), 1000,
                "Encoders: age=%lld ms | "
                "LEFT: travel=%.4f, speed=%.4f | "
                "RIGHT: travel=%.4f, speed=%.4f",
                static_cast<long long>(age_ms),
                left.travel, left.speed, right.travel, right.speed);
        } else if (Clock::now() - activated_at_ > std::chrono::seconds(1)) {
            RCLCPP_ERROR(get_logger(), "No encoder telemetry received");
            sendZero();
            return hardware_interface::return_type::ERROR;
        }
    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "Horizon read error: %s", e.what());
        sendZero();
        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
}

hardware_interface::return_type A200HardwareInterface::write(
    const rclcpp::Time&, const rclcpp::Duration&) {

    if (!session_ || !session_->isConnected()) {
        return hardware_interface::return_type::ERROR;
    }

    try {
        // Получаем команды от ROS 2 Control
        double left = get_command(std::string(LEFT) + "/output_percent");
        double right = get_command(std::string(RIGHT) + "/output_percent");

        // Проверяем корректность команд
        if (!std::isfinite(left) || !std::isfinite(right)) {
            throw std::runtime_error("Non-finite output command");
        }

        // Диагностика входящих команд от ROS 2
        RCLCPP_INFO_THROTTLE(
            get_logger(),
            *get_node()->get_clock(),
            1000,
            "ROS command received: LEFT=%.2f%% RIGHT=%.2f%%",
            left,
            right
        );

        // Проверяем разрешение движения
        if (!enable_motion_) {
            left = 0.0;
            right = 0.0;
        } else {
            left = std::clamp(left, -max_output_percent_, max_output_percent_);
            right = std::clamp(right, -max_output_percent_, max_output_percent_);
        }

        // Диагностика фактически отправляемых команд
        RCLCPP_INFO_THROTTLE(
            get_logger(),
            *get_node()->get_clock(),
            1000,
            "Horizon output: LEFT=%.2f%% RIGHT=%.2f%%",
            left,
            right
        );

        // Передаём команду в библиотеку Horizon
        session_->setDifferentialOutput(left, right);

    } catch (const std::exception& e) {
        RCLCPP_ERROR(get_logger(), "Horizon write error: %s", e.what());
        sendZero();
        return hardware_interface::return_type::ERROR;
    }

    return hardware_interface::return_type::OK;
}







} // namespace a200_ros2_control

PLUGINLIB_EXPORT_CLASS(a200_ros2_control::A200HardwareInterface,
                       hardware_interface::SystemInterface)
