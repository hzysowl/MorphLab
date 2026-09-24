#pragma once

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/header.hpp>

#include "morphflight_msgs/msg/actuator_command.hpp"
#include "morphflight_msgs/msg/vector_pendulum_state.hpp"
#include "morphflight_mujoco/vector_pendulum_mujoco_backend.hpp"

namespace morphflight_bridge {

class VectorPendulumNode : public rclcpp::Node {
public:
    VectorPendulumNode();

private:
    void physicsTick();
    void publishState();
    void onCommand(const morphflight_msgs::msg::ActuatorCommand::SharedPtr msg);

    std::unique_ptr<morphflight::VectorPendulumMujocoBackend> backend_;

    rclcpp::Publisher<morphflight_msgs::msg::VectorPendulumState>::SharedPtr state_pub_;
    rclcpp::Subscription<morphflight_msgs::msg::ActuatorCommand>::SharedPtr cmd_sub_;
    rclcpp::TimerBase::SharedPtr physics_timer_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

    std::chrono::steady_clock::time_point last_tick_time_;

    morphflight::ActuatorCommand last_cmd_;
    double physics_dt_{0.001};   // 1 kHz
    double servo_tau_{0.05};
};

}  // namespace morphflight_bridge