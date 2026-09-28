#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "morphflight/controllers/lqr_controller.hpp"
#include "morphflight_msgs/msg/actuator_command.hpp"
#include "morphflight_msgs/msg/vector_pendulum_state.hpp"

namespace morphflight_bridge {

class LqrNode : public rclcpp::Node {
public:
    LqrNode();

private:
    void onState(const morphflight_msgs::msg::VectorPendulumState::SharedPtr msg);

    std::unique_ptr<morphflight::LqrController> lqr_;

    rclcpp::Subscription<morphflight_msgs::msg::VectorPendulumState>::SharedPtr state_sub_;
    rclcpp::Publisher<morphflight_msgs::msg::ActuatorCommand>::SharedPtr cmd_pub_;

    double theta_ref_{0.3};
    double thrust_cmd_{20.0};
    double alpha_eq_{0.0};
};

}  // namespace morphflight_bridge
