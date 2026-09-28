#pragma once

#include <array>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>

#include "morphflight_msgs/msg/vector_pendulum_state.hpp"
#include "morphflight_mujoco/cartpole_mujoco_backend.hpp"

namespace morphflight_bridge {

class CartPoleNode : public rclcpp::Node {
public:
    CartPoleNode();

private:
    void physicsTick();
    void publishState();

    std::unique_ptr<morphflight::CartPoleMujocoBackend> backend_;

    rclcpp::Publisher<morphflight_msgs::msg::VectorPendulumState>::SharedPtr state_pub_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::TimerBase::SharedPtr publish_timer_;
    // LQR gain for the linearized cart-pole around upright.
    // Computed offline with scipy (Q=diag(10,1,100,10), R=1).
    // Order: [cart_x, cart_x_dot, theta, theta_dot]
    std::array<double, 4> K_ = {-3.16, -4.48, 20.66, 4.53};

    double physics_dt_{0.005};
    double initial_theta_{0.2};
};

}  // namespace morphflight_bridge
