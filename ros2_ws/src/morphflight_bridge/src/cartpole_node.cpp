#include "morphflight_bridge/cartpole_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <algorithm>

namespace morphflight_bridge {

CartPoleNode::CartPoleNode() : Node("cartpole_node") {

    declare_parameter("mjcf_path", "");
    declare_parameter("initial_theta", 0.2);
    declare_parameter("physics_dt", 0.005);
    declare_parameter("noise_std_theta", 0.0);
    declare_parameter("noise_std_theta_dot", 0.0);

    initial_theta_ = get_parameter("initial_theta").as_double();
    physics_dt_    = get_parameter("physics_dt").as_double();
    noise_std_theta_     = get_parameter("noise_std_theta").as_double();
    noise_std_theta_dot_ = get_parameter("noise_std_theta_dot").as_double();

    std::string mjcf = get_parameter("mjcf_path").as_string();
    if (mjcf.empty()) {
        mjcf = ament_index_cpp::get_package_share_directory("morphflight_experiments")
               + "/models/cartpole.xml";
    }

    backend_ = std::make_unique<morphflight::CartPoleMujocoBackend>(
        mjcf, initial_theta_);

    state_pub_ = create_publisher<morphflight_msgs::msg::VectorPendulumState>(
        "/cartpole/state", 10);

    timer_ = create_wall_timer(
        std::chrono::duration<double>(physics_dt_),
        std::bind(&CartPoleNode::physicsTick, this));

    publish_timer_ = create_wall_timer(
        std::chrono::milliseconds(10),
        std::bind(&CartPoleNode::publishState, this));

    RCLCPP_INFO(get_logger(),
        "CartPoleNode ready. MJCF=%s, theta0=%.3f rad",
        mjcf.c_str(), initial_theta_);
    RCLCPP_INFO(get_logger(),
        "LQR K = [%.2f, %.2f, %.2f, %.2f]",
        K_[0], K_[1], K_[2], K_[3]);
    RCLCPP_INFO(get_logger(), "Sensor noise: theta=%.4f, theta_dot=%.4f",
        noise_std_theta_, noise_std_theta_dot_);        
}

void CartPoleNode::physicsTick() {
    // Read current state
    auto s = backend_->getRobotState();
    auto m = backend_->getMorphologyState();

    double theta_meas     = m.pendulum_angle
                          + noise_std_theta_ * normal_(rng_);
    double theta_dot_meas = m.pendulum_angular_velocity
                          + noise_std_theta_dot_ * normal_(rng_);

    double x[4] = { s.position[0], s.linear_velocity[0],
                    theta_meas, theta_dot_meas };
    //double u = -(K_[0]*x[0] + K_[1]*x[1] + K_[2]*x[2] + K_[3]*x[3]);
    // Hand-tuned PD (temporary, until LQR is re-identified for the
    // MuJoCo distributed-mass model)
    const double theta     = x[2];
    const double theta_dot = x[3];

    // Step 1: pure pole control (no cart feedback yet).
    // If theta converges, control direction is correct.
    // Cart will drift away -- that's expected for now.
        // Add cart feedback slowly. Start small to avoid destabilizing theta.
    // Cascade control:
    //   outer loop: cart position -> theta reference
    //   inner loop: theta PD -> force
    // --- Outer loop: cart position -> theta reference ---
    // Saturate theta_ref! Otherwise large cart_x forces absurd targets
    // like theta_ref = -2 rad, which destroys the inner loop.
    const double kx_cart = 0.08;    // was 0.3, much softer
    const double kv_cart = 0.25;    // was 0.6, more damping per unit pos
    double theta_ref = -kx_cart * x[0] - kv_cart * x[1];

    constexpr double kThetaRefMax = 0.15;   // rad (~8.6 deg)
    if (theta_ref >  kThetaRefMax) theta_ref =  kThetaRefMax;
    if (theta_ref < -kThetaRefMax) theta_ref = -kThetaRefMax;

    // --- Inner loop: theta PD -> force ---
    const double kp_theta = 60.0;
    const double kd_theta = 12.0;
    double u = kp_theta * (theta - theta_ref) + kd_theta * theta_dot;
    // Clamp to actuator range [-50, 50]
    u = std::max(-100.0, std::min(100.0, u));

    // Send command
    morphflight::ActuatorCommand cmd;
    cmd.thrust_cmd = u;
    backend_->setActuatorCommand(cmd);

    // Step physics
    backend_->step(physics_dt_);

    static int diag = 0;
    if (++diag % 200 == 0) {
        RCLCPP_INFO(get_logger(),
            "t=%.2f theta=%+.4f theta_dot=%+.4f u=%+.3f",
            backend_->getMorphologyState().stamp / 1e9,
            m.pendulum_angle, m.pendulum_angular_velocity, u);
    }
}

void CartPoleNode::publishState() {
    auto s = backend_->getRobotState();
    auto m = backend_->getMorphologyState();

    morphflight_msgs::msg::VectorPendulumState out;
    out.header.stamp = now();
    out.header.frame_id = "world";
    out.theta     = m.pendulum_angle;
    out.theta_dot = m.pendulum_angular_velocity;
    out.alpha_cmd = 0.0;
    out.alpha_actual = 0.0;
    out.thrust_cmd = backend_->getAppliedForce();
    out.fx = s.position[0];          // reuse fx for cart_x
    out.fz = s.linear_velocity[0];   // reuse fz for cart_x_dot

    state_pub_->publish(out);
}

}  // namespace morphflight_bridge

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<morphflight_bridge::CartPoleNode>();

    // Publish state at 100 Hz using a separate thread
    // (simple approach: piggyback on physicsTick by using a second timer)
    // For simplicity here we just spin.
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
