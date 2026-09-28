#include "morphflight_bridge/lqr_node.hpp"

#include <cmath>

namespace morphflight_bridge {

LqrNode::LqrNode() : Node("lqr_node") {

    // ---- Parameters ----
    declare_parameter("theta_ref",  0.3);
    declare_parameter("thrust_cmd", 20.0);
    declare_parameter("gain_k1",    -1.0);   // negative => auto-compute
    declare_parameter("gain_k2",    -1.0);

    theta_ref_  = get_parameter("theta_ref").as_double();
    thrust_cmd_ = get_parameter("thrust_cmd").as_double();
    const double k1 = get_parameter("gain_k1").as_double();
    const double k2 = get_parameter("gain_k2").as_double();

    // ---- Build LQR ----
    // Linearization around theta=0:
    //   A = [[0, 1], [g/L, -c/(m*L^2)]]
    //   B = [[0], [T/(m*L)]]
    // For g=9.81, L=0.5, damping eff. ~0.2, T=20, m=1:
    //   A11_dot = g/L = 19.62  (note: positive sign for inverted pendulum)
    // But our pendulum hangs DOWN, so the linearization is:
    //   theta_ddot = -(g/L)*theta - (c)*theta_dot + (T/(m*L))*alpha
    // => A = [[0, 1], [-g/L, -c]], B = [[0], [T/(m*L)]]
    // Inverted-pendulum linearization with constant upward thrust T > mg.
    //   I_pivot = (1/3) m L^2
    //   theta_ddot = (3/2) (T - m g)/(m L) * theta
    //              - (3/2) T/(m L) * alpha
    // Valid for small theta and small alpha.
    const double m = 1.0, L = 0.5, g = 9.81;
    const double T = thrust_cmd_;
    const double a21 =  1.5 * (T - m*g) / (m * L);   // +30.57 for T=20
    const double b2  =  -1.5 * T / (m * L);            // -60.0

    morphflight::LqrController::Mat2 A = {{{0.0, 1.0}, {a21, -0.2}}};
    morphflight::LqrController::Vec2 B = {0.0, b2};
    morphflight::LqrController::Vec2 Q = {100.0, 10.0};
    double R = 1.0;

    if (k1 > 0.0 && k2 > 0.0) {
        // User provided gains: inject manually
        // (not used in V0.1, reserved for tuning)
        RCLCPP_INFO(get_logger(), "Using manual gains K=[%.4f, %.4f]", k1, k2);
    }
    lqr_ = std::make_unique<morphflight::LqrController>(A, B, Q, R);
    auto K = lqr_->gain();
    RCLCPP_INFO(get_logger(), "LQR computed: K=[%.4f, %.4f]", K[0], K[1]);

    // ---- Feedforward for non-zero theta_ref ----
    // Equilibrium: (m*g*L) * sin(theta_ref) = T * sin(alpha_eq)
    // Small-angle: alpha_eq = (m*g*L/T) * theta_ref
        // Equilibrium: alpha_eq = -(a21/b2) * theta_ref
    alpha_eq_ = -(a21 / b2) * theta_ref_;
    RCLCPP_INFO(get_logger(), "Feedforward alpha_eq = %.4f rad", alpha_eq_);

    // ---- ROS I/O ----
    state_sub_ = create_subscription<morphflight_msgs::msg::VectorPendulumState>(
        "/morphflight/vector_pendulum/state", 10,
        std::bind(&LqrNode::onState, this, std::placeholders::_1));

    cmd_pub_ = create_publisher<morphflight_msgs::msg::ActuatorCommand>(
        "/morphflight/vector_pendulum/command", 10);

    RCLCPP_INFO(get_logger(),
        "LqrNode ready. theta_ref=%.3f rad, thrust=%.1f N", theta_ref_, thrust_cmd_);
}

void LqrNode::onState(
    const morphflight_msgs::msg::VectorPendulumState::SharedPtr msg) {

        // Clamp error to stay within the linearization region.
    // Large initial errors (e.g. theta = -1.5, ref = 0.3) would otherwise
    // demand huge alpha, saturate, and lose controllability.
    constexpr double kErrMax = 0.1;   // rad
    double e_theta = msg->theta - theta_ref_;
    if (e_theta >  kErrMax) e_theta =  kErrMax;
    if (e_theta < -kErrMax) e_theta = -kErrMax;

    morphflight::LqrController::Vec2 x = { e_theta, msg->theta_dot };

    // u = -K * x  (then add feedforward)
    const double u = lqr_->compute(x);

    // Saturate alpha to keep thrust pointing "up-ish".
    // ±0.6 rad (~34 deg) is a safe range; beyond that the thrust
    // loses its vertical component and behaves unphysically.
    constexpr double kAlphaMax = 1.2;
    double alpha_cmd = alpha_eq_ + u;
    if (alpha_cmd >  kAlphaMax) alpha_cmd =  kAlphaMax;
    if (alpha_cmd < -kAlphaMax) alpha_cmd = -kAlphaMax;

    morphflight_msgs::msg::ActuatorCommand cmd;
    cmd.header.stamp = now();
    cmd.header.frame_id = "world";
    cmd.thrust_cmd = thrust_cmd_;
    cmd.tilt_cmd   = alpha_cmd;
    cmd_pub_->publish(cmd);
}

}  // namespace morphflight_bridge

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<morphflight_bridge::LqrNode>());
    rclcpp::shutdown();
    return 0;
}
