#include "morphflight_bridge/vector_pendulum_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>

namespace morphflight_bridge {

VectorPendulumNode::VectorPendulumNode()
    : Node("vector_pendulum_node") {

    declare_parameter("mjcf_path", "");
    declare_parameter("servo_tau", 0.05);
    declare_parameter("physics_dt", 0.001);
    declare_parameter("initial_theta", 0.0);

    servo_tau_ = get_parameter("servo_tau").as_double();
    physics_dt_ = get_parameter("physics_dt").as_double();

    std::string mjcf = get_parameter("mjcf_path").as_string();
    if (mjcf.empty()) {
        mjcf = ament_index_cpp::get_package_share_directory("morphflight_experiments")
               + "/models/vector_pendulum.xml";
    }

    const double initial_theta = get_parameter("initial_theta").as_double();
    backend_ = std::make_unique<morphflight::VectorPendulumMujocoBackend>(
        mjcf, servo_tau_, initial_theta);
    RCLCPP_INFO(get_logger(), "Initial pendulum angle: %.4f rad", initial_theta);

    state_pub_ = create_publisher<morphflight_msgs::msg::VectorPendulumState>(
        "/morphflight/vector_pendulum/state", 10);
    cmd_sub_ = create_subscription<morphflight_msgs::msg::ActuatorCommand>(
        "/morphflight/vector_pendulum/command", 10,
        std::bind(&VectorPendulumNode::onCommand, this, std::placeholders::_1));

    physics_timer_ = create_wall_timer(
        std::chrono::duration<double>(physics_dt_),
        std::bind(&VectorPendulumNode::physicsTick, this));
    publish_timer_ = create_wall_timer(
        std::chrono::milliseconds(20),
        std::bind(&VectorPendulumNode::publishState, this));

    RCLCPP_INFO(get_logger(), "VectorPendulumNode ready. MJCF=%s", mjcf.c_str());
}

void VectorPendulumNode::onCommand(
    const morphflight_msgs::msg::ActuatorCommand::SharedPtr msg) {
    last_cmd_.thrust_cmd = msg->thrust_cmd;
    last_cmd_.tilt_cmd   = msg->tilt_cmd;
}

void VectorPendulumNode::publishState() {
    auto m = backend_->getMorphologyState();
    auto a = backend_->getActuatorState();

    morphflight_msgs::msg::VectorPendulumState out;
    out.header.stamp = now();
    out.header.frame_id = "world";
    out.theta = m.pendulum_angle;
    out.theta_dot = m.pendulum_angular_velocity;
    out.alpha_cmd = last_cmd_.tilt_cmd;
    out.alpha_actual = a.tilt;
    out.thrust_cmd = last_cmd_.thrust_cmd;

    morphflight::Scalar Fx = 0.0, Fz = 0.0;
    morphflight::VectorPendulumMujocoBackend::decomposeThrust(
        a.thrust, a.tilt, Fx, Fz);
    out.fx = Fx;
    out.fz = Fz;

    state_pub_->publish(out);

}

void VectorPendulumNode::physicsTick() {
    static int diag_counter = 0;
    if (++diag_counter % 1000 == 0) {
        auto m = backend_->getMorphologyState();
        RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 1000,
            "sim_t=%.3f theta=%.6f theta_dot=%.6e tilt_cmd=%.4f tilt_act=%.4f",
            m.stamp / 1e9, m.pendulum_angle, m.pendulum_angular_velocity,
            last_cmd_.tilt_cmd, backend_->getTiltAngle());
    }
    //backend_->setActuatorCommand(last_cmd_);
    //backend_->step(physics_dt_);

    const auto now_t = std::chrono::steady_clock::now();

    // 首次调用初始化
    if (last_tick_time_.time_since_epoch().count() == 0) {
        last_tick_time_ = now_t;
        return;
    }

    // 计算自上次 tick 以来的实际 wall time
    double elapsed = std::chrono::duration<double>(now_t - last_tick_time_).count();
    last_tick_time_ = now_t;

    // 限制单次最大追赶量（防止长时间暂停后疯狂追赶）
    constexpr double kMaxCatchUp = 0.05;  // 50 ms
    if (elapsed > kMaxCatchUp) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
            "physicsTick lag %.3f s, clamping to %.3f s", elapsed, kMaxCatchUp);
        elapsed = kMaxCatchUp;
    }

    // 按实际流逝的 wall time 步进
    int n_steps = static_cast<int>(elapsed / physics_dt_);
    for (int i = 0; i < n_steps; ++i) {
        backend_->setActuatorCommand(last_cmd_);
        backend_->step(physics_dt_);
    }
}

}  // namespace morphflight_bridge

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<morphflight_bridge::VectorPendulumNode>());
    rclcpp::shutdown();
    return 0;
}
