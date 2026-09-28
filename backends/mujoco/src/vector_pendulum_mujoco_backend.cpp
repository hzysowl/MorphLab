#include "morphflight_mujoco/vector_pendulum_mujoco_backend.hpp"

#include <mujoco/mujoco.h>

#include <cmath>
#include <cstring>
#include <stdexcept>

namespace morphflight {

VectorPendulumMujocoBackend::VectorPendulumMujocoBackend(
    const std::string& mjcf_path, Scalar servo_tau, Scalar initial_theta)
    : mjcf_path_(mjcf_path), servo_tau_(servo_tau),
      initial_theta_(initial_theta) {

    char error[1024] = {0};
    model_ = mj_loadXML(mjcf_path_.c_str(), nullptr, error, sizeof(error));
    if (!model_) {
        throw std::runtime_error("mj_loadXML failed: " + std::string(error));
    }
    data_ = mj_makeData(model_);
    if (!data_) {
        mj_deleteModel(model_);
        model_ = nullptr;
        throw std::runtime_error("mj_makeData failed");
    }
    reset();
}

VectorPendulumMujocoBackend::~VectorPendulumMujocoBackend() {
    if (data_)  mj_deleteData(data_);
    if (model_) mj_deleteModel(model_);
}

void VectorPendulumMujocoBackend::reset() {
    mj_resetData(model_, data_);
    data_->qpos[0] = initial_theta_;
    tilt_actual_ = 0.0;
    last_cmd_ = ActuatorCommand{};
    mj_forward(model_, data_);
}

void VectorPendulumMujocoBackend::setActuatorCommand(const ActuatorCommand& cmd) {
    last_cmd_ = cmd;
}

void VectorPendulumMujocoBackend::step(Scalar dt) {
    // 1. Servo first-order response
    const Scalar alpha_cmd = last_cmd_.tilt_cmd;
    const Scalar alpha_dot = (alpha_cmd - tilt_actual_) / servo_tau_;
    tilt_actual_ += alpha_dot * dt;

    // 2. Compute and apply thrust
    applyThrust();

    // 3. Advance physics
    mj_step(model_, data_);
}

void VectorPendulumMujocoBackend::applyThrust() {
    const Scalar T     = last_cmd_.thrust_cmd;
    const Scalar alpha = tilt_actual_;

    Scalar Fx = 0.0;
    Scalar Fz = 0.0;
    decomposeThrust(T, alpha, Fx, Fz);

    // Clear all applied forces
    std::memset(data_->xfrc_applied, 0,
                sizeof(Scalar) * 6 * static_cast<size_t>(model_->nbody));

    // Pendulum body is index 1 (index 0 is world)
    const int body_id = 1;
    data_->xfrc_applied[6 * body_id + 0] = Fx;
    data_->xfrc_applied[6 * body_id + 1] = 0.0;
    data_->xfrc_applied[6 * body_id + 2] = Fz;
    data_->xfrc_applied[6 * body_id + 3] = 0.0;
    data_->xfrc_applied[6 * body_id + 4] = 0.0;
    data_->xfrc_applied[6 * body_id + 5] = 0.0;
}

RobotState VectorPendulumMujocoBackend::getRobotState() const {
    RobotState s;
    s.stamp = static_cast<TimeStamp>(data_->time * 1e9);
    return s;
}

ActuatorState VectorPendulumMujocoBackend::getActuatorState() const {
    ActuatorState s;
    s.stamp  = static_cast<TimeStamp>(data_->time * 1e9);
    s.thrust = last_cmd_.thrust_cmd;
    s.tilt   = tilt_actual_;
    return s;
}

MorphologyState VectorPendulumMujocoBackend::getMorphologyState() const {
    MorphologyState m;
    m.stamp = static_cast<TimeStamp>(data_->time * 1e9);
    m.pendulum_angle            = data_->qpos[0];
    m.pendulum_angular_velocity = data_->qvel[0];
    return m;
}

}  // namespace morphflight

namespace morphflight {

std::pair<Scalar, Scalar>
VectorPendulumMujocoBackend::getJointLimit() const {
    // joint 0 => range at indices 0 and 1
    return {model_->jnt_range[0], model_->jnt_range[1]};
}

}  // namespace morphflight
