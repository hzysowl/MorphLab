#include "morphflight_mujoco/cartpole_mujoco_backend.hpp"

#include <mujoco/mujoco.h>

#include <cstring>
#include <stdexcept>

namespace morphflight {

CartPoleMujocoBackend::CartPoleMujocoBackend(
    const std::string& mjcf_path, Scalar initial_theta)
    : mjcf_path_(mjcf_path), initial_theta_(initial_theta) {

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

CartPoleMujocoBackend::~CartPoleMujocoBackend() {
    if (data_)  mj_deleteData(data_);
    if (model_) mj_deleteModel(model_);
}

void CartPoleMujocoBackend::reset() {
    mj_resetData(model_, data_);
    data_->qpos[1] = initial_theta_;
    applied_force_ = 0.0;
    last_cmd_ = ActuatorCommand{};
    mj_forward(model_, data_);
}

void CartPoleMujocoBackend::setActuatorCommand(const ActuatorCommand& cmd) {
    last_cmd_ = cmd;
}

void CartPoleMujocoBackend::step(Scalar dt) {
    // dt is accepted for interface compatibility; MuJoCo uses its own
    // model timestep from the XML. We ignore dt and call mj_step once.
    (void)dt;

    applied_force_ = last_cmd_.thrust_cmd;
    data_->ctrl[0] = applied_force_;

    mj_step(model_, data_);
}

RobotState CartPoleMujocoBackend::getRobotState() const {
    RobotState s;
    s.stamp = static_cast<TimeStamp>(data_->time * 1e9);
    s.position[0]          = data_->qpos[0];
    s.linear_velocity[0]   = data_->qvel[0];
    return s;
}

ActuatorState CartPoleMujocoBackend::getActuatorState() const {
    ActuatorState s;
    s.stamp  = static_cast<TimeStamp>(data_->time * 1e9);
    s.thrust = applied_force_;
    s.tilt   = 0.0;   // unused for cart-pole
    return s;
}

MorphologyState CartPoleMujocoBackend::getMorphologyState() const {
    MorphologyState m;
    m.stamp = static_cast<TimeStamp>(data_->time * 1e9);
    m.pendulum_angle            = data_->qpos[1];
    m.pendulum_angular_velocity = data_->qvel[1];
    return m;
}

}  // namespace morphflight
