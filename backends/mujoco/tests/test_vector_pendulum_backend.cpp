#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>

#include "morphflight_mujoco/vector_pendulum_mujoco_backend.hpp"

using namespace morphflight;

#ifndef TEST_DATA_DIR
#error "TEST_DATA_DIR must be defined by CMake"
#endif

static std::string mjcfPath() {
    return std::string(TEST_DATA_DIR) + "/vector_pendulum.xml";
}

class VectorPendulumBackendTest : public ::testing::Test {
protected:
    void SetUp() override {
        backend_ = std::make_unique<VectorPendulumMujocoBackend>(mjcfPath(), 0.05);
    }
    std::unique_ptr<VectorPendulumMujocoBackend> backend_;
};

TEST_F(VectorPendulumBackendTest, LoadsModel) {
    EXPECT_NE(backend_, nullptr);
}

TEST_F(VectorPendulumBackendTest, InitialStateIsHangingDown) {
    auto m = backend_->getMorphologyState();
    EXPECT_NEAR(m.pendulum_angle, 0.0, 1e-6);
    EXPECT_NEAR(m.pendulum_angular_velocity, 0.0, 1e-6);
}

TEST_F(VectorPendulumBackendTest, ServoFirstOrderResponseReachesTarget) {
    ActuatorCommand cmd;
    cmd.thrust_cmd = 0.0;
    cmd.tilt_cmd   = 0.1;
    backend_->setActuatorCommand(cmd);

    // 10 * tau = 0.5 s = 500 steps of 1 ms
    for (int i = 0; i < 500; ++i) backend_->step(0.001);

    EXPECT_NEAR(backend_->getTiltAngle(), 0.1, 1e-3);
}

TEST_F(VectorPendulumBackendTest, VerticalThrustKeepsPendulumAtRest) {
    ActuatorCommand cmd;
    cmd.thrust_cmd = 5.0;
    cmd.tilt_cmd   = 0.0;
    backend_->setActuatorCommand(cmd);

    for (int i = 0; i < 1000; ++i) backend_->step(0.001);

    auto m = backend_->getMorphologyState();
    EXPECT_NEAR(m.pendulum_angle, 0.0, 1e-6);
}

TEST_F(VectorPendulumBackendTest, TiltedThrustCausesPendulumMotion) {
    ActuatorCommand cmd;
    cmd.thrust_cmd = 20.0;
    cmd.tilt_cmd   = 0.2;
    backend_->setActuatorCommand(cmd);

    for (int i = 0; i < 1000; ++i) backend_->step(0.001);

    auto m = backend_->getMorphologyState();
    EXPECT_GT(std::abs(m.pendulum_angle), 0.01);
}

TEST_F(VectorPendulumBackendTest, ResetReturnsToInitialState) {
    ActuatorCommand cmd;
    cmd.thrust_cmd = 20.0;
    cmd.tilt_cmd   = 0.3;
    backend_->setActuatorCommand(cmd);
    for (int i = 0; i < 500; ++i) backend_->step(0.001);

    backend_->reset();

    auto m = backend_->getMorphologyState();
    EXPECT_NEAR(m.pendulum_angle, 0.0, 1e-6);
    EXPECT_NEAR(backend_->getTiltAngle(), 0.0, 1e-9);
}

TEST(ForceDecompositionTest, ZeroAlphaIsAllVertical) {
    Scalar Fx = 0.0, Fz = 0.0;
    VectorPendulumMujocoBackend::decomposeThrust(10.0, 0.0, Fx, Fz);
    EXPECT_NEAR(Fx, 0.0, 1e-9);
    EXPECT_NEAR(Fz, 10.0, 1e-9);
}

TEST(ForceDecompositionTest, HalfPiAlphaIsAllHorizontal) {
    Scalar Fx = 0.0, Fz = 0.0;
    VectorPendulumMujocoBackend::decomposeThrust(10.0, M_PI / 2.0, Fx, Fz);
    EXPECT_NEAR(Fx, 10.0, 1e-9);
    EXPECT_NEAR(Fz, 0.0,  1e-9);
}
