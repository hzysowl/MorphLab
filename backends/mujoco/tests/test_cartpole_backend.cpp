#include <gtest/gtest.h>

#include <cmath>
#include <memory>
#include <string>

#include "morphflight_mujoco/cartpole_mujoco_backend.hpp"

using namespace morphflight;

#ifndef TEST_DATA_DIR
#error "TEST_DATA_DIR must be defined by CMake"
#endif

static std::string mjcfPath() {
    return std::string(TEST_DATA_DIR) + "/cartpole.xml";
}

class CartPoleBackendTest : public ::testing::Test {
protected:
    void SetUp() override {
        backend_ = std::make_unique<CartPoleMujocoBackend>(mjcfPath(), 0.0);
    }
    std::unique_ptr<CartPoleMujocoBackend> backend_;
};

TEST_F(CartPoleBackendTest, LoadsModel) {
    EXPECT_NE(backend_, nullptr);
}

TEST_F(CartPoleBackendTest, InitialThetaIsZero) {
    auto m = backend_->getMorphologyState();
    EXPECT_NEAR(m.pendulum_angle, 0.0, 1e-9);
    EXPECT_NEAR(m.pendulum_angular_velocity, 0.0, 1e-9);
}

TEST_F(CartPoleBackendTest, InitialThetaCanBeSet) {
    CartPoleMujocoBackend b(mjcfPath(), 0.2);
    auto m = b.getMorphologyState();
    EXPECT_NEAR(m.pendulum_angle, 0.2, 1e-6);
}

TEST_F(CartPoleBackendTest, ZeroForceKeepsCartStill) {
    ActuatorCommand cmd;
    cmd.thrust_cmd = 0.0;
    backend_->setActuatorCommand(cmd);
    for (int i = 0; i < 100; ++i) backend_->step(0.005);
    auto s = backend_->getRobotState();
    EXPECT_NEAR(s.position[0], 0.0, 1e-6);
}

TEST_F(CartPoleBackendTest, PositiveForceMovesCartRight) {
    ActuatorCommand cmd;
    cmd.thrust_cmd = 10.0;
    backend_->setActuatorCommand(cmd);
    for (int i = 0; i < 200; ++i) backend_->step(0.005);
    auto s = backend_->getRobotState();
    EXPECT_GT(s.position[0], 0.0);
}

TEST_F(CartPoleBackendTest, ResetReturnsToInitial) {
    ActuatorCommand cmd;
    cmd.thrust_cmd = 20.0;
    backend_->setActuatorCommand(cmd);
    for (int i = 0; i < 200; ++i) backend_->step(0.005);
    backend_->reset();
    auto m = backend_->getMorphologyState();
    auto s = backend_->getRobotState();
    EXPECT_NEAR(m.pendulum_angle, 0.0, 1e-9);
    EXPECT_NEAR(s.position[0],    0.0, 1e-9);
    EXPECT_NEAR(backend_->getAppliedForce(), 0.0, 1e-9);
}

TEST_F(CartPoleBackendTest, AppliedForceIsEchoed) {
    ActuatorCommand cmd;
    cmd.thrust_cmd = 7.5;
    backend_->setActuatorCommand(cmd);
    backend_->step(0.005);
    auto a = backend_->getActuatorState();
    EXPECT_NEAR(a.thrust, 7.5, 1e-9);
}

TEST_F(CartPoleBackendTest, UncontrolledPoleFalls) {
    CartPoleMujocoBackend b(mjcfPath(), 0.1);
    ActuatorCommand cmd;
    cmd.thrust_cmd = 0.0;
    b.setActuatorCommand(cmd);
    for (int i = 0; i < 400; ++i) b.step(0.005);
    auto m = b.getMorphologyState();
    EXPECT_GT(std::abs(m.pendulum_angle), 0.1);
}
