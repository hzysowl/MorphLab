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

// ---- Step 6 additions ----

TEST_F(VectorPendulumBackendTest, JointLimitIsPlusMinus90Deg) {
    auto lim = backend_->getJointLimit();
    EXPECT_NEAR(lim.first,  -1.5708, 1e-4);
    EXPECT_NEAR(lim.second,  1.5708, 1e-4);
}

TEST_F(VectorPendulumBackendTest, PendulumCannotExceedLimit) {
    ActuatorCommand cmd;
    cmd.thrust_cmd = 50.0;
    cmd.tilt_cmd   = 0.5;
    backend_->setActuatorCommand(cmd);
        Scalar max_abs = 0.0;
    for (int i = 0; i < 5000; ++i) {
        backend_->step(0.001);
        const Scalar a = backend_->getMorphologyState().pendulum_angle;
        if (std::abs(a) > max_abs) max_abs = std::abs(a);
    }
    const Scalar final_a = backend_->getMorphologyState().pendulum_angle;

    // Steady-state: soft constraint keeps the joint near the limit.
    EXPECT_LE(std::abs(final_a), 1.5708 + 0.05);

    // Transient: strong thrust causes some penetration, but bounded.
    EXPECT_LT(max_abs, 1.5708 + 0.20);
}

TEST_F(VectorPendulumBackendTest, ZeroThrustWithDampingDecays) {
    ActuatorCommand kick;
    kick.thrust_cmd = 30.0;
    kick.tilt_cmd   = 0.4;
    backend_->setActuatorCommand(kick);
    for (int i = 0; i < 300; ++i) backend_->step(0.001);

    ActuatorCommand idle;
    idle.thrust_cmd = 0.0;
    idle.tilt_cmd   = 0.0;
    backend_->setActuatorCommand(idle);

    auto e0 = std::abs(backend_->getMorphologyState().pendulum_angular_velocity);
    for (int i = 0; i < 3000; ++i) backend_->step(0.001);
    auto e1 = std::abs(backend_->getMorphologyState().pendulum_angular_velocity);
    EXPECT_LT(e1, e0);
}
