#include <gtest/gtest.h>

#include "morphflight/physics_backend.hpp"

namespace morphflight {
namespace {

// Minimal stub backend to verify the interface can be implemented.
class DummyBackend : public PhysicsBackend {
public:
    void reset() override { reset_called = true; }
    void setActuatorCommand(const ActuatorCommand& c) override { last_cmd = c; }
    void step(Scalar dt) override { time += dt; }

    RobotState      getRobotState()      const override { return state; }
    ActuatorState   getActuatorState()   const override { return act; }
    MorphologyState getMorphologyState() const override { return morph; }

    bool            reset_called{false};
    ActuatorCommand last_cmd{};
    Scalar          time{0.0};
    RobotState      state{};
    ActuatorState   act{};
    MorphologyState morph{};
};

TEST(PhysicsBackendTest, CanImplementInterface) {
    DummyBackend b;
    b.reset();
    EXPECT_TRUE(b.reset_called);

    ActuatorCommand cmd;
    cmd.thrust_cmd = 5.0;
    cmd.tilt_cmd   = 0.1;
    b.setActuatorCommand(cmd);
    EXPECT_DOUBLE_EQ(b.last_cmd.thrust_cmd, 5.0);
    EXPECT_DOUBLE_EQ(b.last_cmd.tilt_cmd,   0.1);

    b.step(0.001);
    b.step(0.001);
    EXPECT_DOUBLE_EQ(b.time, 0.002);
}

TEST(PhysicsBackendTest, PolymorphicDispatch) {
    DummyBackend impl;
    PhysicsBackend* base = &impl;
    base->step(0.5);
    EXPECT_DOUBLE_EQ(impl.time, 0.5);
}

}  // namespace
}  // namespace morphflight