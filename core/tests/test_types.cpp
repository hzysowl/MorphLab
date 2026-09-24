#include <gtest/gtest.h>

#include "morphflight/actuator_command.hpp"
#include "morphflight/desired_wrench.hpp"
#include "morphflight/robot_state.hpp"

namespace morphflight {
namespace {

TEST(RobotStateTest, DefaultIsIdentityAtOrigin) {
    RobotState s;
    EXPECT_EQ(s.stamp, 0);
    EXPECT_DOUBLE_EQ(s.position[0], 0.0);
    EXPECT_DOUBLE_EQ(s.position[1], 0.0);
    EXPECT_DOUBLE_EQ(s.position[2], 0.0);
    EXPECT_DOUBLE_EQ(s.orientation[0], 1.0);  // w
    EXPECT_DOUBLE_EQ(s.orientation[1], 0.0);
    EXPECT_DOUBLE_EQ(s.orientation[2], 0.0);
    EXPECT_DOUBLE_EQ(s.orientation[3], 0.0);
}

TEST(ActuatorCommandTest, DefaultIsZero) {
    ActuatorCommand cmd;
    EXPECT_DOUBLE_EQ(cmd.thrust_cmd, 0.0);
    EXPECT_DOUBLE_EQ(cmd.tilt_cmd, 0.0);
}

TEST(DesiredWrenchTest, DefaultIsZero) {
    DesiredWrench w;
    EXPECT_DOUBLE_EQ(w.force[0], 0.0);
    EXPECT_DOUBLE_EQ(w.torque[0], 0.0);
}

TEST(TypeTraitsTest, ScalarIsDouble) {
    static_assert(std::is_same<Scalar, double>::value, "Scalar must be double");
    SUCCEED();
}

TEST(TypeTraitsTest, TimeStampIsInt64) {
    static_assert(std::is_same<TimeStamp, std::int64_t>::value,
                  "TimeStamp must be int64_t");
    SUCCEED();
}

}  // namespace
}  // namespace morphflight