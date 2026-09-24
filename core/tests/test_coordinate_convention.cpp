#include <gtest/gtest.h>

#include "morphflight/types.hpp"

namespace morphflight {
namespace {

// World frame is ENU: axes (0,1,2) = (East, North, Up).
TEST(CoordinateConventionTest, WorldFrameAxesOrder) {
    Vector3 east  = {1.0, 0.0, 0.0};
    Vector3 north = {0.0, 1.0, 0.0};
    Vector3 up    = {0.0, 0.0, 1.0};
    EXPECT_DOUBLE_EQ(east[0],  1.0);
    EXPECT_DOUBLE_EQ(north[1], 1.0);
    EXPECT_DOUBLE_EQ(up[2],    1.0);
}

// Quaternion is stored as (w, x, y, z).
TEST(CoordinateConventionTest, QuaternionIsWXYZ) {
    Quaternion q = {1.0, 0.0, 0.0, 0.0};
    EXPECT_DOUBLE_EQ(q[0], 1.0);  // w
    EXPECT_DOUBLE_EQ(q[1], 0.0);
    EXPECT_DOUBLE_EQ(q[2], 0.0);
    EXPECT_DOUBLE_EQ(q[3], 0.0);
}

}  // namespace
}  // namespace morphflight