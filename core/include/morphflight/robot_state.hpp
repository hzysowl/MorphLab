#pragma once
#include "morphflight/types.hpp"
namespace morphflight {
struct RobotState {
    TimeStamp stamp{0};
    Vector3    position{0.0, 0.0, 0.0};
    Quaternion orientation{1.0, 0.0, 0.0, 0.0};
    Vector3    linear_velocity{0.0, 0.0, 0.0};
    Vector3    angular_velocity{0.0, 0.0, 0.0};
};
}
