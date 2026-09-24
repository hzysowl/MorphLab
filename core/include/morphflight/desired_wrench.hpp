#pragma once
#include "morphflight/types.hpp"
namespace morphflight {
struct DesiredWrench {
    TimeStamp stamp{0};
    Vector3 force{0.0, 0.0, 0.0};
    Vector3 torque{0.0, 0.0, 0.0};
};
}
