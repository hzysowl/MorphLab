#pragma once
#include "morphflight/types.hpp"
namespace morphflight {
struct ActuatorState {
    TimeStamp stamp{0};
    Scalar thrust{0.0};
    Scalar tilt{0.0};
};
}
