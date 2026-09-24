#pragma once

#include "morphflight/types.hpp"

namespace morphflight {

/// Morphology state (V0.1: Vector-Thrust Pendulum).
///
///   pendulum_angle              [rad]    from hanging-down position
///   pendulum_angular_velocity   [rad/s]
///
/// Future variants (DRAGON joint angles, LEGION configuration) will add
/// their own fields here or in dedicated sub-structs.
struct MorphologyState {
    TimeStamp stamp{0};

    Scalar pendulum_angle{0.0};              // [rad]
    Scalar pendulum_angular_velocity{0.0};   // [rad/s]
};

}  // namespace morphflight