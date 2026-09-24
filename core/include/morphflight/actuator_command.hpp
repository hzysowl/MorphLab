#pragma once

#include "morphflight/types.hpp"

namespace morphflight {

/// Command sent to the actuators (V0.1).
///
/// thrust_cmd  [N]    desired thrust
/// tilt_cmd    [rad]  desired tilt angle
///
/// Deliberately uses physical units, not PWM / normalized values.
struct ActuatorCommand {
    TimeStamp stamp{0};

    Scalar thrust_cmd{0.0};   // [N]
    Scalar tilt_cmd{0.0};     // [rad]
};

}  // namespace morphflight