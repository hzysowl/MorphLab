#pragma once
#include "morphflight/actuator_command.hpp"
#include "morphflight/actuator_state.hpp"
#include "morphflight/morphology_state.hpp"
#include "morphflight/robot_state.hpp"
namespace morphflight {
class PhysicsBackend {
public:
    virtual ~PhysicsBackend() = default;
    virtual void reset() = 0;
    virtual void setActuatorCommand(const ActuatorCommand& cmd) = 0;
    virtual void step(Scalar dt) = 0;
    virtual RobotState      getRobotState()      const = 0;
    virtual ActuatorState   getActuatorState()   const = 0;
    virtual MorphologyState getMorphologyState() const = 0;
};
}
