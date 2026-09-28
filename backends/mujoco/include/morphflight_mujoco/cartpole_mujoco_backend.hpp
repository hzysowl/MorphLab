#pragma once

#include <string>

#include "morphflight/physics_backend.hpp"

struct mjModel_;
struct mjData_;
typedef struct mjModel_ mjModel;
typedef struct mjData_  mjData;

namespace morphflight {

/// Cart-Pole backend implemented on MuJoCo.
///
/// State:
///   qpos[0] = cart position [m]
///   qpos[1] = pole angle [rad]  (0 = upright, positive = tilted)
///   qvel[0] = cart velocity [m/s]
///   qvel[1] = pole angular velocity [rad/s]
///
/// Control:
///   ctrl[0] = horizontal force on cart [N]
///
/// Mapping into core types:
///   RobotState.position[0]       <- qpos[0]
///   RobotState.linear_velocity[0] <- qvel[0]
///   MorphologyState.pendulum_angle <- qpos[1]
///   MorphologyState.pendulum_angular_velocity <- qvel[1]
///   ActuatorCommand.thrust_cmd   -> ctrl[0]
class CartPoleMujocoBackend : public PhysicsBackend {
public:
    CartPoleMujocoBackend(const std::string& mjcf_path,
                          Scalar initial_theta = 0.0);
    ~CartPoleMujocoBackend() override;

    void reset() override;
    void setActuatorCommand(const ActuatorCommand& cmd) override;
    void step(Scalar dt) override;

    RobotState      getRobotState()      const override;
    ActuatorState   getActuatorState()   const override;
    MorphologyState getMorphologyState() const override;

    /// Test-only accessor: current applied force.
    Scalar getAppliedForce() const { return applied_force_; }

private:
    mjModel* model_{nullptr};
    mjData*  data_{nullptr};
    std::string mjcf_path_;
    Scalar initial_theta_{0.0};
    Scalar applied_force_{0.0};
    ActuatorCommand last_cmd_{};
};

}  // namespace morphflight
