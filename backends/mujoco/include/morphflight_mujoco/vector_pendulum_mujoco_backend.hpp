#pragma once

#include <cmath>
#include <string>
#include <utility>

#include "morphflight/physics_backend.hpp"

struct mjModel_;
struct mjData_;
typedef struct mjModel_ mjModel;
typedef struct mjData_  mjData;

namespace morphflight {

/// Vector-Thrust Pendulum backend implemented on MuJoCo.
///
/// Physical model:
///   - Rigid rod hinged at world origin, hinge axis = Y (North)
///   - pendulum_angle theta measured from hanging-down position
///   - Thrust T applied at rod tip in world XZ plane
///   - Thrust tilt angle alpha: Fx = T*sin(alpha), Fz = T*cos(alpha)
///   - Servo first-order response: d(alpha)/dt = (alpha_cmd - alpha)/tau
class VectorPendulumMujocoBackend : public PhysicsBackend {
public:
    VectorPendulumMujocoBackend(const std::string& mjcf_path,
                                 Scalar servo_tau = 0.05,
                                 Scalar initial_theta = 0.0);
    ~VectorPendulumMujocoBackend() override;

    void reset() override;
    void setActuatorCommand(const ActuatorCommand& cmd) override;
    void step(Scalar dt) override;

    RobotState      getRobotState()      const override;
    ActuatorState   getActuatorState()   const override;
    MorphologyState getMorphologyState() const override;

    /// Test-only accessor: current servo angle.
    Scalar getTiltAngle() const { return tilt_actual_; }

    /// Joint limits [rad]. returns (lower, upper).
    std::pair<Scalar, Scalar> getJointLimit() const;

    /// Pure function: decompose thrust T at tilt angle alpha into Fx, Fz.
    /// Exposed for unit testing.
    static void decomposeThrust(Scalar T, Scalar alpha, Scalar& Fx, Scalar& Fz) {
        Fx = T * std::sin(alpha);
        Fz = T * std::cos(alpha);
    }

private:
    mjModel* model_{nullptr};
    mjData*  data_{nullptr};
    std::string mjcf_path_;

    Scalar servo_tau_{0.05};
    Scalar initial_theta_{0.0};
    Scalar tilt_actual_{0.0};

    ActuatorCommand last_cmd_{};

    void applyThrust();
};

}  // namespace morphflight
