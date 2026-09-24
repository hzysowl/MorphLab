#pragma once

#include <array>
#include <cstdint>

namespace morphflight {

/// All physical quantities use double precision.
using Scalar = double;

/// Timestamp in nanoseconds since Unix epoch.
/// Matches ROS 2 internal representation.
using TimeStamp = std::int64_t;

/// 3D vector stored as (x, y, z).
using Vector3 = std::array<Scalar, 3>;

/// Quaternion stored as (w, x, y, z).
using Quaternion = std::array<Scalar, 4>;

}  // namespace morphflight