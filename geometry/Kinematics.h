#pragma once
#include <array>
#include "../math/Math.h"
#include "../geometry/Geometry.h"

namespace Kinematics
{

    void compute_InverseKinematics(
        const PlatformGeometry& geom,
        const Pose6DoF& pose,
        std::array<real_t, 6>& leg_lengths,
        std::array<std::array<real_t, 3>, 6>& actuators_unit_vector,
        std::array<std::array<real_t, 3>, 6>& jointCoordinates_Platform_World);

    /// Jacobian
    // This gives the 6x6 Jacobian for Stewart Platform

    void compute_Jacobian(  const Pose6DoF& pose,
                            std::array<std::array<real_t, 3>, 6>& actuators_unit_vector,
                            std::array<std::array<real_t, 3>, 6>& jointCoordinates_Platform_World,
                            std::array<std::array<real_t, 6>, 6>& Jacobian);

    // Forward Kinematics
}
