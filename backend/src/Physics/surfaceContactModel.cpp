#include "Physics/surfaceContactModel.h"

#include <cmath>
#include <stdexcept>

//******************************************************
//************* PUBLIC *********************************
//******************************************************

SurfaceContactResult SurfaceContactModel::computeReactionForce(
    const Eigen::Vector3d& position,
    const Eigen::Vector3d& externalForce,
    const Eigen::Vector3d& angularVelocity,
    double mass
    ) const
{
    SurfaceContactResult result;

    // --- Validate physical input parameters ---

    if (!std::isfinite(mass) || mass <= 0.0)
    {
        throw std::invalid_argument(
            "Spacecraft mass must be finite and positive."
            );
    }

    const double radius = position.norm();

    if (!std::isfinite(radius) || radius <= 0.0)
    {
        throw std::invalid_argument(
            "Position must have a finite, non-zero norm."
            );
    }

    if (!externalForce.allFinite() ||
        !angularVelocity.allFinite())
    {
        throw std::invalid_argument(
            "Force and angular velocity must be finite."
            );
    }

    // --- Compute outward surface normal ---

    const Eigen::Vector3d surfaceNormal = position / radius;

    // --- Compute required centripetal acceleration ---

    const Eigen::Vector3d centripetalAcceleration = angularVelocity.cross(angularVelocity.cross(position));

    // --- Compute required contact reaction force ---

    const Eigen::Vector3d requiredReactionForce = mass * centripetalAcceleration - externalForce;

    // --- Compute signed normal force ---

    result.requiredNormalForce = requiredReactionForce.dot(surfaceNormal);

    // --- Compute tangential contact force ---

    result.requiredTangentialForce = requiredReactionForce - result.requiredNormalForce * surfaceNormal;

    // --- Enforce unilateral surface contact ---

    if (result.requiredNormalForce > 0.0)
    {
        result.reactionForce = requiredReactionForce;
        result.contactMaintained = true;
    }

    return result;
}