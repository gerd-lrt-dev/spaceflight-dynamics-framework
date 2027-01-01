#include "Physics/basicMoonGravityModel.h"

//******************************************************
//************* PUBLIC *********************************
//******************************************************

Eigen::Vector3d BasicMoonGravityModel::computeGravityAcceleration(const Eigen::Vector3d& position) const
{
    const double rNorm = position.norm();
    const double r3 = rNorm * rNorm * rNorm;

    return -position * (configData.muMoon / r3);
}

Eigen::Vector3d BasicMoonGravityModel::computeAcceleration(
    const Eigen::Vector3d& pos,
    const Eigen::Vector3d& vel,
    double mass,
    const Eigen::Vector3d& thrust
    ) const
{
    const Eigen::Vector3d gravityAcceleration =
        computeGravityAcceleration(pos);

    const Eigen::Vector3d thrustAcceleration =
        thrust / mass;

    return gravityAcceleration + thrustAcceleration;
}