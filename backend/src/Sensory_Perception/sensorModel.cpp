#include "Sensory_Perception/sensorModel.h"

double SensorModel::computeGLoad(const Eigen::Vector3d& totalAcceleration, const Eigen::Vector3d& gravityAcceleration) const
{
    // --- Compute proper acceleration ---

    const Eigen::Vector3d properAcceleration = totalAcceleration - gravityAcceleration;

    // --- Normalize to standard Earth gravity ---

    return properAcceleration.norm() / configData.earthGravity;
}
