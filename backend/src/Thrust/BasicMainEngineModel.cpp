#include "Thrust/BasicMainEngineModel.h"

// -------------------------------------------------------------------------
// Public class methods
// -------------------------------------------------------------------------
basicMainEngineModel::basicMainEngineModel(const EngineConfig& eConfig)
    : engineConfig_(EngineConfig::Create(eConfig.engineActivated,
                                         eConfig.id,
                                         eConfig.name,
                                         eConfig.type,
                                         eConfig.tankID,
                                         eConfig.Isp,
                                         eConfig.timeConstant,
                                         eConfig.responseRate,
                                         eConfig.maxThrust,
                                         eConfig.direction,
                                         eConfig.position)
                    )
{
    engineConfig_.engineActivated = true;
}

void basicMainEngineModel::updateActuatorState(const double &dt)
{
    if(engineConfig_.timeConstant != 0)
    {
        // Update internal actuator state
        nominalThrust_ +=  (1 - exp(-dt / engineConfig_.timeConstant)) * (ME_thrustState_.target - nominalThrust_);
    }
    else
    {
        throw std::runtime_error("time constant tau is zero!");
    }
}
void basicMainEngineModel::updateThrust(const double &propellantAvailabilityFactor)
{
    // Apply propellant availability
    ME_thrustState_.current = nominalThrust_ * propellantAvailabilityFactor;

    // Calculate mass flow
    ME_thrustState_.consumptionRate = calcMassFlow(ME_thrustState_.current, engineConfig_.Isp, envConfig_.earthGravity);

}

void basicMainEngineModel::updateTorque()
{
    Eigen::Vector3d vectorizedThrust    = ME_thrustState_.current * ME_thrustState_.SBF_direction;
    ME_thrustState_.SBF_currentTorque   = engineConfig_.position.cross(vectorizedThrust);
}

// -------------------------------------------------------------------------
// Public setter override functions
// -------------------------------------------------------------------------

void basicMainEngineModel::setEnginePowerSwitch(bool activateEngine)
{
    engineConfig_.engineActivated = activateEngine;
}

void basicMainEngineModel::setTarget(const double &tThrust)
{
    engineConfig_.engineActivated ? ME_thrustState_.target = tThrust : ME_thrustState_.target = 0.0;
}

void basicMainEngineModel::setTargetInPercentage(const double &tThrustInPercentage)
{
    engineConfig_.engineActivated ? ME_thrustState_.target = tThrustInPercentage * engineConfig_.maxThrust : ME_thrustState_.target = 0.0;
}

// -------------------------------------------------------------------------
// Public getter override functions
// -------------------------------------------------------------------------
int basicMainEngineModel::getEngineID() const
{
    return engineConfig_.id;
}

std::string basicMainEngineModel::getEngineName() const
{
    return engineConfig_.name;
}

EngineType basicMainEngineModel::getEngineType() const
{
    return engineConfig_.type;
}

double basicMainEngineModel::getTargetThrust() const
{
    return ME_thrustState_.target;
}

double basicMainEngineModel::getCurrentThrust() const
{
    return ME_thrustState_.current;
}

Eigen::Vector3d basicMainEngineModel::getCurrentTorque() const
{
    return ME_thrustState_.SBF_currentTorque;
}

double basicMainEngineModel::getFuelConsumption() const
{
    return ME_thrustState_.consumptionRate;
}

double basicMainEngineModel::getRequestedFuelConsumption() const
{
    return calcMassFlow(nominalThrust_, engineConfig_.Isp, envConfig_.earthGravity);
}

double basicMainEngineModel::getTankID() const
{
    return engineConfig_.tankID;
}

Eigen::Vector3d basicMainEngineModel::getSBF_DirectionOfThrust() const
{
    return engineConfig_.direction;
}

Eigen::Vector3d basicMainEngineModel::getEnginePosition() const
{
    return engineConfig_.position;
}

double basicMainEngineModel::getMaxThrust() const
{
    return engineConfig_.maxThrust;
}

// -------------------------------------------------------------------------
// Private setter functions
// -------------------------------------------------------------------------
void basicMainEngineModel::setDefaultValues()
{
    ME_thrustState_.current = 0.0;
    ME_thrustState_.target  = 0.0;
    nominalThrust_          = 0.0;
}

// -------------------------------------------------------------------------
// Private calculation methods
// -------------------------------------------------------------------------

double basicMainEngineModel::calcMassFlow(const double &currenThrust, const double &Isp, const double &earthGravity) const
{
    return currenThrust / (Isp * earthGravity);
}
