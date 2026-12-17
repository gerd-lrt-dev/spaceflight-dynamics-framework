#pragma once

#include <iostream>
#include <eigen3/Eigen/Dense>
#include <Thrust/EngineType.h>

class IThrustModel{
public:

    virtual             ~IThrustModel() = default;

    virtual void        updateActuatorState(const double& dt) = 0;

    virtual void        updateThrust(const double &propellantAvailabilityFactor) = 0;

    virtual void        updateTorque() = 0;

    virtual void        setEnginePowerSwitch(bool activateEngine) = 0;

    virtual void        setTarget(const double &tThrust) = 0;

    virtual void        setTargetInPercentage(const double &tThrustInPercentage) = 0;

    virtual int         getEngineID() const = 0;

    virtual std::string getEngineName() const = 0;

    virtual EngineType  getEngineType() const = 0;

    virtual double      getTargetThrust() const = 0;

    virtual double      getCurrentThrust() const = 0;

    virtual Eigen::Vector3d     getCurrentTorque() const = 0;

    virtual Eigen::Vector3d     getSBF_DirectionOfThrust() const = 0;

    virtual Eigen::Vector3d     getEnginePosition() const = 0;

    virtual double      getFuelConsumption() const = 0;

    virtual double      getRequestedFuelConsumption() const = 0;

    virtual double      getTankID() const = 0;

    virtual double      getMaxThrust() const = 0;
};
