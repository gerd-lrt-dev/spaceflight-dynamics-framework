#pragma once

#include "Thrust/iThrust.h"
#include "Thrust/EngineConfig.h"
#include "Thrust/EngineType.h"
#include "Thrust/ME_thrustState.h"
#include "environmentConfig.h"

#include <iostream>
#include <eigen3/Eigen/Dense>

class basicMainEngineModel : public IThrustModel{

public:
    /**
     * @brief Constructor
     * @param eConfig Configuration parameters for a spacecraft engine
     * @param fState Fuel-related state variables for the engine
     */
    basicMainEngineModel(const EngineConfig& eConfig);

    /**
     * @brief Destructor
     *
     * Currently trivial, no dynamic resources.
     */
    ~basicMainEngineModel() override = default;

    /**
     * @brief Updates the internal actuator state independently of propellant availability.
     *
     * Computes the nominal thrust using a continuous-time first-order response
     * model with time constant τ:
     *
     *     d(nominalThrust) / dt = (target - nominalThrust) / τ
     *
     * The exact discrete solution for a constant target over the time step is:
     *
     *     nominalThrust += (1 - exp(-dt / τ)) * (target - nominalThrust)
     *
     * The resulting nominal thrust represents the thrust achievable under
     * unrestricted propellant supply and provides the basis for determining
     * the requested mass flow rate.
     *
     * @note Must be called exactly once per simulation step before determining
     *       the requested fuel consumption and updating the actual thrust.
     *
     * @param dt Simulation time step [s].
     */
    void updateActuatorState(const double &dt) override;

    /**
     * @brief Updates the actual thrust and mass flow based on propellant availability.
     *
     * Scales the previously computed nominal thrust by the propellant
     * availability factor provided by the thrust orchestrator:
     *
     *     actualThrust = nominalThrust * propellantAvailabilityFactor
     *
     * The actual mass flow rate is calculated from the resulting thrust.
     * Neither the internal actuator state nor the commanded target thrust
     * is modified by this function.
     *
     * @pre updateActuatorState() has been called for the current simulation step.
     *
     * @param propellantAvailabilityFactor Dimensionless scaling factor [0, 1]:
     *        - 0.0: No propellant available.
     *        - 0.0 < factor < 1.0: Partial propellant supply.
     *        - 1.0: Unrestricted propellant supply.
     */
    void updateThrust(const double &propellantAvailabilityFactor) override;

    /**
     * @brief Updates the Torque provided by main engine.
     *
     * The torque will be calculated based on the provided thrust and the
     * position vector relative to the spacecrafts center of gravity.
     *
     */
    void updateTorque() override;

    // -------------------------------------------------------------------------
    // Public setter override functions
    // -------------------------------------------------------------------------

    /**
     * @brief Activates specific engine
     * @param engineNr
     *
     * Only thrust orchestrator is authorized to activate engine (to use this function)
     */
    void setEnginePowerSwitch(bool activateEngine) override;

    /**
     * @brief Set a new target thrust
     * @param tThrust ///<  [N] Target thrust
     */
    void setTarget(const double &tThrust) override;

    /**
     * @brief Set a new target thrust in percentage
     * @param tThrust ///<  [%] Target thrust 0.0 ... 1.0
     *
     * thrust in percentage is going to tranformed in function
     */
    void setTargetInPercentage(const double &tThrustInPercentage) override;

    // -------------------------------------------------------------------------
    // Public getter override functions
    // -------------------------------------------------------------------------

    /**
     * @brief Get the Engine ID
     * @return Engine ID as an Integer
     */
    int getEngineID() const override;

    /**
     * @brief Returns the engine name
     *
     * The engine Name specifies the function of engine
     * Example: "MainEngine"
     *
     * @return Engine name string
     */
    std::string getEngineName() const override;

    /**
     * @brief Get the Engine Type such as main, translation (RCS), rotation (RCS)
     * @return Engine Type
     */
    EngineType getEngineType() const override;

    /**
     * @brief Get the target thrust
     * @return ///< [N] target thrust
     */
    double getTargetThrust() const override;

    /**
     * @brief Get the current thrust
     * @return ///< [N] Current thrust
     */
    double getCurrentThrust() const override;

    /**
     * @brief Get the current Torque provided by engine
     * @return ///< [Nm] Current Torque
     */
    Eigen::Vector3d getCurrentTorque() const override;

    /**
     * @brief Getter function for thrust direction
     * @return ///< [-] Vector with direction of thrust ins Spacecraft Body Frame (SBF)
     *
     * The vector is aligned with the static coordinate system of the spacecraft
     */
    Eigen::Vector3d getSBF_DirectionOfThrust() const override;

    /**
     * @brief Returns the engines position related to the spacecraft center of gravity
     * @return Engine position [m]
     */
    Eigen::Vector3d getEnginePosition() const override;

    /**
     * @brief Getter function for fuel live fuel consumption
     * @return ///< [kg / dt] Real-time fuel consumption
     */
    double getFuelConsumption() const override;

    /**
     * @brief Returns the requested mass flow rate based on nominal thrust.
     *
     * Represents the propellant demand for unrestricted operation during
     * the current simulation step.
     *
     * @pre updateActuatorState() has been called for the current simulation step.
     *
     * @return Requested mass flow rate [kg/s].
     */
    double getRequestedFuelConsumption() const override;

    /**
     * @brief Getter function for tank ID
     * @return tank id as integer
     *
     * The tank ID specifies which tank is connected to the engine system
     */
    double getTankID() const override;

    /**
     * @brief Getter function for maximum thrust given by engine config
     * @return ///< [N] Maximum Thrust
     */
    double getMaxThrust() const override;

private:
    EngineConfig engineConfig_;      ///< [-] Configuration parameters for a spacecraft engine.
    ME_ThrustState ME_thrustState_;  ///< [-] Dynamic state of the engine thrust.
    EnvironmentConfig envConfig_{};  ///< [-] Environmental constants used by the propulsion model.

    /**
     * @brief Internal thrust state independent of propellant availability.
     *
     * Represents the thrust computed by the first-order actuator dynamics
     * assuming unrestricted propellant supply. The actual delivered thrust
     * is obtained by applying the propellant availability factor.
     *
     * @unit Newton [N]
     */
    double nominalThrust_{0.0};

    // -------------------------------------------------------------------------
    // Private setter functions
    // -------------------------------------------------------------------------
    /**
     * @brief Set default values & start conditions
     */
    void setDefaultValues();

    // -------------------------------------------------------------------------
    // Private calculation methods
    // -------------------------------------------------------------------------
    /**
     * @brief Calculate mass flow rate
     * @param currenThrust      ///<[N] Current Thrust in Newton
     * @param Isp               ///<[s] Specific Impulse
     * @param earthGravity      ///<[m/s^2] Normal earth gravity
     * @return                  ///<[kg/s] Mass flow rate
     */
    double calcMassFlow(const double &currenThrust, const double &Isp, const double &earthGravity) const;
};
