#ifndef THRUST_H
#define THRUST_H

#include <memory>
#include <numeric>
#include <vector>
#include <eigen3/Eigen/Dense>

#include "Thrust/iThrust.h"
#include "Thrust/BasicMainEngineModel.h"
#include "Thrust/BasicRCSModel.h"
#include "Thrust/RCSControlAllocator.h"
#include "Thrust/ME_thrustState.h"
#include "Thrust/RCS_ThrustState.h"
#include "Thrust/EngineConfig.h"
#include "Thrust/FueltankStruct.h"

/**
 * @class Thrust
 * @brief Propulsion orchestrator of the spacecraft.
 *
 * This class no longer represents a single engine. Instead, it acts as the
 * central propulsion manager for the spacecraft and coordinates:
 *
 * - multiple engine models
 * - multiple propellant tanks
 * - thrust target dispatching
 * - engine activation / deactivation
 * - aggregated thrust computation
 * - global fuel bookkeeping
 *
 * Each engine is represented by an implementation of @ref IThrustModel and is
 * stored internally in the propulsion system. The class combines the individual
 * engine outputs into a single resulting thrust vector that can be passed to
 * the physics simulation.
 *
 * The propulsion system also owns the available fuel tanks. Each engine may
 * consume propellant from an assigned tank. This enables future support for
 * multi-tank and subsystem-specific fuel architectures, e.g.:
 *
 * - main engine tank
 * - attitude control / RCS tank
 * - reserve tank
 *
 * Current scope:
 * - multi-engine support
 * - 3D thrust vector aggregation
 * - multiple fuel tanks
 *
 * Future scope:
 * - engine groups
 * - tank authorization / routing
 * - crossfeed systems
 * - engine failure simulation
 */
class Thrust
{
public:

    /**
     * @brief Default constructor.
     *
     * Creates an empty propulsion system without engines and without tanks.
     * Engines and tanks must be initialized later via @ref initializeEngines.
     */
    Thrust();

    /**
     * @brief Default destructor.
     */
    ~Thrust();

    /**
     * @brief Advances the complete propulsion system by one simulation step.
     *
     * This function updates all registered propulsion models and keeps the
     * propulsion system state consistent. During each simulation step the
     * individual engine dynamics are propagated, fuel consumption is applied,
     * and the resulting forces and torques are aggregated for use by the
     * translational and rotational dynamics models.
     *
     * /**
     * @note Propellant allocation for shared fuel tanks is sequential and
     *       follows the order of registered engine models in models_.
     *
     *       Each engine consumes its allocated propellant before the next
     *       engine is processed. If the available propellant is insufficient
     *       to satisfy all engines, earlier registered models receive priority.
     *
     *       This allocation policy ensures deterministic behavior but does
     *       not model proportional propellant distribution or physical
     *       feed-system dynamics.
     *
     * Responsibilities:
     * - propagate engine dynamics in discrete time
     * - update actual thrust values from commanded thrust
     * - update engine-generated torques
     * - reduce fuel in the assigned tanks
     * - aggregate total spacecraft thrust
     * - aggregate total spacecraft torque
     * - keep the propulsion system state consistent
     *
     * The individual engine models typically use a first-order response model:
     *
     * \f[
     * T(t+\Delta t)=T(t)+\frac{\Delta t}{\tau}
     * \left(T_{target}-T(t)\right)
     * \f]
     *
     * where:
     * - \f$T\f$ is the current thrust
     * - \f$T_{target}\f$ is the commanded thrust
     * - \f$\tau\f$ is the engine time constant
     * - \f$\Delta t\f$ is the simulation time step
     *
     * If no fuel is available, the propulsion system does not advance thrust
     * production and the corresponding engine output remains inactive.
     *
     * The aggregated thrust vector is expressed in the spacecraft body-fixed
     * frame (SBF) and is used by the translational dynamics model. Likewise,
     * the aggregated torque vector is expressed in the spacecraft body-fixed
     * frame (SBF) and serves as the input for the rotational dynamics model.
     *
     * @param dt Simulation time step [s]
     */
    void updatePropulsion(double dt);

    // -------------------------------------------------------------------------
    // Public setter functions
    // -------------------------------------------------------------------------

    /**
     * @brief Initializes engines and fuel tanks of the propulsion system.
     *
     * This function creates the internal engine models from the supplied engine
     * configurations and registers the available fuel tanks.
     *
     * The engine list may contain an arbitrary number of engines. This enables
     * spacecraft configurations such as:
     * - single main engine
     * - main engine + attitude thrusters
     * - multi-engine propulsion clusters
     *
     * The tank list may also contain multiple tanks. Each value in the vector
     * represents the initial mass or capacity of one tank.
     *
     * @param engines Vector of engine configurations
     * @param tanks Vector of tank masses / capacities [kg]
     */
    void initializeEngines(std::vector<EngineConfig> &engines, std::vector<RCSEngineConfig> &RCSEngines, const std::vector<FuelTank> &tanks);

    /**
     * @brief Activates a specific engine.
     *
     * @param engineNr Index of the engine to activate
     */
    void activateEngine(const size_t &engineNr);

    /**
     * @brief Deactivates a specific engine.
     *
     * @param engineNr Index of the engine to deactivate
     */
    void deactivateEngine(const size_t &engineNr);

    /**
     * @brief Deactivates all engines.
     */
    void turnOffAllEngines();

    /**
     * @brief Sets a new target thrust for a specific engine.
     *
     * @param tThrust Target thrust [N]
     * @param engineNr Index of the engine to command
     */
    void setTargetThrustInNewton(EngineType engine, const double &tMainEngineThrust = 0.0, const Eigen::Vector3d &tRCSThrust = {0.0, 0.0, 0.0});

    /**
     * @brief Sets a new target thrust for a specific engine in normalized form.
     *
     * The input value is interpreted as a fraction of the engine's maximum
     * thrust capability.
     *
     * Main engine thrust is incoming as a double value. Thrust for RCS engines are
     * in vectorized form. The parameter EngineType is necessary for the model
     * routing descision.
     *
     * @param tThrustInPercentage Normalized thrust command [0..1]
     * @param engineNr Index of the engine to command
     */
    void setTargetThrustInPercentage(EngineType engine, const double &tMainEngineThrust = 0.0, const Eigen::Vector3d &tRCSThrust = {0.0, 0.0, 0.0});

    /**
     * @brief Sets the target thrust percentage for rotational RCS thrusters.
     *
     * Allocates the requested rotational RCS command to a thruster based on its
     * position relative to the spacecraft center of mass and its thrust direction.
     *
     * @param RCSThrust Requested rotational RCS command vector in SBF.
     * @param thrusterPosition Position of the thruster in SBF.
     * @param centerOfMass Current spacecraft center of mass in SBF.
     * @param thrusterDirection Direction of the thrust force in SBF.
     */
    void setRCSRotationTargetThrustInPercentage(const Eigen::Vector3d &RCSThrust, const Eigen::Vector3d &centerOfMass);

    /**
     * @brief Sets target thrust to zero for all engines.
     *
     * Can be used after landing, in emergency situations, or as part of a
     * general propulsion shutdown.
     */
    void shutDownAllEngines() const;

    // -------------------------------------------------------------------------
    // Public getter functions
    // -------------------------------------------------------------------------

    /**
     * @brief Returns the current runtime state of the main engine.
     *
     * Provides the consolidated thrust state of the main engine managed by the
     * propulsion system. The returned state contains the current engine-related
     * quantities required by higher-level systems such as the spacecraft,
     * telemetry, control, and visualization layers.
     *
     * The state may include quantities such as current and commanded thrust,
     * propellant consumption rate, and the currently generated torque.
     *
     * @return Current main engine thrust state.
     */
    ME_ThrustState getMainEngineThrustState() const;

    /**
     * @brief Returns the commanded target thrust vector.
     *
     * Depending on the selected engine type, this function returns either the
     * combined target thrust of all propulsion subsystems or the target thrust
     * of a specific subsystem.
     *
     * @param engine Specifies the propulsion subsystem to query. If set to
     * EngineType::All (default), the total target thrust is returned.
     *
     * @return Commanded thrust vector [N]
     */
    Eigen::Vector3d getTargetThrust(EngineType engine) const;

    /**
     * @brief Returns the current thrust vector of a selected engine type.
     *
     * The function evaluates the currently active thrust contribution of the
     * specified propulsion subsystem and returns the resulting thrust vector.
     *
     * @param engine Specifies the propulsion subsystem to query.
     *
     * @return Current thrust vector of the selected engine type [N].
     */
    Eigen::Vector3d getCurrentThrustOfOneEngine(EngineType engine) const;

    /**
     * @brief Returns the accumulated current thrust vector of all engines.
     *
     * The function sums the current thrust contributions of all propulsion
     * models managed by the thrust orchestrator and returns the resulting
     * total thrust vector.
     *
     * @return Accumulated thrust vector of all engines [N].
     */
    Eigen::Vector3d getCurrentThrustOfAllEngines() const;

    /**
     * @brief Returns the current thrust in normalized form.
     *
     * Depending on the selected engine type, this function returns either the
     * normalized total thrust or the normalized thrust contribution of a
     * specific subsystem.
     *
     * The returned vector represents the thrust components relative to the
     * maximum available thrust authority of the selected propulsion system.
     *
     * @param engine Specifies the propulsion subsystem to query. If set to
     * EngineType::All (default), the total normalized thrust is returned.
     *
     * @return Normalized thrust vector [%]
     */
    Eigen::Vector3d getCurrentThrustInPercentage(EngineType engine) const;

    /**
     * @brief Returns the questioned direction of thrust as a normalized factor
     * @param EngineType type of requested engine
     * @param engineID ID of requested engine typically 0 is related to mainengine
     * @return Normalized Direction of thrust
     */
    Eigen::Vector3d getDirectionOfThrust(EngineType engine = EngineType::MainEngine, int engineID = 0) const;

    /**
     * @brief Returns the total spacecraft torque generated by the propulsion system.
     *
     * Returns the aggregated torque vector produced by all active propulsion
     * models. The torque is expressed in the spacecraft body-fixed frame (SBF)
     * and represents the net rotational moment acting about the spacecraft's
     * center of mass.
     *
     * The returned torque is intended as the input to the rotational dynamics
     * model for computing the spacecraft's angular acceleration.
     *
     * @return Aggregated spacecraft torque in the spacecraft body-fixed frame [N·m].
     */
    Eigen::Vector3d getTotalTorque() const;

    /**
     * @brief Returns the complete runtime state of all configured RCS engines.
     *
     * Collects and returns the current propulsion state of every registered
     * Reaction Control System (RCS) thruster managed by the Thrust Orchestrator.
     *
     * Each entry in the returned container represents one individual RCS engine
     * and contains metadata, thrust values, actuator state, and thrust direction.
     *
     * The returned data is intended for:
     * - frontend telemetry visualization
     * - cockpit instrumentation
     * - debugging and validation
     * - telemetry export (e.g. XML/CSV)
     * - future research and post-processing workflows
     *
     * Both translational and rotational RCS engines may be included depending on
     * the active propulsion configuration.
     *
     * @return Vector containing the runtime state of all RCS engines.
     */
    std::vector<RCS_ThrustState> getFullRCSEngineData() const;

    /**
     * @brief Returns the total current fuel consumption of all engines.
     *
     * @return Total propellant mass flow rate [kg/s]
     */
    double getTotalFuelConsumption() const;

    /**
     * @brief Computes the total remaining fuel mass over all tanks.
     *
     * @return Sum of all tank masses [kg]
     */
    double getFuelMassOfAllTanks() const;

    /**
     * @brief Computes the remaining fuel mass of a specific tank.
     *
     * @param tankID - ID of requestet tank
     * @return Tank masses [kg]
     */
    double getFuelMassOfSpecificTank(int tankID) const;

    /**
     * @brief Returns access to all fuel tanks of the spacecraft.
     *
     * Provides a read-only reference to the internal list of fuel tanks.
     * Each tank contains its own state information, such as current mass,
     * capacity, and usage.
     *
     * This replaces the previous aggregated fuel mass interface, allowing
     * more flexible handling of multiple tank systems (e.g., main tank,
     * RCS tank, or future crossfeed configurations).
     *
     * The caller can iterate over all tanks to compute derived values such as:
     * - total remaining propellant mass
     * - per-system fuel usage
     * - UI display of individual tank states
     *
     * Access example:
     * @code
     * double totalFuel = 0.0;
     * for(const auto& tank : spacecraft.getFuelTanks()) {
     *     totalFuel += tank.mass;
     * }
     * @endcode
     *
     * @return Constant reference to the vector of fuel tanks.
     */
    const std::vector<FuelTank>& getFuelTanks() const;

private:
    // -------------------------------------------------------------------------
    // Private Member
    // -------------------------------------------------------------------------
    /**
     * @brief Internal list of engine models managed by the propulsion system.
     *
     * Each entry represents one concrete engine model implementing
     * @ref IThrustModel.
     */
    std::vector<std::unique_ptr<IThrustModel>> models_;

    /**
     * @brief Internal list of spacecraft fuel tanks.
     *
     * Each tank acts as a propellant reservoir that may be assigned to one or
     * more engines.
     */
    std::vector<FuelTank> tanks_;

    /**
     * @brief Legacy single-engine configuration cache.
     *
     * @note This member may become obsolete in a fully multi-engine
     *       architecture and should be reviewed during future refactoring.
     */
    EngineConfig engineConfig_;

    /**
     * @brief Global thrust-related state of the propulsion system.
     *
     * Used for aggregated propulsion telemetry and backward-compatible access.
     */
    ME_ThrustState ME_thrustState_;

    // -------------------------------------------------------------------------
    // Private Methods
    // -------------------------------------------------------------------------

    /**
     * @brief Adds fuel tanks to the propulsion system.
     *
     * Each entry in the vector represents one tank with a given initial fuel
     * mass or capacity.
     *
     * @param tanks Vector of tank masses [kg]
     */
    void addFuelTank(const std::vector<FuelTank> &tanks);

    /**
     * @brief Adds a single engine model to the propulsion system.
     *
     * Ownership of the engine model is transferred to the propulsion system.
     *
     * @param model Engine model instance
     */
    void addModel(std::unique_ptr<IThrustModel> model);
};

#endif
