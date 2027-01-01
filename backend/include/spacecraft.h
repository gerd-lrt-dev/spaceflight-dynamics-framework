#ifndef SPACECRAFT_H
#define SPACECRAFT_H

#include "Thrust.h"
#include "environmentConfig.h"
#include "physics.h"
#include "simDataStruct.h"
#include "spacecraftStateStruct.h"
#include "stateVectorStruct.h"
#include "customSpacecraftStruct.h"
#include "Optimization/thrustOptimizer.h"
#include "Automation/iautopilot.h"
#include "Controller/iController.h"
#include "Thrust/EngineConfig.h"
#include "Coordinates/coordinateTransformer.h"
#include "Physics/surfaceContactModel.h"
#include "Physics/translationalForces.h"

#include <memory>
#include <eigen3/Eigen/Dense>

/**
 * @class spacecraft
 * @brief Represents a spacecraft with a main engine and fuel.
 *
 * The class encapsulates the physical properties of a spacecraft,
 * such as mass (empty and fuel), maximum thrust, and its main engine.
 * This allows for physics-based simulations including thrust updates
 * and mass-dependent calculations.
 * This class calculates the damage a spacecraft takes by specific manouvers.
 * 
 * TODO: Spacecraft should get an point for center of gravity, which moves, when
 * fuel is gettin lower
 */
class spacecraft
{
private:
    /**
     * @name Physical properties
     * Physical and mechanical properties of the spacecraft.
     * Dynamic parameters are strictly seperated from constant parameters
     * Dynamic -> private members, static -> customSpacecraft struct
     * operation vs. configuration
     */
    ///@{
    std::unique_ptr<physics> physics_;          ///< Physics engine handling lander motion
    Thrust thrustOrchestration;                 ///< Orchestrator class for engine simulation

    StateVector state_;                         ///< Encapsulates the complete translational and rotational state of the spacecraft and is single source of thruth
    EnvironmentConfig environmentConfig_;       ///< [-] Environment config struct with constant parameters.
    SpacecraftState spacecraftState_;           ///< State of spacecraft
    customSpacecraft spacecraftConfig_;         ///< [] Parameters which defines spacecraft. This are filled by json config data.
    SimulationFrameContext simFrameContext_;    ///< Stores position & velocity states in all different frames.
    MissionContext missionContext_;
    CoordinateTransformer coordTransf_;         ///< Object of coordinate transformation class for transformation calculations
    SurfaceContactModel surfaceContactModel_;   ///< Evaluates surface raction forces and resolves translational impact events.

    CoordinateTransformer::SpacecraftBodyFrame originState_;       ///< Initial State of spacecraft in MCI. This struct is needed for all coordinate transformation procedures.

    /**
     * @enum SurfaceContactState
     * @brief Represents the translational contact condition
     *        between the spacecraft and the lunar surface.
     *
     * @details
     * The contact state is independent of the structural
     * integrity and operational status of the spacecraft.
     */
    enum class SurfaceContactState
    {
        FreeFlight,    ///< Unconstrained translational motion.
        SurfaceBound   ///< Motion constrained to the rotating surface.
    };

    /**
     * @brief Current physical surface contact condition.
     */
    SurfaceContactState surfaceContactState_ = SurfaceContactState::FreeFlight;

    double dt = 0;                  ///< [s] Time steps. Provided by updateTime.
    double time = 0;                ///< [s] Absolute time. Will be added by dt from udpateTime.
    double GLoad = 0;               ///< [m/s²] GLoad of spacecraft

    double spacecraftIntegrity;     ///< [%] Current integrity of the spacecraft.

    std::string consoleTxt;

    ///@}

    /**
     * @brief Sets default values required to run the simulation
     * 
     * This function initializes all spacecraft parameters that are not explicitly
     * set via the constructor or via customSpacecraft struct with constant parameters.
     * It ensures that the spacecraft has a valid initial state for simulation.
     *
     * Specifically, it sets default values for:
     * - @ref spacecraftIntegrity
     * - @ref spacecraftState_
     * - @ref totalMass
     * - @ref state_.I_Position
     * - @ref state_.I_Velocity
     *
     * Called automatically in the constructor.
     */
    void setDefaultValues();

    /**
     * @brief Initializes the physical surface contact state
     *        from the initial spacecraft kinematics.
     *
     * @details
     * Detects spacecraft initialized at rest relative
     * to the rotating lunar surface and establishes
     * translational and rotational surface constraints.
     *
     * No impact impulse or landing damage is generated
     * during stationary surface initialization.
     */
    void initializeSurfaceContactState();

    /**
     * @brief Initializes all mission-dependent reference frames.
     *
     * This method constructs the static mission reference data required for
     * navigation, guidance, and coordinate transformations.
     *
     * Starting from the landing site definition stored in the MissionContext
     * as Moon Surface Coordinates (MSC), the method computes:
     *
     * - The landing site expressed in the Moon-Centered Moon-Fixed frame (MCMF)
     * - The landing site expressed in the Moon-Centered Inertial frame (MCI)
     * - The local East-North-Up (ENU) frame attached to the landing site
     *
     * These reference frames are generally constant throughout the simulation
     * and therefore only need to be recomputed when:
     *
     * - A new mission is loaded
     * - The landing site changes
     * - The simulation is reset
     *
     * @param t0 Simulation start time in seconds. Used when transforming the
     *           landing site from the rotating MCMF frame into the inertial
     *           MCI frame.
     */
    void initializeMissionFrames(double t0);

    // -------------------------------------------------------------------------
    // Private update functions
    // -------------------------------------------------------------------------

    /**
     * @brief Updates total mass
     * Updates the total mass of the spacecraft in connection with fuel consumption due to the combustion process.
     * Updates the total mass of the class directly without return.
     */
    void updateTotalMassOnFuelReduction(double emptyMass, double fuelMass);

    /**
     * @brief Determines whether the spacecraft is in
     *        geometric contact with the lunar surface.
     *
     * @details
     * Compares the radial distance of the spacecraft
     * from the lunar center with the configured lunar
     * radius.
     *
     * A spacecraft located on or below the spherical
     * surface is considered to be in geometric contact.
     *
     * @return true if geometric surface contact exists.
     * @return false otherwise.
     *
     * @note This method evaluates geometry only.
     *       Impact resolution, contact forces and
     *       structural integrity are handled separately.
     *
     * @note A numerical radial tolerance is applied to
     *       established surface contact to compensate for
     *       floating-point round-off errors.
     */
    [[nodiscard]] bool hasGeometricSurfaceContact() const;

    /**
     * @brief Determines whether propulsion commands
     *        are permitted in the current spacecraft state.
     *
     * @details
     * Main engine and reaction control system commands
     * are permitted exclusively during operational flight.
     *
     * @return true if propulsion commands are permitted.
     * @return false otherwise.
     *
     * @note Existing actuator dynamics remain active
     *       independently of command authority.
     */
    [[nodiscard]] bool isPropulsionCommandAllowed() const;

    /**
     * @brief Resolves a newly occurring spacecraft impact
     *        with the lunar surface.
     *
     * @details
     * Evaluates geometric surface contact and delegates
     * the impact resolution to the surface contact model.
     *
     * If an impact is resolved, the corrected position
     * and post-impact velocity are committed to the
     * spacecraft state vector.
     *
     * Landing damage is evaluated using the pre-impact
     * normal approach speed.
     *
     * The physical contact state is subsequently
     * transitioned to SurfaceBound.
     *
     * @note Existing surface-bound contact does not
     *       trigger another impact resolution.
     */
    void resolveSurfaceImpact();

    /**
     * @brief Computes the external translational forces
     *        acting on the spacecraft.
     *
     * @details
     * Evaluates the local gravitational force and
     * transforms the resulting propulsion force into
     * the MCI frame.
     *
     * Surface contact forces are excluded and must be
     * evaluated separately by the surface contact model.
     *
     * @param mass Current spacecraft mass [kg].
     *
     * @return External translational forces in MCI [N].
     */
    [[nodiscard]] TranslationalForces computeExternalForces(double mass) const;

    /**
     * @brief Updates spacecraft kinematics according to
     *        the current physical surface contact state.
     *
     * @details
     * Selects between unconstrained flight dynamics and
     * surface-bound kinematics.
     *
     * If surface contact cannot be maintained, the
     * spacecraft transitions to free flight and is
     * propagated within the current simulation step.
     *
     * Newly occurring surface impacts are resolved
     * following free-flight propagation.
     *
     * @param dt Simulation time step [s].
     *
     * @note Physical contact transitions are independent
     *       of structural integrity and operational state.
     */
    void updateKinematics(double dt);

    /**
     * @brief Updates all dynamic movement-related data of the spacecraft.
     *
     * This function evaluates all relevant physical models affecting the spacecraft
     * motion, including environmental forces, actuation effects, and control inputs.
     * Based on these evaluations, the time derivatives of the spacecraft state are
     * computed and applied to update the internal state vector.
     *
     * The function does not manage simulation time or time stepping directly.
     * It is intended to be called as part of a higher-level update routine
     * (e.g. updateStep), ensuring a consistent and coordinated state update.
     *
     * All updates performed by this function are internal to the spacecraft object.
     * No partial or intermediate state is exposed to external components.
     */
    void updateMovementData(double dt);

    /**
     * @brief Propagates spacecraft kinematics while
     *        constrained to the rotating lunar surface.
     *
     * @details
     * Evaluates external forces and determines the required
     * surface reaction force for ideal sticking contact.
     *
     * Translational and rotational motion are constrained
     * to the lunar surface while contact is maintained.
     *
     * Position and attitude are propagated analytically
     * using lunar rotation.
     *
     * Inertial velocity and body-frame angular velocity
     * are derived from the corresponding rigid-body
     * kinematic constraints.
     *
     * @param dt Simulation time step [s].
     *
     * @return true if surface contact is maintained and
     *         the spacecraft state has been propagated.
     * @return false if the surface cannot maintain contact.
     *
     * @pre The spacecraft is in surface-bound motion.
     *
     * @note Relative sliding, tipping and rotational
     *       compliance are excluded from this model.
     */
    [[nodiscard]] bool updateSurfaceBoundKinematics(double dt);

    /**
     * @brief Updates all dynamic movement-related data of the spacecraft to zero
     * @param dt
     *
     * Function is used for landed or crashed states
     */
    void updateMovementDataToZero(double dt);

    /**
     * @brief Updates all derived coordinate frame representations of the spacecraft state.
     *
     * This method computes the current spacecraft state expressed in all supported
     * coordinate systems based on the current MCI truth state stored in the
     * StateVector.
     *
     * The update includes transformations between:
     *
     * - MCI (Moon-Centered Inertial)
     * - MCMF (Moon-Centered Moon-Fixed)
     * - MSC (Moon Surface Coordinates)
     * - ENU (East-North-Up)
     * - SBF (Spacecraft Body Frame)
     *
     * The provided MissionContext supplies mission-specific reference information,
     * such as the landing site definition used for ENU frame generation.
     *
     * This method should be called once per simulation step after the spacecraft
     * state has been propagated.
     *
     * @param t absolute time
     */
    void updateFrames(double dt);

    /**
     * @brief Update G-Load in preperation for sending to UI
     * @param totalAcceleration
     * @param gravityAcceleration
     * @return GLoad
     */
    void updateGLoad(const Eigen::Vector3d& totalAcceleration, const Eigen::Vector3d& gravityAcceleration);

    // -------------------------------------------------------------------------
    // Private intializer functions
    // -------------------------------------------------------------------------

    // -------------------------------------------------------------------------
    // Private setter functions
    // -------------------------------------------------------------------------
    /**
     * @brief Sets spacecraft state
     * @param newState
     *
     * Currently not used. Maybe obsolete
     */
    void setSpacecraftState(SpacecraftState newState);

    /**
     * @brief Update position to new values
     * @param 3D Vector with cartesian-coordinates [m]
     */
    void setPosition(const Eigen::Vector3d& pos);

    /**
     * @brief Sets velocity of spacecraft
     * @param 3D Vector with velocities in three dimensions [m/s]
     */
    void setVelocity(const Eigen::Vector3d& vel);

    /**
     * @brief Sets orientation of spacecraft
     * @param Quaternion with q0 Scalar component, q1 First vector component, q2 Second vector component, q3 Third vector component
     */
    void setOrientation(const Eigen::Quaterniond& q);

    /**
     * @brief Sets angular velocity of spacecraft
     * @param Angular velocity vector of the spacecraft [rad/s].
     */
    void setAngularVelocity(const Eigen::Vector3d& angVel);

    /**
     * @brief Sets GLoad
     * @param GLoad [m/²].
     */
    void setGLoad(const double& GLoad);

    // -------------------------------------------------------------------------
    // Private getter functions
    // -------------------------------------------------------------------------

    // -------------------------------------------------------------------------
    // Apply functions
    // -------------------------------------------------------------------------

    /**
     * @brief Applies landing damage based on impact velocity and spacecraft mass.
     *
     * This function calculates the percentage damage the spacecraft receives
     * during landing. The damage is proportional to the kinetic energy (KE) at impact
     * relative to a reference safe landing energy.
     *
     * The calculation steps are as follows:
     * 1. Compute the total kinetic energy of the spacecraft:
     *      KE = 0.5 * total_mass * v^2
     *      where:
     *          - total_mass = emptyMass + fuelMass
     *          - v = vertical velocity at impact [m/s]
     *
     * 2. Define a reference kinetic energy (KE_ref) corresponding to a safe landing:
     *      KE_ref = 0.5 * total_mass * v_safe^2
     *      where:
     *          - v_safe = maximum safe landing velocity
     *
     * 3. Compute proportional damage:
     *      damage_percent = KE / KE_ref
     *
     * 4. Update spacecraft integrity:
     *      new_integrity = old_integrity - damage_percent
     *      Integrity is clamped to [0, 1].
     *
     * 5. Update operational status:
     *      spacecraftIsOperational = (new_integrity >= structuralIntegrity)
     *
     * @param impactVelocity Vertical velocity at landing [m/s]
     * @param safeVelocity Maximum safe landing velocity [m/s] (default is 2 m/s)
     */
    void applyLandingDamage(double impactVelocity);

public:
    /**
     * @brief Constructs a spacecraft using parameters loaded from a configuration object.
     *
     * This constructor initializes all physical, mechanical, and inertial properties of the
     * spacecraft using the values provided in a @ref customSpacecraft configuration structure.
     * All mass properties, propulsion system parameters, inertial characteristics, initial
     * state vectors, and integrity limits are copied directly into the spacecraft instance.
     *
     * The spacecraft’s main engine, thrust model, inertia model, and initial state (position,
     * rotation, velocity, and center of mass) are fully initialized based on this configuration.
     *
     * @param landerMoon
     *     A configuration structure containing complete physical and operational parameters
     *     of the spacecraft. Fields include:
     *       - @c emptyMass                 Dry mass of the spacecraft (kg)
     *       - @c fuelM                     Initial fuel mass (kg)
     *       - @c maxFuelM                  Maximum fuel capacity (kg)
     *
     *       - @c maxT                      Maximum main engine thrust (N)
     *       - @c Isp                       Specific impulse of the main engine (s)
     *       - @c timeConstant              Engine throttle response time constant (s)
     *       - @c responseRate              Maximum engine thrust rate-of-change (1/s)
     *       - @c B_mainThrustDirection     Direction of thrust vector in body frame (unit vector)
     *       - @c B_mainThrustPosition      Thrust application point relative to body origin (m)
     *
     *       - @c Ixx                       Moment of inertia around body X-axis (kg·m²)
     *       - @c Iyy                       Moment of inertia around body Y-axis (kg·m²)
     *       - @c Izz                       Moment of inertia around body Z-axis (kg·m²)
     *
     *       - @c B_initialPos              Initial spacecraft position in body coordinates (m)
     *       - @c B_initialRot              Initial spacecraft rotation in body coordinates (rad)
     *       - @c B_initialCenterOfMass     Initial center of mass location (m)
     *       - @c initialVelocity           Initial velocity vector in body frame (m/s)
     *
     *       - @c structuralIntegrity       Percentage threshold below which spacecraft fails (%)
     *       - @c safeVelocity              Maximum safe landing velocity (m/s)
     *
     * The constructor assumes that the provided configuration structure has been validated
     * prior to construction (e.g., via JSON loader or configuration class).
     */
    spacecraft(customSpacecraft lMoon, MissionContext mContext);

    /**
     * @brief Destructor
     *
     * Cleans up resources if needed. Currently trivial.
     */
    ~spacecraft();

    // -------------------------------------------------------------------------
    // Updater functions
    // -------------------------------------------------------------------------

    /**
     * @brief Advances the simulation by one discrete time step.
     *
     * This function performs a complete and physically consistent state update
     * of the spacecraft over the given time increment. It triggers the evaluation
     * of all relevant dynamic models (e.g. environment, actuation, and control),
     * computes the time derivatives of the full state vector, and integrates the
     * result over the specified time step.
     *
     * The update is executed as a single, atomic operation to ensure that the
     * translational and rotational states remain synchronized. No partial state
     * updates are exposed during the execution of this function.
     *
     * This method is intended to be called exactly once per simulation time step
     * by the simulation controller.
     *
     * @param dt Simulation time step [s].
     */
    void updateStep(double dt);

    /**
     * @brief Updates spacecraft integrity in case of damage
     * 
     * If the spacecraft sustains damage, this function adds the damage to 
     * the spacecraft's integrity. Funktion updates spacecraftIntegrity automatically
     * 
     * @note Damage (delta) has to be a negative value! 
     * 
     * 
     * Damage will deduct the integrity of spacecraft
     * - @ref spacecraftIntegrity
     */
    void updateSpacecraftIntegrity();

    /**
     * @brief Set thrust up to specific level for main engine
     * @param targetThrustInPercentage clamped to [0, 1] where 1 is 100% of max thrust
     * 
     * This function initiates the main engine and provide thrust for spacecraft. It 
     * provides thrust until the setted target thrust is reached.
     */
    void setMainEngineThrust(const double &targetThrustInPercentage);

    /**
     * @brief Set thrust for RCS engines up to specific level
     * @param targetThrust Thrust clamped to [0, 1] where 1 is 100% of max thrust
     *
     * This function initiates the RCS (Reaction Control System) engines and provide thrust for spacecraft. It
     * provides thrust until the setted target thrust is reached.
     */
    void setTargetRCSThrust(const Eigen::Vector3d &targetThrustInPercentage, const EngineType &engineType);

    /**
     * @brief Set Console Text for output in cockpit page
     * @param txt as std string
     */
    void setConsoleText(const std::string &txt);

    /**
     * @brief compute optimization
     * @return vector with optimized thrust controls
     */
    std::vector<double> compute_optimization(double h0, double v0, double m0, double dt);

    // -------------------------------------------------------------------------
    // Requester functions
    // -------------------------------------------------------------------------
    /**
     * @brief Returns the current totalthrust.
     *
     * Queries the thrust orchestration for sum of all thrust forces.
     * This function gets called for physics calculation
     *
     * @return Current thrust vector [N]
     */
    Eigen::Vector3d requestTotalThrust() const;

    /**
     * @brief Returns the commanded main engine thrust.
     *
     * Queries the propulsion model for the desired main engine thrust as provided
     * by the guidance or control system prior to actuator dynamics and limitations.
     *
     * @return Commanded main engine thrust vector [N]
     */
    Eigen::Vector3d requestMainEngineTargetThrust() const;

    /**
     * @brief Returns the actual main engine thrust.
     *
     * Queries the propulsion model for the current thrust generated by the main
     * engine after applying actuator dynamics and physical constraints.
     *
     * @return Actual main engine thrust vector [N]
     */
    Eigen::Vector3d requestMainEngineThrust() const;

    /**
     * @brief Returns the commanded main engine thrust as percentage.
     *
     * Provides the commanded thrust level relative to the maximum available
     * main engine thrust.
     *
     * @return Commanded thrust as percentage of maximum thrust [%]
     */
    Eigen::Vector3d requestMainEngineThrustInPercentage() const;

    /**
     * @brief Return thrust direction of engine due to config paramter
     * @return Thrust direction as Eigen::Vector3d
     */
    Eigen::Vector3d requestMainEngineDirection() const;

    /**
     * @brief Returns the current main engine fuel consumption rate.
     *
     * Queries the propulsion model for the instantaneous propellant mass flow
     * associated with the main engine.
     *
     * @return Fuel mass flow rate [kg/s]
     */
    double requestMainEngineLiveFuelConsumption() const;

    /**
     * @brief Returns the complete runtime state of all configured RCS engines.
     *
     * Requests the current dynamic state of every Reaction Control System (RCS)
     * thruster managed by the propulsion subsystem.
     *
     * The returned container includes one state entry per individual RCS engine
     * and contains both:
     * - dynamic runtime data (thrust levels, actuator state)
     * - lightweight engine metadata (ID, name, axis, direction)
     *
     * The data is primarily intended for:
     * - cockpit visualization
     * - frontend telemetry
     * - debugging and validation
     * - telemetry export and post-processing
     * - future research workflows
     *
     * Both translational and rotational RCS thrusters may be included depending
     * on the active spacecraft configuration.
     *
     * @return Vector containing the runtime state of all configured RCS engines.
     */
    std::vector<RCS_ThrustState> requestFullRCSEngineData() const;

    /**
     * @brief Returns the commanded RCS thrust vector.
     *
     * Queries the propulsion model for the desired RCS thrust vector prior to
     * actuator dynamics, allocation, and saturation effects.
     *
     * @return Commanded RCS thrust vector [N]
     */
    Eigen::Vector3d requestRCSTargetThrust() const;

    /**
     * @brief Returns the actual RCS thrust vector.
     *
     * Queries the propulsion model for the resulting RCS thrust vector after
     * actuator dynamics, allocation, and physical constraints have been applied.
     *
     * @return Actual RCS thrust vector [N]
     */
    Eigen::Vector3d requestRCSThrust() const;

    /**
     * @brief Returns the commanded RCS thrust as percentage.
     *
     * Provides the commanded RCS thrust vector relative to the available thrust
     * authority along each axis.
     *
     * @return Commanded RCS thrust as percentage [%]
     */
    Eigen::Vector3d requestRCSThrustInPercentage() const;

    /**
     * @brief Returns the current RCS fuel consumption rate.
     *
     * Queries the propulsion model for the instantaneous propellant mass flow
     * associated with the RCS.
     *
     * @return Fuel mass flow rate [kg/s]
     */
    double requestRCSLiveFuelConsumption() const;

    // -------------------------------------------------------------------------
    // Public setter functions
    // -------------------------------------------------------------------------

    /**
     * @brief Set inital position
     * Sets position only in spacecraftdata struct.
     * This function has no rights to wirte into statevector!
     */
    void setInitalPosition(const Eigen::Vector3d& position);

    /**
     * @brief Set inital velocity
     * Sets velocity only in spacecraftdata struct.
     * This function has no rights to wirte into statevector!
     */
    void setInitalVelocity(const Eigen::Vector3d& velocity);


    // -------------------------------------------------------------------------
    // Public getter functions
    // -------------------------------------------------------------------------

    /**
     * @brief Returns a consolidated snapshot of the current simulation state.
     *
     * Collects the current spacecraft, navigation, propulsion, fuel, load, and
     * console data required by the telemetry pipeline and combines them into a
     * single simulation data structure.
     *
     * The returned data represents the simulation state at the time of the
     * request and serves as the primary data source for the TelemetryMapper.
     * Individual subsystem states are queried from their respective owners and
     * assembled without modifying the underlying simulation state.
     *
     * The collected data includes:
     * - spacecraft state and navigation state vector
     * - main engine thrust state and propellant consumption
     * - individual RCS engine states
     * - fuel tank states and total remaining propellant mass
     * - current G-load
     * - spacecraft console output
     *
     * The reported vertical position is adjusted by the lunar radius to provide
     * altitude relative to the lunar surface rather than the absolute MCI
     * position component.
     *
     * @return Consolidated snapshot of the current simulation data.
     */
    simData getFullSimulationData() const;

    /**
     * @brief getter for Integrity
     * @return [%] integrity
     */
    double getIntegrity();

     /**
     * @brief Return current state of spacecraft
     * @return Current state of space craft organized in a full state struct
     */
    const StateVector& getState() const;

    /**
     * @brief Returns the current spacecraft position expressed in the
     * Moon-Centered Inertial (MCI) frame.
     *
     * This value is part of the authoritative translational state used for
     * physics propagation.
     *
     * @return Spacecraft position in MCI coordinates [m].
     */
    Eigen::Vector3d MCI_getPosition() const;


    /**
     * @brief Returns the current spacecraft velocity expressed in the
     * Moon-Centered Inertial (MCI) frame.
     *
     * This value is part of the authoritative translational state used for
     * physics propagation.
     *
     * @return Spacecraft velocity in MCI coordinates [m/s].
     */
    Eigen::Vector3d MCI_getVelocity() const;


    /**
     * @brief Returns the current spacecraft attitude relative to the
     * inertial reference frame.
     *
     * @return Attitude quaternion in scalar-first convention
     *         (w, x, y, z).
     */
    Eigen::Quaterniond IB_getOrientation() const;


    /**
     * @brief Returns the current spacecraft angular velocity expressed in the
     * Spacecraft Body Frame (SBF).
     *
     * @return Angular velocity vector in SBF coordinates [rad/s].
     */
    Eigen::Vector3d SBF_getAngularVelocity() const;


    /**
     * @brief Returns the current spacecraft position expressed in the local
     * East-North-Up (ENU) frame of the configured landing site.
     *
     * The ENU position is derived from the authoritative MCI state and represents
     * the spacecraft relative to the landing-site reference frame.
     *
     * Components:
     * - x: East
     * - y: North
     * - z: Up
     *
     * @return Spacecraft position in ENU coordinates [m].
     */
    Eigen::Vector3d ENU_getPosition() const;


    /**
     * @brief Returns the current spacecraft velocity expressed in the local
     * East-North-Up (ENU) frame of the configured landing site.
     *
     * The z-component represents the local vertical velocity, where positive
     * values indicate motion upward and negative values indicate descent.
     *
     * @return Spacecraft velocity in ENU coordinates [m/s].
     */
    Eigen::Vector3d ENU_getVelocity() const;


    /**
     * @brief Returns the current spacecraft translational state expressed in the
     * local East-North-Up (ENU) frame of the configured landing site.
     *
     * The returned state is derived from the authoritative MCI state and contains
     * both position and velocity relative to the landing-site ENU frame.
     *
     * @return Current spacecraft ENU state.
     */
    const CoordinateTransformer::State& ENU_getState() const;

    /**
     * @brief Return current total mass
     * @return total mass
     * 
     * Note that total mass is constantly changing due to fuelmass 
     * which decrease in case of providing thrust
     */
    double getTotalMass();

    /**
     * @brief Return current total mass
     * Considers mass of all tanks for physical calculation
     * @return total mass of fuel [kg]
     */
    double requestTotalFuelMass() const;

    /**
     * @brief Return Fuel tank information for all installed tanks
     *
     * @return Vector with Fuel Tank Struct
     */
    std::vector<FuelTank> requestFuelTanks() const;

    /**
     * @brief Return GLoad
     * @return GLoad [m/s²]
     */
    double getGload() const;

    /**
     * @brief Returns the current spacecraft console output.
     *
     * Provides the current console text generated or maintained by the
     * spacecraft for display by external systems such as the cockpit frontend.
     *
     * @return Current spacecraft console text.
     */
    std::string getConsoleTxt() const;

    /**
     * @brief Getter for spacecraft state
     * @return Current spacecraft state
     */
    SpacecraftState getSpacecraftState() const;
};

#endif
