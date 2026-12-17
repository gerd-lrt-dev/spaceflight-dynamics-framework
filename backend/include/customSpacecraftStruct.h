#ifndef CUSTOMSPACECRAFTSTRUCT_H
#define CUSTOMSPACECRAFTSTRUCT_H

#include "Thrust/EngineConfig.h"
#include "Thrust/RCSConfig.h"
#include "Thrust/FueltankStruct.h"
#include "Coordinates/coordinateTransformer.h"

#include <vector>
#include <eigen3/Eigen/Dense>

/**
 * @brief Supported reference frames for spacecraft initial-state definition.
 *
 * Defines the frame in which the configured initial position and velocity
 * are provided before the simulation runtime state is initialized.
 *
 * - ENU: Initial state is specified relative to the configured mission
 *        landing site and is transformed to MCI during initialization.
 * - MCI: Initial state is specified directly in Moon-Centered Inertial
 *        coordinates and can be assigned directly to the runtime state.
 */
enum class InitialStateFrame
{
    ENU,
    MCI
};

/**
 * @struct customSpacecraft
 * @brief Defines all physical and configuration parameters of a spacecraft.
 *
 * All parameters are expressed in the spacecraft's body reference frame (B-frame),
 * unless explicitly stated otherwise. The struct contains mass properties,
 * propulsion characteristics, attitude-related inertial properties, and
 * frame-initialization parameters.
 */
struct customSpacecraft
{
    // -------------------------------------------------------------------------
    // Mass Properties
    // -------------------------------------------------------------------------

    double emptyMass;
    ///< [kg] Dry mass of the spacecraft (structure + engines, no fuel).

    double maxFuelM;
    ///< [kg] Maximum fuel tank capacity (optional; used for validation or HUD).

    /**
     * @brief Center of mass position in the spacecraft body-fixed frame.
     *
     * Defines the spacecraft center of mass relative to the SBF origin.
     * The value serves as the reference point for calculating engine moment
     * arms and may be updated during simulation as the mass distribution changes.
     *
     * Unit: m
     */
    Eigen::Vector3d centerOfMass{};

    // -------------------------------------------------------------------------
    // Propulsion System
    // -------------------------------------------------------------------------

    /**
     * @brief List of main engine configurations for the spacecraft.
     *
     * Each element in this vector represents a single engine of the spacecraft,
     * including its thrust capabilities, specific impulse, orientation, and
     * dynamic response properties.
     *
     * Examples of engine types:
     * - Main descent engine
     *
     * Access example:
     * @code
     * for(const auto& eng : spacecraft.engines_) {
     *     double thrust = eng.maxThrust;
     *     Eigen::Vector3d dir = eng.direction;
     * }
     * @endcode
     */
    std::vector<EngineConfig> engines_;

    /**
     * @brief List of rcs engine configurations for the spacecraft.
     *
     * Each element in this vector represents a single engine of the spacecraft,
     * including its thrust capabilities, specific impulse, orientation, and
     * dynamic response properties.
     *
     * Examples of engine types:
     * - Attitude control thrusters (RCS)
     *
     * Access example:
     * @code
     * for(const auto& eng : spacecraft.engines_) {
     *     double thrust = eng.maxThrust;
     *     Eigen::Vector3d dir = eng.direction;
     * }
     * @endcode
     */
    std::vector<RCSEngineConfig> RCSengines_;

    // -------------------------------------------------------------------------
    // Tank System
    // -------------------------------------------------------------------------

    std::vector<FuelTank> tanks_;

    // -------------------------------------------------------------------------
    // Attitude Dynamics (Rigid Body Inertia)
    // -------------------------------------------------------------------------

    /**
     * @brief Spacecraft inertia tensor expressed in the body-fixed frame (SBF).
     *
     * Defines the spacecraft's rotational inertia about its center of mass.
     * The diagonal elements represent the moments of inertia about the body
     * X-, Y-, and Z-axes, while the off-diagonal elements represent the
     * products of inertia.
     *
     * \f[
     * \mathbf{I}_{SBF} =
     * \begin{bmatrix}
     * I_{xx} & I_{xy} & I_{xz} \\
     * I_{yx} & I_{yy} & I_{yz} \\
     * I_{zx} & I_{zy} & I_{zz}
     * \end{bmatrix}
     * \f]
     *
     * For spacecraft models aligned with their principal axes, the tensor
     * is diagonal and all products of inertia are zero.
     *
     * @note Unit: [kg·m²]
     */
    Eigen::Matrix3d SBF_inertia;

    // -------------------------------------------------------------------------
    // State (Body Frame Coordinates)
    // -------------------------------------------------------------------------

    InitialStateFrame initialStateFrame_ = InitialStateFrame::MCI;
    ///< Initial State Frame given by config

    Eigen::Vector3d MCI_initialPos;
    ///< [m] Initial spacecraft position expressed in body coordinates.
    ///< Typically initial (0, 0, 0) because physics handles world/Moon coordinates.

    Eigen::Vector3d MCI_initialVelocity;
    ///< [m/s] Velocity in three spatial directions

    CoordinateTransformer::State ENU_initialState;
    ///< [m] Initial state in the ENU (East, North, Up) reference frame

    Eigen::Quaterniond IB_initialRot;
    ///< [rad] Initial orientation (pitch, yaw, roll) in body coordinates.

    Eigen::Vector3d SBF_initialCenterOfMass;
    ///< [m] Center of mass location in body frame at t=0.
    ///< Should be updated dynamically if fuel mass distribution changes.

    // -------------------------------------------------------------------------
    // Integrity & Operational Status
    // Attributes controlling spacecraft health, integrity, and operational status.
    // -------------------------------------------------------------------------

    double       structuralIntegrity;       ///< [%] Threshold at which the spacecraft becomes non-operational
    double       safeVelocity;              ///< [m/s] Velocity in which is the spacecraft able to land safely
};

#endif // CUSTOMSPACECRAFTSTRUCT_H
