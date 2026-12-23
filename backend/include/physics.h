#ifndef PHYSICS_H
#define PHYSICS_H

#include <memory>
#include <eigen3/Eigen/Dense>

#include "environmentConfig.h"
#include "spacemath.h"
#include "Physics/iPhysicsModel.h"
#include "Physics/iRotationalPhysicsModel.h"
#include "Physics/translationalForces.h"
#include "Integrators/iIntegrator.h"
#include "Sensory_Perception/iSensor.h"

/**
 * @class physics
 * @brief Orchestrator class coordinating physics model and numerical integration.
 *
 * The physics class acts as a façade and coordination layer between
 * the physical model (IPhysicsModel) and the numerical integrator
 * (IIntegrator). It does not implement physical laws or numerical
 * algorithms itself.
 *
 * Responsibilities:
 * - Query the active physics model for current acceleration.
 * - Delegate position and velocity updates to the configured integrator.
 * - Provide wrapper functions for external systems (e.g. spacecraft)
 *   to keep their interface stable and independent of internal changes.
 *
 * This design enables interchangeable physics models (e.g. Moon, Mars,
 * drag models) and integrators (Euler, RK4, Verlet) without modifying
 * higher-level systems.
 *
 * The class is intentionally lightweight and stateless except for
 * references to the selected model and integrator.
 */
class physics
{
private:
    // Constants & parameters
    EnvironmentConfig configData;
    spacemath math;
    std::shared_ptr<IPhysicsModel> model_;
    std::shared_ptr<IRotationalPhysicsModel> rotModel_;
    std::shared_ptr<IIntegrator> integrator_;
    std::shared_ptr<ISensor> sensor_;

public:
    /**
     * @brief Constructor
     */
    physics(std::shared_ptr<IPhysicsModel> model, std::shared_ptr<IRotationalPhysicsModel> rotModel, std::shared_ptr<IIntegrator> integrator, std::shared_ptr<ISensor> sensor) : model_(model), rotModel_(rotModel), integrator_(integrator), sensor_(sensor) {};

    /**
     * @brief Destructor
     */
    ~physics();

    /**
     * @brief Computes the current acceleration via the active physics model.
     *
     * Wrapper function delegating the calculation to the configured
     * IPhysicsModel implementation.
     *
     * @param thrust    Current thrust force magnitude.
     * @param mass      Current spacecraft mass.
     * @param thrustDir Normalized thrust direction vector.
     * @param pos       Current position vector.
     * @return Resulting acceleration vector.
     */
    Eigen::Vector3d computeAcc(const Eigen::Vector3d& pos, const Eigen::Vector3d& vel, double mass, const Eigen::Vector3d& thrust) const;

    /**
     * @brief Retrieves the local gravitational acceleration
     *        from the active physical model.
     *
     * @param position Spacecraft position in MCI [m].
     *
     * @return Gravitational acceleration vector in MCI [m/s²].
     */
    Eigen::Vector3d computeGravityAcceleration(const Eigen::Vector3d& position) const;

    /**
     * @brief Computes the translational acceleration from
     *        the resultant external force.
     *
     * @details
     * Applies Newton's second law using the complete
     * translational force balance in the MCI frame.
     *
     * \f[
     * \mathbf{a}_{MCI} =
     * \frac{\sum \mathbf{F}_{MCI}}{m}
     * \f]
     *
     * @param forces External force contributions in MCI [N].
     * @param mass Current total spacecraft mass [kg].
     *
     * @return Resulting translational acceleration in MCI [m/s²].
     *
     * @throws std::invalid_argument If the spacecraft mass
     *         is non-positive or non-finite.
     */
    [[nodiscard]] Eigen::Vector3d computeAccelerationFromForces(const TranslationalForces& forces, double mass) const;

    /**
     * @brief Integrates velocity using the configured integrator.
     *
     * Wrapper function delegating numerical integration to IIntegrator.
     *
     * @param vel Current velocity vector.
     * @param acc Current acceleration vector.
     * @param dt  Time step in seconds.
     * @return Updated velocity vector.
     */
    Eigen::Vector3d computeVel(const Eigen::Vector3d& vel, const Eigen::Vector3d& acc, double dt) const;

    /**
     * @brief Integrates position using the configured integrator.
     *
     * Wrapper function delegating numerical integration to IIntegrator.
     *
     * @param pos Current position vector.
     * @param vel Current velocity vector.
     * @param acc Current acceleration vector.
     * @param dt  Time step in seconds.
     * @return Updated position vector.
     */
    Eigen::Vector3d computePos(const Eigen::Vector3d& pos, const Eigen::Vector3d& vel, const Eigen::Vector3d& acc, double dt) const;

    /**
     * @brief Computes the current angular acceleration via the active rotational physics model.
     *
     * Wrapper function delegating the rotational dynamics calculation to the
     * configured IRotationalPhysicsModel implementation.
     *
     * The calculation uses the spacecraft's current angular velocity, inertia
     * tensor, and aggregated external torque. All rotational quantities are
     * expressed in the spacecraft body-fixed frame (SBF).
     *
     * For a rigid body, the underlying model typically evaluates Euler's
     * rotational equation of motion:
     *
     * \f[
     * \dot{\boldsymbol{\omega}} =
     * \mathbf{I}^{-1}
     * \left[
     * \boldsymbol{\tau}
     * -
     * \boldsymbol{\omega}
     * \times
     * \left(
     * \mathbf{I}\boldsymbol{\omega}
     * \right)
     * \right]
     * \f]
     *
     * where:
     * - \f$\boldsymbol{\omega}\f$ is the current angular velocity [rad/s]
     * - \f$\dot{\boldsymbol{\omega}}\f$ is the angular acceleration [rad/s²]
     * - \f$\mathbf{I}\f$ is the inertia tensor [kg·m²]
     * - \f$\boldsymbol{\tau}\f$ is the total applied torque [N·m]
     *
     * @param SBF_angularVelocity Current spacecraft angular velocity in SBF [rad/s].
     * @param SBF_inertia         Spacecraft inertia tensor expressed in SBF [kg·m²].
     * @param SBF_torque          Aggregated spacecraft torque expressed in SBF [N·m].
     *
     * @return Angular acceleration vector expressed in SBF [rad/s²].
     */
    Eigen::Vector3d computeAngAcc(const Eigen::Vector3d& SBF_angularVelocity, const Eigen::Matrix3d& SBF_inertia, const Eigen::Vector3d& SBF_torque) const;

    /**
     * @brief Integrates the spacecraft angular velocity using the configured integrator.
     *
     * Wrapper function delegating first-order numerical integration to
     * IIntegrator. The current angular velocity is advanced using the
     * current angular acceleration over the given simulation timestep.
     *
     * All rotational quantities are expressed in the spacecraft body-fixed
     * frame (SBF).
     *
     * @param SBF_angularVelocity     Current angular velocity in SBF [rad/s].
     * @param SBF_angularAcceleration Current angular acceleration in SBF [rad/s²].
     * @param dt                      Simulation timestep [s].
     *
     * @return Updated angular velocity vector in SBF [rad/s].
     */
    Eigen::Vector3d computeAngVel(const Eigen::Vector3d& SBF_angularVelocity, const Eigen::Vector3d& SBF_angularAcceleration, double dt) const;


    /**
     * @brief Integrates the spacecraft attitude using the configured integrator.
     *
     * Wrapper function delegating quaternion-based attitude propagation to
     * IIntegrator. The current attitude quaternion is advanced using the
     * spacecraft angular velocity over the given simulation timestep.
     *
     * The angular velocity is expressed in the spacecraft body-fixed frame
     * (SBF). The attitude quaternion represents the spacecraft orientation
     * relative to the inertial reference frame.
     *
     * @param attitude            Current spacecraft attitude quaternion.
     * @param SBF_angularVelocity Current angular velocity in SBF [rad/s].
     * @param dt                  Simulation timestep [s].
     *
     * @return Updated and normalized spacecraft attitude quaternion.
     */
    Eigen::Quaterniond computeAttitude(const Eigen::Quaterniond& attitude, const Eigen::Vector3d& SBF_angularVelocity, double dt) const;

    /**
     * @brief Computes the proper G-load experienced by the spacecraft.
     *
     * This function calculates the proper acceleration (felt acceleration)
     * excluding the gravitational component. The result is expressed in
     * multiples of Earth's standard gravity (g₀ = 9.80665 m/s²).
     *
     * The G-load corresponds to what an ideal accelerometer would measure.
     * It reflects all non-gravitational forces acting on the spacecraft,
     * such as thrust or ground reaction forces.
     *
     * If the spacecraft is landed, the ground reaction force compensates
     * gravitational acceleration, resulting in a non-zero proper G-load
     * even though the total acceleration may be zero (static equilibrium).
     *
     * @param totalAcceleration   Total acceleration acting on the spacecraft [m/s²],
     *                            typically including thrust, gravity, and
     *                            contact forces.
     * @param gravityAcceleration Gravitational acceleration vector [m/s²]
     *                            at the spacecraft's current position.
     * @param isLanded            Indicates whether the spacecraft is in
     *                            ground contact. This may be used to handle
     *                            numerical stabilization or special landing logic.
     *
     * @return Proper G-load in multiples of g₀.
     *
     * @note Proper acceleration is computed as:
     *       \f$ G = \frac{||\vec{a}_\text{total} - \vec{a}_\text{gravity}||}{g_0} \f$
     *
     * @note In free fall: totalAcceleration ≈ gravityAcceleration → G ≈ 0.
     * @note In static equilibrium on a surface: totalAcceleration = 0,
     *       but proper acceleration equals the ground reaction force,
     *       resulting in a non-zero G-load (e.g., ~0.166 g on the Moon).
     *
     * @see Eigen::Vector3d
     */
    double computeGLoad(const Eigen::Vector3d& totalAcceleration, const Eigen::Vector3d& gravityAcceleration, bool isLanded);
};

#endif
