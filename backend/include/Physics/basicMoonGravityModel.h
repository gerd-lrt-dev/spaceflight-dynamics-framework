#pragma once

#include "Physics/iPhysicsModel.h"
#include "environmentConfig.h"

#include <eigen3/Eigen/Dense>

/**
 * @class BasicMoonGravityModel
 * @brief Simple physical model providing lunar gravity and thrust acceleration.
 *
 * This model computes the total acceleration of a spacecraft assuming:
 * - A central gravitational field originating from the moon center.
 * - No atmosphere, drag or perturbations.
 * - A thrust force acting in a given direction.
 *
 * The gravitational field is modeled as an inverse-square radial field.
 * The class is stateless except for the referenced EnvironmentConfig.
 */
class BasicMoonGravityModel : public IPhysicsModel {
public:

    /**
     * @brief Constructs the model with environment configuration data.
     *
     * @param cfg Reference to global environment configuration containing
     *            physical constants such as gravitational parameters.
     */
    BasicMoonGravityModel(const EnvironmentConfig& cfg) : configData(cfg) {}

    /**
     * @brief Computes the local lunar gravitational acceleration.
     *
     * @details
     * Evaluates the central gravitational field at the specified
     * spacecraft position in the Moon-Centered Inertial (MCI) frame.
     *
     * The gravitational acceleration is computed according to:
     *
     * \f[
     * \mathbf{g}(\mathbf{r}) =
     * -\frac{\mu_{Moon}}{\|\mathbf{r}\|^3}\mathbf{r}
     * \f]
     *
     * The result is independent of spacecraft mass, propulsion,
     * surface contact and other external forces.
     *
     * @param position Spacecraft position in MCI [m].
     *
     * @return Gravitational acceleration vector in MCI [m/s²].
     *
     * @pre The position vector must have a finite, non-zero norm.
     */
    Eigen::Vector3d computeGravityAcceleration(const Eigen::Vector3d& position) const override;

    /**
     * @brief Computes the total translational acceleration.
     *
     * @details
     * Combines the local lunar gravitational acceleration with
     * the acceleration resulting from the applied thrust force.
     *
     * @param pos Spacecraft position in MCI [m].
     * @param vel Spacecraft velocity in MCI [m/s].
     *            Currently unused by the central gravity model.
     * @param mass Current spacecraft mass [kg].
     * @param thrust Resulting thrust force vector in MCI [N].
     *
     * @return Total translational acceleration in MCI [m/s²].
     *
     * @pre The spacecraft mass must be positive.
     * @pre The position vector must have a finite, non-zero norm.
     */
    Eigen::Vector3d computeAcceleration(const Eigen::Vector3d& pos, const Eigen::Vector3d& vel, double mass, const Eigen::Vector3d& thrust) const override;

private:

    //********************************************
    //*********  MEMBERS  ************************
    //********************************************

    /**
     * @brief Reference to environment configuration containing constants.
     */
    const EnvironmentConfig& configData;

    //********************************************
    //*********  METHODS  ************************
    //********************************************
};
