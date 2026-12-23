#ifndef SURFACECONTACTMODEL_H
#define SURFACECONTACTMODEL_H

#include <eigen3/Eigen/Dense>

/**
 * @struct SurfaceContactResult
 * @brief Represents the result of a surface contact
 *        force evaluation.
 *
 * @details
 * Contains the required contact reaction, its normal
 * and tangential components, and the resulting contact
 * condition.
 *
 * All force vectors are expressed in the MCI frame.
 */
struct SurfaceContactResult
{
    /**
     * @brief Physically applied surface reaction force
     *        in MCI [N].
     */
    Eigen::Vector3d reactionForce = Eigen::Vector3d::Zero();

    /**
     * @brief Required signed normal force [N].
     *
     * A negative value indicates that maintaining
     * surface contact would require a tensile force.
     */
    double requiredNormalForce = 0.0;

    /**
     * @brief Required tangential contact force
     *        in MCI [N].
     */
    Eigen::Vector3d requiredTangentialForce = Eigen::Vector3d::Zero();

    /**
     * @brief Indicates whether the surface contact
     *        constraint can be maintained.
     */
    bool contactMaintained = false;
};

/**
 * @class SurfaceContactModel
 * @brief Evaluates translational contact forces between
 *        a spacecraft and a rotating spherical surface.
 *
 * @details
 * The model assumes:
 * - A rigid spherical surface.
 * - Constant planetary angular velocity.
 * - Unilateral normal contact.
 * - Ideal sticking contact while supported.
 *
 * The required reaction force is derived from the
 * translational equations of motion:
 *
 * \f[
 * \mathbf{F}_{C} =
 * m \left(
 * \boldsymbol{\omega} \times
 * (\boldsymbol{\omega} \times \mathbf{r})
 * \right)
 * - \mathbf{F}_{external}
 * \f]
 *
 * @note Impact resolution and state propagation are
 *       handled separately.
 */

class SurfaceContactModel
{
public:

    /**
     * @brief Evaluates the surface reaction force.
     *
     * @param position Spacecraft position in MCI [m].
     *
     * @param externalForce Resultant external force
     *        excluding surface contact forces in MCI [N].
     *
     * @param angularVelocity Angular velocity of the
     *        planetary body in MCI [rad/s].
     *
     * @param mass Current spacecraft mass [kg].
     *
     * @return Surface contact evaluation result.
     *
     * @pre The spacecraft is in geometric contact
     *      with the surface.
     * @pre The spacecraft is initially stationary
     *      relative to the surface.
     * @pre The position vector has a finite,
     *      non-zero norm.
     * @pre The spacecraft mass is finite and positive.
     */
    [[nodiscard]] SurfaceContactResult computeReactionForce(
        const Eigen::Vector3d& position,
        const Eigen::Vector3d& externalForce,
        const Eigen::Vector3d& angularVelocity,
        double mass
        ) const;
};
#endif // SURFACECONTACTMODEL_H
