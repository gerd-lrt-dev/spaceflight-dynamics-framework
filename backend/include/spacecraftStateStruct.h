#ifndef SPACECRAFTSTATESTRUCT_H
#define SPACECRAFTSTATESTRUCT_H

/**
 * @enum SpacecraftState
 * @brief Represents the structural and operational
 *        status of the spacecraft.
 *
 * @details
 * The spacecraft state determines operational
 * capabilities and propulsion command authority.
 *
 * Physical motion is governed independently by
 * the dynamics and surface contact models.
 */
enum class SpacecraftState
{
    Operational,  ///< Operational flight with propulsion authority.
    Landed,       ///< Structurally valid spacecraft supported by the surface.
    Crashed,      ///< Structural failure with remaining integrity.
    Destroyed     ///< Complete loss of structural integrity.
};

#endif // SPACECRAFTSTATESTRUCT_H