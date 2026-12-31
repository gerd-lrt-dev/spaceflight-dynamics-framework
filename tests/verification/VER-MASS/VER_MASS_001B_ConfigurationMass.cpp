/**
 * @file VER_MASS_001B_ConfigurationMass.cpp
 * @brief T28 / #115: characterize the current parseLander mass fallbacks.
 *
 * These cases record today's behavior. D37 (#97) owns the validation policy
 * and diagnostics for invalid inputs.
 */
#include <cmath>
#include <gtest/gtest.h>
#include "jsonConfigReader.h"

namespace
{
// Minimal ENU spacecraft based on ui/Resources/configs/lander.json.
// Vary one mass at a time and keep the second tank as a control.
nlohmann::json landerConfig()
{
    return nlohmann::json::parse(R"json({
        "emptyMass": 800.5,
        "centerOfMass": {"x": 0, "y": 0, "z": 0.2},
        "Ixx": 850, "Iyy": 910, "Izz": 720,
        "initialState": {
            "positionFrame": "ENU",
            "velocityFrame": "ENU",
            "ENU_InitialPosition": {"east": 0, "north": 0, "up": 1000},
            "ENU_InitialVelocity": {"east": 0, "north": 0, "up": 0},
            "IB_InitialOrientation": {"w": 1, "x": 0, "y": 0, "z": 0},
            "SBF_InitialCenterOfMass": {"x": 0, "y": 0, "z": 0.2}
        },
        "structuralIntegrity": 0.25,
        "safeVelocity": 5,
        "engines": [],
        "tanks": [
            {"id": 0, "name": "MainTank", "role": "main", "fuelMass": 5.25},
            {"id": 1, "name": "RCSTank", "role": "rcs", "fuelMass": 2.5}
        ]
    })json");
}

// All masses are in kg. The parser copies the input or assigns a constant,
// with no integration or conversion. These values are exact in binary.
void expectTank(const FuelTank& tank, double fuelKg)
{
    SCOPED_TRACE(tank.name);
    EXPECT_TRUE(std::isfinite(tank.mass));
    EXPECT_TRUE(std::isfinite(tank.capacity));
    EXPECT_GE(tank.mass, 0.0);
    EXPECT_GE(tank.capacity, 0.0);
    EXPECT_EQ(tank.mass, fuelKg);
    EXPECT_EQ(tank.capacity, fuelKg);
}

void expectMasses(const customSpacecraft& lander, double dryKg, double mainFuelKg)
{
    EXPECT_TRUE(std::isfinite(lander.emptyMass));
    EXPECT_GT(lander.emptyMass, 0.0);
    EXPECT_EQ(lander.emptyMass, dryKg);

    ASSERT_EQ(lander.tanks_.size(), 2u);
    EXPECT_EQ(lander.tanks_[0].id, 0);
    expectTank(lander.tanks_[0], mainFuelKg);
    EXPECT_EQ(lander.tanks_[1].id, 1);
    expectTank(lander.tanks_[1], 2.5);
}
}

TEST(VER_MASS_001B_ConfigurationMass, PreservesPositiveMasses)
{
    expectMasses(jsonConfigReader::parseLander(landerConfig()), 800.5, 5.25);
}

TEST(VER_MASS_001B_ConfigurationMass, ZeroDryMassFallsBackToOneKg)
{
    auto config = landerConfig();
    config.at("emptyMass") = 0.0;
    expectMasses(jsonConfigReader::parseLander(config), 1.0, 5.25);
}

TEST(VER_MASS_001B_ConfigurationMass, NegativeDryMassFallsBackToOneKg)
{
    auto config = landerConfig();
    config.at("emptyMass") = -4.5;
    expectMasses(jsonConfigReader::parseLander(config), 1.0, 5.25);
}

TEST(VER_MASS_001B_ConfigurationMass, ZeroFuelGivesZeroMassAndCapacity)
{
    auto config = landerConfig();
    config.at("tanks").at(0).at("fuelMass") = 0.0;
    expectMasses(jsonConfigReader::parseLander(config), 800.5, 0.0);
}

TEST(VER_MASS_001B_ConfigurationMass, NegativeFuelGivesZeroMassAndCapacity)
{
    auto config = landerConfig();
    config.at("tanks").at(0).at("fuelMass") = -3.25;
    expectMasses(jsonConfigReader::parseLander(config), 800.5, 0.0);
}
