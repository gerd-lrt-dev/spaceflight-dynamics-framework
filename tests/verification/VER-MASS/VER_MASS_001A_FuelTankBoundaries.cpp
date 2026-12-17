/**
 * @file VER_MASS_001A_FuelTankBoundaries.cpp
 * @brief T20 / #89: isolated production FuelTank boundary verification.
 */
#include <gtest/gtest.h>
#include "Thrust/FueltankStruct.h"

namespace
{
FuelTank makeTank()
{
    return FuelTank{0, "Test tank", "Propulsion", 20.0, 10.0};
}
}

TEST(VER_MASS_001A_FuelTankBoundaries, ConsumesKnownMass)
{
    auto tank = makeTank();
    tank.consume(2.5);
    EXPECT_DOUBLE_EQ(tank.mass, 7.5);
    EXPECT_DOUBLE_EQ(tank.fillRatio(), 0.375);
    EXPECT_FALSE(tank.empty());
}

TEST(VER_MASS_001A_FuelTankBoundaries, IgnoresNonPositiveConsumption)
{
    auto tank = makeTank();
    tank.consume(0.0);
    EXPECT_DOUBLE_EQ(tank.mass, 10.0);
    tank.consume(-2.0);
    EXPECT_DOUBLE_EQ(tank.mass, 10.0);
}

TEST(VER_MASS_001A_FuelTankBoundaries, ClampsAtEmptyTank)
{
    auto tank = makeTank();
    tank.consume(12.0);
    EXPECT_DOUBLE_EQ(tank.mass, 0.0);
    EXPECT_TRUE(tank.empty());
    EXPECT_DOUBLE_EQ(tank.fillRatio(), 0.0);
    tank.consume(1.0);
    EXPECT_DOUBLE_EQ(tank.mass, 0.0);
}
