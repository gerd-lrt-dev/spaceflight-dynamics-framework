/**
 * @file VER_MASS_001_FuelConsumption.cpp
 * @brief T09: analytical and integrated fuel consumption / mass verification.
 *
 * @details Reference: VER_MASS_001.md. All expected thrust, flow and
 * mass values are calculated independently from the documented engine law.
 * The actual spacecraft update path is exercised; no mock propulsion or
 * mass update is used. Lunar gravity is removed analytically from the
 * observed velocity increment because spacecraft has no gravity-off API.
 */
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <vector>

#include "spacecraft.h"
#include "environmentConfig.h"
#include "Thrust/BasicMainEngineModel.h"

namespace
{
constexpr double kDry = 100.0;
constexpr double kFuel = 20.0;
constexpr double kIsp = 100.0;
// Independent, frozen acceptance reference for EnvironmentConfig::earthGravity.
// B15 / #95: production engines must consume the central constant; this
// reference must not follow an unintended change in that configuration.
constexpr double kG0 = 9.81;
constexpr double kA = 98.0665;
constexpr double kB = 49.03325;
constexpr double kDt = 0.1;
constexpr double kTau = 0.05; // Minimum valid configured main-engine time constant.
constexpr int kSteps = 100;
constexpr double kFlowTol = 1e-10;
constexpr double kMassTol = 1e-9;
constexpr double kForceTol = 1e-9;
constexpr double kAccTol = 1e-9;
constexpr double kMu = 1.635 * 1737400.0 * 1737400.0;

EngineConfig engine(int id, double magnitude, double direction = 1.0)
{
    return EngineConfig::Create(true, id, id == 0 ? "Engine A" : "Engine B",
        EngineType::MainEngine, 0, kIsp, kTau, 8.0, magnitude,
        Eigen::Vector3d(direction, 0.0, 0.0), Eigen::Vector3d::Zero());
}

customSpacecraft configuration(double fuel = kFuel, bool two = false,
                               double directionB = 1.0)
{
    customSpacecraft cfg{};
    cfg.emptyMass = kDry;
    cfg.fuelM = fuel;
    cfg.maxFuelM = kFuel;
    cfg.centerOfMass.setZero();
    cfg.SBF_initialCenterOfMass.setZero();
    cfg.SBF_inertia = Eigen::Matrix3d::Identity() * 100.0;
    cfg.initialStateFrame_ = InitialStateFrame::MCI;
    cfg.MCI_initialPos = Eigen::Vector3d(1837400.0, 0.0, 0.0);
    cfg.MCI_initialVelocity = Eigen::Vector3d(0.0, 100.0, 0.0);
    cfg.ENU_initialState.position.setZero();
    cfg.ENU_initialState.velocity.setZero();
    cfg.IB_initialRot = Eigen::Quaterniond::Identity();
    cfg.structuralIntegrity = 0.25;
    cfg.safeVelocity = 5.0;
    cfg.tanks_.push_back(FuelTank{0, "Test tank", "Propulsion", kFuel, fuel});
    cfg.engines_.push_back(engine(0, kA));
    if (two)
        cfg.engines_.push_back(engine(1, kB, directionB));
    return cfg;
}

MissionContext mission()
{
    MissionContext ctx{};
    ctx.MSC_LandingSite.latitude = 0.0;
    ctx.MSC_LandingSite.longitude = 0.0;
    ctx.MSC_LandingSite.altitude = 0.0;
    return ctx;
}

// Exact first-order step response to a constant target from zero initial thrust.
double expectedThrust(double target, int step)
{
    return target * (-std::expm1(-step * kDt / kTau));
}

double expectedFlow(double target, int step)
{
    return expectedThrust(target, step) / (kIsp * kG0);
}

// Closed-form sum of the right-endpoint flow samples, not a production recurrence.
double expectedConsumed(double target, int steps)
{
    const double r = std::exp(-kDt / kTau);
    return target * kDt / (kIsp * kG0)
        * (steps - r * (-std::expm1(-steps * kDt / kTau)) / (1.0 - r));
}

void expectVector(const Eigen::Vector3d& actual, const Eigen::Vector3d& expected,
                  double tolerance)
{
    ASSERT_TRUE(actual.allFinite());
    for (int i = 0; i < 3; ++i)
        EXPECT_NEAR(actual[i], expected[i], tolerance) << "component " << i;
}

void expectMass(spacecraft& vehicle, double fuel)
{
    const double actualFuel = vehicle.requestTotalFuelMass();
    const double actualMass = vehicle.getTotalMass();
    ASSERT_TRUE(std::isfinite(actualFuel));
    ASSERT_TRUE(std::isfinite(actualMass));
    EXPECT_GE(actualFuel, 0.0);
    EXPECT_GE(actualMass, kDry);
    EXPECT_NEAR(actualFuel, fuel, kMassTol) << "remaining fuel";
    EXPECT_NEAR(actualMass, kDry + fuel, kMassTol) << "total mass";
    EXPECT_NEAR(actualMass, kDry + actualFuel, kMassTol)
        << "post-step mass and tank state must be synchronized";
}

// Production spacecraft includes central gravity. Remove its independent
// analytical contribution at the pre-step position to isolate thrust acceleration.
Eigen::Vector3d thrustAcceleration(spacecraft& vehicle,
                                   const Eigen::Vector3d& prePosition,
                                   const Eigen::Vector3d& preVelocity)
{
    const double radius = prePosition.norm();
    const Eigen::Vector3d gravity = -kMu * prePosition / (radius * radius * radius);
    return (vehicle.MCI_getVelocity() - preVelocity) / kDt - gravity;
}
} // namespace

TEST(VER_MASS_001_FuelConsumption, EnvironmentGravityMatchesReferenceConvention)
{
    const EnvironmentConfig environment{};
    EXPECT_DOUBLE_EQ(environment.earthGravity, kG0)
        << "Central Earth gravity convention changed; review reference dataset.";
}

TEST(VER_MASS_001_FuelConsumption, TC01_ConstantEngineOperation)
{
    spacecraft vehicle(configuration(), mission());
    vehicle.setMainEngineThrust(1.0);
    expectMass(vehicle, kFuel);
    double previousFuel = kFuel;

    for (int step = 1; step <= kSteps; ++step)
    {
        SCOPED_TRACE(::testing::Message() << "TC01 step " << step);
        vehicle.updateStep(kDt);
        const double flow = expectedFlow(kA, step);
        EXPECT_NEAR(vehicle.requestMainEngineLiveFuelConsumption(), flow, kFlowTol);
        expectVector(vehicle.requestTotalThrust(),
                     Eigen::Vector3d(expectedThrust(kA, step), 0.0, 0.0), kForceTol);
        const double currentFuel = vehicle.requestTotalFuelMass();
        EXPECT_NEAR(previousFuel - currentFuel, flow * kDt, kMassTol);
        EXPECT_NEAR(kFuel - currentFuel, expectedConsumed(kA, step), kMassTol);
        expectMass(vehicle, kFuel - expectedConsumed(kA, step));
        previousFuel = currentFuel;
    }
}

TEST(VER_MASS_001_FuelConsumption, TC02_ZeroThrust)
{
    spacecraft vehicle(configuration(), mission());
    vehicle.setMainEngineThrust(0.0);
    expectMass(vehicle, kFuel);

    for (int step = 1; step <= kSteps; ++step)
    {
        SCOPED_TRACE(::testing::Message() << "TC02 step " << step);
        const auto position = vehicle.MCI_getPosition();
        const auto velocity = vehicle.MCI_getVelocity();
        vehicle.updateStep(kDt);
        EXPECT_NEAR(vehicle.requestMainEngineLiveFuelConsumption(), 0.0, kFlowTol);
        expectVector(vehicle.requestTotalThrust(), Eigen::Vector3d::Zero(), kForceTol);
        expectVector(thrustAcceleration(vehicle, position, velocity),
                     Eigen::Vector3d::Zero(), kAccTol);
        expectMass(vehicle, kFuel);
    }
}

TEST(VER_MASS_001_FuelConsumption, TC03_IndividualEngineFlows)
{
    // Separate production engine instances expose individual flow directly;
    // spacecraft exposes only aggregate main-engine flow.
    basicMainEngineModel a(engine(0, kA));
    basicMainEngineModel b(engine(1, kB));
    a.setTargetInPercentage(1.0);
    b.setTargetInPercentage(1.0);
    for (int step = 1; step <= kSteps; ++step)
    {
        SCOPED_TRACE(::testing::Message() << "TC03 individual step " << step);

        a.updateActuatorState(kDt);
        a.updateThrust(1.0);

        b.updateActuatorState(kDt);
        b.updateThrust(1.0);

        EXPECT_NEAR(a.getFuelConsumption(), expectedFlow(kA, step), kFlowTol);
        EXPECT_NEAR(b.getFuelConsumption(), expectedFlow(kB, step), kFlowTol);
    }
}

TEST(VER_MASS_001_FuelConsumption, TC03_SharedTankAndOpposingThrust)
{
    for (double direction : {1.0, -1.0})
    {
        spacecraft vehicle(configuration(kFuel, true, direction), mission());
        vehicle.setMainEngineThrust(1.0);
        expectMass(vehicle, kFuel);
        double previousFuel = kFuel;
        for (int step = 1; step <= kSteps; ++step)
        {
            SCOPED_TRACE(::testing::Message() << "TC03 direction B=" << direction
                                             << ", step " << step);
            vehicle.updateStep(kDt);
            const double flow = expectedFlow(kA + kB, step);
            EXPECT_NEAR(vehicle.requestMainEngineLiveFuelConsumption(), flow, kFlowTol);
            const double currentFuel = vehicle.requestTotalFuelMass();
            EXPECT_NEAR(previousFuel - currentFuel, flow * kDt, kMassTol);
            EXPECT_NEAR(kFuel - currentFuel, expectedConsumed(kA + kB, step), kMassTol);
            expectMass(vehicle, kFuel - expectedConsumed(kA + kB, step));
            expectVector(vehicle.requestTotalThrust(),
                         Eigen::Vector3d(expectedThrust(kA + direction * kB, step), 0.0, 0.0),
                         kForceTol);
            previousFuel = currentFuel;
        }
    }
}

TEST(VER_MASS_001_FuelConsumption, TC04_DepletionAndDryMassBoundary)
{
    constexpr double initialFuel = 0.025;
    spacecraft vehicle(configuration(initialFuel), mission());
    vehicle.setMainEngineThrust(1.0);
    expectMass(vehicle, initialFuel);
    double expectedRemaining = initialFuel;
    double previousFuel = initialFuel;

    for (int step = 1; step <= 5; ++step)
    {
        SCOPED_TRACE(::testing::Message() << "TC04 step " << step);
        const double availableBefore = expectedRemaining;
        const double requested = expectedFlow(kA, step) * kDt;
        const double consumed = std::min(availableBefore, requested);
        expectedRemaining -= consumed;
        vehicle.updateStep(kDt);

        const double actualFuel = vehicle.requestTotalFuelMass();
        EXPECT_NEAR(previousFuel - actualFuel, consumed, kMassTol);
        expectMass(vehicle, expectedRemaining);

        // Physical impulse budget: a full-step force must not imply more
        // propellant than was available. This detects unscaled partial burns
        // without prescribing a particular internal depletion algorithm.
        const auto force = vehicle.requestTotalThrust();
        ASSERT_TRUE(force.allFinite());
        const double impulse = force.norm() * kDt;
        const double availableImpulse = availableBefore * kIsp * kG0;
        EXPECT_LE(impulse, availableImpulse + kForceTol * kDt)
            << "delivered impulse exceeds available propellant budget";

        if (availableBefore == 0.0)
        {
            expectVector(force, Eigen::Vector3d::Zero(), kForceTol);
            EXPECT_NEAR(vehicle.requestMainEngineLiveFuelConsumption(), 0.0, kFlowTol);
        }
        previousFuel = actualFuel;
    }
    EXPECT_NEAR(initialFuel - vehicle.requestTotalFuelMass(), initialFuel, kMassTol);
    EXPECT_NEAR(vehicle.getTotalMass(), kDry, kMassTol);
}

TEST(VER_MASS_001_FuelConsumption, TC05_MassDependentAcceleration)
{
    spacecraft vehicle(configuration(), mission());
    vehicle.setMainEngineThrust(1.0);
    expectMass(vehicle, kFuel);
    double previousAcceleration = 0.0;

    for (int step = 1; step <= kSteps; ++step)
    {
        SCOPED_TRACE(::testing::Message() << "TC05 step " << step);
        const auto position = vehicle.MCI_getPosition();
        const auto velocity = vehicle.MCI_getVelocity();

        // Production updateStep samples mass BEFORE consumption for dynamics.
        // Compare velocity increments to that same pre-step analytical mass.
        const double preMass = kDry + kFuel - expectedConsumed(kA, step - 1);
        vehicle.updateStep(kDt);
        const double expected = expectedThrust(kA, step) / preMass;
        const auto actual = thrustAcceleration(vehicle, position, velocity);
        expectVector(actual, Eigen::Vector3d(expected, 0.0, 0.0), kAccTol);
        EXPECT_GT(actual.x(), previousAcceleration);
        expectMass(vehicle, kFuel - expectedConsumed(kA, step));
        previousAcceleration = actual.x();
    }
}
