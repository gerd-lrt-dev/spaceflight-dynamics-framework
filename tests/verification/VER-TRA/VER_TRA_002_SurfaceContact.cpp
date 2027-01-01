/**
 * @file VER_TRA_002_SurfaceContact.cpp
 * @brief B19 regression for rotating lunar contact and propulsion authority.
 *
 * The equatorial fixture starts with the local inertial surface velocity.
 * Angles are in radians, time in seconds and all other quantities in SI.
 */
#include <gtest/gtest.h>
#include "spacecraft.h"
#include <cmath>

namespace {
using Vec = Eigen::Vector3d;
using Status = SpacecraftState;
constexpr double radius = 1737400.0;
constexpr double omega = 2.6617e-6;
constexpr double dt = 0.01;

customSpacecraft lander(double height, double up)
{
    customSpacecraft c{};
    c.emptyMass = 1000;
    c.maxFuelM = 100;
    c.centerOfMass.setZero();
    c.SBF_initialCenterOfMass.setZero();
    c.SBF_inertia = 100 * Eigen::Matrix3d::Identity();
    c.initialStateFrame_ = InitialStateFrame::MCI;
    c.MCI_initialPos = Vec(radius + height, 0, 0);
    c.MCI_initialVelocity = Vec(up, omega * (radius + height), 0);
    c.ENU_initialState.position.setZero();
    c.ENU_initialState.velocity.setZero();
    c.IB_initialRot = Eigen::Quaterniond::Identity();
    c.structuralIntegrity = 0.6;
    c.safeVelocity = 4;
    c.tanks_.push_back(FuelTank{0, "Tank", "Propulsion", 100, 100});
    c.engines_.push_back(EngineConfig::Create(true, 0, "Main",
        EngineType::MainEngine, 0, 300, 0.5, 8, 5000, Vec::UnitX(), Vec::Zero()));
    c.RCSengines_.push_back(RCSEngineConfig::Create(true, 1, "Translate",
        EngineType::RCS_translation, "X", 0, 300, 40, 0, 0.05, 0.05, 0,
        Vec::UnitX(), Vec::Zero()));
    c.RCSengines_.push_back(RCSEngineConfig::Create(true, 2, "Rotate",
        EngineType::RCS_rotation, "Z", 0, 300, 40, 0, 0.05, 0.05, 0,
        Vec::UnitY(), Vec::UnitX()));
    return c;
}

void checkCommands(spacecraft& s, bool allowed)
{
    s.setMainEngineThrust(1);
    s.setTargetRCSThrust(Vec::UnitX(), EngineType::RCS_translation);
    s.setTargetRCSThrust(Vec::UnitZ(), EngineType::RCS_rotation);
    EXPECT_NEAR(s.requestMainEngineTargetThrust().norm(), allowed ? 5000 : 0, 1e-9);
    const auto jets = s.requestFullRCSEngineData();
    ASSERT_EQ(jets.size(), 2u);
    for (const auto& jet : jets)
        EXPECT_NEAR(jet.targetThrust, allowed ? 40 : 0, 1e-9);
}

TEST(VER_TRA_002_SurfaceContact, OperationalAcceptsCommands)
{
    spacecraft s(lander(100, 0), MissionContext{});
    ASSERT_EQ(s.getSpacecraftState(), Status::Operational);
    checkCommands(s, true);
}

TEST(VER_TRA_002_SurfaceContact, StationaryStartBlocksCommandsBeforeFirstStep)
{
    for (auto frame : {InitialStateFrame::MCI, InitialStateFrame::ENU})
    {
        auto c = lander(0, 0);
        c.initialStateFrame_ = frame;
        spacecraft s(c, MissionContext{});
        ASSERT_EQ(s.getSpacecraftState(), Status::Landed);
        checkCommands(s, false);
        s.updateStep(dt);
        ASSERT_EQ(s.getSpacecraftState(), Status::Landed);
        EXPECT_DOUBLE_EQ(s.getIntegrity(), 1);
        EXPECT_NEAR(s.getGload(), (1.635 - omega * omega * radius) / 9.80665, 1e-10);
        checkCommands(s, false);
    }
}

void checkImpact(double speed, Status expected)
{
    spacecraft s(lander(1, -speed), MissionContext{});
    ASSERT_EQ(s.getSpacecraftState(), Status::Operational);
    for (int i = 0; i < 200 && s.getSpacecraftState() == Status::Operational; ++i)
        s.updateStep(dt);
    ASSERT_EQ(s.getSpacecraftState(), expected);
    const double integrity = s.getIntegrity();
    EXPECT_LT(integrity, 1);
    checkCommands(s, false);
    const Vec origin = s.ENU_getState().position;
    for (int i = 0; i < 2000; ++i)
    {
        s.updateStep(dt);
        ASSERT_EQ(s.getSpacecraftState(), expected);
        ASSERT_DOUBLE_EQ(s.getIntegrity(), integrity);
        ASSERT_LT(s.ENU_getState().velocity.norm(), 1e-9);
        ASSERT_LT((s.ENU_getState().position - origin).norm(), 1e-7);
    }
    EXPECT_NEAR(s.MCI_getVelocity().norm(), omega * radius, 1e-9);
    EXPECT_NEAR(s.getGload(), (1.635 - omega * omega * radius) / 9.80665, 1e-10);
}

TEST(VER_TRA_002_SurfaceContact, LandedRemainsBound) { checkImpact(1, Status::Landed); }
TEST(VER_TRA_002_SurfaceContact, CrashedRemainsBound) { checkImpact(3, Status::Crashed); }
TEST(VER_TRA_002_SurfaceContact, DestroyedRemainsBound) { checkImpact(5, Status::Destroyed); }

// A descending lander builds up thrust before contact. The shutdown
// removes the command, while the PT1 actuator can still cause liftoff.
TEST(VER_TRA_002_SurfaceContact, ResidualThrustCanReleaseContact)
{
    spacecraft s(lander(1.0, -2), MissionContext{});
    s.setMainEngineThrust(1);
    for (int i = 0; i < 100 && s.getSpacecraftState() == Status::Operational; ++i)
        s.updateStep(dt);
    ASSERT_EQ(s.getSpacecraftState(), Status::Landed);
    const double integrity = s.getIntegrity();
    EXPECT_TRUE(s.requestMainEngineTargetThrust().isZero());
    EXPECT_GT(s.requestMainEngineThrust().norm(), 1100 * 1.635);
    s.updateStep(dt);
    EXPECT_EQ(s.getSpacecraftState(), Status::Operational);
    EXPECT_GT(s.ENU_getState().velocity.z(), 0);
    EXPECT_DOUBLE_EQ(s.getIntegrity(), integrity);
}

TEST(VER_TRA_002_SurfaceContact, MaintainsTiltOverOneLunarRotation)
{
    auto c = lander(0, 0);
    c.IB_initialRot = Eigen::AngleAxisd(0.7, Vec::UnitY());
    spacecraft s(c, MissionContext{});
    constexpr int steps = 4096;
    const double angle = 2 * std::acos(-1.0) / steps;
    const Vec bodyRate = c.IB_initialRot.conjugate() * Vec(0, 0, omega);
    // Accelerated constraint test with no thrust and constant angular speed.
    for (int i = 1; i <= steps; ++i)
    {
        s.updateStep(angle / omega);
        const Eigen::Quaterniond expected =
            Eigen::AngleAxisd(i * angle, Vec::UnitZ()) * c.IB_initialRot;
        ASSERT_EQ(s.getSpacecraftState(), Status::Landed);
        ASSERT_NEAR(s.IB_getOrientation().norm(), 1, 1e-12);
        ASSERT_LT(s.IB_getOrientation().angularDistance(expected), 1e-10);
        ASSERT_LT((s.SBF_getAngularVelocity() - bodyRate).norm(), 1e-15);
        ASSERT_NEAR(s.MCI_getPosition().norm(), radius, 1e-8);
    }
}

TEST(VER_TRA_002_SurfaceContact, RequiresPositiveNormalReaction)
{
    const SurfaceContactModel model;
    const Vec r(radius, 0, 0);
    const Vec w(0, 0, omega);
    const Vec external(-1635, 12, 0);
    const auto contact = model.computeReactionForce(r, external, w, 1000);
    ASSERT_TRUE(contact.contactMaintained);
    EXPECT_NEAR(contact.requiredNormalForce, 1635 - 1000 * omega * omega * radius, 1e-9);
    EXPECT_NEAR(contact.reactionForce.y(), -12, 1e-12);
    for (double outward : {0.0, 1.0})
    {
        const auto free = model.computeReactionForce(r, Vec(outward, 12, 0), Vec::Zero(), 1000);
        EXPECT_FALSE(free.contactMaintained);
        EXPECT_TRUE(free.reactionForce.isZero());
    }
}

TEST(VER_TRA_002_SurfaceContact, SingleInelasticImpulseRelativeToMovingSurface)
{
    const SurfaceContactModel model;
    const Vec w(0, 0, omega);
    const Vec surface(0, radius * omega, 0);
    const Vec relative(-2, 1, 3);
    const auto hit = model.resolveImpact(Vec(radius - 0.1, 0, 0),
        surface + relative, w, 1000, radius);
    ASSERT_TRUE(hit.impactResolved);
    EXPECT_NEAR(hit.normalImpactSpeed, 2, 1e-12);
    EXPECT_LT((hit.contactImpulse + 1000 * relative).norm(), 1e-9);
    EXPECT_LT((hit.postImpactVelocity - surface).norm(), 1e-12);
    for (double speed : {-5e-13, 0.0, 1.0})
    {
        const auto next = model.resolveImpact(hit.contactPosition,
            surface + speed * Vec::UnitX(), w, 1000, radius);
        EXPECT_FALSE(next.impactResolved);
        EXPECT_TRUE(next.contactImpulse.isZero());
    }
}
} // namespace
