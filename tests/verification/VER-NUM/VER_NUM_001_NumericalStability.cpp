/**
 * @file VER_NUM_001_NumericalStability.cpp
 * @brief T10 / VER-NUM-001. Analytical references and limits in VER_NUM_001.md.
 */
#include "Integrators/eulerIntegrator.h"
#include <gtest/gtest.h>

#include <array>
#include <bit>
#include <cmath>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <numbers>
#include <sstream>
#include <vector>

namespace {
using Eigen::Quaterniond;
using Eigen::Vector3d;

constexpr double duration = 1000.0;
constexpr double jerk = 1e-4;
constexpr double rate = 0.1;
constexpr double degrees = 180.0 / std::numbers::pi;
constexpr std::array steps{5000, 10000, 20000, 40000};

enum class Motion { Free, Constant, Ramp, Spin };
constexpr std::array motions{Motion::Free, Motion::Constant, Motion::Ramp, Motion::Spin};

struct Error {
    double peak = 0;
    int index = 0;
    double finalValue = 0;

    void record(double value, int sample) {
        finalValue = value;
        if (value > peak) {
            peak = value;
            index = sample;
        }
    }
};

struct Metrics {
    Error position, velocity, attitude, norm;
    double dx = 0, dv = 0, lag = 0;
};

using Sample = std::array<double, 10>;
using History = std::vector<Sample>;
constexpr std::array names{"rx", "ry", "rz", "vx", "vy", "vz", "qw", "qx", "qy", "qz"};

// A history is needed only for TC07. TC08 guards run before every reduction.
void propagate(Motion motion, int count, Metrics& out,
               History* save = nullptr, const History* compare = nullptr)
{
    EulerIntegrator integrator;
    const double h = duration / count;
    const bool spin = motion == Motion::Spin;
    const bool ramp = motion == Motion::Ramp;
    const Vector3d r0 = ramp || spin ? Vector3d{0, 0, 0} : Vector3d{100, -200, 50};
    const Vector3d v0 = ramp || spin ? Vector3d{0, 0, 0} : Vector3d{1.2, -0.7, 0.3};
    const Vector3d a0 = motion == Motion::Constant ? Vector3d{0.1, -0.04, 0.02} : Vector3d{0, 0, 0};
    const Vector3d omega{0, 0, rate};
    Vector3d r = r0, v = v0;
    Quaterniond q = Quaterniond::Identity();
    double phase = 0, compensation = 0;
    SCOPED_TRACE(::testing::Message() << "TC0" << 1 + static_cast<int>(motion) << " h=" << h);
    ASSERT_TRUE(omega.allFinite());

    for (int i = 0; i <= count; ++i) {
        const double t = i * h;
        const Quaterniond previous = q;
        if (i > 0) {
            if (spin) {
                q = integrator.integrateQuaternion(previous, omega, h);
            } else {
                const Vector3d a = ramp ? Vector3d{jerk * ((i - 1)*h), 0, 0} : a0;
                ASSERT_TRUE(a.allFinite()) << "acceleration at " << i - 1;
                r = integrator.integrateSecondOrder(r, v, a, h);
                v = integrator.integrateFirstOrder(v, a, h);
            }
        }
        const Sample state{r.x(), r.y(), r.z(), v.x(), v.y(), v.z(), q.w(), q.x(), q.y(), q.z()};
        for (std::size_t k = 0; k < state.size(); ++k) {
            ASSERT_TRUE(std::isfinite(state[k])) << names[k] << " sample " << i;
            if (compare) {
                ASSERT_EQ(std::bit_cast<std::uint64_t>(state[k]),
                          std::bit_cast<std::uint64_t>((*compare)[i][k]))
                    << names[k] << " sample " << i;
            }
        }
        if (save) save->push_back(state);

        if (!spin) {
            Vector3d refR = r0 + t*v0 + 0.5*t*t*a0;
            Vector3d refV = v0 + t*a0;
            if (ramp) {
                refR.x() = jerk*t*t*t/6;
                refV.x() = jerk*t*t/2;
                ASSERT_TRUE(r.y() == 0 && r.z() == 0 && v.y() == 0 && v.z() == 0)
                    << "transverse drift at " << i;
            }
            const double dr = (refR-r).norm(), dv = (refV-v).norm();
            ASSERT_TRUE(std::isfinite(dr)) << "position error at " << i;
            ASSERT_TRUE(std::isfinite(dv)) << "velocity error at " << i;
            out.position.record(dr, i);
            out.velocity.record(dv, i);
            out.dx = refR.x()-r.x();
            out.dv = refV.x()-v.x();
            continue;
        }

        const double length = q.norm();
        ASSERT_TRUE(std::isfinite(length) && length > 0) << "quaternion norm at " << i;
        out.norm.record(std::abs(length-1), i);
        ASSERT_LT(std::abs(q.x()), 1e-12) << "sample " << i;
        ASSERT_LT(std::abs(q.y()), 1e-12) << "sample " << i;
        const Quaterniond ref{std::cos(rate*t/2), 0, 0, std::sin(rate*t/2)};
        const Quaterniond error = ref.inverse()*q;
        const double angle = 2*std::atan2(error.vec().norm(), std::abs(error.w()));
        ASSERT_TRUE(std::isfinite(angle)) << "attitude error at " << i;
        out.attitude.record(angle, i);

        // Kahan summation of signed increments retains complete revolutions.
        Quaterniond delta = previous.inverse()*q;
        ASSERT_TRUE(delta.coeffs().allFinite()) << "relative quaternion at " << i;
        if (delta.w() < 0) delta.coeffs() *= -1;
        const double increment = 2*std::atan2(delta.z(), delta.w()) - compensation;
        const double sum = phase + increment;
        compensation = (sum-phase)-increment;
        phase = sum;
        ASSERT_TRUE(std::isfinite(phase)) << "phase at " << i;
        out.lag = rate*t-phase;
    }
}

std::ostream& operator<<(std::ostream& os, const Error& e)
{
    return os << e.finalValue << " (max " << e.peak << " at " << e.index << ")";
}

void checkOrder(double previous, double current, double expected, std::ostream& log)
{
    ASSERT_GT(current, 0);
    if (previous == 0) return;
    const double order = std::log2(previous/current);
    ASSERT_TRUE(std::isfinite(order));
    EXPECT_NEAR(order, expected, 0.01);
    log << " p=" << order;
}

template<class Check>
void verify(Motion motion, Check check)
{
    Metrics prior;
    for (int n : steps) {
        const double h = duration/n;
        SCOPED_TRACE(h);
        Metrics m;
        ASSERT_NO_FATAL_FAILURE(propagate(motion, n, m));
        std::ostringstream log;
        log << std::setprecision(12) << "h=" << h;
        if (motion != Motion::Spin)
            log << " position[m]=" << m.position << " velocity[m/s]=" << m.velocity;
        ASSERT_NO_FATAL_FAILURE(check(h, m, prior, log));
        std::cout << log.str() << '\n';
        prior = m;
    }
}

TEST(VER_NUM_001_NumericalStability, TC01_FreeTranslation)
{
    verify(Motion::Free, [](double, const Metrics& m, const Metrics&, std::ostream&) {
        EXPECT_EQ(m.velocity.peak, 0);
        EXPECT_LE(m.position.peak, 1e-8);
    });
}

TEST(VER_NUM_001_NumericalStability, TC02_ConstantAcceleration)
{
    verify(Motion::Constant, [](double, const Metrics& m, const Metrics&, std::ostream&) {
        EXPECT_LE(m.position.peak, 1e-6);
        EXPECT_LE(m.velocity.peak, 1e-9);
    });
}

TEST(VER_NUM_001_NumericalStability, TC03_TranslationConvergence)
{
    verify(Motion::Ramp, [](double h, const Metrics& m, const Metrics& prior, std::ostream& log) {
        const double dx = jerk*(duration*duration*h/4-duration*h*h/12);
        const double dv = jerk*duration*h/2;
        EXPECT_NEAR(m.dx, dx, 1e-6);
        EXPECT_NEAR(m.dv, dv, 1e-9);
        log << " dx=" << m.dx << " predicted=" << dx;
        ASSERT_NO_FATAL_FAILURE(checkOrder(prior.dx, m.dx, 1, log));
        log << " dv=" << m.dv << " predicted=" << dv;
        ASSERT_NO_FATAL_FAILURE(checkOrder(prior.dv, m.dv, 1, log));
    });
}

TEST(VER_NUM_001_NumericalStability, TC04_PrincipalAxisRotation)
{
    verify(Motion::Spin, [](double, const Metrics& m, const Metrics&, std::ostream& log) {
        EXPECT_LT(m.attitude.peak*degrees, 0.2);
        log << " attitude[rad]=" << m.attitude;
    });
}

TEST(VER_NUM_001_NumericalStability, TC05_QuaternionNorm)
{
    verify(Motion::Spin, [](double, const Metrics& m, const Metrics&, std::ostream& log) {
        EXPECT_LE(m.norm.peak, 1e-12);
        log << " norm error=" << m.norm;
    });
}

TEST(VER_NUM_001_NumericalStability, TC06_PhaseConvergence)
{
    verify(Motion::Spin, [](double h, const Metrics& m, const Metrics& prior, std::ostream& log) {
        const double predicted = rate*duration-2*(duration/h)*std::atan(rate*h/2);
        EXPECT_NEAR(m.lag, predicted, 1e-9);
        log << " lag[deg]=" << m.lag*degrees << " predicted=" << predicted*degrees;
        ASSERT_NO_FATAL_FAILURE(checkOrder(prior.lag, m.lag, 2, log));
    });
}

TEST(VER_NUM_001_NumericalStability, TC07_DeterministicRepeatability)
{
    for (Motion motion : motions) {
        for (int n : steps) {
            History history;
            history.reserve(n + 1);
            Metrics first, second;
            ASSERT_NO_FATAL_FAILURE(propagate(motion, n, first,&history));
            ASSERT_NO_FATAL_FAILURE(propagate(motion, n, second, nullptr,&history));
        }
    }
}

TEST(VER_NUM_001_NumericalStability, TC08_NumericalFiniteness)
{
    for (Motion motion : motions) {
        for (int n : steps) {
            for (int run = 0; run < 2; ++run) {
                Metrics m;
                ASSERT_NO_FATAL_FAILURE(propagate(motion, n, m));
            }
        }
    }
}
} // namespace
