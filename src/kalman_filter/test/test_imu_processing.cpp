// Tests for the IMU helpers (imu_processing.h).

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <random>

#include "imu_processing.h"

namespace
{
constexpr double kRate = 100.0;    // IMU rate [Hz]
constexpr double kNoise = 0.0012;  // gyro noise std [rad/s] (the sim's)

// Feeds gyro z = bias + turn_rate + noise at kRate until the estimator says the window is done.
GyroBiasEstimator::Result run(GyroBiasEstimator &est, double bias, double turn_rate, unsigned seed = 1)
{
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, kNoise);
    for (int i = 0;; ++i) {
        const double t = 100.0 + i / kRate;  // arbitrary start time
        if (est.add(t, bias + turn_rate + noise(rng)))
            return est.result();
    }
}
}  // namespace

// Still robot: the mean is the bias, to within a few std errors.
TEST(GyroBiasEstimator, StillRobotGivesTheBias)
{
    GyroBiasEstimator est(2.0, 0.005);
    const auto r = run(est, 0.003, 0.0);
    ASSERT_TRUE(r.ok);
    EXPECT_EQ(r.samples, 201);  // 2 s at 100 Hz, both ends included
    EXPECT_NEAR(r.bias, 0.003, 4 * r.sigma);
    EXPECT_NEAR(r.std, kNoise, 0.2 * kNoise);
    EXPECT_DOUBLE_EQ(r.sigma, std::max(r.std / std::sqrt(201.0), 1e-4));  // std error, floored
}

// The reported uncertainty never drops below 1e-4 rad/s, however long the window.
TEST(GyroBiasEstimator, SigmaHasAFloor)
{
    GyroBiasEstimator est(1000.0, 0.005);
    const auto r = run(est, 0.0, 0.0);
    ASSERT_TRUE(r.ok);
    EXPECT_DOUBLE_EQ(r.sigma, 1e-4);
}

// A robot turning steadily has no extra spread, but one that starts or stops
// turning does: a 0.1 rad/s step halfway spreads the samples far over 3 x gyro_sigma.
TEST(GyroBiasEstimator, TurningRobotIsRejected)
{
    GyroBiasEstimator est(2.0, 0.005);
    std::mt19937 rng(2);
    std::normal_distribution<double> noise(0.0, kNoise);
    GyroBiasEstimator::Result r;
    for (int i = 0;; ++i) {
        const double t = i / kRate;
        if (est.add(t, (t > 1.0 ? 0.1 : 0.0) + noise(rng))) {
            r = est.result();
            break;
        }
    }
    EXPECT_FALSE(r.ok);
}

// Fewer than 10 samples in the window is not enough to trust.
TEST(GyroBiasEstimator, TooFewSamplesIsRejected)
{
    GyroBiasEstimator est(0.05, 0.005);  // 0.05 s at 100 Hz: 6 samples
    const auto r = run(est, 0.003, 0.0);
    EXPECT_FALSE(r.ok);
    EXPECT_LT(r.samples, 10);
}

// reset() starts a fresh window: the old samples do not leak into the next result.
TEST(GyroBiasEstimator, ResetStartsAFreshWindow)
{
    GyroBiasEstimator est(2.0, 0.005);
    run(est, 0.02, 0.0);
    est.reset();
    EXPECT_TRUE(est.empty());
    const auto r = run(est, -0.01, 0.0, 3);
    ASSERT_TRUE(r.ok);
    EXPECT_NEAR(r.bias, -0.01, 4 * r.sigma);
}
