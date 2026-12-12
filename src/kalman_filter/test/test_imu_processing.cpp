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

// ----- AccelBiasEstimator -----

namespace
{
constexpr double kAccelNoise = 0.006;  // accel noise std [m/s^2] (the sim's)

// Feeds accel x / y = bias + noise at kRate until the estimator says the window is done.
AccelBiasEstimator::Result run_accel(AccelBiasEstimator &est, double bias_x, double bias_y, unsigned seed = 1)
{
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, kAccelNoise);
    for (int i = 0;; ++i) {
        const double t = 100.0 + i / kRate;
        const double ax = bias_x + noise(rng);
        const double ay = bias_y + noise(rng);
        if (est.add(t, ax, ay))
            return est.result();
    }
}
}  // namespace

// Still robot: the means are the x and y biases, to within a few std errors.
TEST(AccelBiasEstimator, StillRobotGivesTheBias)
{
    AccelBiasEstimator est(2.0, 0.05);
    const auto r = run_accel(est, 0.04, -0.02);
    ASSERT_TRUE(r.ok);
    EXPECT_EQ(r.samples, 201);  // 2 s at 100 Hz, both ends included
    const double std_err = kAccelNoise / std::sqrt(201.0);
    EXPECT_NEAR(r.bias_x, 0.04, 4 * std_err);
    EXPECT_NEAR(r.bias_y, -0.02, 4 * std_err);
    EXPECT_NEAR(r.std_x, kAccelNoise, 0.2 * kAccelNoise);
    EXPECT_NEAR(r.std_y, kAccelNoise, 0.2 * kAccelNoise);
}

// A push on one axis is enough to reject the window: here y goes from 0 to
// 0.5 m/s^2 halfway, spreading y far over 3 x accel_sigma while x stays still.
TEST(AccelBiasEstimator, MovingRobotIsRejected)
{
    AccelBiasEstimator est(2.0, 0.05);
    std::mt19937 rng(2);
    std::normal_distribution<double> noise(0.0, kAccelNoise);
    AccelBiasEstimator::Result r;
    for (int i = 0;; ++i) {
        const double t = i / kRate;
        const double ax = noise(rng);
        const double ay = (t > 1.0 ? 0.5 : 0.0) + noise(rng);
        if (est.add(t, ax, ay)) {
            r = est.result();
            break;
        }
    }
    EXPECT_FALSE(r.ok);
    EXPECT_LT(r.std_x, 3 * 0.05);  // x alone would have passed
}

// Fewer than 10 samples in the window is not enough to trust.
TEST(AccelBiasEstimator, TooFewSamplesIsRejected)
{
    AccelBiasEstimator est(0.05, 0.05);  // 0.05 s at 100 Hz: 6 samples
    const auto r = run_accel(est, 0.04, -0.02);
    EXPECT_FALSE(r.ok);
    EXPECT_LT(r.samples, 10);
}

// reset() starts a fresh window: the old samples do not leak into the next result.
TEST(AccelBiasEstimator, ResetStartsAFreshWindow)
{
    AccelBiasEstimator est(2.0, 0.05);
    run_accel(est, 0.3, 0.3);
    est.reset();
    EXPECT_TRUE(est.empty());
    const auto r = run_accel(est, -0.05, 0.01, 3);
    ASSERT_TRUE(r.ok);
    const double std_err = kAccelNoise / std::sqrt(201.0);
    EXPECT_NEAR(r.bias_x, -0.05, 4 * std_err);
    EXPECT_NEAR(r.bias_y, 0.01, 4 * std_err);
}

// z has its own, wider limit: the jitter of a floating robot at rest must not
// discard its bias, while real heaving still does. x and y are judged apart.
TEST(AccelBias, VerticalJitterIsAllowedForZOnly)
{
  AccelBiasEstimator jitter(2.0, 0.05, 0.5), heaving(2.0, 0.05, 0.5);
  for (int i = 0; i <= 200; ++i)
  {
    const double sign = i % 2 ? 1.0 : -1.0;
    jitter.add(0.01 * i, 0.05, 0.0, 0.05 + 0.4 * sign);
    heaving.add(0.01 * i, 0.05, 0.0, 0.05 + 2.0 * sign);
  }
  EXPECT_TRUE(jitter.result().ok_z);
  EXPECT_NEAR(jitter.result().bias_z, 0.05, 0.01);
  EXPECT_FALSE(heaving.result().ok_z);
  EXPECT_TRUE(heaving.result().ok);
}

