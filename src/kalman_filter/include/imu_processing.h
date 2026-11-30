#pragma once

// IMU helpers for the planar EKF. Plain C++, no ROS, so they can be unit tested.

#include <vector>

// Gyro z bias measured while the robot sits still: the true yaw rate is then
// zero, so the mean gyro z over the window is the bias.
//
//   GyroBiasEstimator est(2.0, gyro_sigma);
//   if (est.add(t, gyro_z)) { auto r = est.result(); ... }   // per IMU sample
class GyroBiasEstimator
{
public:
  struct Result
  {
    bool ok = false;   // false: too few samples, or the gyro varied too much (robot not still)
    double bias = 0;   // mean gyro z [rad/s]
    double sigma = 0;  // its uncertainty: std error of the mean, at least 1e-4 rad/s [rad/s]
    double std = 0;    // std of the samples [rad/s]
    int samples = 0;
  };

  // duration: how long to average [s]. gyro_sigma: the gyro's noise std [rad/s];
  // samples spreading over 3x that mean the robot was turning.
  GyroBiasEstimator(double duration = 2.0, double gyro_sigma = 0.005);

  void reset();                     // forget the samples, start a new window
  bool add(double t, double gyro_z); // t [s]; true once `duration` has passed since the first sample
  Result result() const;            // from the samples so far
  bool empty() const { return samples_.empty(); }
  double duration() const { return duration_; }

private:
  double duration_, gyro_sigma_;
  double t0_ = 0.0;            // time of the first sample
  std::vector<double> samples_;
};
