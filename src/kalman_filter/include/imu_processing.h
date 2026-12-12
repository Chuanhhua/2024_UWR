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

// Accelerometer x / y bias measured while the robot sits still: the true planar
// acceleration is then zero, so the mean of x and y over the window is the bias.
// Feed it the same tilt-compensated (levelled) acceleration the EKF predict gets,
// so the bias is measured in the frame it is subtracted in. Whatever gravity the
// tilt compensation leaves on x / y (IMU mounting, orientation error) is measured
// with it, which is right as long as the robot's attitude stays about the same.
//
//   AccelBiasEstimator est(2.0, accel_sigma);
//   if (est.add(t, ax, ay)) { auto r = est.result(); ... }   // per IMU sample
class AccelBiasEstimator
{
public:
  struct Result
  {
    bool ok = false;               // false: too few samples, or the accel varied too much (robot not still)
    double bias_x = 0, bias_y = 0; // mean acceleration [m/s^2]
    double std_x = 0, std_y = 0;   // std of the samples [m/s^2]
    bool ok_z = false;             // the same as ok, for z alone (a floating robot bobs vertically)
    double bias_z = 0, std_z = 0;  // vertical: mean and std [m/s^2]
    int samples = 0;
  };

  // duration: how long to average [s]. accel_sigma: the accelerometer's noise std [m/s^2];
  // samples spreading over 3x that on x or y mean the robot was moving.
  // accel_z_sigma: the same limit for z, which can be far noisier: a floating
  // robot bobs, and Gazebo's buoyancy makes z jitter by ~0.4 m/s^2 at rest.
  AccelBiasEstimator(double duration = 2.0, double accel_sigma = 0.05, double accel_z_sigma = 0.5);

  void reset();                                 // forget the samples, start a new window
  bool add(double t, double accel_x, double accel_y, double accel_z = 0.0); // t [s]; true once `duration` has passed since the first sample
  Result result() const;                        // from the samples so far
  bool empty() const { return xs_.empty(); }
  double duration() const { return duration_; }

private:
  double duration_, accel_sigma_, accel_z_sigma_;
  double t0_ = 0.0;            // time of the first sample
  std::vector<double> xs_, ys_, zs_;
};
