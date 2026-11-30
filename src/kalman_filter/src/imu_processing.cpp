#include "imu_processing.h"

#include <algorithm>
#include <cmath>

GyroBiasEstimator::GyroBiasEstimator(double duration, double gyro_sigma)
    : duration_(duration), gyro_sigma_(gyro_sigma) {}

void GyroBiasEstimator::reset() { samples_.clear(); }

bool GyroBiasEstimator::add(double t, double gyro_z)
{
  if (samples_.empty())
  {
    t0_ = t;
  }
  samples_.push_back(gyro_z);
  return t - t0_ >= duration_;
}

GyroBiasEstimator::Result GyroBiasEstimator::result() const
{
  Result r;
  r.samples = static_cast<int>(samples_.size());
  if (r.samples < 10)
  {
    return r; // too few to trust
  }
  const double n = static_cast<double>(r.samples);
  for (const double g : samples_)
  {
    r.bias += g / n;
  }
  double var = 0.0;
  for (const double g : samples_)
  {
    var += (g - r.bias) * (g - r.bias) / (n - 1);
  }
  r.std = std::sqrt(var);
  r.sigma = std::max(r.std / std::sqrt(n), 1e-4);
  r.ok = r.std <= 3.0 * gyro_sigma_; // a still gyro varies by about its noise; much more means it turned
  return r;
}
