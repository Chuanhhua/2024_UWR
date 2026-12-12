#include "imu_processing.h"

#include <algorithm>
#include <cmath>

namespace
{
  constexpr int kMinSamples = 10; // fewer samples than this in a window are too few to trust

  struct MeanStd
  {
    double mean = 0.0, std = 0.0;
  };

  // Mean and sample std (n - 1) of at least two values.
  MeanStd mean_std(const std::vector<double> &values)
  {
    const double n = static_cast<double>(values.size());
    MeanStd m;
    for (const double v : values)
    {
      m.mean += v / n;
    }
    double var = 0.0;
    for (const double v : values)
    {
      var += (v - m.mean) * (v - m.mean) / (n - 1);
    }
    m.std = std::sqrt(var);
    return m;
  }
} // namespace

// ----- gyro -----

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
  if (r.samples < kMinSamples)
  {
    return r; // too few to trust
  }
  const MeanStd m = mean_std(samples_);
  r.bias = m.mean;
  r.std = m.std;
  r.sigma = std::max(r.std / std::sqrt(static_cast<double>(r.samples)), 1e-4);
  r.ok = r.std <= 3.0 * gyro_sigma_; // a still gyro varies by about its noise; much more means it turned
  return r;
}

// ----- accelerometer -----

AccelBiasEstimator::AccelBiasEstimator(double duration, double accel_sigma, double accel_z_sigma)
    : duration_(duration), accel_sigma_(accel_sigma), accel_z_sigma_(accel_z_sigma) {}

void AccelBiasEstimator::reset()
{
  xs_.clear();
  ys_.clear();
  zs_.clear();
}

bool AccelBiasEstimator::add(double t, double accel_x, double accel_y, double accel_z)
{
  if (xs_.empty())
  {
    t0_ = t;
  }
  xs_.push_back(accel_x);
  ys_.push_back(accel_y);
  zs_.push_back(accel_z);
  return t - t0_ >= duration_;
}

AccelBiasEstimator::Result AccelBiasEstimator::result() const
{
  Result r;
  r.samples = static_cast<int>(xs_.size());
  if (r.samples < kMinSamples)
  {
    return r; // too few to trust
  }
  const MeanStd x = mean_std(xs_), y = mean_std(ys_);
  r.bias_x = x.mean;
  r.bias_y = y.mean;
  r.std_x = x.std;
  r.std_y = y.std;
  // a still accelerometer varies by about its noise; much more on either axis means the robot moved
  r.ok = r.std_x <= 3.0 * accel_sigma_ && r.std_y <= 3.0 * accel_sigma_;
  const MeanStd z = mean_std(zs_);
  r.bias_z = z.mean;
  r.std_z = z.std;
  r.ok_z = r.std_z <= 3.0 * accel_z_sigma_;
  return r;
}
