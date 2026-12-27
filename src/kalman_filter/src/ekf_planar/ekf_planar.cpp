#include "ekf_planar/ekf_planar.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <utility>

namespace
{
  constexpr double kMaxHeight = 0.5; // [m] the body origin cannot be higher than this above the water

  // Where a sonar is and which way it points, in the pool frame, plus the derivatives of both w.r.t.
  // heading (the only state they depend on besides position, whose derivatives are trivial).
  struct SonarGeom
  {
    double sx, sy;   // sonar position (x, y): where the sonar is in the pool
    double dsx, dsy; // d(sx, sy)/dpsi: how sonar position changes if the heading changes
    double ux, uy;   // unit beam direction
    double dux, duy; // d(ux, uy)/dpsi: how beam direction changes if the heading changes
  };

  // Computes the global position and direction of a sonar based on the robot's state and the sonar's
  // parameters. It utilizes trigonometric functions to transform the robot's frame of reference into
  // the pool's coordinate system, returning a SonarGeom object.
  SonarGeom sonar_geom(const EkfPlanar::State &x, const EkfPlanar::Sonar &sonar)
  {
    // cosine and sine of the heading, used to rotate from the robot's frame into the pool's
    const double cos_psi = std::cos(x(EkfPlanar::PSI));
    const double sin_psi = std::sin(x(EkfPlanar::PSI));

    // beam's direction in the pool = robot heading + the sonar's angle on the robot
    const double beam_dir = x(EkfPlanar::PSI) + sonar.alpha;

    SonarGeom g;
    // sonar position (global) = robot position + mount offset rotated by heading
    g.sx = x(EkfPlanar::PX) + cos_psi * sonar.ox - sin_psi * sonar.oy;
    g.sy = x(EkfPlanar::PY) + sin_psi * sonar.ox + cos_psi * sonar.oy;
    g.dsx = -sin_psi * sonar.ox - cos_psi * sonar.oy;
    g.dsy = cos_psi * sonar.ox - sin_psi * sonar.oy;
    g.ux = std::cos(beam_dir);
    g.uy = std::sin(beam_dir);
    g.dux = -g.uy;
    g.duy = g.ux;
    return g;
  }
} // namespace

EkfPlanar::EkfPlanar(const Params &params)
    : ekf_params_(params), gated_innovations_(params.sonars.size())
{
  x_.setZero();
  P_ = Cov::Identity();
}

void EkfPlanar::init(const State &x0, const Cov &P0)
{
  x_ = x0;
  x_(PSI) = wrap_angle(x_(PSI));
  P_ = P0;
  for (auto &streak : gated_innovations_)
    streak.clear();
  depth_gated_heights_.clear();
}

double EkfPlanar::wrap_angle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// -----predict-----

// the motion model
EkfPlanar::State EkfPlanar::f(const State &x, const Eigen::Vector2d &a_body, double gyro_z,
                              double dt, double a_up)
{
  // cosine and sine of the heading, used to rotate from the robot's frame into the pool's
  const double cos_psi = std::cos(x(PSI));
  const double sin_psi = std::sin(x(PSI));
  // body acceleration rotated into the pool frame by the current heading
  const double ax = cos_psi * a_body(0) - sin_psi * a_body(1);
  const double ay = sin_psi * a_body(0) + cos_psi * a_body(1);

  State xn = x;
  xn(PX) += x(VX) * dt + 0.5 * ax * dt * dt; // position: s = s + v·t + ½·a·t²
  xn(PY) += x(VY) * dt + 0.5 * ay * dt * dt;
  xn(PSI) = wrap_angle(x(PSI) + (gyro_z - x(BG)) * dt); // heading: add bias-corrected yaw rate
  xn(VX) += ax * dt;                                    // velocity: v = v + a·t
  xn(VY) += ay * dt;
  xn(PZ) += x(VZ) * dt + 0.5 * a_up * dt * dt;          // height, the same way as x and y
  xn(VZ) += a_up * dt;
  // xn(BG) stays constant; Q lets it wander slowly
  return xn;
}

EkfPlanar::Cov EkfPlanar::F_jacobian(const State &x, const Eigen::Vector2d &a_body, double dt)
{
  // cosine and sine of the heading, used to rotate from the robot's frame into the pool's
  const double cos_psi = std::cos(x(PSI));
  const double sin_psi = std::sin(x(PSI));
  // body acceleration rotated into the pool frame by the current heading
  const double ax = cos_psi * a_body(0) - sin_psi * a_body(1);
  const double ay = sin_psi * a_body(0) + cos_psi * a_body(1);
  // d(ax)/dpsi = -ay, d(ay)/dpsi = ax

  // Start from the identity, "each state carries over to the next step unchanged", then add how
  // each state also affects the others.
  Cov F = Cov::Identity();
  F(PX, VX) = dt; // an x-velocity error of 2 m/s becomes an x-position error of dt metres
  F(PX, PSI) =
      -0.5 * ay * dt * dt; // a heading error tilts the rotated acceleration, which shifts position
  F(PY, VY) = dt;          // an y-velocity error of 2 m/s becomes an y-position error of dt metres
  F(PY, PSI) =
      0.5 * ax * dt * dt; // a heading error tilts the rotated acceleration, which shifts position
  F(PSI, BG) = -dt;       // a bias error of 1 rad/s becomes a heading error of −dt radians
  F(VX, PSI) = -ay * dt;  // a heading error shifts velocity
  F(VY, PSI) = ax * dt;   // a heading error shifts velocity
  F(PZ, VZ) = dt;
  return F;
}

void EkfPlanar::predict(const Eigen::Vector2d &a_body, double gyro_z, double dt, double a_up)
{
  if (dt <= 0.0)
  {
    return;
  }

  const Cov F = F_jacobian(x_, a_body, dt); // slopes at the OLD state
  x_ = f(x_, a_body, gyro_z, dt, a_up);     // move the guess forward using motion model

  // Process noise: accelerometer noise held over dt, gyro noise on heading, random walk on bias.
  P_ = F * P_ * F.transpose() + process_noise(dt, ekf_params_.accel_sigma, ekf_params_.gyro_sigma);
  keep_in_pool();
}

void EkfPlanar::predict_gap(double dt)
{
  if (dt <= 0.0)
  {
    return;
  }

  // No IMU data: assume constant velocity and heading. Zero acceleration, and a
  // measured yaw rate equal to the bias, so the corrected turn rate is zero.
  const Eigen::Vector2d no_accel = Eigen::Vector2d::Zero();
  const Cov F = F_jacobian(x_, no_accel, dt);
  x_ = f(x_, no_accel, x_(BG), dt);

  // The noise is the unknown motion during the gap, not the sensor noise.
  P_ = F * P_ * F.transpose() +
       process_noise(dt, ekf_params_.gap_accel_sigma, ekf_params_.gap_yaw_rate_sigma);
  keep_in_pool();
}

// Without sonar readings the integrated height drifts without bound; the pool bounds it.
void EkfPlanar::keep_in_pool()
{
  const double z = std::clamp(x_(PZ), -ekf_params_.pool_depth, kMaxHeight);
  if (z != x_(PZ))
  {
    x_(PZ) = z;
    x_(VZ) = 0.0;
  }
}

// Process noise over dt: white acceleration of std accel_sigma on each axis
// (isotropic, so the heading rotation does not matter), white turn rate of std
// yaw_rate_sigma on heading, and the random walk on the gyro bias.
EkfPlanar::Cov EkfPlanar::process_noise(double dt, double accel_sigma, double yaw_rate_sigma) const
{
  const double qa = accel_sigma * accel_sigma;
  const double dt2 = dt * dt;
  Cov Q = Cov::Zero();
  for (const auto &[pos, vel] : {std::pair{PX, VX}, std::pair{PY, VY}, std::pair{PZ, VZ}})
  {
    const double q = pos == PZ ? ekf_params_.accel_z_sigma * ekf_params_.accel_z_sigma : qa;
    Q(pos, pos) = q * dt2 * dt2 / 4.0;
    Q(pos, vel) = Q(vel, pos) = q * dt2 * dt / 2.0;
    Q(vel, vel) = q * dt2;
  }
  Q(PSI, PSI) = yaw_rate_sigma * yaw_rate_sigma * dt2;
  Q(BG, BG) = ekf_params_.gyro_bias_walk * ekf_params_.gyro_bias_walk * dt;
  return Q;
}

// ----- sonar -----

/// The measurement model: expected reading against one wall
EkfPlanar::SonarResult EkfPlanar::sonar_wall_model(const State &x, int sonar, const Wall &wall,
                                                   double &h, Row *H) const
{
  const SonarGeom geom = sonar_geom(x, ekf_params_.sonars.at(sonar));

  // perpendicular distance from sonar to wall, n·q − c
  const double d = wall.nx * geom.sx + wall.ny * geom.sy - wall.c;
  // cos of the angle between beam and wall's unit normal (1 = head on),
  // based on n_1 . n_2 = cos(theta) for unit vectors
  const double cos_phi = -(wall.nx * geom.ux + wall.ny * geom.uy);

  if (cos_phi <= 1e-9 || d < 0.0)
  {
    return SonarResult::NoWall; // facing away or beyond the wall
  }

  const double phi =
      std::acos(std::min(1.0, cos_phi)); // angle between beam and wall's unit normal
  if (phi > ekf_params_.max_incidence)
  {
    return SonarResult::TooOblique; // beyond threshold the reading is ignored
  }

  const double dd_dpsi =
      wall.nx * geom.dsx + wall.ny * geom.dsy; // how d changes as heading changes
  const double dcos_phi_dpsi =
      -(wall.nx * geom.dux + wall.ny * geom.duy);  // how cos_phi changes with heading
  const double beta = ekf_params_.beam_half_angle; // half the sonar's cone width

  double dh_dd;   // how h (expected reading) changes with d (perpendicular distance)
  double dh_dpsi; // how h (expected reading) changes with psi (robot heading)

  if (phi <= beta)
  {
    // case 1: the wall's normal is inside the cone, so the sonar reads d
    h = d;
    dh_dd = 1.0;
    dh_dpsi = dd_dpsi;
  }
  else if (beta <= 0.0)
  {
    // case 2: ideal thin beam, h = d / cos_phi
    // (written this way to avoid acos' slope at cos_phi = 1)
    h = d / cos_phi;
    dh_dd = 1.0 / cos_phi;
    dh_dpsi = (dd_dpsi * cos_phi - d * dcos_phi_dpsi) / (cos_phi * cos_phi); // quotient rule
  }
  else
  {
    // case 3: wide beam, the ray closest to the normal is the cone edge, at angle phi − beta from
    // the normal
    const double cos_edge_angle = std::cos(phi - beta);

    const double dphi_dpsi =
        -dcos_phi_dpsi / std::sqrt(1.0 - cos_phi * cos_phi); // phi > beta > 0, so cos_phi < 1
    const double dcos_edge_angle_dpsi = -std::sin(phi - beta) * dphi_dpsi;

    h = d / cos_edge_angle; // Its length is d / cos(phi − beta)
    dh_dd = 1.0 / cos_edge_angle;
    dh_dpsi =
        (dd_dpsi * cos_edge_angle - d * dcos_edge_angle_dpsi) / (cos_edge_angle * cos_edge_angle);
  }

  // Fills in the Jacobian row. Velocity and gyro bias don't affect range readings
  if (H)
  {
    H->setZero();
    (*H)(PX) = dh_dd * wall.nx;
    (*H)(PY) = dh_dd * wall.ny;
    (*H)(PSI) = dh_dpsi;
  }
  return SonarResult::Used;
}
///  The pool has several walls and this finds the one the beam actually hits.
EkfPlanar::SonarResult EkfPlanar::sonar_model(const State &x, int sonar, double &h, Row *H) const
{
  // The sonar reports the NEAREST echo anywhere in its cone, so the wall it
  // hits is the one with the shortest cone range, not centre-line range. Near
  // a wall, a beam running alongside it can clip it with the cone edge before
  // the centre line reaches the wall ahead.
  const SonarGeom geom = sonar_geom(x, ekf_params_.sonars.at(sonar));
  const double beta = std::max(0.0, ekf_params_.beam_half_angle);
  const Wall *first = nullptr;
  double best = std::numeric_limits<double>::infinity();

  for (const Wall &wall : ekf_params_.walls)
  {
    const double d = wall.nx * geom.sx + wall.ny * geom.sy -
                     wall.c; // perpendicular distance from sonar to wall
    if (d < 0.0)
    {
      continue; // beyond the wall
    }
    const double cos_phi =
        -(wall.nx * geom.ux +
          wall.ny * geom.uy); // cos of the angle between beam and wall's unit normal
    // the ray in the cone closest to the wall's normal
    const double edge = std::max(0.0, std::acos(std::clamp(cos_phi, -1.0, 1.0)) - beta);
    if (edge >= M_PI / 2 - 1e-9)
    {
      continue; // no ray in the cone reaches this wall
    }
    const double range = d / std::cos(edge);
    if (range < best)
    {
      best = range;
      first = &wall;
    }
  }
  if (!first)
  {
    return SonarResult::NoWall;
  }

  // If the nearest echo is a grazing one, sonar_wall_model rejects it
  // (TooOblique / NoWall) rather than this reading being matched to a wall
  // further away.

  const SonarResult result = sonar_wall_model(x, sonar, *first, h, H);
  if (result != SonarResult::Used)
  {
    return result;
  }
  if (h < ekf_params_.min_range || h > ekf_params_.max_range)
  {
    return SonarResult::OutOfRange;
  }
  return SonarResult::Used;
}

/// Correct the state and covariance with one sonar reading. Returns whether the reading was used.
EkfPlanar::SonarResult EkfPlanar::update_sonar(int sonar, double range)
{
  if (sonar < 0 || sonar >= static_cast<int>(ekf_params_.sonars.size()))
  {
    throw std::out_of_range("EkfPlanar::update_sonar: bad sonar index");
  }

  double h;
  Row H;
  const SonarResult result = sonar_model(x_, sonar, h, &H);
  // A reading outside the sonar's limits is unusable
  const bool in_range = range >= ekf_params_.min_range && range <= ekf_params_.max_range;
  // The filter predicts the wall out of range, but the sonar hears it: the filter, not the
  // sonar, may be off (a lost estimate that has drifted too far from the wall). Go on to the
  // gate, so a consistent run of such readings counts towards recovery; skipping them
  // would leave a lost filter lost for good.
  const bool predicted_out = result == SonarResult::OutOfRange && in_range;
  if (result != SonarResult::Used && !predicted_out)
  {
    return result;
  }
  if (!in_range)
  {
    return SonarResult::OutOfRange;
  }

  const double pos_var = ekf_params_.reset_pos_sigma * ekf_params_.reset_pos_sigma;
  const double vel_var = ekf_params_.reset_vel_sigma * ekf_params_.reset_vel_sigma;
  // Doubt only what this sonar can measure: position and velocity along the direction its
  // range changes with, which is the wall's normal. Widening the other direction too would
  // let the other sonars explain their small differences by changing a velocity nothing is
  // checking.
  const Eigen::Vector2d towards_wall = Eigen::Vector2d(H(PX), H(PY)).normalized();
  const Eigen::Matrix2d along = towards_wall * towards_wall.transpose();
  Cov inflation = Cov::Zero();
  inflation.block<2, 2>(PX, PX) = pos_var * along; // PX, PY and VX, VY are neighbours in the state
  inflation.block<2, 2>(VX, VX) = vel_var * along;
  if (ekf_params_.sonar_heading)
  {
    inflation(PSI, PSI) = ekf_params_.reset_psi_sigma * ekf_params_.reset_psi_sigma;
  } // else: nothing here could shrink it again
  const double R = ekf_params_.sonar_sigma * ekf_params_.sonar_sigma; // measurement noise variance
  return range_update(gated_innovations_[sonar], range - h, range - h, H, R, inflation, ekf_params_.sonar_heading);
}

EkfPlanar::SonarResult EkfPlanar::range_update(std::deque<double> &streak, double agreement,
                                               double innovation, const Row &H, double R,
                                               const Cov &inflation, bool correct_heading)
{
  if (scalar_update(innovation, H, R, ekf_params_.gate_chi2, correct_heading))
  {
    streak.clear(); // accepted: the run of rejections is over
    return SonarResult::Used;
  }

  // Rejected. One or two in a row is a bad echo. A whole run of them that agree
  // with each other means the filter itself is off and too confident to accept
  // the truth. A run that scatters is a bad sonar (outliers): keep gating it.
  const int count = ekf_params_.gate_reset_count;
  if (count <= 0)
  {
    return SonarResult::Gated; // recovery disabled
  }
  streak.push_back(agreement); // remember this rejected reading
  if (static_cast<int>(streak.size()) > count)
  {
    streak.pop_front(); // keep only the last `count` (a sliding window)
  }
  if (static_cast<int>(streak.size()) < count)
  {
    return SonarResult::Gated; // not enough rejections in a row yet
  }
  // Agreement is judged about a straight line through the run, not about its mean: a filter
  // with a velocity error sees its innovations ramp steadily, and that ramp is as much a
  // sign of a lost filter as a constant offset. Scattered junk stays scattered about any line.
  if (ekf_params_.gate_reset_spread > 0.0)
  {
    const double n = static_cast<double>(streak.size());
    const double i_mean = (n - 1.0) / 2.0;
    double y_mean = 0.0;
    for (double y : streak)
    {
      y_mean += y / n;
    }
    double sxy = 0.0, sxx = 0.0;
    for (size_t i = 0; i < streak.size(); ++i)
    {
      sxy += (i - i_mean) * (streak[i] - y_mean);
      sxx += (i - i_mean) * (i - i_mean);
    }
    const double slope = sxy / sxx; // innovation change per reading
    double lo = std::numeric_limits<double>::infinity(), hi = -lo;
    for (size_t i = 0; i < streak.size(); ++i)
    {
      const double residual = streak[i] - y_mean - slope * (i - i_mean);
      lo = std::min(lo, residual);
      hi = std::max(hi, residual);
    }
    if (hi - lo > ekf_params_.gate_reset_spread)
    {
      return SonarResult::Gated; // they disagree with each other: blame the sonar, not the filter
    }
  }

  // Lost: admit more uncertainty, then take this reading without the gate.
  // x_ is unchanged, so the innovation and H still hold.
  streak.clear(); // start counting rejections afresh
  P_ += inflation;

  // apply this reading with no gate (infinite threshold); with P now large the gain is ~1, so the
  // estimate moves most of the way to what the sonar says
  scalar_update(innovation, H, R, std::numeric_limits<double>::infinity(), correct_heading);

  return SonarResult::Recovered;
}

// ----- depth -----

EkfPlanar::SonarResult EkfPlanar::depth_model(const State &x, double roll, double pitch,
                                              double &h, Row *H) const
{
  const DepthSonar &sonar = ekf_params_.depth_sonar;
  const double beta = std::max(0.0, ekf_params_.beam_half_angle);
  // angle between the beam (body -z) and straight down
  const double tilt = std::acos(std::clamp(std::cos(roll) * std::cos(pitch), -1.0, 1.0));
  if (tilt > ekf_params_.max_incidence)
  {
    return SonarResult::TooOblique;
  }
  // height of the sonar relative to the body origin, with the robot tilted
  const double sz = -std::sin(pitch) * sonar.ox +
                    std::cos(pitch) * (std::sin(roll) * sonar.oy + std::cos(roll) * sonar.oz);
  const double d = x(PZ) + sz + ekf_params_.pool_depth; // height of the sonar above the floor
  // as for a wall: the floor's normal inside the cone reads d, otherwise the cone's edge
  const double cos_edge = std::cos(std::max(0.0, tilt - beta));
  h = d / cos_edge;

  if (H)
  {
    H->setZero();
    (*H)(PZ) = 1.0 / cos_edge;
  }
  return SonarResult::Used;
}

EkfPlanar::SonarResult EkfPlanar::update_depth(double range, double roll, double pitch)
{
  double h;
  Row H;
  const SonarResult result = depth_model(x_, roll, pitch, h, &H);
  if (result != SonarResult::Used)
  {
    return result;
  }
  if (range < ekf_params_.min_range || range > ekf_params_.max_range)
  {
    return SonarResult::OutOfRange;
  }
  // Near a wall the cone's edge can echo off it before the floor, and that reading is not
  // the depth: skip any reading long enough to have reached a wall.
  // (Planar position of the body origin: the mount offset is small beside this margin.)
  const double tilt = std::acos(std::clamp(std::cos(roll) * std::cos(pitch), -1.0, 1.0));
  const double spread = std::sin(std::min(M_PI / 2, tilt + std::max(0.0, ekf_params_.beam_half_angle)));
  for (const Wall &wall : ekf_params_.walls)
  {
    if (wall.nx * x_(PX) + wall.ny * x_(PY) - wall.c < range * spread)
    {
      return SonarResult::TooOblique;
    }
  }

  // the height this reading says the body is at: what rejected readings must agree on
  const double implied_z = x_(PZ) + (range - h) / H(PZ);
  Cov inflation = Cov::Zero();
  inflation(PZ, PZ) = ekf_params_.reset_pos_sigma * ekf_params_.reset_pos_sigma;
  const double R = ekf_params_.depth_sigma * ekf_params_.depth_sigma;
  const SonarResult update = range_update(depth_gated_heights_, implied_z, range - h, H, R, inflation);
  if (update == SonarResult::Recovered)
  { // a lost height means the velocity is wrong too: start it again from rest
    x_(VZ) = 0.0;
    P_.row(VZ).setZero();
    P_.col(VZ).setZero();
    P_(VZ, VZ) = ekf_params_.reset_vel_sigma * ekf_params_.reset_vel_sigma;
  }
  return update;
}

// ----- sideslip -----

double EkfPlanar::sideslip_model(const State &x, Row *H)
{
  // The robot's left axis in pool coordinates is (−sinψ, cosψ).
  const double cos_psi = std::cos(x(PSI));
  const double sin_psi = std::sin(x(PSI));

  // Taking the dot product of the global velocity with robot's left axis gives the sideways velocity v_side in the body frame.
  const double v_side = -sin_psi * x(VX) + cos_psi * x(VY);

  if (H)
  {
    H->setZero();
    (*H)(PSI) = -cos_psi * x(VX) - sin_psi * x(VY); // partial derivatives of v_side with respect to heading
    (*H)(VX) = -sin_psi;                            // partial derivative of v_side with respect to vx
    (*H)(VY) = cos_psi;                             // partial derivative of v_side with respect to vy
  }
  return v_side;
}

void EkfPlanar::update_no_sideslip()
{
  Row H;
  const double h = sideslip_model(x_, &H);
  const double R = ekf_params_.sideslip_sigma * ekf_params_.sideslip_sigma;
  scalar_update(0.0 - h, H, R, std::numeric_limits<double>::infinity()); // "measurement" is 0: the robot never moves sideways. No gate.
}

// ----- update core -----

bool EkfPlanar::scalar_update(double innovation, const Row &H, double R, double gate_chi2, bool correct_heading)
{
  const double S = (H * P_ * H.transpose())(0, 0) + R; // S is the variance expected for the innovation
  last_y_ = innovation;                                // saved for diagnostics or logging
  last_S_ = S;                                         // saved for diagnostics or logging

  // This is a chi-square gate. The squared innovation divided by S measures how surprising the
  // reading is in units of standard deviations squared. With one degree of freedom, a value above
  // 6.63 (default) happens only 1% of the time if everything is working, so it's treated as an outlier
  // (multipath echo, a corner) and ignored.
  if (innovation * innovation / S > gate_chi2)
  {
    return false;
  }

  State K = P_ * H.transpose() / S; // Kalman gain
  if (!correct_heading)
  {
    K(PSI) = 0.0; // consider update: heading and gyro bias are not corrected
    K(BG) = 0.0;
  }
  x_ += K * innovation;                   // Applies the correction
  x_(PSI) = wrap_angle(x_(PSI));          // keep heading in [−π, π]

  // Joseph form: same result as (I - KH)P, but stays symmetric and positive
  const Cov I_KH = Cov::Identity() - K * H;
  P_ = I_KH * P_ * I_KH.transpose() + K * R * K.transpose();
  P_ = 0.5 * (P_ + P_.transpose());
  return true;
}
