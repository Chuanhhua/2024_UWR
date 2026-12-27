#pragma once

// Planar EKF for the zig-zag-with-yaw experiment, plus depth.
//
// Frames
//   Pool frame (ENU): +x along the width, away from the left wall;
//   +y down the length, +z up with 0 at the water surface.
//
//   Body frame (FLU): +x forward, +y left, +z up. Heading is measured
//   counter-clockwise from pool +x.
//
// State x = [px, py, psi, vx, vy, b_g, pz, vz]
//   px, py  position of the body origin in the pool frame [m]
//   psi     heading [rad]
//   vx, vy  velocity in the pool frame [m/s]
//   b_g     gyro z bias [rad/s]
//   pz, vz  height of the body origin and vertical velocity [m, m/s]. They are
//           independent of the other states: nothing in the planar part changes them
//
// Information sources
//   predict()             IMU: body-frame planar acceleration, yaw rate and vertical acceleration
//
//   update_sonar()        Sonar range to whichever wall the beam hits first
//
//   update_no_sideslip()  The robot only moves the way it points, so its
//                         sideways body velocity is ~0. Together with the
//                         wall ranges this makes along-wall motion (py)
//                         observable on legs that are diagonal to the wall.
//
//   update_depth()        Down sonar range to the flat pool floor, allowing
//                         for roll and pitch

#include <deque>
#include <eigen3/Eigen/Dense>
#include <vector>

class EkfPlanar
{
public:
  static constexpr int N = 8; // number of states
  enum Idx
  {
    PX = 0,
    PY,
    PSI,
    VX,
    VY,
    BG,
    PZ,
    VZ
  }; // names for each state-vector position; the values increment from PX=0
  using State =
      Eigen::Matrix<double, N, 1>;         // State is an 8x1 Eigen column vector, one value per state
  using Cov = Eigen::Matrix<double, N, N>; // 8×8: the covariance P (and F, Q)
  using Row = Eigen::Matrix<double, 1, N>; // 1×8: a Jacobian row H for ONE measurement

  struct Sonar
  {
    double ox, oy; // mount position in the body frame [m] (z ignored: walls are vertical)
    double alpha;  // beam direction in the body frame [rad], 0 = forward, CCW positive
  };

  // The sonar pointing down (along body -z).
  struct DepthSonar
  {
    double ox = 0.0, oy = 0.0, oz = -0.3; // mount position in the body frame [m]
  };

  // A wall is the line n.q = c (dot product form), with unit normal n pointing INTO the pool,
  // so n.q - c is the (positive) distance of a point q inside the pool.
  //   left wall  x = 0 : {  1,  0,   0 }
  //   right wall x = W : { -1,  0,  -W }
  //   near end   y = 0 : {  0,  1,   0 }
  //   far end    y = L : {  0, -1,  -L }
  struct Wall
  {
    // part of equation of a line n·s = c, where n is the unit normal,
    // s is sonar sonar coordinates in pool frame and c is a constant
    double nx, ny, c;
  };

  struct Params
  {
    std::vector<Sonar> sonars;
    std::vector<Wall> walls;

    double beam_half_angle = 0.0; // [rad] half the cone width; 0 = ideal thin beam
    double max_incidence = 0.873; // [rad] reject beams more oblique than this (50 deg)
    double min_range = 0.1;       // [m]
    double max_range = 2.5;       // [m]
    double sonar_sigma = 0.02;    // [m] range noise std
    DepthSonar depth_sonar;
    double pool_depth = 2.0;      // [m] water surface to the flat floor; pz is kept between the two
    double depth_sigma = 0.02;    // [m] down-sonar noise std, with what the tilt model leaves
    double accel_z_sigma = 0.5;   // [m/s^2] vertical acceleration uncertainty: well above the sensor
                                  // noise, so that z follows the sonar and does not lock on to a drift
    double gate_chi2 = 6.63;      // reject if innovation^2 / S exceeds this (99%, 1 DOF)

    // Recovery from a lost filter. When one sonar is gated this many times in a
    // row AND those readings agree with each other (their innovations span at
    // most gate_reset_spread about a straight-line fit, so a steady ramp from a
    // velocity error counts as agreeing), assume the filter is wrong rather than the sonar:
    // widen the uncertainty by the sigmas below and apply that reading ungated.
    // Position and velocity are widened only along the direction that sonar
    // measures (the wall's normal), so a side-wall sonar leaves the along-wall
    // estimate alone.
    // Readings that scatter (random outliers) never trigger it.
    // gate_reset_count 0 disables recovery; gate_reset_spread 0 skips the agreement check.
    int gate_reset_count = 20;      // 1 s at 20 Hz
    double gate_reset_spread = 0.2; // [m] max - min of the gated innovations about their line fit that still counts as agreeing
    double reset_pos_sigma = 0.5;   // [m] added to position, towards the wall
    double reset_psi_sigma = 0.087; // [rad] added to heading (5 deg)
    double reset_vel_sigma = 0.1;   // [m/s] added to velocity, towards the wall

    // true: a horizontal sonar update corrects every state, heading and gyro bias included
    // (through the heading term of H and their correlation with position). false: a Schmidt
    // "consider" update: S still includes the heading uncertainty, but the gain on heading and
    // gyro bias is 0, so the sonars correct position and velocity only and heading is the
    // integrated, bias-corrected gyro; recovery then leaves the heading variance alone.
    bool sonar_heading = true;

    double accel_sigma = 0.05;    // [m/s^2] accelerometer noise (also covers small biases)
    double gyro_sigma = 0.005;    // [rad/s] gyro noise
    double gyro_bias_walk = 1e-4; // [rad/s/sqrt(s)] how fast the gyro bias may wander

    double sideslip_sigma = 0.01; // Non-holonomic constraint: std of sideways body velocity [m/s]

    // IMU gaps (predict_gap). With no IMU data the real acceleration and turn rate
    // during the gap are unknown, so these are how much the robot may have
    // accelerated / turned, not sensor noise. They set how fast P grows over a gap.
    double gap_accel_sigma = 0.2;    // [m/s^2] unknown acceleration during a gap
    double gap_yaw_rate_sigma = 0.1; // [rad/s] unknown turn rate during a gap (0.1 = 5.7 deg/s)
  };

  // Recovered: the reading was used after gate_reset_count gated readings in a row that agreed with each other
  enum class SonarResult
  {
    Used,
    NoWall,
    TooOblique,
    OutOfRange,
    Gated,
    Recovered
  };

  explicit EkfPlanar(const Params &params);

  void init(const State &x0, const Cov &P0);

  // Predict the next state and covariance given the IMU readings and time step.
  // a_body: gravity-free planar acceleration in the body frame [m/s^2]
  // gyro_z: measured yaw rate [rad/s]
  // a_up: gravity-free vertical (world z) acceleration [m/s^2]
  void predict(const Eigen::Vector2d &a_body, double gyro_z, double dt, double a_up = 0.0);

  // Predict across a gap in the IMU data: constant velocity and heading (zero
  // acceleration, yaw rate = the bias), with gap_accel_sigma / gap_yaw_rate_sigma
  // as process noise so the uncertainty grows to match the missing time.
  void predict_gap(double dt);

  SonarResult update_sonar(int sonar, double range); // correct with one sonar reading
  void update_no_sideslip();                         // apply "no sideways motion"
  // correct pz with one down-sonar reading, taken with the robot at this roll and pitch [rad]
  SonarResult update_depth(double range, double roll, double pitch);

  const State &state() const { return x_; }            // get the current estimate
  const Cov &cov() const { return P_; }                // get the current uncertainty
  const Params &params() const { return ekf_params_; } // get the parameters

  // Last innovation (measurement minus prediction) and its variance S,
  // for logging and tuning.
  double last_innovation() const { return last_y_; }
  double last_innovation_var() const { return last_S_; }

  // --- Models. Public so the unit tests can check the Jacobians. ---

  // Motion model x_k+1 = f(x_k, u)
  static State f(const State &x, const Eigen::Vector2d &a_body, double gyro_z, double dt, double a_up = 0.0);
  // Motion model Jacobian F = df/dx.
  static Cov F_jacobian(const State &x, const Eigen::Vector2d &a_body, double dt);

  // Expected range of `sonar` against one wall, and H = dh/dx.
  // Returns TooOblique / NoWall when the beam cannot produce a usable echo
  // from that wall; range limits are NOT applied here.
  SonarResult sonar_wall_model(const State &x, int sonar, const Wall &wall,
                               double &h,               // ← output: h(x), the expected reading
                               Row *H = nullptr) const; // ← optional output: H = ∂h/∂x (1×8)

  // The full measurement model the filter uses:
  // picks the wall the beam hits first, calls sonar_wall_model on it, then applies the range
  // limits.
  SonarResult sonar_model(const State &x, int sonar, double &h, Row *H = nullptr) const;

  // Expected range of the down sonar to the floor, and H = dh/dx. TooOblique when tilted
  // past max_incidence. The range limits are not applied: with one flat floor there is
  // nothing to confuse, so update_depth() can correct even a badly wrong pz.
  SonarResult depth_model(const State &x, double roll, double pitch, double &h, Row *H = nullptr) const;

  // Sideways body velocity, and its Jacobian.
  static double sideslip_model(const State &x, Row *H = nullptr);

  static double wrap_angle(double a);

private:
  // Scalar EKF update with innovation, Jacobian row H, and noise variance R.
  // Returns false (and changes nothing) if the innovation fails the chi-square gate.
  void keep_in_pool(); // pz between the floor and just above the surface

  // correct_heading false: no correction of heading and gyro bias (their gain is set to 0;
  // the Joseph form keeps P right for that gain)
  bool scalar_update(double innovation, const Row &H, double R, double gate_chi2, bool correct_heading = true);

  // Gated range update with the lost-filter recovery. gated: this sonar's run of rejected
  // readings, each as `agreement`, the value that has to agree between them for recovery.
  // inflation: added to P when it recovers.
  // correct_heading: as in scalar_update.
  SonarResult range_update(std::deque<double> &gated, double agreement, double innovation, const Row &H,
                           double R, const Cov &inflation, bool correct_heading = true);

  // Process noise Q over dt for the given acceleration and turn-rate stds.
  Cov process_noise(double dt, double accel_sigma, double yaw_rate_sigma) const;

  Params ekf_params_;
  State x_;
  Cov P_;
  double last_y_ = 0.0, last_S_ = 0.0;
  std::vector<std::deque<double>> gated_innovations_; // per sonar: innovations of the current run of rejections (last gate_reset_count), for recovery
  std::deque<double> depth_gated_heights_;             // down sonar: the pz each rejected reading implies
};