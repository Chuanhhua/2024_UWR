// ROS 2 wrapper around EkfPlanar.
//
// Inputs
//   imu_topic   (sensor_msgs/Imu)              predict + no-sideslip update (if use_no_sideslip); a gap longer
//                                              than max_imu_gap is bridged at constant velocity
//   range_topics (sensor_msgs/Range, one per sonar), or if that is empty
//   sonar_topic (sonar_msgs/ThreeSonarDepth)   one range update per configured sonar
//                                              (none if use_sonar is false: IMU dead reckoning)
//   depth_topic (sensor_msgs/Range)            the down sonar: z, allowing for roll and pitch.
//                                              Empty: z is not estimated and stays at init_z
//
// Outputs
//   ~/map_pose           (nav_msgs/Odometry)          pose + velocity in `map_frame_id` (the pool frame)
//   ~/odom               (nav_msgs/Odometry)          the same estimate in `odom_frame_id`
//   ~/sonar_diagnostics  (std_msgs/Float64MultiArray) one message per sonar update, for tuning:
//                        [sonar, range, predicted, innovation, S, innovation^2/S, used, recovered]
//                        (predicted and innovation are from before the update; S too, except
//                        on recovery, where it is after the covariance was widened;
//                        recovered = 1: the reading was applied without the gate, see gate_reset_count)
//   ~/depth_diagnostics  the same for the down sonar (its sonar field is -1)
//   TF map_frame_id -> odom_frame_id (static) and
//      odom_frame_id -> child_frame_id                (if publish_tf)
//
// Services
//   ~/reset       (std_srvs/Trigger)           back to the start pose (init_*), as at launch
//
// IMU bias (measure_gyro_bias, measure_accel_bias)
//   After launch and after ~/reset the robot must sit still for bias_duration
//   seconds: the node holds (and publishes) the start pose, ignores the sonars,
//   and averages gyro z and the levelled accel x / y / z (z less gravity).
//   Gyro:  the mean is the starting value of the EKF's gyro bias state. If the
//          gyro was not still, it falls back to bias 0 / init_bias_sigma.
//   Accel: the mean is a fixed bias, subtracted from every later sample before
//          predict (not an EKF state). If the accel was not still, it stays 0.
//
// Frames
//   The EKF works in the pool frame (origin at the left wall / near end corner,
//   +x across the width, +y down the length). The map frame is the pool frame
//   shifted by (pool_origin_x, pool_origin_y), with the same axes (true for the
//   Gazebo world). z is up, 0 at the water surface, the same in both. The odom frame
//   is the start pose (init_x, init_y, init_z, init_psi):
//   origin where the EKF is initialised, +x along the start heading. It stays
//   fixed in the map, also over ~/reset, which goes back to that pose.
//
// Assumes the IMU axes are aligned with base_link (true in the sim).

#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/range.hpp>
#include <sonar_msgs/msg/three_sonar_depth.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/utils.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>

#include "ekf_planar/ekf_planar.h"
#include "imu_processing.h"

namespace
{
  using SonarResult = EkfPlanar::SonarResult;

  // Returns the distance [mm] and confidence of field 1, 2 or 3 of a ThreeSonarDepth message.
  //   msg:   the ThreeSonarDepth message
  //   field: which of its three sonars to read, 1, 2 or 3
  std::pair<double, double> sonar_field(const sonar_msgs::msg::ThreeSonarDepth &msg, int field)
  {
    switch (field)
    {
    case 1:
      return {msg.distance_1, msg.confidence_1};
    case 2:
      return {msg.distance_2, msg.confidence_2};
    case 3:
      return {msg.distance_3, msg.confidence_3};
    }
    throw std::invalid_argument("sonar field must be 1, 2 or 3");
  }
} // namespace

class EkfPlanarNode : public rclcpp::Node
{
public:
  // Reads the parameters, sets the start state, and creates the subscriptions, publishers, ~/reset service and stats timer.
  EkfPlanarNode() : Node("ekf_planar"), ekf_(load_params())
  {
    // ----- initial state (pool frame) -----
    EkfPlanar::State x0;
    x0 << declare_parameter("init_x", 7.5), declare_parameter("init_y", 12.5),
        declare_parameter("init_psi", M_PI / 2), 0.0, 0.0, 0.0,
        declare_parameter("init_z", 0.0), 0.0;
    // Start uncertainty, as stds: each is squared onto the diagonal of the
    // starting covariance P0 (off-diagonals start at 0).
    const double sx = declare_parameter("init_x_sigma", 0.1);
    const double sy = declare_parameter("init_y_sigma", 0.1);
    const double sh = declare_parameter("init_psi_sigma", 0.05);
    const double sv = declare_parameter("init_vel_sigma", 0.02);
    const double sb = declare_parameter("init_bias_sigma", 0.01);
    const double sz = declare_parameter("init_z_sigma", 0.5);
    EkfPlanar::Cov P0 = EkfPlanar::Cov::Zero();
    P0.diagonal() << sx * sx, sy * sy, sh * sh, sv * sv, sv * sv, sb * sb, sz * sz, sv * sv; // px, py, psi, vx, vy, bg, pz, vz
    ekf_.init(x0, P0);
    x0_ = x0; // kept for ~/reset
    P0_ = P0;

    // IMU bias measured at the start (and after ~/reset): the robot sits still
    // for bias_duration seconds while the filter holds the start pose.
    //   gyro:  the mean gyro z is the starting bias state, its std error the bias std
    //   accel: the mean levelled accel x / y is a fixed bias, subtracted before predict
    measure_gyro_bias_ = declare_parameter("measure_gyro_bias", false);
    measure_accel_bias_ = declare_parameter("measure_accel_bias", false);
    const double bias_duration = declare_parameter("bias_duration", 2.0);
    gyro_bias_est_ = GyroBiasEstimator(bias_duration, ekf_.params().gyro_sigma);
    accel_bias_est_ = AccelBiasEstimator(bias_duration, ekf_.params().accel_sigma, ekf_.params().accel_z_sigma);
    measuring_bias_ = measure_gyro_bias_ || measure_accel_bias_;

    // ----- output -----
    map_frame_id_ = declare_parameter("map_frame_id", std::string("map"));
    odom_frame_id_ = declare_parameter("odom_frame_id", std::string("odom"));
    child_frame_id_ = declare_parameter("child_frame_id", std::string("base_link"));
    // pool frame -> map offset; 0 = map is the pool frame (the Gazebo world)
    origin_x_ = declare_parameter("pool_origin_x", 0.0);
    origin_y_ = declare_parameter("pool_origin_y", 0.0);
    publish_tf_ = declare_parameter("publish_tf", true);
    // the odom frame in the map: the start pose
    tf2::Quaternion start_orientation;
    start_orientation.setRPY(0.0, 0.0, x0(EkfPlanar::PSI));
    map_to_odom_ = tf2::Transform(start_orientation,
                                  tf2::Vector3(x0(EkfPlanar::PX) + origin_x_, x0(EkfPlanar::PY) + origin_y_,
                                               x0(EkfPlanar::PZ)));

    // ----- input handling -----
    min_confidence_ = declare_parameter("min_confidence", 50.0);
    tilt_compensate_ = declare_parameter("tilt_compensate", true);
    gravity_ = declare_parameter("gravity", 9.80665);
    max_imu_gap_ = declare_parameter("max_imu_gap", 0.5);
    // true: apply the no-sideslip update, only for a robot that does not move sideways (strafe)
    use_no_sideslip_ = declare_parameter("use_no_sideslip", false);
    // false: ignore the horizontal sonars, so the filter is IMU dead reckoning (a baseline);
    // the down sonar (depth_topic) is not affected
    use_sonar_ = declare_parameter("use_sonar", true);
    // ground truth the offline analysis (analyze_ekf.py) scores this EKF against; not used by
    // the filter, only declared and logged so each run records which one it was set up for
    const std::string truth_topic = declare_parameter("truth_topic", std::string("/pose_gt_sonar"));

    map_pose_pub_ = create_publisher<nav_msgs::msg::Odometry>("~/map_pose", 10);
    odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("~/odom", 10);
    sonar_diagnostics_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("~/sonar_diagnostics", 10);
    if (publish_tf_)
    {
      tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
      static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);
      publish_map_to_odom();
    }

    imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
        declare_parameter("imu_topic", std::string("/imu/data")), rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::Imu &msg)
        { imu_callback(msg); });
    // Sonar input: one sensor_msgs/Range topic per sonar if range_topics is
    // set, otherwise the three fields of a ThreeSonarDepth.
    const auto range_topics = declare_parameter("range_topics", std::vector<std::string>{});
    const auto sonar_topic = declare_parameter("sonar_topic", std::string("/sbs"));
    if (!range_topics.empty())
    {
      if (range_topics.size() != ekf_.params().sonars.size())
      {
        throw std::invalid_argument("range_topics needs one topic per sonar");
      }
      for (size_t sonar_index = 0; sonar_index < range_topics.size(); ++sonar_index)
      {
        range_subs_.push_back(create_subscription<sensor_msgs::msg::Range>(
            range_topics[sonar_index], rclcpp::SensorDataQoS(),
            [this, sonar_index](const sensor_msgs::msg::Range &msg)
            { sonar_callback(sonar_index, msg); }));
      }
    }
    else
    {
      if (sonar_fields_.size() != ekf_.params().sonars.size())
      {
        throw std::invalid_argument("sonar_fields needs one entry per sonar");
      }
      sonar_sub_ = create_subscription<sonar_msgs::msg::ThreeSonarDepth>(
          sonar_topic, 10, [this](const sonar_msgs::msg::ThreeSonarDepth &msg)
          { ThreeSonarDepth_callback(msg); });
    }

    const auto depth_topic = declare_parameter("depth_topic", std::string(""));
    use_depth_ = !depth_topic.empty();
    if (use_depth_)
    {
      depth_diagnostics_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>("~/depth_diagnostics", 10);
      depth_sub_ = create_subscription<sensor_msgs::msg::Range>(
          depth_topic, rclcpp::SensorDataQoS(),
          [this](const sensor_msgs::msg::Range &msg)
          { depth_callback(msg); });
    }

    // ~/reset (std_srvs/Trigger): back to the start pose and uncertainty, as at
    // launch, e.g. to start a new run without restarting the node
    reset_srv_ = create_service<std_srvs::srv::Trigger>(
        "~/reset", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                          std::shared_ptr<std_srvs::srv::Trigger::Response> response)
        {
                ekf_.init(x0_, P0_);
                have_imu_ = false;  // the next IMU sample starts the prediction afresh
                measuring_bias_ = measure_gyro_bias_ || measure_accel_bias_;  // and measures the IMU bias again first
                gyro_bias_est_.reset();
                accel_bias_est_.reset();
                accel_bias_.setZero();
                accel_bias_z_ = 0.0;
                counts_.fill(0);
                depth_used_ = depth_rejected_ = 0;
                low_confidence_ = 0;
                no_echo_ = 0;
                response->success = true;
                response->message = "EKF reset to its start pose";
                RCLCPP_INFO(get_logger(), "reset to pool (%.2f, %.2f), heading %.1f deg",
                            x0_(EkfPlanar::PX), x0_(EkfPlanar::PY), x0_(EkfPlanar::PSI) * 180 / M_PI); });

    // periodic health summary: how the sonar updates went
    stats_timer_ = create_wall_timer(std::chrono::seconds(5), [this]
                                     { log_stats(); });

    RCLCPP_INFO(get_logger(), "EKF started at pool (%.2f, %.2f), heading %.1f deg, %zu sonars%s, no-sideslip update %s, "
                "ground truth %s",
                x0(EkfPlanar::PX), x0(EkfPlanar::PY), x0(EkfPlanar::PSI) * 180 / M_PI,
                ekf_.params().sonars.size(), use_sonar_ ? "" : " (ignored: IMU dead reckoning)",
                use_no_sideslip_ ? "on" : "off", truth_topic.c_str());
  }

private:
  // Reads the filter parameters (sonar layout, pool, noise, gating), called from the initialiser list before anything else.
  EkfPlanar::Params load_params()
  {
    EkfPlanar::Params params;

    // Sonars, one entry per EKF sonar. Defaults: the sim's surge (forward)
    // and sway (left) sonars, both at the body origin in the plane.
    const auto ox = declare_parameter("sonar_ox", std::vector<double>{0.0, 0.0});
    const auto oy = declare_parameter("sonar_oy", std::vector<double>{0.0, 0.0});
    const auto alpha = declare_parameter("sonar_alpha", std::vector<double>{0.0, M_PI / 2});
    // which ThreeSonarDepth field (1, 2, 3) each sonar reads from; only used
    // without range_topics, but its length must still match when given
    const auto fields = declare_parameter("sonar_fields", std::vector<int64_t>{1, 2});
    const size_t num_sonars = ox.size();
    if (oy.size() != num_sonars || alpha.size() != num_sonars)
    {
      throw std::invalid_argument("sonar_ox, sonar_oy and sonar_alpha must have the same length");
    }
    for (size_t sonar_index = 0; sonar_index < num_sonars; ++sonar_index)
    {
      params.sonars.push_back({ox[sonar_index], oy[sonar_index], alpha[sonar_index]});
    }
    for (const int64_t field : fields)
    {
      if (field < 1 || field > 3)
      {
        throw std::invalid_argument("sonar_fields entries must be 1, 2 or 3");
      }
      sonar_fields_.push_back(static_cast<int>(field));
    }

    // Rectangular pool: width along x, length along y. Defaults are the real
    // (and simulated) 15 x 25 m pool; only override for a different pool.
    const double pool_width = declare_parameter("pool_width", 15.0);
    const double pool_length = declare_parameter("pool_length", 25.0);
    params.walls = {{1, 0, 0}, {-1, 0, -pool_width}, {0, 1, 0}, {0, -1, -pool_length}};
    params.pool_depth = declare_parameter("pool_depth", params.pool_depth);
    params.depth_sigma = declare_parameter("depth_sigma", params.depth_sigma);
    params.accel_z_sigma = declare_parameter("accel_z_sigma", params.accel_z_sigma);
    params.depth_sonar.ox = declare_parameter("depth_sonar_ox", params.depth_sonar.ox);
    params.depth_sonar.oy = declare_parameter("depth_sonar_oy", params.depth_sonar.oy);
    params.depth_sonar.oz = declare_parameter("depth_sonar_oz", params.depth_sonar.oz);

    params.beam_half_angle = declare_parameter("beam_half_angle", params.beam_half_angle);
    params.max_incidence = declare_parameter("max_incidence", params.max_incidence);
    params.min_range = declare_parameter("min_range", params.min_range);
    params.max_range = declare_parameter("max_range", params.max_range);
    params.sonar_sigma = declare_parameter("sonar_sigma", params.sonar_sigma);
    params.gate_chi2 = declare_parameter("gate_chi2", params.gate_chi2);
    params.gate_reset_count = static_cast<int>(declare_parameter("gate_reset_count", int64_t{params.gate_reset_count}));
    params.gate_reset_spread = declare_parameter("gate_reset_spread", params.gate_reset_spread);
    params.reset_pos_sigma = declare_parameter("reset_pos_sigma", params.reset_pos_sigma);
    params.reset_psi_sigma = declare_parameter("reset_psi_sigma", params.reset_psi_sigma);
    params.reset_vel_sigma = declare_parameter("reset_vel_sigma", params.reset_vel_sigma);
    params.sonar_heading = declare_parameter("sonar_heading", params.sonar_heading);
    params.accel_sigma = declare_parameter("accel_sigma", params.accel_sigma);
    params.gyro_sigma = declare_parameter("gyro_sigma", params.gyro_sigma);
    params.gyro_bias_walk = declare_parameter("gyro_bias_walk", params.gyro_bias_walk);
    params.sideslip_sigma = declare_parameter("sideslip_sigma", params.sideslip_sigma);
    params.gap_accel_sigma = declare_parameter("gap_accel_sigma", params.gap_accel_sigma);
    params.gap_yaw_rate_sigma = declare_parameter("gap_yaw_rate_sigma", params.gap_yaw_rate_sigma);
    return params;
  }

  // Adds one IMU sample to the bias measurement and, once the window is over, applies the measured biases.
  //   stamp:  time of the IMU sample
  //   gyro_z: measured yaw rate [rad/s]
  //   accel:  levelled acceleration without gravity [m/s^2], as level_accel() returns it
  void measure_bias(const rclcpp::Time &stamp, double gyro_z, const Eigen::Vector3d &accel)
  {
    if (gyro_bias_est_.empty())
    {
      RCLCPP_INFO(get_logger(), "measuring the %s bias: keep the robot still for %.1f s",
                  measure_gyro_bias_ && measure_accel_bias_ ? "gyro and accel"
                  : measure_gyro_bias_                     ? "gyro"
                                                           : "accel",
                  gyro_bias_est_.duration());
    }
    // Both get the same stamps and duration, so their windows end on the same sample.
    const double t = stamp.seconds();
    const bool done = gyro_bias_est_.add(t, gyro_z);
    accel_bias_est_.add(t, accel.x(), accel.y(), accel.z());
    if (!done)
    {
      return;
    }
    measuring_bias_ = false;
    if (measure_gyro_bias_)
    {
      apply_gyro_bias(gyro_bias_est_.result());
    }
    if (measure_accel_bias_)
    {
      apply_accel_bias(accel_bias_est_.result());
    }
    gyro_bias_est_.reset();
    accel_bias_est_.reset();
  }

  // Writes a measured gyro bias into the filter's bias state (value and std), or warns and leaves it if the measurement failed.
  //   result: the finished gyro bias measurement
  void apply_gyro_bias(const GyroBiasEstimator::Result &result)
  {
    if (!result.ok)
    {
      RCLCPP_WARN(get_logger(), "gyro bias not measured (%d samples, std %.4f rad/s: robot not still?): "
                                "starting from bias 0 and init_bias_sigma",
                  result.samples, result.std);
      return;
    }
    EkfPlanar::State x = ekf_.state();
    EkfPlanar::Cov P = ekf_.cov();
    x(EkfPlanar::BG) = result.bias;
    P.row(EkfPlanar::BG).setZero();
    P.col(EkfPlanar::BG).setZero();
    P(EkfPlanar::BG, EkfPlanar::BG) = result.sigma * result.sigma;
    ekf_.init(x, P);
    RCLCPP_INFO(get_logger(), "gyro bias %.4f deg/s (std %.4f) from %d samples", result.bias * 180 / M_PI,
                result.sigma * 180 / M_PI, result.samples);
  }

  // Stores a measured accel bias, to be subtracted before every predict, or warns and keeps 0 if the measurement failed.
  //   result: the finished accel bias measurement
  void apply_accel_bias(const AccelBiasEstimator::Result &result)
  {
    if (use_depth_)
    {
      if (result.ok_z)
      {
        accel_bias_z_ = result.bias_z;
        RCLCPP_INFO(get_logger(), "accel bias z %.4f m/s^2 (sample std %.4f)", result.bias_z, result.std_z);
      }
      else
      {
        RCLCPP_WARN(get_logger(), "accel z bias not measured (std %.3f m/s^2: robot bobbing?): using none", result.std_z);
      }
    }
    if (!result.ok)
    {
      RCLCPP_WARN(get_logger(), "accel bias not measured (%d samples, std x %.3f y %.3f m/s^2: robot not still?): "
                                "using no accel bias",
                  result.samples, result.std_x, result.std_y);
      return;
    }
    accel_bias_ = Eigen::Vector2d(result.bias_x, result.bias_y);
    RCLCPP_INFO(get_logger(), "accel bias x %.4f y %.4f m/s^2 (sample std x %.4f y %.4f) from %d samples",
                result.bias_x, result.bias_y, result.std_x, result.std_y, result.samples);
  }

  // Acceleration without gravity in a level frame that turns with the robot.
  // The accelerometer measures specific force (gravity included). Undoing roll
  // and pitch puts gravity on z only, leaving the planar acceleration on x / y
  // and, less gravity, the vertical one on z. Without an orientation (or with
  // tilt_compensate off) the robot is taken as level. Also stores roll and pitch.
  //   msg: the IMU sample (accelerometer, and orientation for the tilt compensation)
  Eigen::Vector3d level_accel(const sensor_msgs::msg::Imu &msg)
  {
    tf2::Vector3 accel(msg.linear_acceleration.x, msg.linear_acceleration.y, msg.linear_acceleration.z);
    roll_ = pitch_ = 0.0;
    if (tilt_compensate_ && msg.orientation_covariance[0] >= 0.0)
    { // -1 = no orientation
      const tf2::Quaternion orientation(msg.orientation.x, msg.orientation.y, msg.orientation.z, msg.orientation.w);
      double yaw;
      tf2::Matrix3x3(orientation).getRPY(roll_, pitch_, yaw);
      tf2::Matrix3x3 level;
      level.setRPY(roll_, pitch_, 0.0);
      accel = level * accel;
    }
    return Eigen::Vector3d(accel.x(), accel.y(), accel.z() - gravity_);
  }

  // IMU topic callback: measures the IMU bias first if asked, then predicts with the levelled, bias-corrected acceleration and yaw rate and publishes.
  //   msg: the IMU sample (gyro z, accelerometer, and orientation for the tilt compensation)
  void imu_callback(const sensor_msgs::msg::Imu &msg)
  {
    const rclcpp::Time stamp(msg.header.stamp);
    const Eigen::Vector3d accel = level_accel(msg);
    if (measuring_bias_)
    {
      measure_bias(stamp, msg.angular_velocity.z, accel); // hold the start pose (no predict, sonar ignored) meanwhile
      publish(stamp);
      return;
    }
    if (!have_imu_)
    {
      have_imu_ = true;
      last_imu_ = stamp;
      return;
    }
    const double dt = (stamp - last_imu_).seconds();
    last_imu_ = stamp;
    if (dt <= 0.0)
    {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "skipping IMU sample, dt = %.3f s", dt);
      return;
    }

    if (dt > max_imu_gap_)
    {
      // Too long to integrate this sample's accel / gyro across: bridge the gap at
      // constant velocity and heading instead, so the position keeps moving and P
      // grows with the missing time (the sonars then pull it back in).
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "IMU gap of %.3f s: predicted across it at constant velocity", dt);
      ekf_.predict_gap(dt);
    }
    else
    {
      // without the down sonar, z is not integrated (it would only drift)
      const double a_up = use_depth_ ? accel.z() - accel_bias_z_ : 0.0;
      ekf_.predict(accel.head<2>() - accel_bias_, msg.angular_velocity.z, dt, a_up);
    }
    if (use_no_sideslip_)
    {
      ekf_.update_no_sideslip();
    }
    publish(stamp);
  }

  // Down sonar callback: corrects z with the range to the floor, at the latest roll and pitch,
  // and publishes the innovation on ~/depth_diagnostics.
  //   msg: the range reading [m]
  void depth_callback(const sensor_msgs::msg::Range &msg)
  {
    if (!have_imu_ || !std::isfinite(msg.range))
    {
      return;
    }
    const SonarResult result = ekf_.update_depth(msg.range, roll_, pitch_);
    if (result != SonarResult::Used && result != SonarResult::Gated && result != SonarResult::Recovered)
    {
      ++depth_rejected_;
      return;
    }
    result == SonarResult::Gated ? ++depth_rejected_ : ++depth_used_;
    const double y = ekf_.last_innovation(), S = ekf_.last_innovation_var();
    std_msgs::msg::Float64MultiArray diagnostics;
    diagnostics.data = {-1.0, msg.range, msg.range - y, y, S, y * y / S,
                        result == SonarResult::Gated ? 0.0 : 1.0};
    depth_diagnostics_pub_->publish(diagnostics);
  }

  // ThreeSonarDepth topic callback: applies each configured field's distance (mm) unless its confidence is below min_confidence.
  //   msg: distances [mm] and confidences of up to three sonars; sonar_fields says which field feeds which EKF sonar
  void ThreeSonarDepth_callback(const sonar_msgs::msg::ThreeSonarDepth &msg)
  {
    for (size_t sonar_index = 0; sonar_index < sonar_fields_.size(); ++sonar_index)
    {
      const auto [mm, conf] = sonar_field(msg, sonar_fields_[sonar_index]);
      if (conf < min_confidence_ || mm <= 0.0)
      {
        ++low_confidence_;
        continue;
      }
      update_from_sonar(sonar_index, mm / 1000.0);
    }
  }

  // Range topic callback for one sonar: applies the range in metres, or counts it as no echo if it is +inf (or otherwise non-finite).
  //   sonar_index: which EKF sonar the topic belongs to (its position in range_topics)
  //   msg:         the range reading [m]
  void sonar_callback(size_t sonar_index, const sensor_msgs::msg::Range &msg)
  {
    if (!std::isfinite(msg.range))
    {
      ++no_echo_;
      return;
    }
    update_from_sonar(sonar_index, msg.range);
  }

  // Runs the EKF update for one sonar range, counts the result, and publishes the innovation on ~/sonar_diagnostics.
  //   sonar_index: which EKF sonar the reading is from (index into sonar_ox / sonar_oy / sonar_alpha)
  //   range:       the measured range [m]
  void update_from_sonar(size_t sonar_index, double range)
  {
    if (!have_imu_ || !use_sonar_)
    {
      return; // wait until predict has a time base; or dead reckoning
    }

    const SonarResult result = ekf_.update_sonar(static_cast<int>(sonar_index), range);
    ++counts_[static_cast<int>(result)];

    if (result == SonarResult::Recovered)
    {
      RCLCPP_WARN(get_logger(), "sonar %zu gated %d times in a row, consistently: widened uncertainty to recover",
                  sonar_index, ekf_.params().gate_reset_count);
    }

    // the innovation is only computed when the update actually ran
    if (result == SonarResult::Used || result == SonarResult::Gated || result == SonarResult::Recovered)
    {
      const double y = ekf_.last_innovation(), S = ekf_.last_innovation_var();
      std_msgs::msg::Float64MultiArray sonar_diagnostics;
      sonar_diagnostics.data = {static_cast<double>(sonar_index), range, range - y, y, S, y * y / S,
                result == SonarResult::Gated ? 0.0 : 1.0, result == SonarResult::Recovered ? 1.0 : 0.0};
      sonar_diagnostics_pub_->publish(sonar_diagnostics);
    }
  }

  // Publishes the static TF map -> odom (latched, so once is enough).
  void publish_map_to_odom()
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = now();
    tf.header.frame_id = map_frame_id_;
    tf.child_frame_id = odom_frame_id_;
    const tf2::Vector3 &origin = map_to_odom_.getOrigin();
    const tf2::Quaternion rotation = map_to_odom_.getRotation();
    tf.transform.translation.x = origin.x();
    tf.transform.translation.y = origin.y();
    tf.transform.translation.z = origin.z();
    tf.transform.rotation.x = rotation.x();
    tf.transform.rotation.y = rotation.y();
    tf.transform.rotation.z = rotation.z();
    tf.transform.rotation.w = rotation.w();
    static_tf_broadcaster_->sendTransform(tf);
  }

  // The same estimate expressed in the odom frame: pose and pose covariance are re-expressed,
  // the twist is in the body frame and so does not change.
  //   map_pose: the estimate in the map frame
  nav_msgs::msg::Odometry to_odom_frame(const nav_msgs::msg::Odometry &map_pose) const
  {
    const auto &p = map_pose.pose.pose.position;
    const auto &q = map_pose.pose.pose.orientation;
    const tf2::Transform map_to_base(tf2::Quaternion(q.x, q.y, q.z, q.w), tf2::Vector3(p.x, p.y, p.z));
    const tf2::Transform odom_to_base = map_to_odom_.inverseTimes(map_to_base);
    const tf2::Quaternion rotation = odom_to_base.getRotation();

    nav_msgs::msg::Odometry odom = map_pose;
    odom.header.frame_id = odom_frame_id_;
    odom.pose.pose.position.x = odom_to_base.getOrigin().x();
    odom.pose.pose.position.y = odom_to_base.getOrigin().y();
    odom.pose.pose.position.z = odom_to_base.getOrigin().z();
    odom.pose.pose.orientation.x = rotation.x();
    odom.pose.pose.orientation.y = rotation.y();
    odom.pose.pose.orientation.z = rotation.z();
    odom.pose.pose.orientation.w = rotation.w();

    // rotate the 6x6 (x, y, z, roll, pitch, yaw) covariance's x / y into the odom axes
    const double yaw = tf2::getYaw(map_to_odom_.getRotation());
    Eigen::Matrix<double, 6, 6> R = Eigen::Matrix<double, 6, 6>::Identity();
    R.block<2, 2>(0, 0) << std::cos(yaw), std::sin(yaw), -std::sin(yaw), std::cos(yaw);
    using Cov6 = Eigen::Matrix<double, 6, 6, Eigen::RowMajor>;
    const Cov6 cov = R * Eigen::Map<const Cov6>(map_pose.pose.covariance.data()) * R.transpose();
    Eigen::Map<Cov6>(odom.pose.covariance.data()) = cov;
    return odom;
  }

  // Publishes the current estimate as Odometry on ~/map_pose (map frame) and ~/odom (odom frame),
  // velocity in the body frame, and, if enabled, TF odom -> base_link.
  //   stamp: time to put on the messages (the IMU sample's time)
  void publish(const rclcpp::Time &stamp)
  {
    const auto &x = ekf_.state();
    const auto &P = ekf_.cov();
    const double psi = x(EkfPlanar::PSI);
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, psi);

    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = map_frame_id_;
    odom.child_frame_id = child_frame_id_;
    odom.pose.pose.position.x = x(EkfPlanar::PX) + origin_x_;
    odom.pose.pose.position.y = x(EkfPlanar::PY) + origin_y_;
    odom.pose.pose.position.z = x(EkfPlanar::PZ);
    odom.pose.pose.orientation.x = orientation.x();
    odom.pose.pose.orientation.y = orientation.y();
    odom.pose.pose.orientation.z = orientation.z();
    odom.pose.pose.orientation.w = orientation.w();

    // pose covariance is 6x6 over (x, y, z, roll, pitch, yaw); fill the planar part
    const int pose_idx[3] = {0, 1, 5};
    const int ekf_idx[3] = {EkfPlanar::PX, EkfPlanar::PY, EkfPlanar::PSI};
    for (int row = 0; row < 3; ++row)
    {
      for (int col = 0; col < 3; ++col)
      {
        odom.pose.covariance[pose_idx[row] * 6 + pose_idx[col]] = P(ekf_idx[row], ekf_idx[col]);
      }
    }

    odom.pose.covariance[14] = P(EkfPlanar::PZ, EkfPlanar::PZ);
    odom.twist.twist.linear.z = x(EkfPlanar::VZ);
    odom.twist.covariance[14] = P(EkfPlanar::VZ, EkfPlanar::VZ);

    // Odometry twist is in the child (body) frame: rotate the pool velocity by -psi
    const double cos_psi = std::cos(psi), sin_psi = std::sin(psi);
    Eigen::Matrix2d Rt;
    Rt << cos_psi, sin_psi, -sin_psi, cos_psi;
    const Eigen::Vector2d vb = Rt * Eigen::Vector2d(x(EkfPlanar::VX), x(EkfPlanar::VY));
    const Eigen::Matrix2d Pv = Rt * P.block<2, 2>(EkfPlanar::VX, EkfPlanar::VX) * Rt.transpose();
    odom.twist.twist.linear.x = vb(0);
    odom.twist.twist.linear.y = vb(1);
    odom.twist.covariance[0] = Pv(0, 0);
    odom.twist.covariance[1] = odom.twist.covariance[6] = Pv(0, 1);
    odom.twist.covariance[7] = Pv(1, 1);
    map_pose_pub_->publish(odom);
    const nav_msgs::msg::Odometry in_odom = to_odom_frame(odom);
    odom_pub_->publish(in_odom);

    if (tf_broadcaster_)
    {
      geometry_msgs::msg::TransformStamped tf;
      tf.header = in_odom.header;
      tf.child_frame_id = child_frame_id_;
      tf.transform.translation.x = in_odom.pose.pose.position.x;
      tf.transform.translation.y = in_odom.pose.pose.position.y;
      tf.transform.translation.z = in_odom.pose.pose.position.z;
      tf.transform.rotation = in_odom.pose.pose.orientation;
      tf_broadcaster_->sendTransform(tf);
    }
  }

  // Logs the estimate and how the sonar readings were handled since the last call (every 5 s), then clears the counts.
  void log_stats()
  {
    const auto &x = ekf_.state();
    RCLCPP_INFO(get_logger(),
                "pool (%.2f, %.2f) psi %.1f deg bias %.3f deg/s | sonar used %d gated %d recovered %d "
                "no-wall %d oblique %d out-of-range %d low-conf %d no-echo %d",
                x(EkfPlanar::PX), x(EkfPlanar::PY), x(EkfPlanar::PSI) * 180 / M_PI,
                x(EkfPlanar::BG) * 180 / M_PI, counts_[static_cast<int>(SonarResult::Used)],
                counts_[static_cast<int>(SonarResult::Gated)], counts_[static_cast<int>(SonarResult::Recovered)],
                counts_[static_cast<int>(SonarResult::NoWall)],
                counts_[static_cast<int>(SonarResult::TooOblique)],
                counts_[static_cast<int>(SonarResult::OutOfRange)], low_confidence_, no_echo_);
    if (use_depth_)
    {
      RCLCPP_INFO(get_logger(), "z %.3f m | down sonar used %d rejected %d", x(EkfPlanar::PZ), depth_used_, depth_rejected_);
    }
    counts_.fill(0);
    low_confidence_ = 0;
    no_echo_ = 0;
    depth_used_ = depth_rejected_ = 0;
  }

  // ----- filter -----
  std::vector<int> sonar_fields_; // filled by load_params(), so declared before ekf_
  EkfPlanar ekf_;
  EkfPlanar::State x0_; // start state and covariance, for ~/reset
  EkfPlanar::Cov P0_;

  // ----- IMU bias measured at the start -----
  bool measure_gyro_bias_ = false, measure_accel_bias_ = false, measuring_bias_ = false;
  GyroBiasEstimator gyro_bias_est_;   // set up in the constructor from bias_duration and gyro_sigma
  AccelBiasEstimator accel_bias_est_; // set up in the constructor from bias_duration and accel_sigma
  Eigen::Vector2d accel_bias_ = Eigen::Vector2d::Zero(); // measured accel x / y bias, subtracted before predict [m/s^2]

  // ----- parameters -----
  std::string map_frame_id_, odom_frame_id_, child_frame_id_;
  tf2::Transform map_to_odom_; // the odom frame in the map: the start pose
  double origin_x_ = 0, origin_y_ = 0, gravity_ = 9.80665;
  bool use_depth_ = false;
  double roll_ = 0.0, pitch_ = 0.0; // from the latest IMU sample, for the down sonar
  double accel_bias_z_ = 0.0;       // measured vertical accel bias [m/s^2]
  int depth_used_ = 0, depth_rejected_ = 0;
  bool publish_tf_ = true, tilt_compensate_ = true, use_no_sideslip_ = false, use_sonar_ = true;
  double min_confidence_ = 50, max_imu_gap_ = 0.5;

  // ----- IMU timing -----
  bool have_imu_ = false;
  rclcpp::Time last_imu_;

  // ----- stats for log_stats() -----
  std::array<int, 6> counts_{}; // indexed by SonarResult
  int low_confidence_ = 0, no_echo_ = 0;

  // ----- ROS interfaces -----
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<sonar_msgs::msg::ThreeSonarDepth>::SharedPtr sonar_sub_;
  std::vector<rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr> range_subs_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr depth_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr depth_diagnostics_pub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr map_pose_pub_, odom_pub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr sonar_diagnostics_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr stats_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<EkfPlanarNode>());
  rclcpp::shutdown();
  return 0;
}
