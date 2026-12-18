//
// Created by guanlin on 25-8-30.
//

#pragma once

#include "bipedal_wheel_controller/vmc/VMC.h"
#include "bipedal_wheel_controller/estimation/contact_estimator.h"
#include <array>
#include <limits>
#include <string>
#include <Eigen/Core>
#include <geometry_msgs/Vector3.h>
#include <utility>

namespace rm_chassis_controllers
{

using State10 = Eigen::Matrix<double, 10, 1>;
using Input4 = Eigen::Matrix<double, 4, 1>;
using Gain10 = Eigen::Matrix<double, 4, 10>;
using Joint6 = Eigen::Matrix<double, 6, 1>;
using Curve6 = Eigen::Matrix<double, 6, 1>;
enum Index
{
  S,
  V,
  YAW,
  YAW_RATE,
  THETA_L,
  DTHETA_L,
  THETA_R,
  DTHETA_R,
  BODY_PITCH,
  BODY_RATE
};
struct PhysicalLeg
{
  double mass{0.};
  Curve6 lb{Curve6::Zero()}, lw{Curve6::Zero()}, inertia{Curve6::Zero()};
  Curve6 offset{Curve6::Zero()};
};
struct PhysicalModel
{
  double mb{0.}, Ib{0.}, Izz{0.}, mw{0.}, Iw{0.}, Rw{0.}, Rl{0.}, g{0.}, lc{0.}, phi_c{0.};
  std::array<PhysicalLeg, 2> legs;
  Eigen::Vector2d geometry_domain{Eigen::Vector2d::Zero()};
};
// Non-RT gain calculation result, passed to the control loop through a realtime buffer.
struct GainUpdate
{
  Eigen::Matrix<double, 10, 40> coeffs{Eigen::Matrix<double, 10, 40>::Zero()};
  State10 q{State10::Zero()};
  Input4 r{Input4::Zero()};
};
struct Config
{
  Eigen::Matrix<double, 10, 40> coeffs{Eigen::Matrix<double, 10, 40>::Zero()};
  Eigen::Matrix<double, 2, 2> domain{Eigen::Matrix<double, 2, 2>::Zero()};
  Input4 uff{Input4::Zero()};
  double wheel_radius{0.};
  PhysicalModel model;
  State10 q{State10::Zero()};
  Input4 r{Input4::Zero()};
};


struct NormalFeedback
{
  State10 reference{State10::Zero()}; // Xref, with zero position and integrated yaw target.
  bool reference_valid{false};
  Input4 output{Input4::Zero()}; // U4 consumed by VMC/wheels and the compatibility status.
  Eigen::Vector2d axial_force{Eigen::Vector2d::Zero()}; // F consumed by VMC and the same status.
  bool active{false}; // Selects Normal U4/F for status publication; does not authorize control.
};

struct JumpParams
{
  // Switch & cadence (1)
  double cooldown{ std::numeric_limits<double>::quiet_NaN() };

  // Takeoff
  double preload_length{ std::numeric_limits<double>::quiet_NaN() },
      thrust_force{ std::numeric_limits<double>::quiet_NaN() },
      thrust_length{ std::numeric_limits<double>::quiet_NaN() },
      drive_force_ramp{ std::numeric_limits<double>::quiet_NaN() };
  double drive_kp{ std::numeric_limits<double>::quiet_NaN() },
      drive_kd{ std::numeric_limits<double>::quiet_NaN() },
      drive_momentum_gain{ std::numeric_limits<double>::quiet_NaN() },
      drive_pitch_target{ std::numeric_limits<double>::quiet_NaN() },
      drive_rate_target{ std::numeric_limits<double>::quiet_NaN() };
  double preload_max_time{ std::numeric_limits<double>::quiet_NaN() },
      preload_speed{ std::numeric_limits<double>::quiet_NaN() },
      preload_tracking_kp{ std::numeric_limits<double>::quiet_NaN() },
      preload_angle_deadband{ std::numeric_limits<double>::quiet_NaN() },
      launch_theta_bias{ std::numeric_limits<double>::quiet_NaN() },
      launch_coast_offset{ std::numeric_limits<double>::quiet_NaN() },
      launch_sweep_gain{ std::numeric_limits<double>::quiet_NaN() },
      launch_velocity_gain{ std::numeric_limits<double>::quiet_NaN() },
      launch_pitch_gain{ std::numeric_limits<double>::quiet_NaN() },
      theta_eq_launch_max{ std::numeric_limits<double>::quiet_NaN() },
      cone_exit_angle{ std::numeric_limits<double>::quiet_NaN() };

  // Airborne (16)
  double release_time{ std::numeric_limits<double>::quiet_NaN() },
      min_air_time{ std::numeric_limits<double>::quiet_NaN() };
  double tuck_length{ std::numeric_limits<double>::quiet_NaN() },
      air_tuck_time{ std::numeric_limits<double>::quiet_NaN() },
      air_extend{ std::numeric_limits<double>::quiet_NaN() },
      air_extend_start{ std::numeric_limits<double>::quiet_NaN() },
      air_extend_time{ std::numeric_limits<double>::quiet_NaN() };
  double air_kp{ std::numeric_limits<double>::quiet_NaN() },
      air_kd{ std::numeric_limits<double>::quiet_NaN() };
  double air_theta{ std::numeric_limits<double>::quiet_NaN() },
      air_theta_vel_gain{ std::numeric_limits<double>::quiet_NaN() },
      air_theta_time{ std::numeric_limits<double>::quiet_NaN() };
  double air_theta_kp{ std::numeric_limits<double>::quiet_NaN() },
      air_theta_kd{ std::numeric_limits<double>::quiet_NaN() },
      air_body_kd{ std::numeric_limits<double>::quiet_NaN() };
  double air_wheel_kp{ std::numeric_limits<double>::quiet_NaN() };

  // Landing (8)
  double landing_hold{ std::numeric_limits<double>::quiet_NaN() },
      landing_v_hold{ std::numeric_limits<double>::quiet_NaN() },
      landing_v_blend{ std::numeric_limits<double>::quiet_NaN() };
  double landing_kp_init{ std::numeric_limits<double>::quiet_NaN() },
      landing_kd{ std::numeric_limits<double>::quiet_NaN() },
      landing_shrink_time{ std::numeric_limits<double>::quiet_NaN() },
      landing_pitch_kp{ std::numeric_limits<double>::quiet_NaN() },
      landing_pitch_kd{ std::numeric_limits<double>::quiet_NaN() };

  // Hardware & framework invariants
  static constexpr double kContactMaxAge = 0.01;
  static constexpr double kMotorTorqueMax = 46.0;
  static constexpr double kMotorTorqueHighSpeed = 30.0;
  static constexpr double kMotorDerateSpeedStart = 4.5;
  static constexpr double kMotorDerateSpeedEnd = 11.0;
  static constexpr double kWheelTorqueLimit = 3.58;
  static constexpr double kSwingTorqueLimit = 12.0;
  static constexpr double kAxialForceMin = -450.0;
  static constexpr double kAxialForceMax = 600.0;

  bool valid() const;
};

struct ControlParams
{
  double recovery_leg_speed{5.};
  double down5cmStairPitchThreshold{.1}, down5cmStairThetaThreshold{.2};
  JumpParams jump;
};
struct ModelParams
{
  double M{};         // Mass used by existing axial turning compensation, kg.
  double f_gravity{}; // Per-side nominal axial support, N.
};

struct ChassisGeometryParams
{
  double wheel_track;    // 轮距(左右)
};

struct LegStateThresholdParams
{
  double under_lower;
  double under_upper;
  double front_lower;
  double front_upper;
  double behind_lower;
  double behind_upper;
  double upstair_des_theta;
  double upstair_des_length;
  double upstair_exit_theta_threshold;
  double upstair_exit_length_threshold;
  double arrive_time_threshold;
};

struct LegCommand
{
  double force;    // Thrust
  double torque;   // Torque
  double input[2]; // input
};

enum LegOrientation
{
  UNDER,
  FRONT,
  BEHIND
};

enum BalanceMode
{
  NORMAL,
  STAND_UP,
  SIT_DOWN,
  RECOVER,
  UPSTAIRS,
  PROTECT
};

enum Side
{
  LEFT = 0,
  RIGHT,
};

// Named mode views derived from the canonical X10, not a second estimator.
struct LegPosture
{
  double theta{0.}, rate{0.};
};

struct LegState
{
  LegPosture posture;
  VMCPtr vmc{nullptr};
};

struct ChassisState
{
  // Current whole-body observation, shared by Normal and the original mode interface.
  State10 x{State10::Zero()};
  Eigen::Vector2d length{Eigen::Vector2d::Zero()}, dlength{Eigen::Vector2d::Zero()};
  double dt{0.}; // Host-supplied computation step for integration and the velocity estimator.
  ContactEstimate contact; // Shared observation; only Normal's jump consumes action events.
  bool velocity_valid{false};

  // Raw body-frame IMU / wrapped attitude also serve recovery outside the LQR observation range.
  geometry_msgs::Vector3 angular_vel;
  geometry_msgs::Vector3 linear_acc;
  double x_vel = 0.0; // Last computed speed for odometry, which runs before the next observation update.
  double recovery_pitch = 0.0, recovery_roll = 0.0, upright_z = 1.0;
  double roll = 0.0;
  double roll_rate = 0.0; // ZYX Euler derivative, rad/s.
  double pitch = 0.0;
  double yaw = 0.0;
};

} // namespace rm_chassis_controllers
