//
// Created by guanlin on 25-8-30.
//

#pragma once

#include "bipedal_wheel_controller/vmc/VMC.h"
#include "bipedal_wheel_controller/estimation/contact_estimator.h"
#include <array>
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
  // Switch & cadence (2)
  bool enabled{ false };
  double cooldown{ 2.0 };

  // Takeoff (11)
  double preload_length{ 0.12 }, thrust_force{ 350.0 }, thrust_length{ 0.25 }, drive_force_ramp{ 0.015 };
  double drive_kp{ 28.0 }, drive_kd{ 3.5 }, drive_pitch_target{ 0.08 }, drive_rate_target{ 0.35 };
  double theta_eq_launch_max{ 0.11 }, preload_tilt_wait_max{ 0.80 }, cone_exit_angle{ 0.27 };

  // Airborne (16)
  double release_time{ 0.025 }, min_air_time{ 0.06 };
  double tuck_length{ 0.12 }, air_tuck_time{ 0.13 }, air_extend{ 0.25 }, air_extend_start{ 0.135 },
      air_extend_time{ 0.17 };
  double air_kp{ 850.0 }, air_kd{ 42.0 };
  double air_theta{ 0.10 }, air_theta_vel_gain{ 0.03 }, air_theta_time{ 0.18 };
  double air_theta_kp{ 6.0 }, air_theta_kd{ 0.8 }, air_body_kd{ 1.8 };
  double air_wheel_kp{ 0.12 };

  // Landing (7)
  double landing_hold{ 0.05 }, landing_v_hold{ 0.08 }, landing_v_blend{ 0.25 };
  double landing_kp_init{ 1050.0 }, landing_kd{ 190.0 }, landing_shrink_time{ 0.55 }, landing_pitch_kd{ 4.0 };

  // Hardware & framework invariants
  static constexpr double kContactMaxAge = 0.01;
  static constexpr double kJointTorqueBudget = 38.0;
  static constexpr double kMotorTorqueMax = 40.0;
  static constexpr double kMotorTorqueHighSpeed = 24.0;
  static constexpr double kMotorDerateSpeedStart = 5.0;
  static constexpr double kMotorDerateSpeedEnd = 10.46;
  static constexpr double kWheelTorqueLimit = 3.58;
  static constexpr double kSwingTorqueLimit = 12.0;
  static constexpr double kAxialForceMin = -450.0;
  static constexpr double kAxialForceMax = 500.0;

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
