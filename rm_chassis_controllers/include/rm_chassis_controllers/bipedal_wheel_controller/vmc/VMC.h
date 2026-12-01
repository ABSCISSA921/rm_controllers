//
// Created by wk on 2026/2/25.
//
#pragma once

#include <memory>
#include <Eigen/Core>

namespace rm_chassis_controllers
{
struct LegPos
{
  double L0;     // Leg length
  double theta;  // Leg angle
};

struct LegSpd
{
  double dL0;     // Leg length rate
  double dTheta;  // Leg angle rate
};

class VMC
{
public:
  explicit VMC(double l1, double l2, double l5 = 0) : l1_(l1), l2_(l2), l3_(l2), l4_(l1), l5_(l5){};
  ~VMC() = default;

  /**
   * @brief Calculate the leg position (length and angle) based on joint angles.
   *
   * This function computes the forward kinematics to find the end-effector position
   * in polar coordinates (length L0 and angle theta) and updates the internal position state.
   *
   * @param phi1 The first joint angle (e.g., hip/thigh joint).
   * @param phi4 The second joint angle (e.g., knee/calf joint), possibly relative or absolute depending on mechanism.
   */
  void legPos(double phi1, double phi4);

  /**
   * @brief Calculate the leg velocity (length rate and angle rate) based on joint velocities.
   *
   * This function computes the end-effector velocity in polar coordinates
   * by mapping joint velocities through the Jacobian and updates the internal velocity state.
   *
   * @param dphi1 Velocity of the first joint.
   * @param dphi4 Velocity of the second joint.
   */
  void legSpd(double dphi1, double dphi4);

  // The next sample initializes this leg's speed filter.
  void resetSpeedFilter();

  /**
   * @brief Convert Cartesian forces/torques to joint torques.
   *
   * This function maps forces acting on the leg end-effector (in polar space)
   * to the required joint torques using the transpose of the Jacobian.
   *
   * @param force Force along the leg length (radial force).
   * @param swing_torque Torque corresponding to the leg angle.
   * @param torques Output array in joint order.
   */
  void legConv(double force, double swing_torque, double torques[2]);

  const Eigen::Matrix2d& jacobian() const
  {
    return jacobian_;
  }

  /**
   * @brief Calculate and update the internal Jacobian matrix of the leg mechanism.
   *
   * The Jacobian relates joint velocities to end-effector velocities.
   * This function computes the 2x2 Jacobian matrix for the current joint configuration
   * and stores it internally for subsequent velocity or force conversions.
   *
   * @param phi1 Current position of the first joint.
   * @param phi4 Current position of the second joint.
   */
  void calcJacobian(double phi1, double phi4);

  inline double getL1() const
  {
    return l1_;
  }
  inline double getL2() const
  {
    return l2_;
  }
  inline double getL3() const
  {
    return l3_;
  }
  inline double getL4() const
  {
    return l4_;
  }
  inline double getL5() const
  {
    return l5_;
  }
  inline const LegPos& getPos() const
  {
    return pos_;
  }
  inline const LegSpd& getSpd() const
  {
    return spd_;
  }

private:
  Eigen::Matrix2d jacobian_{ Eigen::Matrix2d::Zero() };
  LegPos pos_;
  LegSpd spd_{};
  bool speed_filter_initialized_{ false };

  double l1_, l2_, l3_, l4_, l5_;
};
using VMCPtr = std::shared_ptr<VMC>;
}  // namespace rm_chassis_controllers
