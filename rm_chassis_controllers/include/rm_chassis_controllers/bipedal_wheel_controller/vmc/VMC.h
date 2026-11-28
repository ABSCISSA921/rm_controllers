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

struct LegForce
{
  double F;   // Force along leg length (radial)
  double Tp;  // Torque/Force corresponding to leg angle (tangential)
};

class VMC
{
public:
  explicit VMC(double l1, double l2, double l5 = 0) : l1_(l1), l2_(l2), l3_(l2), l4_(l1), l5_(l5) {};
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
  void leg_pos(double phi1, double phi4);

  /**
   * @brief Calculate the leg velocity (length rate and angle rate) based on joint velocities.
   *
   * This function computes the end-effector velocity in polar coordinates
   * by mapping joint velocities through the Jacobian and updates the internal velocity state.
   *
   * @param dphi1 Velocity of the first joint.
   * @param dphi4 Velocity of the second joint.
   */
  void leg_spd(double dphi1, double dphi4);

  // The next velocity sample seeds this instance's filter history.
  void resetSpeedFilter();

  /**
   * @brief Convert Cartesian forces/torques to joint torques.
   *
   * This function maps forces acting on the leg end-effector (in polar space)
   * to the required joint torques using the transpose of the Jacobian.
   *
   * @param F  Force along the leg length (radial force).
   * @param Tp Torque/Force corresponding to the leg angle (tangential force/torque).
   * @param T  Output array where T[0] is the torque for joint 1 and T[1] is the torque for joint 2.
   */
  void leg_conv(double F, double Tp, double T[2]);

  Eigen::Matrix2d jacobian() const;
  // Solves J^T [F, Tp] = tau. Failure leaves out unchanged; it is not a zero-force measurement.
  bool solveVirtualForce(double tau1, double tau2, LegForce& out, double min_rcond = 1e-4) const;
  // Same solve for a time-aligned historical Jacobian. Scale the radial row before conditioning.
  static bool solveVirtualForce(const Eigen::Matrix2d& jacobian, double length_scale,
                                const Eigen::Vector2d& torque, LegForce& out, double min_rcond = 1e-4);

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
  void calc_jacobian(double phi1, double phi4);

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
  double J_[2][2]{};
  double phi1_, phi4_;
  LegPos pos_;
  LegSpd spd_{};

  double l1_, l2_, l3_, l4_, l5_;
  bool speed_filter_initialized_{ false };
};
using VMCPtr = std::shared_ptr<VMC>;
}  // namespace rm_chassis_controllers
