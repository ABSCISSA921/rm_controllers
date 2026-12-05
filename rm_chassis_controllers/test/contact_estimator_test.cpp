#include <gtest/gtest.h>
#include <Eigen/Geometry>
#include <cmath>
#include "bipedal_wheel_controller/estimation/contact_estimator.h"
#include "bipedal_wheel_controller/vmc/VMC.h"

using namespace rm_chassis_controllers;

namespace
{
ContactEstimator::Params parameters()
{
  ContactEstimator::Params p;
  p.effective_inertia_mass.setOnes();
  p.length_scale = .458;
  p.length_min = .06;
  p.length_max = .38;
  p.filter_tau = .004;
  p.warmup_time = 0.;
  p.max_sample_gap = .01;
  p.alignment_tolerance = 4e-4;
  p.airborne_force = 15.;
  p.contact_force = 30.;
  p.airborne_dwell = p.contact_dwell = .01;
  p.virtual_hip_base[0].y() = .223;
  p.virtual_hip_base[1].y() = -.223;
  return p;
}

ContactEstimator::Input sample(double time, double motor_force = 100., double delay = 0.)
{
  ContactEstimator::Input x;
  x.time = time;
  x.effort_time = x.acceleration_time = time - delay;
  x.specific_force_base.z() = 9.81;
  for (auto& leg : x.legs)
  {
    leg.length = .2;
    leg.jacobian << .1, -.1, .5, .5;
    leg.effort << .1 * motor_force, -.1 * motor_force;
    leg.valid = true;
  }
  return x;
}
}  // namespace

TEST(VmcInverseTest, RealGeometryRoundTripAndIndependentDifference)
{
  for (double phi1 : { 2.3, 2.5, 2.7, 2.9, 3.201231175157, 3.390285845877 })
    for (double offset : { -.08, .0, .13 })
    {
      const double phi4 = M_PI - phi1 + offset;
      VMC vmc(.21, .248);
      vmc.calc_jacobian(phi1, phi4);
      vmc.leg_pos(phi1, phi4);
      const Eigen::Matrix2d jacobian = vmc.jacobian();
      for (int col = 0; col < 2; ++col)
      {
        const double h = 1e-6;
        VMC plus(.21, .248), minus(.21, .248);
        plus.leg_pos(phi1 + (col == 0 ? h : 0.), phi4 + (col == 1 ? h : 0.));
        minus.leg_pos(phi1 - (col == 0 ? h : 0.), phi4 - (col == 1 ? h : 0.));
        EXPECT_NEAR(jacobian(0, col), (plus.getPos().L0 - minus.getPos().L0) / (2. * h), 1e-8);
        EXPECT_NEAR(jacobian(1, col), (plus.getPos().theta - minus.getPos().theta) / (2. * h), 1e-8);
      }
      double torque[2];
      vmc.leg_conv(100., -7., torque);
      LegForce recovered{};
      ASSERT_TRUE(vmc.solveVirtualForce(torque[0], torque[1], recovered));
      EXPECT_NEAR(recovered.F, 100., 1e-10);
      EXPECT_NEAR(recovered.Tp, -7., 1e-10);
    }
}

TEST(VmcInverseTest, RejectsSingularIllConditionedAndNonfiniteWithoutInventingZero)
{
  LegForce out{ 123., 4. };
  Eigen::Matrix2d j = Eigen::Matrix2d::Zero();
  EXPECT_FALSE(VMC::solveVirtualForce(j, .458, Eigen::Vector2d::Ones(), out));
  j.diagonal() << 1e-12, 1.;
  EXPECT_FALSE(VMC::solveVirtualForce(j, .458, Eigen::Vector2d::Ones(), out));
  j(0, 0) = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(VMC::solveVirtualForce(j, .458, Eigen::Vector2d::Ones(), out));
  EXPECT_DOUBLE_EQ(out.F, 123.);
  EXPECT_DOUBLE_EQ(out.Tp, 4.);
}

TEST(ContactEstimatorTest, StaticMotorSpringAndWheelWeightHaveSeparateContributions)
{
  ContactEstimator estimator;
  ASSERT_TRUE(estimator.configure(parameters()));
  ContactEstimate out;
  for (int k = 0; k < 30; ++k)
  {
    auto x = sample(.001 * k, 75.);
    for (auto& leg : x.legs)
      leg.spring_force = 25.;
    out = estimator.update(x);
  }
  for (const auto& leg : out.legs)
  {
    ASSERT_TRUE(leg.valid);
    EXPECT_NEAR(leg.force_raw, 109.81, 1e-10);
    EXPECT_NEAR(leg.force, 109.81, 1e-10);
    EXPECT_EQ(leg.state, ContactState::CONTACT);
  }
}

TEST(ContactEstimatorTest, FreeFallSpecificForceIsZeroRatherThanMinusGravity)
{
  ContactEstimator estimator;
  auto p = parameters();
  p.effective_inertia_mass.setConstant(.8);
  p.link_gravity_mass.setConstant(.9);
  ASSERT_TRUE(estimator.configure(p));
  ContactEstimate out;
  for (int k = 0; k < 30; ++k)
  {
    auto x = sample(.001 * k, -25.);
    x.specific_force_base.setZero();
    for (auto& leg : x.legs)
      leg.spring_force = 25.;
    out = estimator.update(x);
  }
  ASSERT_TRUE(out.legs[0].valid);
  EXPECT_NEAR(out.legs[0].force, 0., 1e-10);
  EXPECT_EQ(out.legs[0].state, ContactState::AIRBORNE);
}

TEST(ContactEstimatorTest, DistalInertiaAndLinkStaticLoadAreSeparate)
{
  ContactEstimator estimator;
  auto p = parameters();
  p.effective_inertia_mass.setConstant(.8);
  p.link_gravity_mass.setConstant(.9);
  p.filter_tau = 1e-9;
  ASSERT_TRUE(estimator.configure(p));
  ContactEstimate out;
  for (int k = 0; k < 3; ++k)
    out = estimator.update(sample(k * .001));
  ASSERT_TRUE(out.legs[0].valid);
  EXPECT_NEAR(out.legs[0].force_raw, 100. + (.8 + .9) * 9.81, 1e-10);
  estimator.reset();
  for (int k = 0; k < 3; ++k)
  {
    const double t = k * .001;
    auto x = sample(t);
    x.specific_force_base.z() += 1.5;  // Hip accelerates upward.
    for (auto& leg : x.legs)
    {
      leg.length += t * t;
      leg.length_rate = 2. * t;  // Wheel accelerates downward relative to hip.
    }
    out = estimator.update(x);
  }
  ASSERT_TRUE(out.legs[0].valid);
  EXPECT_NEAR(out.legs[0].hip_specific_force_z, 9.81 + 1.5, 1e-10);
  EXPECT_NEAR(out.legs[0].wheel_specific_force_z, 9.81 + 1.5 - 2., 1e-10);
  EXPECT_NEAR(out.legs[0].force_raw, 100. + .8 * (9.81 + 1.5 - 2.) + .9 * (9.81 + 1.5), 1e-10);
}

TEST(ContactEstimatorTest, InvalidMassParametersAreRejected)
{
  ContactEstimator estimator;
  auto p = parameters();
  p.effective_inertia_mass[0] = 0.;
  EXPECT_FALSE(estimator.configure(p));
  p = parameters();
  p.link_gravity_mass[1] = -.1;
  EXPECT_FALSE(estimator.configure(p));
  p.link_gravity_mass[1] = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(estimator.configure(p));
}

TEST(ContactEstimatorTest, LinkContributionUsesTheAlignedHipLeverArm)
{
  ContactEstimator estimator;
  auto p = parameters();
  p.effective_inertia_mass.setConstant(.8);
  p.link_gravity_mass.setConstant(.9);
  p.imu_position_base << .15962, 0., -.099125;
  ASSERT_TRUE(estimator.configure(p));
  ContactEstimate out;
  for (int k = -1; k <= 1; ++k)
  {
    auto x = sample(1. + .001 * k, 0.);
    x.angular_velocity_base.y() = 10. * .001 * k;
    x.specific_force_base.z() = 9.81 - 10. * .15962;
    out = estimator.update(x);
  }
  ASSERT_TRUE(out.legs[0].valid);
  EXPECT_NEAR(out.legs[0].hip_specific_force_z, 9.81, 1e-10);
  EXPECT_NEAR(out.legs[0].wheel_specific_force_z, 9.81, 1e-10);
  EXPECT_NEAR(out.legs[0].force_raw, (.8 + .9) * 9.81, 1e-10);
}

TEST(ContactEstimatorTest, OneStepFeedbackToleratesBothSignsOf23MicrosecondJitter)
{
  ContactEstimator estimator;
  ASSERT_TRUE(estimator.configure(parameters()));
  double t = 1., previous_t = 0.;
  for (int k = 0; k < 40; ++k)
  {
    previous_t = t;
    t += .001 + (k % 2 ? 23e-6 : -23e-6);
    auto x = sample(t, 0., .001);
    x.rotation_world_base = Eigen::AngleAxisd(.01 * k, Eigen::Vector3d::UnitY()).toRotationMatrix();
    x.specific_force_base = Eigen::AngleAxisd(-.01 * (k - 1), Eigen::Vector3d::UnitY()) *
                            Eigen::Vector3d(0., 0., 9.81);
    for (auto& leg : x.legs)
    {
      leg.jacobian.row(0) << .1 + .001 * k, -(.1 + .001 * k);
      leg.effort << (.1 + .001 * (k - 1)) * 100., -(.1 + .001 * (k - 1)) * 100.;
    }
    const auto out = estimator.update(x);
    if (k >= 2)
    {
      ASSERT_TRUE(out.legs[0].valid);
      EXPECT_NEAR(out.sample_time, previous_t, 1e-12);
      EXPECT_NEAR(out.legs[0].force_raw, 100. * std::cos(.01 * (k - 1)) + 9.81, 1e-10);
    }
  }
}

TEST(ContactEstimatorTest, JitterOutsideToleranceAndWrongFrameStayUnknown)
{
  {
    ContactEstimator estimator;
    ASSERT_TRUE(estimator.configure(parameters()));
    ContactEstimate out;
    for (int k = 0; k < 30; ++k)
    {
      auto x = sample(k * .001, 100., .001);
      x.effort_time += (k % 2 ? 350e-6 : -350e-6);
      out = estimator.update(x);
    }
    EXPECT_TRUE(out.legs[0].valid);
  }
  for (double mismatch : { -450e-6, 450e-6, .0006 })
    for (bool corrupt_effort : { false, true })
    {
      ContactEstimator estimator;
      ASSERT_TRUE(estimator.configure(parameters()));
      ContactEstimate out;
      for (int k = 0; k < 30; ++k)
      {
        auto x = sample(k * .001, 100., .001);
        if (corrupt_effort)
          x.effort_time += mismatch;
        else
          x.acceleration_time += mismatch;
        out = estimator.update(x);
      }
      EXPECT_FALSE(out.legs[0].valid);
      EXPECT_EQ(out.legs[0].state, ContactState::UNKNOWN);
      EXPECT_TRUE(std::isnan(out.legs[0].force));
    }
}

TEST(ContactEstimatorTest, DelayedFeedbackUsesHistoricalJacobianAndPose)
{
  ContactEstimator estimator;
  auto p = parameters();
  p.filter_tau = 1e-9;
  ASSERT_TRUE(estimator.configure(p));
  for (int k = 0; k < 6; ++k)
  {
    auto x = sample(.001 * k, 0., .001);
    x.rotation_world_base = Eigen::AngleAxisd(.1 * k, Eigen::Vector3d::UnitY()).toRotationMatrix();
    x.specific_force_base = Eigen::AngleAxisd(-.1 * (k - 1), Eigen::Vector3d::UnitY()) *
                            Eigen::Vector3d(0., 0., 9.81);
    const double current_scale = .1 + .01 * k, previous_scale = .1 + .01 * (k - 1);
    for (auto& leg : x.legs)
    {
      leg.jacobian.row(0) << current_scale, -current_scale;
      leg.effort << previous_scale * 100., -previous_scale * 100.;
    }
    auto out = estimator.update(x);
    if (k < 2)
    {
      EXPECT_FALSE(out.legs[0].valid);
    }
    else
    {
      ASSERT_TRUE(out.legs[0].valid);
      EXPECT_NEAR(out.sample_time, .001 * (k - 1), 1e-12);
      EXPECT_NEAR(out.available_time, .001 * k, 1e-12);
      EXPECT_NEAR(out.legs[0].force_raw, 100. * std::cos(.1 * (k - 1)) + 9.81, 1e-10);
    }
  }
}

TEST(ContactEstimatorTest, UnequalIntervalsDifferentiateAtTheMiddleSample)
{
  ContactEstimator estimator;
  ASSERT_TRUE(estimator.configure(parameters()));
  ContactEstimate out;
  for (double t : { 1.099, 1.100, 1.102 })
  {
    auto x = sample(t, 0.);
    for (auto& leg : x.legs)
    {
      leg.length = .2 + std::pow(t - 1., 3) / 3.;
      leg.length_rate = std::pow(t - 1., 2);
    }
    out = estimator.update(x);
  }
  ASSERT_TRUE(out.legs[0].valid);
  EXPECT_NEAR(out.sample_time, 1.1, 1e-12);
  EXPECT_NEAR(out.legs[0].force_raw, 9.81 - .2, 1e-10);
}

TEST(ContactEstimatorTest, RollAngularAccelerationUsesTheWheelPlaneLeverArm)
{
  ContactEstimator estimator;
  auto p = parameters();
  p.imu_position_base << .15962, 0., -.099125;
  ASSERT_TRUE(estimator.configure(p));
  ContactEstimate out;
  for (int k = -1; k <= 1; ++k)
  {
    auto x = sample(1. + .001 * k, 0.);
    x.angular_velocity_base.x() = 10. * .001 * k;
    out = estimator.update(x);
  }
  ASSERT_TRUE(out.legs[0].valid);
  ASSERT_TRUE(out.legs[1].valid);
  EXPECT_NEAR(out.legs[0].force_raw, 9.81 + 10. * .223, 1e-10);
  EXPECT_NEAR(out.legs[1].force_raw, 9.81 - 10. * .223, 1e-10);
}

TEST(ContactEstimatorTest, MovingLegCrossAndCentripetalTermsAreRetained)
{
  ContactEstimator estimator;
  ASSERT_TRUE(estimator.configure(parameters()));
  ContactEstimate out;
  for (int k = 0; k < 3; ++k)
  {
    auto x = sample(.001 * k, 0.);
    for (auto& leg : x.legs)
    {
      leg.angle = .4;
      leg.length_rate = .3;
      leg.angle_rate = 2.;
    }
    out = estimator.update(x);
  }
  const double expected = 9.81 + .2 * 4. * std::cos(.4) + 2. * .3 * 2. * std::sin(.4);
  ASSERT_TRUE(out.legs[0].valid);
  EXPECT_NEAR(out.legs[0].force_raw, expected, 1e-10);
}

TEST(ContactEstimatorTest, MatchedFilteringPreservesDynamicForceCancellation)
{
  ContactEstimator estimator;
  auto p = parameters();
  p.filter_tau = .01;
  ASSERT_TRUE(estimator.configure(p));
  for (int k = 0; k < 400; ++k)
  {
    const double t = .001 * k;
    auto x = sample(t, .128 * std::cos(8. * t));
    x.specific_force_base.setZero();
    for (auto& leg : x.legs)
    {
      leg.length = .2 - .002 * std::cos(8. * t);
      leg.length_rate = .016 * std::sin(8. * t);
    }
    const auto out = estimator.update(x);
    if (k > 2)
    {
      ASSERT_TRUE(out.legs[0].valid);
      EXPECT_NEAR(out.legs[0].force_raw, 0., 2e-6);
      EXPECT_NEAR(out.legs[0].force, 0., 2e-6);
    }
  }
}

TEST(ContactEstimatorTest, InterruptedLowForceDoesNotAccumulateAnAirborneTransition)
{
  ContactEstimator estimator;
  auto p = parameters();
  p.filter_tau = 1e-9;
  ASSERT_TRUE(estimator.configure(p));
  for (int k = 0; k < 120; ++k)
  {
    const double force = k < 20 || (k - 20) % 8 >= 6 ? 50. : 0.;
    const auto out = estimator.update(sample(k * .001, force));
    if (k >= 15)
    {
      EXPECT_EQ(out.legs[0].state, ContactState::CONTACT);
    }
  }
}

TEST(ContactEstimatorTest, InvalidSideIsUnknownAndDoesNotResetTheOtherSide)
{
  ContactEstimator estimator;
  ASSERT_TRUE(estimator.configure(parameters()));
  ContactEstimate out;
  for (int k = 0; k < 30; ++k)
  {
    auto x = sample(k * .001);
    x.legs[1].length = .4;
    out = estimator.update(x);
  }
  EXPECT_EQ(out.legs[0].state, ContactState::CONTACT);
  EXPECT_TRUE(out.legs[0].valid);
  EXPECT_FALSE(out.legs[1].valid);
  EXPECT_EQ(out.legs[1].state, ContactState::UNKNOWN);
  EXPECT_TRUE(std::isnan(out.legs[1].force));
}

TEST(ContactEstimatorTest, MismatchedTimesAndClockResetCannotInventContact)
{
  ContactEstimator estimator;
  ASSERT_TRUE(estimator.configure(parameters()));
  ContactEstimate out;
  for (int k = 0; k < 30; ++k)
    out = estimator.update(sample(k * .001, 100., .0005));
  EXPECT_FALSE(out.legs[0].valid);
  EXPECT_EQ(out.legs[0].state, ContactState::UNKNOWN);
  out = estimator.update(sample(0.));
  EXPECT_TRUE(std::isnan(out.sample_time));
  EXPECT_FALSE(out.legs[0].valid);
}

TEST(ContactEstimatorTest, WarmupDoesNotPublishAConfidentState)
{
  ContactEstimator estimator;
  auto p = parameters();
  p.warmup_time = .012;
  ASSERT_TRUE(estimator.configure(p));
  for (int k = 0; k < 14; ++k)
  {
    const auto out = estimator.update(sample(k * .001));
    EXPECT_FALSE(out.legs[0].valid);
    EXPECT_EQ(out.legs[0].state, ContactState::UNKNOWN);
  }
  const auto out = estimator.update(sample(.014));
  EXPECT_TRUE(out.legs[0].valid);
  EXPECT_EQ(out.legs[0].state, ContactState::UNKNOWN);
}

TEST(ContactEstimatorTest, ConfirmationRequiresAWholeObservedDwellAfterTheFirstCandidate)
{
  ContactEstimator estimator;
  ASSERT_TRUE(estimator.configure(parameters()));
  for (int k = 0; k < 13; ++k)
  {
    const auto out = estimator.update(sample(k * .001));
    EXPECT_EQ(out.legs[0].state, k < 12 ? ContactState::UNKNOWN : ContactState::CONTACT);
  }
}

TEST(ContactEstimatorTest, MiddleSampleOutsideTheValidatedDomainIsUnknown)
{
  ContactEstimator estimator;
  ASSERT_TRUE(estimator.configure(parameters()));
  estimator.update(sample(0.));
  auto mid = sample(.001);
  mid.legs[0].length = .40;
  estimator.update(mid);
  const auto out = estimator.update(sample(.002));
  EXPECT_FALSE(out.legs[0].valid);
  EXPECT_TRUE(out.legs[1].valid);
}

TEST(ContactEstimatorTest, TuckBandIsInsideDomainAndOldOverRetractionStaysUnknown)
{
  for (double length : { .043, .059999, .06, .09, .12, .14 })
  {
    ContactEstimator estimator;
    ASSERT_TRUE(estimator.configure(parameters()));
    ContactEstimate out;
    for (int k = 0; k < 30; ++k)
    {
      auto x = sample(k * .001);
      x.legs[0].length = length;
      out = estimator.update(x);
    }
    EXPECT_EQ(out.legs[0].valid, length >= .06);
    EXPECT_TRUE(out.legs[1].valid);
    if (length < .06)
    {
      EXPECT_EQ(out.legs[0].state, ContactState::UNKNOWN);
      EXPECT_TRUE(std::isnan(out.legs[0].force));
    }
  }
}

TEST(ContactEstimatorTest, LongStandingContactDoesNotWindUpAgainstShortAirborneGlitch)
{
  ContactEstimator estimator;
  auto p = parameters();
  p.filter_tau = 1e-9;
  ASSERT_TRUE(estimator.configure(p));
  ContactEstimate out;
  int k = 0;
  // Stand continuously for 2 seconds so unbounded contact_time would wind up to 2.0 s.
  for (; k < 2000; ++k)
    out = estimator.update(sample(k * .001, 100.));
  ASSERT_EQ(out.legs[0].state, ContactState::CONTACT);

  // Confirm airborne after full 10 ms dwell (first candidate at k=2000 -> confirmed at k=2010).
  for (int i = 0; i < 15; ++i, ++k)
  {
    auto x = sample(k * .001, 0.);
    x.specific_force_base.setZero();
    out = estimator.update(x);
  }
  ASSERT_EQ(out.legs[0].state, ContactState::AIRBORNE);

  // A 5 ms mid-air spike (>= contact_force) must NOT flip to CONTACT.
  for (int i = 0; i < 5; ++i, ++k)
    out = estimator.update(sample(k * .001, 50.));
  EXPECT_EQ(out.legs[0].state, ContactState::AIRBORNE);

  // Returning to free fall stays AIRBORNE, then a full 10 ms sustained contact confirms CONTACT.
  for (int i = 0; i < 5; ++i, ++k)
  {
    auto x = sample(k * .001, 0.);
    x.specific_force_base.setZero();
    out = estimator.update(x);
  }
  EXPECT_EQ(out.legs[0].state, ContactState::AIRBORNE);
  // 1-step middle-sample latency + first candidate + 10 ms dwell = 12 samples.
  for (int i = 0; i < 11; ++i, ++k)
    out = estimator.update(sample(k * .001, 100.));
  EXPECT_EQ(out.legs[0].state, ContactState::AIRBORNE);
  out = estimator.update(sample(k * .001, 100.));
  EXPECT_EQ(out.legs[0].state, ContactState::CONTACT);
}

TEST(ContactEstimatorTest, LongFlightAirTimeDoesNotDelayTouchdownDetection)
{
  ContactEstimator estimator;
  auto p = parameters();
  p.filter_tau = 1e-9;
  ASSERT_TRUE(estimator.configure(p));
  ContactEstimate out;
  int k = 0;
  // Fly continuously for 400 ms so unbounded air_time would wind up and delay touchdown by ~130 ms.
  for (; k < 400; ++k)
  {
    auto x = sample(k * .001, 0.);
    x.specific_force_base.setZero();
    out = estimator.update(x);
  }
  ASSERT_EQ(out.legs[0].state, ContactState::AIRBORNE);

  // Sustained contact must confirm in exact contact_dwell (1-step middle sample + first candidate + 10 ms = 12).
  for (int i = 0; i < 11; ++i, ++k)
    out = estimator.update(sample(k * .001, 100.));
  EXPECT_EQ(out.legs[0].state, ContactState::AIRBORNE);
  out = estimator.update(sample(k * .001, 100.));
  EXPECT_EQ(out.legs[0].state, ContactState::CONTACT);
}

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
