#include <gtest/gtest.h>
#include "bipedal_wheel_controller/controller_mode/jump.h"
#include "bipedal_wheel_controller/estimation/velocity_kf.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

using namespace rm_chassis_controllers;

namespace
{
JumpParams makeTestJumpParams()
{
  JumpParams params;
  params.cooldown = 2.0;
  params.preload_length = 0.12;
  params.thrust_force = 350.0;
  params.thrust_length = 0.25;
  params.drive_force_ramp = 0.015;
  params.drive_kp = 28.0;
  params.drive_kd = 3.5;
  params.drive_momentum_gain = 12.;
  params.drive_pitch_target = 0.08;
  params.drive_rate_target = 0.35;
  params.theta_eq_launch_max = 0.11;
  params.preload_max_time = 0.040;
  params.preload_speed = 0.22;
  params.preload_tracking_kp = 0.;
  params.preload_angle_deadband = 0.015;
  params.launch_theta_bias = 0.05;
  params.launch_coast_offset = 0.035;
  params.launch_sweep_gain = 0.22;
  params.launch_velocity_gain = 0.23;
  params.launch_pitch_gain = 4.0;
  params.cone_exit_angle = 0.27;
  params.release_time = 0.025;
  params.min_air_time = 0.06;
  params.tuck_length = 0.12;
  params.air_tuck_time = 0.13;
  params.air_extend = 0.25;
  params.air_extend_start = 0.135;
  params.air_extend_time = 0.17;
  params.air_kp = 850.0;
  params.air_kd = 42.0;
  params.air_theta = 0.10;
  params.air_theta_vel_gain = 0.03;
  params.air_theta_time = 0.18;
  params.air_theta_kp = 6.0;
  params.air_theta_kd = 0.8;
  params.air_body_kd = 1.8;
  params.air_wheel_kp = 0.12;
  params.landing_hold = 0.05;
  params.landing_v_hold = 0.08;
  params.landing_v_blend = 0.25;
  params.landing_kp_init = 1050.0;
  params.landing_kd = 190.0;
  params.landing_shrink_time = 0.55;
  params.landing_pitch_kp = 28.0;
  params.landing_pitch_kd = 4.0;
  return params;
}

class JumpTest : public ::testing::Test
{
protected:
  struct TestCommand
  {
    double time{ 0.0 };
    bool request{ false }, ready{ false }, blocked{ false }, ground_allowed{ false };
    double velocity{ 0.0 }, ordinary_length{ 0.15 };
    double normal_gravity{ 125.0 }, normal_leg_kp{ 700.0 }, normal_leg_ki{ 80.0 }, normal_leg_kd{ 55.0 };
    double normal_leg_imax{ 10.0 }, normal_leg_imin{ -10.0 }, normal_leg_integral{ 0.0 }, roll_force{ 0.0 };
    Eigen::Vector2d preload_pid_force{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d turning_force{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d mech_angle{ Eigen::Vector2d::Zero() };
    Eigen::Vector2d filtered_world_rate{ Eigen::Vector2d::Zero() };
    Eigen::Vector4d leg_dq{ Eigen::Vector4d::Zero() };
    Eigen::Vector2d wheel_dq{ Eigen::Vector2d::Zero() };
    State10 equilibrium{ State10::Zero() };

    JumpStateMachine::StepInput step() const
    {
      JumpStateMachine::StepInput in;
      in.time = time;
      in.request = request;
      in.ready = ready;
      in.blocked = blocked;
      in.ground_allowed = ground_allowed;
      in.velocity = velocity;
      in.ordinary_length = ordinary_length;
      in.eq_theta << equilibrium[THETA_L], equilibrium[THETA_R];
      in.filtered_world_rate = filtered_world_rate;
      in.normal_gravity = normal_gravity;
      in.normal_leg_imin = normal_leg_imin;
      in.normal_leg_imax = normal_leg_imax;
      in.normal_leg_integral = normal_leg_integral;
      return in;
    }

    JumpStateMachine::ControlInput ctrl(const Input4& u, const std::array<Eigen::Matrix2d, 2>& jac,
                                        const Eigen::Vector2d& sp) const
    {
      JumpStateMachine::ControlInput in;
      in.normal_gravity = normal_gravity;
      in.normal_leg_kp = normal_leg_kp;
      in.normal_leg_ki = normal_leg_ki;
      in.normal_leg_kd = normal_leg_kd;
      in.normal_leg_imin = normal_leg_imin;
      in.normal_leg_imax = normal_leg_imax;
      in.roll_force = roll_force;
      in.preload_pid_force = preload_pid_force;
      in.turning_force = turning_force;
      in.mech_angle = mech_angle;
      in.filtered_world_rate = filtered_world_rate;
      in.leg_dq = leg_dq;
      in.wheel_dq = wheel_dq;
      in.lqr_u = u;
      in.jacobians = jac;
      in.spring_forces = sp;
      return in;
    }
  };

  JumpParams p;
  JumpStateMachine fsm;
  PhysicalModel model;
  ChassisState s;
  TestCommand cmd;
  JumpStateMachine::Decision out;
  std::array<Eigen::Matrix2d, 2> J;
  Eigen::Vector2d springs{ Eigen::Vector2d::Constant(30.0) };
  Input4 lqr_u{ Input4::Zero() };

  void SetUp() override
  {
    p = makeTestJumpParams();
    model.Rw = 0.06;
    model.g = 9.8;
    model.mb = 19.;
    model.Ib = .38;
    model.mw = 0.8;
    model.Iw = 0.0036;
    model.legs[0].mass = model.legs[1].mass = 0.84;
    fsm.configure(p);
    s = ChassisState{};
    cmd = TestCommand{};
    cmd.ready = cmd.ground_allowed = true;
    cmd.ordinary_length = 0.15;
    cmd.normal_gravity = 125.0;
    cmd.normal_leg_kp = 700.0;
    cmd.normal_leg_ki = 80.0;
    cmd.normal_leg_kd = 55.0;
    cmd.normal_leg_imax = 10.0;
    cmd.normal_leg_imin = -10.0;
    cmd.normal_leg_integral = 0.0;
    s.velocity_valid = true;
    s.length.setConstant(0.12);
    s.dt = 0.001;
    s.linear_acc.z = 9.81;
    J[0] << -0.15, -0.15, 0.25, -0.25;
    J[1] = J[0];
    contact(ContactState::CONTACT);
  }

  void contact(ContactState state, bool air_cand = false, bool contact_cand = false)
  {
    for (auto& leg : s.contact.legs)
    {
      leg.valid = true;
      leg.state = state;
      leg.airborne_candidate = air_cand || (state == ContactState::AIRBORNE);
      leg.contact_candidate = contact_cand || (state == ContactState::CONTACT);
    }
  }

  JumpStateMachine::Output compute()
  {
    return fsm.computeCommand(s, cmd.ctrl(lqr_u, J, springs), model);
  }

  JumpStateMachine::Output computeWith(const std::array<Eigen::Matrix2d, 2>& jac)
  {
    return fsm.computeCommand(s, cmd.ctrl(lqr_u, jac, springs), model);
  }

  void tick(int count = 1, bool with_compute = true)
  {
    for (int k = 0; k < count; ++k)
    {
      cmd.time += s.dt;
      s.contact.sample_time = cmd.time - s.dt;
      out = fsm.stepPhase(s, cmd.step(), model);
      if (with_compute && out.active())
        compute();
    }
  }

  void enterDrive()
  {
    cmd.request = true;
    tick(41);
    ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  }

  void enterAirborne()
  {
    enterDrive();
    s.length.setConstant(0.255);
    tick();
    ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
    contact(ContactState::AIRBORNE);
    tick(25);
    ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
    ASSERT_TRUE(out.was_air);
  }
};

TEST_F(JumpTest, StartupAndReentryConsumeExistingHighLevel)
{
  fsm.reset(true);
  cmd.request = true;
  tick(10);
  EXPECT_FALSE(out.active());
  cmd.request = false;
  tick();
  cmd.request = true;
  tick();
  ASSERT_TRUE(out.active());
  EXPECT_EQ(out.phase, JumpPhase::PRELOAD);
  fsm.reset(true);
  tick();
  EXPECT_FALSE(out.active());
}

TEST_F(JumpTest, RejectionConsumesEdgeUntilNextRisingEdge)
{
  cmd.ready = false;
  cmd.request = true;
  tick();
  EXPECT_FALSE(out.active());
  cmd.ready = true;
  tick(20);
  EXPECT_FALSE(out.active());
  cmd.request = false;
  tick();
  cmd.request = true;
  tick();
  EXPECT_TRUE(out.active());
  EXPECT_EQ(out.phase, JumpPhase::PRELOAD);
}

TEST_F(JumpTest, PreloadAndAirborneRetractionUseIndependentTargets)
{
  p.preload_length = 0.16;
  p.tuck_length = 0.12;
  fsm.configure(p);
  cmd.request = true;
  s.length.setConstant(p.tuck_length);
  tick(40);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  EXPECT_NEAR(out.length_ref[0], p.preload_length, 1e-12);
  EXPECT_NEAR(out.length_ref[1], p.preload_length, 1e-12);

  s.length.setConstant(p.preload_length);
  tick();
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  s.length.setConstant(p.thrust_length + 0.005);
  tick();
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  contact(ContactState::AIRBORNE);
  tick(25);
  ASSERT_TRUE(out.was_air);
  tick(120);
  EXPECT_NEAR(out.length_ref[0], p.tuck_length, 1e-12);
  EXPECT_NEAR(out.length_ref[1], p.tuck_length, 1e-12);
}

TEST_F(JumpTest, DelayedTakeoffKeepsWaitingBeforeConfirmedFlightAndLanding)
{
  enterDrive();
  s.length.setConstant(0.255);
  tick();
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  ASSERT_FALSE(out.was_air);

  // Continued ground contact while unloading must not be mistaken for a landing.
  tick(100);
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  EXPECT_TRUE(out.active());
  EXPECT_FALSE(out.was_air);
  EXPECT_FALSE(out.entered_landing);

  contact(ContactState::AIRBORNE);
  tick();
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  ASSERT_TRUE(out.was_air);

  // Touchdown inside kMinAirTime (60 ms) is ignored; once air_time >= 60 ms it enters LANDING.
  contact(ContactState::CONTACT);
  tick(59);
  EXPECT_EQ(out.phase, JumpPhase::AIRBORNE);
  tick();
  EXPECT_EQ(out.phase, JumpPhase::LANDING);
  EXPECT_TRUE(out.entered_landing);
  EXPECT_TRUE(out.was_air);
}

TEST_F(JumpTest, PreloadUpdatesClearanceWithoutMovingTheDriveDeadline)
{
  cmd.request = true;
  tick(39, false);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  EXPECT_NEAR(out.length_ref[0], p.preload_length, 1e-12);

  // Pitch changes the axial target even on the last PRELOAD sample.
  s.x[BODY_PITCH] = 0.12;
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  EXPECT_GT(out.length_ref[0] - p.preload_length, 0.013);

  // Tracking error cannot prolong the latched plan.
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  EXPECT_NEAR(out.length_ref[0], p.thrust_length, 1e-12);
  EXPECT_NEAR(out.length_ref[1], p.thrust_length, 1e-12);
}

TEST_F(JumpTest, AirborneTuckContinuesAcrossEarlyAndDelayedConfirmation)
{
  for (int confirmation_tick : { 1, 25, 50, 100, 160 })
  {
    SCOPED_TRACE(confirmation_tick);
    fsm.reset(false);
    s.length.setConstant(p.preload_length);
    contact(ContactState::CONTACT);
    cmd.request = true;
    tick(41, false);
    ASSERT_EQ(out.phase, JumpPhase::DRIVE);
    const Eigen::Vector2d drive_reference = out.length_ref;

    s.length << 0.255, 0.27;  // The measured lengths differ from the previous reference.
    tick(1, false);
    ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
    EXPECT_TRUE(out.length_ref.isApprox(drive_reference, 1e-12));
    EXPECT_TRUE(fsm.dlengthRef().isZero(1e-12));

    for (int k = 1; k <= std::max(130, confirmation_tick); ++k)
    {
      if (k == confirmation_tick)
        contact(ContactState::AIRBORNE);
      const Eigen::Vector2d previous = out.length_ref;
      tick(1, false);
      ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
      EXPECT_TRUE((out.length_ref.array() <= previous.array() + 1e-12).all());
      EXPECT_TRUE((out.length_ref.array() >= p.tuck_length - 1e-12).all());
      EXPECT_TRUE((fsm.dlengthRef().array() <= 1e-12).all());
    }
    EXPECT_TRUE(out.was_air);
    EXPECT_NEAR(out.length_ref[0], p.tuck_length, 1e-12);
    EXPECT_NEAR(out.length_ref[1], p.tuck_length, 1e-12);
    EXPECT_TRUE(fsm.dlengthRef().isZero(1e-12));
  }
}

TEST_F(JumpTest, EarlyAirExtensionStartsFromPreviousReferenceBeforeTuckCompletes)
{
  p.air_extend_start = 0.01;
  p.air_extend_time = 0.017;
  fsm.configure(p);
  enterAirborne();

  bool extension_started = false;
  for (int k = 0; k < 12; ++k)
  {
    const Eigen::Vector2d previous = out.length_ref;
    tick(1, false);
    if (fsm.dlengthRef().isZero(1e-12))
    {
      extension_started = true;
      EXPECT_GT(previous.minCoeff(), p.tuck_length + 0.02);
      EXPECT_TRUE(out.length_ref.isApprox(previous, 1e-12));
      break;
    }
  }
  ASSERT_TRUE(extension_started);
  for (int k = 0; k < 18; ++k)
  {
    const Eigen::Vector2d previous = out.length_ref;
    tick(1, false);
    EXPECT_TRUE((out.length_ref.array() >= previous.array() - 1e-12).all());
    EXPECT_TRUE((out.length_ref.array() <= p.air_extend + 1e-12).all());
  }
  EXPECT_NEAR(out.length_ref[0], p.air_extend, 1e-12);
  EXPECT_NEAR(out.length_ref[1], p.air_extend, 1e-12);
  EXPECT_TRUE(fsm.dlengthRef().isZero(1e-12));
}

TEST_F(JumpTest, LandingHoldsPreviousReferenceAndReturnsToCurrentNormalTarget)
{
  enterAirborne();
  tick(60, false);
  const Eigen::Vector2d previous = out.length_ref;
  s.length << 0.30, 0.32;
  contact(ContactState::CONTACT);
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::LANDING);
  EXPECT_TRUE(out.length_ref.isApprox(previous, 1e-12));
  tick(49, false);
  EXPECT_TRUE(out.length_ref.isApprox(previous, 1e-12));
  EXPECT_TRUE(fsm.dlengthRef().isZero(1e-12));

  cmd.ordinary_length = 0.17;
  tick(551, false);
  ASSERT_EQ(out.phase, JumpPhase::IDLE);
  EXPECT_NEAR(out.length_ref[0], cmd.ordinary_length, 1e-12);
  EXPECT_NEAR(out.length_ref[1], cmd.ordinary_length, 1e-12);
}

TEST_F(JumpTest, CancellationStartsFromPreviousReferenceInPreloadAndDrive)
{
  p.preload_max_time = 0.05;
  fsm.configure(p);
  s.length.setConstant(0.18);
  cmd.request = true;
  tick(50, false);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  const Eigen::Vector2d preload_reference = out.length_ref;
  s.contact.legs[RIGHT].state = ContactState::AIRBORNE;
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::LANDING);
  EXPECT_FALSE(out.was_air);
  EXPECT_TRUE(out.length_ref.isApprox(preload_reference, 1e-12));

  fsm.reset(false);
  contact(ContactState::CONTACT);
  p.preload_max_time = 0.04;
  fsm.configure(p);
  s.length.setConstant(p.preload_length);
  tick(41, false);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  const Eigen::Vector2d drive_reference = out.length_ref;
  s.length.setConstant(0.20);
  s.x[THETA_L] = p.cone_exit_angle + 0.01;
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::LANDING);
  EXPECT_FALSE(out.was_air);
  EXPECT_TRUE(out.length_ref.isApprox(drive_reference, 1e-12));
}

TEST_F(JumpTest, AirForceUsesCurrentDecisionLengthAndRate)
{
  enterAirborne();
  tick(20, false);
  s.length.setConstant(0.20);
  s.dlength << 0.01, -0.02;
  const auto command = compute();
  const Eigen::Vector2d force = p.air_kp * (out.length_ref - s.length) + p.air_kd * (fsm.dlengthRef() - s.dlength);
  EXPECT_TRUE((command.motor_force + springs).isApprox(force, 1e-10));
}

TEST_F(JumpTest, TuckBrakesTheFastLegOnlyAndReleasesTheConstraintDuringExtension)
{
  p.tuck_length = .112;
  p.air_tuck_time = .175;
  p.air_extend_start = .20;
  p.air_kp = 2000.;
  p.air_kd = 48.;
  fsm.configure(p);
  enterAirborne();
  tick(100);
  s.length << .118, .180;
  s.dlength << -1., -.30;
  const auto tracking = [&](int side) {
    return p.air_kp * (out.length_ref[side] - s.length[side]) + p.air_kd * (fsm.dlengthRef()[side] - s.dlength[side]);
  };
  const double omega = 2. * p.air_kp / p.air_kd;
  const double mass = model.mw + .25 * model.legs[LEFT].mass;
  const double braking = -mass * omega * (.006 * omega - 2.);
  const auto tuck = compute();
  ASSERT_GT(braking, tracking(LEFT));
  EXPECT_NEAR(tuck.motor_force[LEFT] + springs[LEFT], braking, 1e-9);
  EXPECT_NEAR(tuck.motor_force[RIGHT] + springs[RIGHT], tracking(RIGHT), 1e-9);

  tick(105);
  ASSERT_GT(fsm.dlengthRef()[LEFT], 0.);
  ASSERT_GT(braking, tracking(LEFT));
  const auto extension = compute();
  EXPECT_NEAR(extension.motor_force[LEFT] + springs[LEFT], tracking(LEFT), 1e-9);
  EXPECT_NEAR(extension.motor_force[RIGHT] + springs[RIGHT], tracking(RIGHT), 1e-9);
}

TEST_F(JumpTest, TouchdownPitchStiffnessDoesNotFollowDriveTuning)
{
  p.drive_kp = 50.;
  p.landing_pitch_kp = 32.;
  fsm.configure(p);
  enterAirborne();
  tick(75);
  s.x[BODY_PITCH] = .005;
  contact(ContactState::CONTACT);
  tick(1, false);
  ASSERT_TRUE(out.entered_landing);
  EXPECT_NEAR(compute().tp.mean(), .005 * p.landing_pitch_kp, 1e-12);
}

TEST_F(JumpTest, PureConfirmedTouchdownRejects100msUnconfirmedCandidatePulses)
{
  enterAirborne();
  // Sustained unconfirmed candidate_contact for 100 ms must NEVER trigger LANDING.
  for (int i = 0; i < 100; ++i)
  {
    contact(ContactState::AIRBORNE, false, true);
    tick();
    EXPECT_EQ(out.phase, JumpPhase::AIRBORNE);
  }
  // Confirmed ContactState::CONTACT immediately enters LANDING.
  contact(ContactState::CONTACT);
  tick();
  EXPECT_EQ(out.phase, JumpPhase::LANDING);
  EXPECT_TRUE(out.entered_landing);
}

TEST_F(JumpTest, TapRequestCompletesFullFlightAnd250msFilteredIdleDwell)
{
  cmd.request = true;
  tick();
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  cmd.request = false;  // Released immediately.
  tick(40);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);

  s.length.setConstant(0.255);
  tick();
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  contact(ContactState::AIRBORNE);
  tick(25);
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  tick(60);

  s.length.setConstant(0.14);
  contact(ContactState::CONTACT);
  tick();
  ASSERT_EQ(out.phase, JumpPhase::LANDING);

  // Even with +/-0.10 m/s dlength spikes, LANDING completes cleanly to IDLE at 0.60 s (no 6-check stall).
  bool saw_returned_idle = false;
  for (int i = 0; i < 650; ++i)
  {
    s.dlength.setConstant(0.10 * ((i % 2 == 0) ? 1.0 : -1.0));
    tick();
    saw_returned_idle |= out.returned_idle;
  }
  EXPECT_EQ(out.phase, JumpPhase::IDLE);
  EXPECT_FALSE(out.active());
  EXPECT_TRUE(saw_returned_idle);

  // Respect cooldown before second jump, then allow re-entry after cooldown.
  cmd.request = true;
  tick();
  EXPECT_FALSE(out.active());
  cmd.time += p.cooldown + 0.1;
  cmd.request = false;
  tick();
  cmd.request = true;
  tick();
  EXPECT_TRUE(out.active());
  EXPECT_EQ(out.phase, JumpPhase::PRELOAD);
}

TEST_F(JumpTest, MovingJumpAdmitsWithoutBrakingAndHoldsLandingKfVelocity)
{
  s.x[V] = 2.0;
  cmd.velocity = 2.0;
  cmd.request = true;
  tick(41);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  EXPECT_NEAR(out.v_ref, 2.0, 1e-12);

  s.length.setConstant(0.255);
  tick();
  contact(ContactState::AIRBORNE);
  tick(25);
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  tick(60);

  // During landing v_hold (0.08 s), v_ref tracks current KF speed v without braking spike.
  s.length.setConstant(0.14);
  s.x[V] = 2.6;
  contact(ContactState::CONTACT);
  tick(40);
  ASSERT_EQ(out.phase, JumpPhase::LANDING);
  EXPECT_NEAR(out.v_ref, 2.6, 1e-12);

  // After landing_v_hold (0.08) + landing_v_blend (0.25) = 0.33 s, v_ref blends back to cmd.velocity.
  tick(320);
  EXPECT_NEAR(out.v_ref, 2.0, 1e-12);
}

TEST_F(JumpTest, UnreachableAngleAtDeadlineAndDriveConeExitCancelWithoutLaterJump)
{
  // A failed handover consumes this request even if the posture improves later.
  s.x[THETA_L] = s.x[THETA_R] = -0.20;
  cmd.request = true;
  tick(40);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  tick();
  EXPECT_EQ(out.phase, JumpPhase::LANDING);
  EXPECT_FALSE(out.was_air);
  s.x[THETA_L] = s.x[THETA_R] = 0.0;
  tick(50);
  EXPECT_NE(out.phase, JumpPhase::DRIVE);
  tick(201);
  EXPECT_EQ(out.phase, JumpPhase::IDLE);

  // Reset and verify DRIVE cone_exit_angle aborts safely to LANDING without takeoff.
  fsm.reset(false);
  cmd.time += p.cooldown + 0.1;
  s.x[THETA_L] = s.x[THETA_R] = 0.0;
  enterDrive();
  s.x[THETA_L] = p.cone_exit_angle + 0.01;
  tick();
  EXPECT_EQ(out.phase, JumpPhase::LANDING);
  EXPECT_FALSE(out.was_air);
}

TEST_F(JumpTest, LoadedConeExitCanCoastIntoConfirmedFlightWithoutAnotherThrust)
{
  enterDrive();
  tick(20);  // Both legs have supported the thrust after the force ramp.
  s.length.setConstant(.24);
  s.dlength.setConstant(2.);
  s.x[THETA_R] = p.cone_exit_angle + .01;
  tick();
  ASSERT_EQ(out.phase, JumpPhase::LANDING);
  ASSERT_FALSE(out.was_air);

  contact(ContactState::AIRBORNE);
  s.contact.legs[LEFT].state = ContactState::CONTACT;
  tick(15);
  ASSERT_EQ(out.phase, JumpPhase::LANDING);
  s.contact.legs[LEFT].state = ContactState::AIRBORNE;
  s.contact.legs[RIGHT].valid = false;
  tick();
  ASSERT_EQ(out.phase, JumpPhase::LANDING);
  const Eigen::Vector2d last_ref = out.length_ref;

  contact(ContactState::AIRBORNE);
  s.dlength.setZero();
  s.length = last_ref;
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  ASSERT_TRUE(out.was_air);
  EXPECT_TRUE(out.length_ref.isApprox(last_ref, 1.e-12));
  EXPECT_DOUBLE_EQ(fsm.thetaRef()[RIGHT], s.x[THETA_R]);
  EXPECT_TRUE(fsm.dlengthRef().isZero());
  EXPECT_TRUE((compute().motor_force + springs).isZero(1.e-10));
  tick(120);
  EXPECT_LT(out.length_ref.mean(), last_ref.mean());
  contact(ContactState::CONTACT);
  tick();
  ASSERT_EQ(out.phase, JumpPhase::LANDING);
  EXPECT_TRUE(out.entered_landing);
  contact(ContactState::AIRBORNE);
  tick(12);
  EXPECT_EQ(out.phase, JumpPhase::LANDING);
  contact(ContactState::CONTACT);
  tick(1000);
  ASSERT_EQ(out.phase, JumpPhase::IDLE);
  tick(2100);  // The request stayed high for the entire sequence.
  EXPECT_EQ(out.phase, JumpPhase::IDLE);
}

TEST_F(JumpTest, CancellationBeforeThrustLoadingDoesNotStartAirControl)
{
  enterDrive();
  s.x[THETA_R] = p.cone_exit_angle + .01;
  tick();
  ASSERT_EQ(out.phase, JumpPhase::LANDING);
  contact(ContactState::AIRBORNE);
  tick(60);
  EXPECT_FALSE(out.was_air);
  EXPECT_EQ(out.phase, JumpPhase::LANDING);
  contact(ContactState::CONTACT);
  tick(300);
  EXPECT_EQ(out.phase, JumpPhase::IDLE);
}

TEST_F(JumpTest, PreloadToDriveSymmetrizesTpAndDriveSyncsAsymmetricLegs)
{
  cmd.request = true;
  lqr_u << 0.0, 0.0, 4.0, -4.0;
  tick(40);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);

  // Transition tick PRELOAD -> DRIVE: prev_tp_ symmetrizes to 0 so no asymmetric bias persists;
  // on tick 1 slew clamps both sides equally, then over 12 ms symmetric [+sync, -sync] separates them
  // around drive_body = 28*(0 - 0.08) + 3.5*(0 - 0.35) = -3.465 N·m.
  lqr_u.setZero();
  s.x[THETA_L] = 0.0;
  s.x[THETA_R] = 0.05;
  cmd.time += s.dt;
  s.contact.sample_time = cmd.time - s.dt;
  out = fsm.stepPhase(s, cmd.step(), model);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  const auto first_out = compute();
  EXPECT_DOUBLE_EQ(first_out.tp[0], first_out.tp[1]);

  auto drive_out = first_out;
  for (int k = 0; k < 12; ++k)
  {
    cmd.time += s.dt;
    s.contact.sample_time = cmd.time - s.dt;
    out = fsm.stepPhase(s, cmd.step(), model);
    drive_out = compute();
  }
  EXPECT_GT(drive_out.tp[0], drive_out.tp[1]);
  EXPECT_NEAR(0.5 * (drive_out.tp[0] + drive_out.tp[1]), 28.0 * (0.0 - 0.08) + 3.5 * (0.0 - 0.35), 1e-6);
}

TEST_F(JumpTest, AirborneUnloadWheelZeroAndZeroRollAndPitchCompensated)
{
  s.roll = 0.05;
  s.roll_rate = 0.2;
  cmd.roll_force = -90.0;
  enterDrive();
  s.length.setConstant(0.255);
  tick();
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  EXPECT_FALSE(out.was_air);

  // During initial 25 ms unload in AIRBORNE: Tw is smoothly unloaded toward air_tw (0 for v=0).
  lqr_u << 2.0, -2.0, 0.0, 0.0;
  cmd.roll_force = 0.0;
  tick(12);
  auto rel_out = compute();
  EXPECT_LT(std::abs(rel_out.tw[0]), 2.0);
  EXPECT_GT(std::abs(rel_out.tw[0]), 0.1);

  contact(ContactState::AIRBORNE);
  tick(13);
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  EXPECT_TRUE(out.was_air);

  // Confirmed airborne: exact Tw = 0 and symmetric left/right F regardless of nonzero roll_force.
  s.length.setConstant(0.14);
  cmd.roll_force = -100.0;
  const auto air_out = compute();
  EXPECT_DOUBLE_EQ(air_out.tw[0], 0.0);
  EXPECT_DOUBLE_EQ(air_out.tw[1], 0.0);
  EXPECT_NEAR(air_out.motor_force[0], air_out.motor_force[1], 1e-10);
}

TEST_F(JumpTest, AllocateLegEnforcesPhysicalDerateAndContinuousTpScaling)
{
  // Full budget remains available up to kMotorDerateSpeedStart.
  const auto mid =
      JumpStateMachine::allocateLeg(J[0], 30.0, 400.0, 0.0, Eigen::Vector2d::Constant(JumpParams::kMotorDerateSpeedStart));
  EXPECT_NEAR(mid.tau.cwiseAbs().maxCoeff(), JumpParams::kMotorTorqueMax, 1e-9);

  // At kMotorDerateSpeedEnd, physical motor envelope drops to kMotorTorqueHighSpeed while preserving Tp before F.
  const Eigen::Vector2d high_dq(JumpParams::kMotorDerateSpeedEnd, JumpParams::kMotorDerateSpeedEnd);
  const auto capped = JumpStateMachine::allocateLeg(J[0], 30.0, 400.0, 4.0, high_dq);
  EXPECT_LE(std::abs(capped.tau[0]), JumpParams::kMotorTorqueHighSpeed + 1e-9);
  EXPECT_LE(std::abs(capped.tau[1]), JumpParams::kMotorTorqueHighSpeed + 1e-9);

  // Oversized desired Tp (150 Nm -> 37.5 Nm > 30 Nm cap) uses continuous closed-form scaling without quantization.
  const auto scaled = JumpStateMachine::allocateLeg(J[0], 30.0, 135.0, 150.0, high_dq);
  EXPECT_NEAR(scaled.tp, 4.0 * JumpParams::kMotorTorqueHighSpeed, 1e-9);
  EXPECT_LE(scaled.tau.cwiseAbs().maxCoeff(), JumpParams::kMotorTorqueHighSpeed + 1e-9);

  // Extreme opposite speeds (+/-100 rad/s) always produce finite bounded torques.
  for (double v : { -100.0, -25.0, 25.0, 100.0 })
  {
    const Eigen::Vector2d opp(v, -v);
    const auto extreme = JumpStateMachine::allocateLeg(J[0], 30.0, 350.0, 3.0, opp);
    EXPECT_TRUE(extreme.tau.allFinite());
    EXPECT_TRUE(std::isfinite(extreme.motor_force));
    EXPECT_TRUE(std::isfinite(extreme.tp));
    EXPECT_LE(extreme.tau.cwiseAbs().maxCoeff(), JumpParams::kMotorTorqueHighSpeed + 1e-9);
  }
}

TEST_F(JumpTest, TimeBasedAirborneTuckAndExtendIsSmoothAndImuDriftFree)
{
  auto runAirProfile = [&](double acc_z) {
    JumpStateMachine local_fsm(p);
    ChassisState st = s;
    st.linear_acc.z = acc_z;
    TestCommand c = cmd;
    c.request = true;
    auto stepOne = [&]() {
      c.time += st.dt;
      st.contact.sample_time = c.time - st.dt;
      const auto dec = local_fsm.stepPhase(st, c.step(), model);
      local_fsm.computeCommand(st, c.ctrl(lqr_u, J, springs), model);
      return dec;
    };
    for (int i = 0; i < 41; ++i)
      stepOne();
    st.length.setConstant(0.255);
    stepOne();
    for (auto& leg : st.contact.legs)
    {
      leg.state = ContactState::AIRBORNE;
      leg.airborne_candidate = true;
      leg.contact_candidate = false;
    }
    for (int i = 0; i < 25; ++i)
      stepOne();
    // After tuck (0.13 s) completes and before extend begins (0.135 s), Lref reaches tuck_length;
    // after extend window (0.135 + 0.17 = 0.305 s), Lref reaches air_extend.
    double lref_tuck = 0.0, lref_extend = 0.0;
    for (int i = 0; i < 110; ++i)
    {
      const auto res = stepOne();
      if (i == 109)
        lref_tuck = res.length_ref.mean();
    }
    for (int i = 0; i < 200; ++i)
    {
      const auto res = stepOne();
      if (i == 199)
        lref_extend = res.length_ref.mean();
    }
    return std::make_pair(lref_tuck, lref_extend);
  };

  const auto nominal = runAirProfile(9.81);
  const auto drifted = runAirProfile(0.0);
  EXPECT_NEAR(nominal.first, p.tuck_length, 1e-6);
  EXPECT_NEAR(nominal.second, p.air_extend, 1e-6);
  EXPECT_DOUBLE_EQ(nominal.first, drifted.first);
  EXPECT_DOUBLE_EQ(nominal.second, drifted.second);
}

TEST_F(JumpTest, LandingCompletesSmoothlyToIdleWithMaxTimeoutFallback)
{
  enterAirborne();
  tick(60);
  s.length.setConstant(0.14);
  contact(ContactState::CONTACT);
  tick();
  ASSERT_EQ(out.phase, JumpPhase::LANDING);

  // Even with continuous speed error > 0.30 m/s, LANDING finishes smoothly at kLandingHold + shrink_time (0.60 s).
  s.x[V] = 1.0;
  cmd.velocity = 0.0;
  tick(599);
  EXPECT_EQ(out.phase, JumpPhase::LANDING);
  tick();
  EXPECT_EQ(out.phase, JumpPhase::IDLE);
  EXPECT_TRUE(out.returned_idle);

  // Even if contact never confirms, LANDING exits at kLandingMaxTimeout (1.0 s).
  fsm.reset(false);
  s.x[V] = 0.0;
  s.length.setConstant(p.preload_length);
  cmd.time += p.cooldown + 0.1;
  enterAirborne();
  tick(1000);  // kFlightTimeout -> LANDING
  ASSERT_EQ(out.phase, JumpPhase::LANDING);
  tick(999);
  EXPECT_EQ(out.phase, JumpPhase::LANDING);
  tick();
  EXPECT_EQ(out.phase, JumpPhase::IDLE);
  EXPECT_TRUE(out.returned_idle);
}

TEST_F(JumpTest, PreloadDriveAndLandingHonorNormalGravityAndSymmetricIntegral)
{
  p.preload_max_time = 0.05;
  p.preload_speed = 0.10;
  fsm.configure(p);
  cmd.normal_gravity = 90.0;
  cmd.normal_leg_imax = 50.0;
  cmd.normal_leg_imin = -50.0;
  cmd.normal_leg_integral = -25.0;
  cmd.ordinary_length = 0.15;
  s.length.setConstant(0.18);
  cmd.request = true;

  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  const auto preload_out = compute();
  // The commanded downward acceleration starts at 6 m/s^2. The latched supported load is 90 - 25 N.
  const double initial_force = 90. - (90. - 25.) / model.g * 6. * (1. - 2. * .02 * .02);
  EXPECT_NEAR(preload_out.motor_force[0] + springs[0], initial_force, 1e-9);
  EXPECT_NEAR(preload_out.motor_force[1] + springs[1], initial_force, 1e-9);

  // Loss of support aborts to LANDING without resetting integral to +imax, and LANDING uses normal_gravity
  // while integrating symmetrically within [normal_leg_imin, normal_leg_imax].
  contact(ContactState::AIRBORNE);
  tick(50, false);
  contact(ContactState::CONTACT);
  ASSERT_EQ(out.phase, JumpPhase::LANDING);
  EXPECT_FALSE(out.was_air);
  EXPECT_NEAR(out.integral, -25.0, 1e-9);
  const auto abort_out = compute();
  const double expected_landing_f = 90.0 + cmd.normal_leg_kp * (out.length_ref.mean() - s.length.mean());
  EXPECT_NEAR(abort_out.motor_force[0] + springs[0], expected_landing_f, 1e-9);
  tick(10, true);
  EXPECT_LT(out.integral, -25.0);
  EXPECT_GE(out.integral, cmd.normal_leg_imin);

  // DRIVE thrust ramp starts from normal_gravity.
  fsm.reset(false);
  p.preload_max_time = 0.04;
  fsm.configure(p);
  cmd.time += p.cooldown + 0.1;
  s.length.setConstant(p.preload_length);
  cmd.request = false;
  tick(1, false);
  cmd.request = true;
  tick(41, false);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  const auto drive_out = compute();
  const double ramp_u = 0.001 / 0.015;
  const double expected_drive_f = 90.0 + (ramp_u * ramp_u * (3.0 - 2.0 * ramp_u)) * (p.thrust_force - 90.0);
  EXPECT_NEAR(drive_out.motor_force[0] + springs[0], expected_drive_f, 1e-6);
}

TEST_F(JumpTest, PreloadToDriveClampsOversizedTpAndAirborneMatchesWheelSpeedAndTheta)
{
  // Oversized negative PRELOAD Tp (-25 Nm) must be clamped to -kSwingTorqueLimit on PRELOAD -> DRIVE.
  cmd.request = true;
  lqr_u << 0.0, 0.0, -25.0, -25.0;
  tick(40);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  lqr_u.setZero();
  cmd.time += s.dt;
  s.contact.sample_time = cmd.time - s.dt;
  out = fsm.stepPhase(s, cmd.step(), model);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  const auto drive_first = compute();
  EXPECT_GE(drive_first.tp[0], -JumpParams::kSwingTorqueLimit - 1e-9);
  EXPECT_GE(drive_first.tp[1], -JumpParams::kSwingTorqueLimit - 1e-9);

  // Moving jump latches liftoff horizontal speed (+2.2 m/s) for airborne wheel speed matching
  // and velocity-adaptive air_theta target.
  p.air_theta = 0.03;
  fsm.configure(p);
  fsm.reset(false);
  cmd.time += p.cooldown + 0.1;
  s.length.setConstant(p.preload_length);
  s.x[V] = 2.2;
  cmd.velocity = 2.2;
  cmd.request = false;
  tick();
  enterDrive();
  // Mid-DRIVE kinematic velocity dip must not overwrite the pre-DRIVE latched horizontal speed.
  s.x[V] = 1.6;
  s.length.setConstant(p.thrust_length + 0.005);
  tick();
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  contact(ContactState::AIRBORNE);
  tick(25);
  ASSERT_TRUE(out.was_air);

  // Wheels slowed by gearbox drag below 2.2 / 0.06 = 36.67 rad/s receive bounded positive matching torque.
  cmd.wheel_dq << 20.0, 35.0;
  const auto moving_air = compute();
  EXPECT_NEAR(moving_air.tw[0], 1.0, 1e-9);
  EXPECT_NEAR(moving_air.tw[1], 0.12 * (2.2 / 0.06 - 35.0), 1e-9);

  // After air_theta ramp (180 ms), Raibert placement targets 0.03 - 0.03 * 2.2 = -0.036 rad (wheels ahead of hip).
  tick(180);
  EXPECT_NEAR(fsm.thetaRef()[0], -0.036, 1e-6);
  EXPECT_NEAR(fsm.thetaRef()[1], -0.036, 1e-6);
}

TEST_F(JumpTest, InvalidSlimParametersRejected)
{
  EXPECT_FALSE(JumpParams{}.valid());
  JumpParams bad = p;
  bad.preload_speed = 0.;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.preload_tracking_kp = -1.;
  EXPECT_FALSE(bad.valid());
  bad.preload_tracking_kp = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(bad.valid());
  bad.preload_tracking_kp = 0.;
  EXPECT_TRUE(bad.valid());
  bad = p;
  bad.drive_momentum_gain = -1.;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.preload_max_time = 0.101;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.preload_max_time = 0.0;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.preload_angle_deadband = bad.theta_eq_launch_max;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.launch_theta_bias = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.launch_coast_offset = bad.theta_eq_launch_max + .01;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.launch_sweep_gain = -0.01;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.launch_sweep_gain = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.launch_velocity_gain = -0.01;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.launch_pitch_gain = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.preload_length = 0.0;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.preload_length = 0.21;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.preload_length = bad.thrust_length;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.tuck_length = 0.09;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.air_extend_start = 0.0;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.air_extend_time = 0.0;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.drive_force_ramp = 0.0;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.drive_force_ramp = 0.18;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.release_time = 0.0;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.air_tuck_time = 0.0;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.air_theta_time = 0.0;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.min_air_time = -0.01;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.air_theta_vel_gain = -0.01;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.air_wheel_kp = -0.01;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.landing_pitch_kp = 0.;
  EXPECT_FALSE(bad.valid());
  bad = p;
  bad.landing_hold = -0.01;
  EXPECT_FALSE(bad.valid());

  // Non-negative optional masks/gains accept zero.
  JumpParams zero_ok = p;
  zero_ok.drive_momentum_gain = 0.;
  zero_ok.min_air_time = 0.0;
  zero_ok.air_theta_vel_gain = 0.0;
  zero_ok.air_wheel_kp = 0.0;
  zero_ok.landing_hold = 0.0;
  EXPECT_TRUE(zero_ok.valid());
}

TEST_F(JumpTest, ConfigurableTimingAndAirGainsControlStateMachine)
{
  p.drive_force_ramp = 0.030;
  p.release_time = 0.010;
  p.min_air_time = 0.020;
  p.air_tuck_time = 0.080;
  p.air_theta_time = 0.050;
  p.air_theta = 0.02;
  p.air_theta_vel_gain = 0.04;
  p.air_wheel_kp = 0.20;
  p.landing_hold = 0.020;
  fsm.configure(p);
  fsm.reset(false);

  s.x[V] = 1.5;
  cmd.velocity = 1.5;
  enterDrive();
  const auto drive_out = compute();
  const double ramp_u = 0.001 / 0.030;
  const double expected_drive_f =
      cmd.normal_gravity + (ramp_u * ramp_u * (3.0 - 2.0 * ramp_u)) * (p.thrust_force - cmd.normal_gravity);
  EXPECT_NEAR(drive_out.motor_force[0] + springs[0], expected_drive_f, 1e-6);

  // Release confirms after custom release_time (10 ms) and matches wheel speed with custom air_wheel_kp.
  s.length.setConstant(p.thrust_length + 0.005);
  tick();
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  contact(ContactState::AIRBORNE);
  tick(9);
  EXPECT_FALSE(out.was_air);
  tick(1);
  ASSERT_TRUE(out.was_air);

  cmd.wheel_dq << 24.0, 24.0;
  const auto air_out = compute();
  EXPECT_NEAR(air_out.tw[0], 0.20 * (1.5 / 0.06 - 24.0), 1e-9);

  // Touchdown ignored before min_air_time (20 ms) and accepted at 20 ms; landing hold finishes at 20 ms.
  tick(19);
  contact(ContactState::CONTACT);
  EXPECT_EQ(out.phase, JumpPhase::AIRBORNE);
  tick(1);
  ASSERT_EQ(out.phase, JumpPhase::LANDING);
  tick(19);
  EXPECT_FALSE(out.ground_control);
  tick(1);
  EXPECT_TRUE(out.ground_control);
}

TEST_F(JumpTest, AirborneTracksWorldAngleThroughExtensionAndLimitsMechanicalTravel)
{
  p.air_theta = 0.0;
  p.air_theta_time = 0.05;
  p.air_extend_start = 0.20;
  fsm.configure(p);
  enterAirborne();
  tick(60);  // Advance past air_theta_time (50 ms) while still inside TUCK (< 200 ms) so a_th = 1.0.

  // Moderate nose-down pitch (+0.10 rad) aligns target mech_angle to -0.10 rad (world vertical) while tucked.
  s.x[BODY_PITCH] = 0.10;
  s.x[BODY_RATE] = 0.0;
  s.x[THETA_L] = s.x[THETA_R] = 0.10;
  cmd.mech_angle.setZero();
  cmd.filtered_world_rate.setZero();
  tick(20);
  const auto world_aligned = compute();
  EXPECT_NEAR(fsm.thetaRef()[0], 0., 1e-12);
  EXPECT_NEAR(fsm.thetaRef()[1], 0., 1e-12);
  EXPECT_NEAR(world_aligned.tp[0], -p.air_theta_kp * 0.10, 1e-9);
  EXPECT_NEAR(world_aligned.tp[1], -p.air_theta_kp * 0.10, 1e-9);

  tick(140);
  ASSERT_GT(fsm.dlengthRef().mean(), 0.);
  // The body continues pitching after extension starts. The world target stays vertical.
  s.x[BODY_PITCH] = .33;
  s.x[THETA_L] = s.x[THETA_R] = .21;
  cmd.mech_angle.setConstant(-.12);
  tick(12);
  EXPECT_NEAR(fsm.thetaRef().mean(), 0., 1e-12);
  EXPECT_NEAR(compute().tp.mean(), -.21 * p.air_theta_kp, 1e-9);

  // Compensating for attitude must never demand more than 0.40 rad of mechanical swing.
  for (const double sign : { -1., 1. })
  {
    s.x[BODY_PITCH] = sign * .46;
    s.x[THETA_L] = s.x[THETA_R] = sign * .06;
    cmd.mech_angle.setConstant(-sign * .4);
    tick(30);
    EXPECT_NEAR(fsm.thetaRef().mean() - s.x[BODY_PITCH], -sign * .4, 1e-12);
    EXPECT_NEAR(compute().tp.mean(), 0., 1e-9);
  }

  // With the leg stationary in world coordinates, apply only the body damper.
  s.x[BODY_RATE] = -0.50;
  cmd.filtered_world_rate.setZero();
  tick(30);
  const auto damped = compute();
  EXPECT_NEAR(damped.tp[0], -p.air_body_kd * 0.50, 1e-9);
  EXPECT_NEAR(damped.tp[1], -p.air_body_kd * 0.50, 1e-9);

  cmd.filtered_world_rate.setConstant(.25);
  tick(10);
  EXPECT_NEAR(compute().tp.mean(), -.5 * p.air_body_kd - .25 * p.air_theta_kd, 1e-9);

  // Liftoff confirmation starts the ramp from the measured world pose.
  fsm.reset(false);
  cmd.time += p.cooldown + 0.1;
  contact(ContactState::CONTACT);
  cmd.request = false;
  tick(1, false);
  s.length.setConstant(p.preload_length);
  s.x[BODY_PITCH] = 0.0;
  s.x[BODY_RATE] = 0.0;
  s.x[THETA_L] = s.x[THETA_R] = 0.0;
  cmd.mech_angle.setZero();
  cmd.filtered_world_rate.setZero();
  enterDrive();
  s.x[BODY_PITCH] = -0.15;
  cmd.mech_angle << 0.04, 0.04;
  s.x[THETA_L] = s.x[THETA_R] = -0.11;
  s.length.setConstant(p.thrust_length + 0.005);
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  contact(ContactState::AIRBORNE);
  tick(25, false);
  ASSERT_TRUE(out.was_air);
  EXPECT_NEAR(fsm.thetaRef()[0], -0.11, 1e-12);
  EXPECT_NEAR(fsm.thetaRef()[1], -0.11, 1e-12);
}

TEST_F(JumpTest, DriveToAirborneUnloadsHighHipTorqueFastWithoutDraggingIntoFlight)
{
  p.drive_kp = 32.0;
  p.drive_kd = 4.5;
  p.drive_pitch_target = 0.0;
  p.drive_rate_target = 0.05;
  p.release_time = 0.015;
  p.air_theta = 0.0;
  p.air_body_kd = 1.2;
  fsm.configure(p);
  fsm.reset(false);

  // Enter DRIVE upright, then build high positive DRIVE Tp (> 8.5 Nm/side) during nose-down pitch takeoff.
  enterDrive();
  s.x[BODY_PITCH] = 0.16;
  s.x[BODY_RATE] = 1.0;
  tick(30);
  const auto drive_peak = compute();
  ASSERT_GT(drive_peak.tp[0], 8.5);
  ASSERT_GT(drive_peak.tp[1], 8.5);

  // Enter AIRBORNE with neutral pitch rate and zero mech deflection: residual DRIVE Tp > 3 Nm unloads
  // at kGroundTpSlew (400 Nm/s = 0.4 Nm/ms) instead of dragging into flight at 100 Nm/s.
  s.x[BODY_PITCH] = 0.0;
  s.x[BODY_RATE] = 0.0;
  s.x[THETA_L] = s.x[THETA_R] = 0.0;
  cmd.mech_angle.setZero();
  cmd.filtered_world_rate.setZero();
  s.length.setConstant(p.thrust_length + 0.005);
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  const auto air_1ms = compute();
  EXPECT_NEAR(drive_peak.tp[0] - air_1ms.tp[0], 0.4, 1e-9);

  contact(ContactState::AIRBORNE);
  tick(14);
  tick(1, false);  // Completes 15 ms release_time while prev_tp_ is still above 3.0 Nm.
  ASSERT_TRUE(out.was_air);
  const auto air_16ms = compute();
  EXPECT_LE(air_16ms.tp[0], 3.0 + 1e-9);

  // Once inside [-3.0, +3.0] Nm after confirmation, subsequent airborne steps use kAirTpSlew (100 Nm/s = 0.1 Nm/ms).
  tick(1, false);
  const auto air_17ms = compute();
  EXPECT_NEAR(air_16ms.tp[0] - air_17ms.tp[0], 0.1, 1e-9);
}

TEST_F(JumpTest, MovingDriveSustainsThrustWithoutPrematureConeStarvation)
{
  p.thrust_force = 450.0;
  p.theta_eq_launch_max = 0.16;
  p.cone_exit_angle = 0.36;
  p.drive_force_ramp = 0.008;
  fsm.configure(p);
  s.x[V] = 1.8;
  cmd.velocity = 1.8;
  cmd.equilibrium[THETA_L] = cmd.equilibrium[THETA_R] = 0.047;
  s.x[THETA_L] = s.x[THETA_R] = 0.20;
  s.length.setConstant(p.preload_length);
  cmd.request = true;
  tick(41);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);

  tick(10);
  std::array<Eigen::Matrix2d, 2> J_low;
  J_low[0] << -0.09, -0.09, 0.25, -0.25;
  J_low[1] = J_low[0];
  const auto drive_out = computeWith(J_low);
  EXPECT_GE(drive_out.motor_force[0] + springs[0], 400.0);
  EXPECT_GE(drive_out.motor_force[1] + springs[1], 400.0);

  s.x[THETA_L] = s.x[THETA_R] = 0.30;
  tick();
  EXPECT_EQ(out.phase, JumpPhase::DRIVE);
  s.length.setConstant(p.thrust_length + 0.005);
  tick();
  EXPECT_EQ(out.phase, JumpPhase::AIRBORNE);
}

TEST_F(JumpTest, AlignedShortLegCanDriveOnRequestAndRetainsTheThrustRamp)
{
  p.launch_theta_bias = 0.0;
  p.preload_max_time = 0.100;
  p.theta_eq_launch_max = 0.16;
  fsm.configure(p);
  s.x[V] = cmd.velocity = 1.8;
  s.length.setConstant(0.125);
  // Well outside the direct-time deadband about equilibrium, but inside the unchanged handover envelope.
  s.x[THETA_L] = s.x[THETA_R] = 0.15;
  cmd.request = true;
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  EXPECT_DOUBLE_EQ(out.v_ref, 1.8);
  EXPECT_DOUBLE_EQ(out.length_ref.mean(), p.thrust_length);
  const double u = s.dt / p.drive_force_ramp;
  const double expected = cmd.normal_gravity + u * u * (3. - 2. * u) * (p.thrust_force - cmd.normal_gravity);
  EXPECT_NEAR(compute().motor_force[0] + springs[0], expected, 1e-10);
}

TEST_F(JumpTest, DirectDriveAppliesResidualOnceAndKeepsTheLengthScheduledTrim)
{
  p.launch_theta_bias = .010;
  p.drive_momentum_gain = 0.;  // Isolate the residual in the wheel angle term.
  fsm.configure(p);
  s.x[V] = cmd.velocity = 1.6;
  cmd.request = true;
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  EXPECT_NEAR(fsm.thetaRef().mean(), .0075, 1e-12);
  EXPECT_NEAR(compute().tw.mean(), -.075, 1e-12);
  cmd.equilibrium[THETA_L] = cmd.equilibrium[THETA_R] = -.01;
  s.x[THETA_L] = s.x[THETA_R] = .02;
  tick(1, false);
  EXPECT_NEAR(fsm.thetaRef().mean(), -.0025, 1e-12);
  EXPECT_NEAR(compute().tw.mean(), .225, 1e-12);
}

TEST_F(JumpTest, SuddenReverseRequestPreservesHipMomentumOnTheSameDeadline)
{
  p.preload_max_time = .100;
  p.launch_theta_bias = .008;
  p.theta_eq_launch_max = .16;
  p.launch_velocity_gain = .24;
  fsm.configure(p);
  s.length.setConstant(.15);
  s.x[V] = .09;
  cmd.filtered_world_rate.setConstant(-.60);  // The hip is stationary although the wheels are rolling forward.
  cmd.velocity = -.42;
  cmd.request = true;
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  cmd.filtered_world_rate.setZero();
  tick(100, false);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  const double demand = std::pow(.24 * .51 / .16, 2) + std::pow(.42 / .24, 2);
  EXPECT_NEAR(out.v_ref, -.42 / (1. + demand * demand), 1e-12);
}

TEST_F(JumpTest, ContinuousTimeAllocationTracksAngleAndStrokeInParallel)
{
  p.preload_max_time = 0.100;
  p.theta_eq_launch_max = 0.16;
  p.launch_pitch_gain = 1.0;
  p.launch_theta_bias = 0.0;
  fsm.configure(p);
  // L = 0.1265 retains 95% of the 0.12 -> 0.25 m stroke. Speed is 0.22 m/s.
  const auto check = [&](double pitch, double length, int milliseconds) {
    fsm.reset(false);
    s.x[BODY_PITCH] = pitch;
    s.length.setConstant(length);
    cmd.request = true;
    tick(milliseconds, false);
    ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
    tick(1, false);
    EXPECT_EQ(out.phase, JumpPhase::DRIVE);
  };
  check(0.015 + 15. * .020 * .020, .12, 20);
  check(0.015 + 15. * .057 * .057, .12, 57);
  check(0.015 + 15. * .057 * .057, .1265 + .22 * .08, 80);
  check(0.0, .205, 100);
}

TEST_F(JumpTest, DeadlineUsesPeriodAndDoesNotReplanOnTapOrCommandChange)
{
  p.preload_max_time = 0.10;
  p.launch_theta_bias = 0.;
  p.launch_coast_offset = 0.;
  p.theta_eq_launch_max = .10;
  p.launch_pitch_gain = 1.;
  p.launch_velocity_gain = .2;
  fsm.configure(p);
  // Choose a 70 ms plan with a -0.0885 rad target, then change the period and stick during it.
  s.x[V] = 1.;
  cmd.velocity = 1.5;
  const double demand = 1. + .25 / (1. + .12 * .12);
  const double weight = 1. / (1. + demand * demand);
  s.x[BODY_PITCH] = .0885 / weight - .10;
  s.dt = .002;
  cmd.request = true;
  tick(10, false);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  EXPECT_LT(fsm.thetaRef().mean(), 0.0);
  EXPECT_LT(out.theta_rate_ref, 0.0);
  EXPECT_GT(out.v_ref, s.x[V]);
  EXPECT_GT(out.wheel_feedforward, 0.0);
  cmd.request = false;
  cmd.velocity = -1.0;
  s.x[BODY_PITCH] = -.08;
  s.dt = .001;
  tick(51, false);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  EXPECT_NEAR(fsm.thetaRef().mean(), -.0885 * .070 * .070 / (.070 * .070 + .030 * .030), 1e-12);
  EXPECT_NEAR(out.theta_rate_ref, 0., 1e-12);
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  EXPECT_NEAR(out.v_ref, 1. + .5 * weight, 1.e-12);
  const double bias = -.0885 * .75 * .030 / std::hypot(.030, .070);
  EXPECT_NEAR(fsm.thetaRef().mean(), bias, 1.e-12);
  const double omega = p.drive_kp / p.drive_kd;
  const double body_error = -p.drive_rate_target + omega * (-.08 - p.drive_pitch_target);
  const double h = .5 * model.Ib * body_error - (.8 + .25 * .84) * .12 * .12 * omega * bias;
  const double wheel = -10. * bias - .8 * .5 * weight + p.drive_momentum_gain * .06 / .18 * h;
  EXPECT_NEAR(compute().tw.mean(), wheel, 1e-12);
  tick(1, false);
  EXPECT_NEAR(compute().tw.mean(), wheel, 1e-12);
}

TEST_F(JumpTest, StationaryPreloadCentersTheLegsAndOpposesHipDrift)
{
  // 22-44-41 J3: the old reference multiplied a small standing pitch by 4.25.
  p.preload_max_time = .100;
  p.preload_speed = .18;
  p.preload_length = .118;
  p.thrust_length = .305;
  p.preload_angle_deadband = .040;
  p.theta_eq_launch_max = .16;
  p.launch_theta_bias = .008;
  p.launch_pitch_gain = 4.25;
  p.launch_velocity_gain = .24;
  fsm.configure(p);
  cmd.request = true;
  cmd.equilibrium[THETA_L] = cmd.equilibrium[THETA_R] = .044;
  s.x[THETA_L] = s.x[THETA_R] = -.035;
  s.x[BODY_PITCH] = .029;
  s.length.setConstant(.152);
  const auto reference = [&](double rate) {
    fsm.reset(false);
    cmd.filtered_world_rate.setConstant(rate);
    tick(100, false);
    EXPECT_EQ(out.phase, JumpPhase::PRELOAD);
    const double angle = fsm.thetaRef().mean();
    tick(1, false);
    EXPECT_EQ(out.phase, JumpPhase::DRIVE);
    return angle;
  };
  const double centered = reference(0.);
  // The leg-length plan uses 100 ms. The independent angle plan sets the amplitude.
  const double angle_time_sq = 6. * (.044 + .035 - p.preload_angle_deadband) / 90.;
  EXPECT_NEAR(centered, -.035 + (.044 + .035) * angle_time_sq / (angle_time_sq + .030 * .030), 1.e-10);
  // Equal wheel speeds, opposite hip speeds due to leg swing.
  EXPECT_LT(reference(.60), centered);
  EXPECT_GT(reference(-.60), centered);
}

TEST_F(JumpTest, LargeInitialSweepChangesTheTargetWithoutBypassingHandover)
{
  // 22-46-55 J16: at the same full-stick command, vary only the sweep correction.
  p.preload_max_time = .100;
  p.preload_speed = .18;
  p.theta_eq_launch_max = .16;
  p.launch_theta_bias = .008;
  p.launch_coast_offset = .035;
  p.launch_pitch_gain = 4.25;
  p.launch_velocity_gain = .24;
  s.length.setConstant(.15);
  s.x[V] = 1.25;
  s.x[BODY_PITCH] = .052;
  s.x[THETA_L] = s.x[THETA_R] = .385;
  cmd.request = true;
  cmd.velocity = 2.22;
  cmd.equilibrium[THETA_L] = cmd.equilibrium[THETA_R] = .044;
  const auto reference = [&](double gain) {
    p.launch_sweep_gain = gain;
    fsm.configure(p);
    fsm.reset(false);
    tick(100, false);
    EXPECT_EQ(out.phase, JumpPhase::PRELOAD);
    const double angle = fsm.thetaRef().mean();
    tick(1, false);  // The deliberately frozen state never tracked the new reference.
    EXPECT_EQ(out.phase, JumpPhase::LANDING);
    return angle;
  };
  const double before = reference(0.);
  const double after = reference(.22);
  EXPECT_GT(before, .08);
  EXPECT_LT(std::abs(after), .05);

  // A full stick alone does not imply forward travel.
  s.x[V] = 0.;
  const double from_rest = reference(0.);
  EXPECT_NEAR(reference(.22), from_rest, 1.e-12);
}

TEST_F(JumpTest, ForwardLeadScalesWithAvailableSquatWithoutPostponingLaunch)
{
  p.preload_max_time = .100;
  p.preload_speed = .225;
  p.preload_length = .118;
  p.thrust_length = .305;
  p.theta_eq_launch_max = .16;
  p.launch_theta_bias = .008;
  p.launch_pitch_gain = 4.25;
  p.launch_velocity_gain = .24;
  s.x[V] = 1.25;
  s.x[BODY_PITCH] = .052;
  s.x[THETA_L] = s.x[THETA_R] = .385;
  cmd.request = true;
  cmd.velocity = 2.22;
  cmd.equilibrium[THETA_L] = cmd.equilibrium[THETA_R] = .044;
  const auto angle = [&](double length, double gain) {
    s.length.setConstant(length);
    p.launch_sweep_gain = gain;
    fsm.configure(p);
    fsm.reset(false);
    tick(100, false);
    EXPECT_EQ(out.phase, JumpPhase::PRELOAD);
    const double target = fsm.thetaRef().mean();
    s.x[THETA_L] = s.x[THETA_R] = .044;
    tick(1, false);
    EXPECT_EQ(out.phase, JumpPhase::DRIVE);
    s.x[THETA_L] = s.x[THETA_R] = .385;
    return target;
  };
  const auto lead = [&](double length) {
    const double uncorrected = angle(length, 0.);
    return uncorrected - angle(length, .28);
  };
  const double low = lead(.125), mid = lead(.1386), full = lead(.15);
  EXPECT_NEAR(low, 0., 1e-12);
  EXPECT_GT(mid, low);
  EXPECT_GT(full, mid);
}

TEST_F(JumpTest, ReverseAndBrakingKeepTheOriginalCoastingReference)
{
  p.preload_max_time = .100;
  p.preload_speed = .18;
  p.theta_eq_launch_max = .16;
  p.preload_angle_deadband = .040;
  p.launch_theta_bias = .008;
  p.launch_velocity_gain = .24;
  p.launch_pitch_gain = 4.25;
  fsm.configure(p);
  cmd.request = true;
  cmd.equilibrium[THETA_L] = cmd.equilibrium[THETA_R] = .044;
  s.length.setConstant(.15);
  s.x[V] = -.6;
  s.x[THETA_L] = s.x[THETA_R] = -.20;
  s.x[BODY_PITCH] = -.04;
  for (const double velocity : { -2.2, 0. })
  {
    cmd.velocity = velocity;
    const double dv = velocity - s.x[V];
    const double demand = std::pow(.24 * dv / .16, 2) + dv * dv / (.6 * .6 + .24 * .24);
    const double projected = -.20 + .008 - .24 * dv + 4.25 * .04;
    const double coast = .044 + p.launch_coast_offset;
    const double goal = coast + (projected - coast) / (1. + demand * demand);
    fsm.reset(false);
    tick(100, false);
    ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
    EXPECT_NEAR(fsm.thetaRef().mean(), -.20 + (goal + .20) * .01 / .0109, 1.e-10);
  }
}

TEST_F(JumpTest, AlignedCrouchSkipsStationaryRecentering)
{
  p.preload_max_time = .100;
  p.preload_speed = .18;
  p.preload_length = .118;
  p.thrust_length = .305;
  p.theta_eq_launch_max = .16;
  p.launch_theta_bias = .008;
  p.preload_angle_deadband = .040;
  fsm.configure(p);
  s.length.setConstant(.125);
  cmd.request = true;
  cmd.equilibrium[THETA_L] = cmd.equilibrium[THETA_R] = .055;
  tick(1, false);
  EXPECT_EQ(out.phase, JumpPhase::DRIVE);
  EXPECT_DOUBLE_EQ(out.theta_rate_ref, 0.);
}

TEST_F(JumpTest, FullStickStartsCorrectionImmediatelyAndUsesAtMostThePlannedTime)
{
  p.preload_max_time = .100;
  p.theta_eq_launch_max = .16;
  p.launch_theta_bias = .008;
  p.launch_velocity_gain = .24;
  p.launch_pitch_gain = 4.25;
  p.preload_angle_deadband = .04;
  fsm.configure(p);
  s.dt = .003;
  s.length.setConstant(.15);
  s.x[V] = 1.30;
  cmd.velocity = 2.22;
  cmd.equilibrium[THETA_L] = cmd.equilibrium[THETA_R] = .044;
  s.x[THETA_L] = s.x[THETA_R] = .23;
  s.x[BODY_PITCH] = .05;
  cmd.request = true;
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  EXPECT_LT(fsm.thetaRef().mean(), .23);
  EXPECT_LT(out.theta_rate_ref, 0.);
  cmd.request = false;
  s.x[THETA_L] = s.x[THETA_R] = .04;
  tick(32, false);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  EXPECT_NEAR(cmd.time - s.dt, .099, 1.e-12);
  EXPECT_GT(out.v_ref, s.x[V]);
  EXPECT_LT(out.v_ref, cmd.velocity);
}

TEST_F(JumpTest, HandoverDoesNotWaitForOldLengthAndRateThresholds)
{
  // The old 13 mm and 0.15 m/s settling gates are both unmet.
  s.length.setConstant(.14);
  s.dlength.setConstant(-.40);
  cmd.request = true;
  tick(41);
  EXPECT_EQ(out.phase, JumpPhase::DRIVE);
}

TEST_F(JumpTest, SquattingDoesNotCreateAnUnrequestedLegSweep)
{
  p.preload_length = .118;
  p.preload_speed = .20;
  p.thrust_length = .305;
  p.preload_max_time = .100;
  p.preload_angle_deadband = .04;
  p.launch_theta_bias = .025;  // Inside the deadband for an already aligned chassis.
  fsm.configure(p);
  cmd.request = true;
  s.length.setConstant(.150);
  tick(50);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  EXPECT_TRUE(fsm.thetaRef().isZero());
  EXPECT_DOUBLE_EQ(out.theta_rate_ref, 0.);
  EXPECT_DOUBLE_EQ(out.wheel_feedforward, 0.);
  EXPECT_NEAR(out.length_ref.mean(), .150 - .020 * .34375, 1.e-12);
  EXPECT_NEAR(fsm.dlengthRef().mean(), -.25, 1.e-12);
  EXPECT_NEAR(compute().motor_force.mean() + springs.mean(), 125. * (1. - 3. / model.g), 1.e-10);
  s.length << .135, .132;
  tick(50);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  EXPECT_NEAR(out.length_ref.mean(), .130, 1.e-12);
  EXPECT_NEAR(fsm.dlengthRef().mean(), -.20, 1.e-12);
  EXPECT_NEAR(compute().motor_force.mean() + springs.mean(), 125. * (1. + 6. / model.g), 1.e-10);
  tick();
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  EXPECT_TRUE(fsm.dlengthRef().isZero());

  fsm.reset(false);
  s.length.setConstant(.125);
  tick();
  EXPECT_EQ(out.phase, JumpPhase::DRIVE);
}

TEST_F(JumpTest, PreloadBuildsSupportAndSchedulesTrackingOnTheSameCurve)
{
  p.preload_max_time = .100;
  p.preload_speed = .23;
  p.preload_tracking_kp = 2500.;
  p.launch_theta_bias = 0.;
  fsm.configure(p);
  cmd.request = true;
  s.length.setConstant(.155);
  double previous_length = s.length.mean(), previous_rate = 0., previous_time = 0.;
  for (int i = 1; i <= 100; ++i)
  {
    s.dt = (i % 4 == 1 || i % 4 == 0) ? .0008 : .0012;
    tick(1, false);
    ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
    const double force = compute().motor_force.mean() + springs.mean();
    const double rate = fsm.dlengthRef().mean();
    // The request arrives at the first observation. Preview one current period from each observation.
    const double sample_time = cmd.time - .0008 + s.dt;
    const double average_rate = (out.length_ref.mean() - previous_length) / (sample_time - previous_time);
    EXPECT_NEAR(out.preload_kp, p.preload_tracking_kp * sample_time / p.preload_max_time, 1e-9);
    EXPECT_LT(out.length_ref.mean(), previous_length);
    EXPECT_NEAR(average_rate, .5 * (rate + previous_rate), 6e-5);
    previous_time = sample_time;
    EXPECT_GE(force, 0.);
    EXPECT_LE(force, 2. * cmd.normal_gravity);
    if (i <= 70)
      EXPECT_LT(force, cmd.normal_gravity);
    else
      EXPECT_GT(force, cmd.normal_gravity);
    previous_length = out.length_ref.mean();
    previous_rate = rate;
  }
  EXPECT_NEAR(previous_length, .132, 1e-12);
  EXPECT_NEAR(previous_rate, -.23, 1e-12);
  tick();
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  EXPECT_DOUBLE_EQ(out.preload_kp, 0.);
  fsm.reset(false);
  s.length.setConstant(.12);
  tick();
  EXPECT_EQ(out.phase, JumpPhase::DRIVE);
  EXPECT_DOUBLE_EQ(out.preload_kp, 0.);
}

TEST_F(JumpTest, DirectThrustRampPreviewsOnePeriodFromTheRequestTime)
{
  p.launch_theta_bias = 0.;
  p.drive_pitch_target = p.drive_rate_target = 0.;
  p.thrust_force = 260.;
  p.drive_force_ramp = .008;
  fsm.configure(p);
  cmd.request = true;
  for (double dt : { .0008, .0012, .0011, .0009, .0011, .0011, .001, .0008 })
  {
    s.dt = dt;
    tick(1, false);
    ASSERT_EQ(out.phase, JumpPhase::DRIVE);
    const double u = (cmd.time - .0008 + dt) / p.drive_force_ramp;
    const double ramp = u * u * (3. - 2. * u);
    const double expected = cmd.normal_gravity + ramp * (p.thrust_force - cmd.normal_gravity);
    EXPECT_NEAR(compute().motor_force.mean() + springs.mean(), expected, 1e-10);
  }
}

TEST_F(JumpTest, PartialSquatSamplesTheSameCurveWithoutExceedingFreeFall)
{
  p.preload_max_time = .1;
  p.preload_speed = .20;
  p.launch_theta_bias = 0.;
  fsm.configure(p);
  cmd.request = true;
  s.length.setConstant(.1365);  // 10 mm above the 95% stroke threshold, hence 50 ms.
  tick(50);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  EXPECT_NEAR(out.length_ref.mean(), .1365 - .0165 * .34375, 1.e-12);
  EXPECT_NEAR(fsm.dlengthRef().mean(), -.0165 * 1.25 / .1, 1.e-12);
  tick();
  EXPECT_EQ(out.phase, JumpPhase::DRIVE);

  fsm.reset(false);
  p.preload_max_time = .02;
  fsm.configure(p);
  s.length.setConstant(.17);
  tick(1, false);
  EXPECT_NEAR(compute().motor_force.mean() + springs.mean(), 125. * 2. * .05 * .05, 1.e-10);
}

TEST_F(JumpTest, UnloadBeginsAtEachLegsAllocatedForceIncludingItsSpring)
{
  p.drive_momentum_gain = 0.;
  p.drive_rate_target = p.drive_pitch_target = 0.;
  p.thrust_force = 550.;
  fsm.configure(p);
  enterDrive();
  J[0] << -.15, .15, .5, .5;
  J[1] = J[0];
  springs << 45., 80.;
  cmd.leg_dq << 11., 11., 0., 0.;
  tick(20);
  const auto drive = compute();
  ASSERT_NEAR(drive.motor_force[LEFT], 30. / .15, 1.e-10);
  ASSERT_NEAR(drive.motor_force[RIGHT], 46. / .15, 1.e-10);
  // Give the allocator slack on the first release tick to make a stale 550 N request visible.
  J[0] << -.05, .05, .5, .5;
  J[1] = J[0];
  cmd.leg_dq.setZero();
  const Eigen::Vector2d last_total = drive.motor_force + springs;
  springs << 60., 65.;
  s.length.setConstant(p.thrust_length);
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);
  EXPECT_TRUE((compute().motor_force + springs).isApprox(last_total, 1.e-10));
}

TEST_F(JumpTest, DriveWheelsRespondToLegMomentumAtIdenticalBodyPitch)
{
  enterDrive();
  s.length.setConstant(.22);
  s.x[BODY_PITCH] = p.drive_pitch_target;
  s.x[BODY_RATE] = p.drive_rate_target;
  s.x[THETA_L] = s.x[THETA_R] = fsm.thetaRef().mean();
  cmd.filtered_world_rate.setConstant(1.2);
  const double inertia = (model.mw + .25 * model.legs[LEFT].mass) * .22 * .22;
  const double extra = p.drive_momentum_gain * .06 / .28 * inertia * 1.2;
  EXPECT_NEAR(compute().tw.mean(), .9 * 1.2 + extra, 1.e-10);
  cmd.filtered_world_rate.setConstant(-1.2);
  EXPECT_NEAR(compute().tw.mean(), -.9 * 1.2 - extra, 1.e-10);
  cmd.filtered_world_rate << 1.2, -1.2;
  EXPECT_NEAR(compute().tw.mean(), 0., 1.e-10);
}

TEST_F(JumpTest, RatePreviewAndOppositeLegErrorsRequireActiveCorrection)
{
  p.preload_max_time = .100;
  p.launch_theta_bias = 0.;
  fsm.configure(p);
  cmd.filtered_world_rate << .9, -.9;
  cmd.request = true;
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  fsm.reset(false);
  cmd.filtered_world_rate.setZero();
  s.x[THETA_L] = .06;
  s.x[THETA_R] = -.06;
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::PRELOAD);
  EXPECT_NEAR(fsm.thetaRef().mean(), 0., 1e-12);
  EXPECT_NEAR(out.v_ref, 0., 1e-12);
}

TEST_F(JumpTest, NoStrokeAtDeadlineCancelsInsteadOfEnteringAnEmptyDrive)
{
  s.length.setConstant(p.thrust_length);
  cmd.request = true;
  tick(41);
  EXPECT_EQ(out.phase, JumpPhase::LANDING);
  EXPECT_FALSE(out.was_air);
  s.length.setConstant(.12);
  tick(300);
  EXPECT_EQ(out.phase, JumpPhase::IDLE);
}

TEST_F(JumpTest, RetractionUnloadCannotEndDriveBeforeSupportBuilds)
{
  cmd.request = true;
  tick(40);
  // The left leg is still in confirmed CONTACT, with low force from the preceding squat.
  auto& left = s.contact.legs[LEFT];
  left.contact_candidate = false;
  left.airborne_candidate = true;
  tick(7);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  left.airborne_candidate = false;
  tick(2);
  left.contact_candidate = true;
  tick(10);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  left.contact_candidate = false;
  left.airborne_candidate = true;
  tick();
  EXPECT_EQ(out.phase, JumpPhase::AIRBORNE);
  EXPECT_FALSE(out.was_air);
}

TEST_F(JumpTest, PreRampSupportDoesNotArmAnInheritedUnload)
{
  enterDrive();
  tick(11);
  auto& left = s.contact.legs[LEFT];
  left.contact_candidate = false;
  left.airborne_candidate = true;
  tick(8);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  contact(ContactState::CONTACT);
  tick();
  left.contact_candidate = false;
  left.airborne_candidate = true;
  tick();
  EXPECT_EQ(out.phase, JumpPhase::AIRBORNE);
}

TEST_F(JumpTest, ConfirmedUnilateralLossBeforeLoadingCancelsFromMeasuredLength)
{
  cmd.request = true;
  tick(40);
  s.contact.legs[RIGHT].contact_candidate = false;
  tick(9);
  ASSERT_EQ(out.phase, JumpPhase::DRIVE);
  s.length << .142, .145;
  s.contact.legs[RIGHT].state = ContactState::AIRBORNE;
  s.contact.legs[RIGHT].airborne_candidate = true;
  tick();
  ASSERT_EQ(out.phase, JumpPhase::LANDING);
  EXPECT_FALSE(out.was_air);
  EXPECT_TRUE(out.length_ref.isApprox(s.length, 1e-12));
  contact(ContactState::CONTACT);
  tick(300);
  EXPECT_EQ(out.phase, JumpPhase::IDLE);
}

TEST_F(JumpTest, ConfirmedFlightAndLoadedUnloadStillReleaseImmediately)
{
  enterDrive();
  tick(16);
  s.contact.legs[LEFT].contact_candidate = false;
  s.contact.legs[LEFT].airborne_candidate = true;
  tick();
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);

  fsm.reset(false);
  contact(ContactState::CONTACT);
  s.contact.legs[LEFT].contact_candidate = false;
  enterDrive();
  contact(ContactState::AIRBORNE);
  tick();
  EXPECT_EQ(out.phase, JumpPhase::AIRBORNE);
  tick(25);
  EXPECT_TRUE(out.was_air);
}

TEST_F(JumpTest, DriveRejectsCommonLqrKickAndUsesSagittalMomentumBeforeSaturation)
{
  enterDrive();

  // The full ground LQR contributes only the yaw differential.
  lqr_u << 3.58, 3.58, 0.0, 0.0;
  s.x[BODY_PITCH] = 0.12;
  s.x[BODY_RATE] = 1.0;
  s.x[THETA_L] = fsm.thetaRef()[LEFT];
  s.x[THETA_R] = fsm.thetaRef()[RIGHT];
  cmd.filtered_world_rate.setZero();
  s.x[V] = cmd.velocity;
  const auto pitched = compute();
  const double omega = p.drive_kp / p.drive_kd;
  const double gain = p.drive_momentum_gain * model.Rw / (s.length.mean() + model.Rw);
  const double body = .5 * model.Ib * (1. - p.drive_rate_target + omega * (.12 - p.drive_pitch_target));
  EXPECT_NEAR(pitched.tw[0], gain * body, 1.e-12);
  EXPECT_NEAR(pitched.tw[1], gain * body, 1.e-12);
  lqr_u.setZero();
  cmd.filtered_world_rate.setConstant(1.);
  const double leg = (model.mw + .25 * model.legs[LEFT].mass) * .12 * .12;
  EXPECT_NEAR(compute().tw.mean(), .9 + gain * (body + leg), 1.e-12);
  cmd.filtered_world_rate.setZero();
  s.x[BODY_PITCH] = p.drive_pitch_target;
  s.x[BODY_RATE] = p.drive_rate_target;

  // Pure yaw differential + backward leg lean pulls wheels backward while preserving bounded yaw diff within +/-3.0 Nm.
  lqr_u << 2.0, -2.0, 0.0, 0.0;
  s.x[THETA_L] = s.x[THETA_R] = -0.15;
  const auto yaw_and_lean = compute();
  EXPECT_LT(0.5 * (yaw_and_lean.tw[0] + yaw_and_lean.tw[1]), 0.0);
  EXPECT_NEAR(yaw_and_lean.tw[0] - yaw_and_lean.tw[1], 1.6, 1e-9);
  EXPECT_LE(yaw_and_lean.tw.cwiseAbs().maxCoeff(), 3.0 + 1e-9);

  // Extreme leg excursion clamps cleanly at +/-3.0 Nm.
  lqr_u.setZero();
  s.x[THETA_L] = s.x[THETA_R] = -0.35;
  const auto clamped_tw = compute();
  EXPECT_DOUBLE_EQ(clamped_tw.tw[0], -3.0);
  EXPECT_DOUBLE_EQ(clamped_tw.tw[1], -3.0);
}

TEST_F(JumpTest, AirborneContinuouslyRegulatesWorldAngleDuringTuck)
{
  p.air_theta = 0.0;
  p.air_theta_kp = 8.0;
  fsm.configure(p);
  enterAirborne();
  tick(35);  // Clear initial DRIVE Tp slew while still in TUCK (!air_extending_).

  // During TUCK, forward leg excursion (-0.30 rad) immediately receives restoring swing torque without freezing.
  cmd.mech_angle.setConstant(-0.30);
  s.x[THETA_L] = s.x[THETA_R] = -.30;
  s.x[BODY_RATE] = 0.0;
  cmd.filtered_world_rate.setZero();
  tick(30);  // Let 100 Nm/s air Tp slew settle to +2.40 Nm while still inside TUCK (air_time = 65 ms < 135 ms).
  const auto tuck_out = compute();
  EXPECT_NEAR(tuck_out.tp[0], 2.40, 1e-9);
  EXPECT_NEAR(tuck_out.tp[1], 2.40, 1e-9);
}

TEST_F(JumpTest, ExtendPhaseContactCandidateTriggersLandingImmediately)
{
  enterAirborne();
  // During TUCK (air_time < air_extend_start = 0.135 s), unconfirmed contact_candidate must not trigger LANDING.
  for (int i = 0; i < 100; ++i)
  {
    contact(ContactState::AIRBORNE, false, true);
    tick();
    EXPECT_EQ(out.phase, JumpPhase::AIRBORNE);
  }

  // Advance past air_extend_start into extension; still airborne with no contact candidate.
  contact(ContactState::AIRBORNE);
  tick(40);
  ASSERT_EQ(out.phase, JumpPhase::AIRBORNE);

  // Single-leg contact_candidate during extension immediately enters LANDING without dwell delay.
  s.contact.legs[0].contact_candidate = true;
  tick();
  EXPECT_EQ(out.phase, JumpPhase::LANDING);
  EXPECT_TRUE(out.entered_landing);
  EXPECT_TRUE(out.was_air);
}

TEST_F(JumpTest, LandingHoldProtectsPitchAndBlendsLqrTpSmoothly)
{
  enterAirborne();
  tick(60);

  // Tail-down touchdown with extreme positive LQR hip demand (+12 Nm) must keep wheel torque active
  // while initially protecting body pitch instead of slamming the tail downward.
  s.x[BODY_PITCH] = -0.10;
  s.x[BODY_RATE] = -0.5;
  lqr_u << -3.58, -3.58, 12.0, 12.0;
  contact(ContactState::CONTACT);
  tick(1, false);
  ASSERT_EQ(out.phase, JumpPhase::LANDING);

  const auto first_out = compute();
  EXPECT_DOUBLE_EQ(first_out.tw[0], -3.58);
  EXPECT_DOUBLE_EQ(first_out.tw[1], -3.58);
  EXPECT_LT(first_out.tp[0], 0.0);
  EXPECT_LT(first_out.tp[1], 0.0);

  tick(10);
  const auto early_hold_out = compute();
  EXPECT_LT(early_hold_out.tp[0], 0.0);
  EXPECT_LT(early_hold_out.tp[1], 0.0);

  // After landing_hold (50 ms) and Tp slew settle, hip torque blends smoothly to full positive LQR authority.
  tick(90);
  ASSERT_EQ(out.phase, JumpPhase::LANDING);
  const auto handed_off = compute();
  EXPECT_GT(handed_off.tp[0], 8.0);
  EXPECT_GT(handed_off.tp[1], 8.0);
}

VelocityKalmanFilter::Input velocityInput()
{
  VelocityKalmanFilter::Input x;
  x.rotation_world_base.setIdentity();
  x.yaw = x.yaw_rate = 0.;
  x.specific_force_base << 0., 0., 9.81;
  x.angular_velocity_base.setZero();
  x.imu_position_base.setZero();
  x.wheel_midpoint_base.setZero();
  x.wheel_midpoint_rate_base.setZero();
  x.kinematic_velocity = .1;
  x.dt = .001;
  return x;
}

TEST(VelocitySelectionTest, AirSpinningWheelsCannotInitializeAbsoluteVelocity)
{
  VelocityKalmanFilter kf;
  auto x = velocityInput();
  VelocityKalmanFilter::Output out;
  x.use_velocity = false;
  x.kinematic_velocity = 50.;
  for (int i = 0; i < 50; ++i)
    kf.update(x, out);
  EXPECT_FALSE(out.valid);
  EXPECT_DOUBLE_EQ(out.velocity, 0.);
}

TEST(VelocitySelectionTest, FlightUsesAccelerationScalarUpdateWithoutWheelPull)
{
  VelocityKalmanFilter kf;
  auto x = velocityInput();
  VelocityKalmanFilter::Output out;
  kf.update(x, out);
  ASSERT_TRUE(out.valid);
  x.use_velocity = false;
  x.kinematic_velocity = 50.;
  x.specific_force_base.x() = 1.;
  for (int i = 0; i < 100; ++i)
    kf.update(x, out);
  EXPECT_TRUE(out.valid);
  EXPECT_GT(out.velocity, .17);
  EXPECT_LT(out.velocity, .22);
}

TEST(VelocitySelectionTest, MissingImuHasFinitePredictionValidityAndResetDropsHistory)
{
  VelocityKalmanFilter kf;
  auto x = velocityInput();
  VelocityKalmanFilter::Output out;
  kf.update(x, out);
  x.use_velocity = x.use_acceleration = false;
  for (int i = 0; i < 20; ++i)
    kf.update(x, out);
  EXPECT_TRUE(out.valid);
  for (int i = 0; i < 60; ++i)
    kf.update(x, out);
  EXPECT_FALSE(out.valid);
  kf.reset();
  kf.update(x, out);
  EXPECT_FALSE(out.valid);
  EXPECT_DOUBLE_EQ(out.velocity, 0.);
}
}  // namespace

int main(int argc, char** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
