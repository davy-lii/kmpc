#include <cmath>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "kmpc/collision_query.hpp"
#include "kmpc/self_collision.hpp"
#include "kmpc/collision_send_gate.hpp"
#include "kmpc/config.hpp"
#include "kmpc/kinematics.hpp"
#include "kmpc/test_fixture.hpp"
#include "kmpc/time_parameterizer.hpp"
#include "kmpc/trajectory_package.hpp"
#include "kmpc/v2_execution_state.hpp"

namespace {

kmpc::Kinematics& robot() {
  static kmpc::Kinematics kin(
      std::string(KMPC_URDF_DIR) + "/Light-duty wheeled robot.urdf");
  return kin;
}

kmpc::Config config() {
  const std::string dir(KMPC_CONFIG_DIR);
  return kmpc::Config::load(dir + "/joint_limits.yaml", dir + "/kmpc_params.yaml");
}

}  // namespace

TEST(CollisionBrake, V2ProgressMonotoneWhenBraking) {
  kmpc::V2ExecutionState exec;
  exec.adopt(1, 2, 3, 0.0);
  const double s0 = exec.exec_s();
  (void)exec.advance(0.1, false, false, 1.0, 0.0);
  EXPECT_NEAR(exec.exec_s(), s0, 1e-12);
  (void)exec.advance(0.2, false, false, 1.0, 0.25);
  EXPECT_GT(exec.exec_s(), s0);
  EXPECT_LT(exec.exec_s(), 0.2);
}

TEST(CollisionBrake, CollisionLockSurvivesAdopt) {
  kmpc::V2ExecutionState exec;
  exec.adopt(1, 2, 3, 0.0);
  exec.latch_collision_stop("self_collision_protect_stop");
  EXPECT_TRUE(exec.collision_locked());
  exec.adopt(9, 9, 9, 1.0);
  EXPECT_TRUE(exec.collision_locked());
  exec.clear_collision_lock();
  EXPECT_FALSE(exec.collision_locked());
}

TEST(CollisionBrake, RetreatDoesNotForceLimiting) {
  const kmpc::Config cfg = config();
  kmpc::Vec18 q = kmpc::test_fixture_q0();
  kmpc::Vec18 qdot = kmpc::Vec18::Zero();
  qdot[4] = -0.02;
  const kmpc::CollisionStateQuery rep =
      kmpc::check_state(robot(), cfg.collision, q, &qdot, 0.004);
  kmpc::CollisionSendGate gate;
  kmpc::TrajectoryPackage pkg;
  gate.update_before_send(robot(), cfg.collision, kmpc::CollisionBrakeParams{},
                          pkg, 0.0, q, qdot);
  EXPECT_NE(gate.mode(), kmpc::CollisionSendMode::Braking);
  EXPECT_NEAR(gate.progress_scale(), 1.0, 1e-6);
}

TEST(CollisionBrake, TimeLawSlowsWhenSamplesApproachTorso) {
  const kmpc::Config cfg = config();
  kmpc::JointCurve samples;
  kmpc::Vec18 q0 = kmpc::test_fixture_q0();
  kmpc::Vec18 q1 = q0;
  q1[11] += 0.08;
  q1[12] -= 0.12;
  q1[14] -= 0.10;
  samples.push_back(q0);
  samples.push_back(q1);
  const kmpc::MotionConstraintPolicy policy =
      kmpc::policy_from_config(cfg, 0.3);
  kmpc::TimeParameterizer tp;
  const kmpc::TimeLawTable base =
      tp.compute(samples, policy, {}, nullptr, nullptr, nullptr);
  const kmpc::TimeLawTable slowed = tp.compute(
      samples, policy, {}, &robot(), &cfg.collision, nullptr);
  ASSERT_TRUE(base.ok);
  ASSERT_TRUE(slowed.ok);
  EXPECT_GE(slowed.duration_s, base.duration_s - 1e-6);
}

TEST(CollisionBrake, InsideStopLocksAtZeroVelocity) {
  const kmpc::Config cfg = config();
  kmpc::Vec18 q = kmpc::test_fixture_q0();
  q[0] = 0.072;
  q[1] = -0.657;
  q[2] = 0.850;
  q[3] = 0.010;
  q[11] = 1.543;
  q[12] = -1.188;
  q[13] = 0.033;
  q[14] = -1.033;
  q[15] = 0.581;
  q[16] = -0.948;
  q[17] = 0.973;
  const kmpc::CollisionStateQuery rep =
      kmpc::check_state(robot(), cfg.collision, q, nullptr, 0.004);
  ASSERT_STREQ(rep.reason, "inside_d_stop");
  kmpc::CollisionSendGate gate;
  kmpc::TrajectoryPackage pkg;
  const kmpc::Vec18 zero = kmpc::Vec18::Zero();
  gate.update_before_send(robot(), cfg.collision, kmpc::CollisionBrakeParams{},
                          pkg, 0.0, q, zero);
  EXPECT_TRUE(gate.locked());
  EXPECT_NEAR(gate.progress_scale(), 0.0, 1e-9);
}

TEST(CollisionBrake, ClosingRateMatchesFiniteDifferenceSign) {
  const kmpc::Config cfg = config();
  kmpc::Vec18 q0 = kmpc::test_fixture_q0();
  kmpc::SelfCollision guard(robot(), cfg.collision);
  kmpc::Vec18 q = q0;
  q[0] = 0.072;
  q[1] = -0.657;
  q[2] = 0.850;
  q[3] = 0.010;
  q[11] = 1.543;
  q[12] = -1.188;
  q[13] = 0.033;
  q[14] = -1.033;
  q[15] = 0.581;
  q[16] = -0.948;
  q[17] = 0.973;
  const kmpc::Vec18 path = q - q0;
  const kmpc::Vec18 vel = path * 0.1;
  const kmpc::Vec18 retreat = -vel;
  constexpr double eps = 1e-4;
  for (int k = 0; k <= 1000; ++k) {
    const kmpc::Vec18 at = q0 + (static_cast<double>(k) * 0.001) * path;
    const kmpc::CollisionReport before =
        guard.measure(at - eps * vel, 0.004, nullptr);
    const kmpc::CollisionReport after =
        guard.measure(at + eps * vel, 0.004, nullptr);
  if (before.closest != after.closest || after.min_gap >= before.min_gap) {
      continue;
    }
    const kmpc::CollisionReport closer = guard.measure(at, 0.004, &vel);
    if (closer.min_gap < 0.047 || closer.min_gap > 0.055) {
      continue;
    }
    const kmpc::CollisionReport retreat_rep =
        guard.measure(at, 0.004, &retreat);
    const double fd = (after.min_gap - before.min_gap) / (2.0 * eps);
    EXPECT_LT(fd, -1e-3);
    EXPECT_GT(closer.pair_closing_mps, 1e-3);
    EXPECT_LT(retreat_rep.pair_closing_mps, -1e-3);
    EXPECT_NEAR(closer.pair_closing_mps, -fd, 0.08);
    kmpc::CollisionSendGate close_gate;
    kmpc::CollisionSendGate retreat_gate;
    kmpc::TrajectoryPackage pkg;
    close_gate.update_before_send(robot(), cfg.collision,
                                  kmpc::CollisionBrakeParams{}, pkg, 0.0, at,
                                  vel);
    retreat_gate.update_before_send(robot(), cfg.collision,
                                    kmpc::CollisionBrakeParams{}, pkg, 0.0, at,
                                    retreat);
    EXPECT_LT(close_gate.progress_scale(), retreat_gate.progress_scale());
    EXPECT_NEAR(retreat_gate.progress_scale(), 1.0, 1e-3);
    return;
  }
  GTEST_SKIP() << "no closing sample in sweep";
}

TEST(CollisionBrake, FoldedPoseFailsCurveCheck) {
  const kmpc::Config cfg = config();
  kmpc::SelfCollision guard(robot(), cfg.collision);
  kmpc::Vec18 q = kmpc::test_fixture_q0();
  q[0] = 0.072;
  q[1] = -0.657;
  q[2] = 0.850;
  q[3] = 0.010;
  q[11] = 1.543;
  q[12] = -1.188;
  q[13] = 0.033;
  q[14] = -1.033;
  q[15] = 0.581;
  q[16] = -0.948;
  q[17] = 0.973;
  const kmpc::CollisionReport rep = guard.measure(q, cfg.params.dt);
  ASSERT_LT(rep.min_gap, cfg.collision.d_stop)
      << rep.closest << " gap_m=" << rep.min_gap
      << " wrist_slack_rad=" << rep.wrist_slack;
  ASSERT_TRUE(rep.inside_stop);
  kmpc::JointCurve samples{q};
  double min_gap = 0.0;
  std::string fault;
  EXPECT_FALSE(kmpc::curve_samples_clear(samples, robot(), cfg.collision, &min_gap,
                                         nullptr, &fault));
  EXPECT_LT(min_gap, cfg.collision.d_stop);
}