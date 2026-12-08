#include <cmath>
#include <string>

#include <gtest/gtest.h>

#include "kmpc/config.hpp"
#include "kmpc/kinematics.hpp"
#include "kmpc/self_collision.hpp"
#include "kmpc/test_fixture.hpp"

namespace {

kmpc::Kinematics& robot() {
  static kmpc::Kinematics kin(
      std::string(KMPC_URDF_DIR) + "/Light-duty wheeled robot.urdf");
  return kin;
}

}  // namespace

TEST(SelfCollision, ParallelSegmentsAreOneMeterApart) {
  const kmpc::SegmentClosest seg = kmpc::closest_segments(
      kmpc::Vec3(0.0, 0.0, 0.0), kmpc::Vec3(1.0, 0.0, 0.0),
      kmpc::Vec3(0.0, 1.0, 0.0), kmpc::Vec3(1.0, 1.0, 0.0));
  EXPECT_NEAR(seg.distance, 1.0, 1e-12);
}

TEST(SelfCollision, DamperStopsAtTheBoundaryAndPushesOut) {
  double rhs = 99.0;
  EXPECT_FALSE(kmpc::damper_rhs(0.10, 0.03, 0.10, 0.20, 0.02, 0.004, &rhs));
  EXPECT_TRUE(kmpc::damper_rhs(0.065, 0.03, 0.10, 0.20, 0.02, 0.004, &rhs));
  EXPECT_NEAR(rhs, -0.002, 1e-12);
}

TEST(SelfCollision, YamlLoadsAndFixtureStaysOutsideTheStop) {
  const std::string dir(KMPC_CONFIG_DIR);
  const kmpc::Config cfg = kmpc::Config::load(
      dir + "/joint_limits.yaml", dir + "/kmpc_params.yaml");
  ASSERT_TRUE(cfg.collision.enable);
  kmpc::SelfCollision guard(robot(), cfg.collision);
  const kmpc::Vec18 home = kmpc::test_fixture_q0();
  const kmpc::CollisionReport rep = guard.measure(home, cfg.params.dt);
  EXPECT_GT(rep.min_gap, cfg.collision.d_stop)
      << rep.closest << " gap_m=" << rep.min_gap;
}

TEST(SelfCollision, FoldedLeftArmReachesTheTorsoCapsule) {
  const std::string dir(KMPC_CONFIG_DIR);
  const kmpc::Config cfg = kmpc::Config::load(
      dir + "/joint_limits.yaml", dir + "/kmpc_params.yaml");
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
  EXPECT_LT(rep.min_gap, cfg.collision.d_stop) << rep.closest;
  EXPECT_TRUE(rep.inside_stop) << rep.closest << " gap_m=" << rep.min_gap;
  EXPECT_GT(std::abs(rep.min_gap - rep.wrist_slack), 0.05)
      << "gap_m=" << rep.min_gap << " slack_rad=" << rep.wrist_slack;
}

TEST(SelfCollision, WristAngleLimitDoesNotEnterTheMeterGap) {
  const std::string dir(KMPC_CONFIG_DIR);
  const kmpc::Config cfg = kmpc::Config::load(
      dir + "/joint_limits.yaml", dir + "/kmpc_params.yaml");
  kmpc::SelfCollision guard(robot(), cfg.collision);
  kmpc::Vec18 q = kmpc::test_fixture_q0();
  q[16] = 0.0;
  q[17] = 1.60;
  const kmpc::CollisionReport rep = guard.measure(q, cfg.params.dt);
  EXPECT_TRUE(rep.wrist_limit) << "slack_rad=" << rep.wrist_slack;
  EXPECT_LT(rep.wrist_slack, 0.0);
  EXPECT_GT(std::abs(rep.min_gap - rep.wrist_slack), 0.05)
      << "gap_m=" << rep.min_gap << " slack_rad=" << rep.wrist_slack;
}

TEST(SelfCollision, ClearanceOnlyKeepsTheSameDecisionsWithoutJacobians) {
  const std::string dir(KMPC_CONFIG_DIR);
  const auto cfg = kmpc::Config::load(
      dir + "/joint_limits.yaml", dir + "/kmpc_params.yaml");
  const kmpc::Vec18 home = kmpc::test_fixture_q0();
  kmpc::Vec18 folded = home;
  folded.head<4>() << 0.072, -0.657, 0.850, 0.010;
  folded.tail<7>() << 1.543, -1.188, 0.033, -1.033, 0.581, -0.948, 0.973;
  kmpc::Vec18 wrist = home;
  wrist[16] = 0.0;
  wrist[17] = 1.60;
  kmpc::SelfCollision guard(robot(), cfg.collision);
  for (const auto& pose : {home, folded, wrist}) {
    const auto expected = guard.measure(pose, cfg.params.dt);
    robot().reset_kin_eval_stats();
    const auto actual = guard.measure_clearance(pose, cfg.params.dt);
    EXPECT_DOUBLE_EQ(actual.min_gap, expected.min_gap);
    EXPECT_DOUBLE_EQ(actual.wrist_slack, expected.wrist_slack);
    EXPECT_EQ(actual.closest, expected.closest);
    EXPECT_EQ(actual.wrist_name, expected.wrist_name);
    EXPECT_EQ(actual.inside_stop, expected.inside_stop);
    EXPECT_EQ(actual.wrist_limit, expected.wrist_limit);
    EXPECT_EQ(robot().kin_eval_stats().jac_updates, 0u);
  }
}

// pair_closing_mps > 0 means gap is shrinking (−dq·∂gap/∂q). Old qdot [12],[13] at
// fixture q0 actually opens clearance; rate must match a central difference on gap.
TEST(SelfCollision, ClosingRateAgreesWithFiniteDifference) {
  const std::string dir(KMPC_CONFIG_DIR);
  const kmpc::Config cfg = kmpc::Config::load(
      dir + "/joint_limits.yaml", dir + "/kmpc_params.yaml");
  kmpc::SelfCollision guard(robot(), cfg.collision);
  const kmpc::Vec18 q = kmpc::test_fixture_q0();
  kmpc::Vec18 qdot = kmpc::Vec18::Zero();
  qdot[12] = 0.08;
  qdot[13] = -0.05;
  constexpr double eps = 1e-4;
  const double dt = 0.02;
  const kmpc::CollisionReport before =
      guard.measure(q - eps * qdot, dt, nullptr);
  const kmpc::CollisionReport after = guard.measure(q + eps * qdot, dt, nullptr);
  const double fd_opening_mps = (after.min_gap - before.min_gap) / (2.0 * eps);
  const kmpc::CollisionReport rep = guard.measure(q, dt, &qdot);
  EXPECT_NEAR(rep.pair_closing_mps, -fd_opening_mps, 0.02)
      << rep.closest << " gap_m=" << rep.min_gap
      << " fd_open=" << fd_opening_mps;

  const kmpc::Vec18 qdot_back = -qdot;
  const kmpc::CollisionReport back =
      guard.measure(q, dt, &qdot_back);
  EXPECT_NEAR(back.pair_closing_mps, -rep.pair_closing_mps, 0.02)
      << "reverse motion must flip the closing rate";

  const kmpc::Vec18 qdot0 = kmpc::Vec18::Zero();
  const kmpc::CollisionReport stopped = guard.measure(q, dt, &qdot0);
  EXPECT_NEAR(stopped.pair_closing_mps, 0.0, 1e-9);
  const kmpc::CollisionReport no_rate = guard.measure(q, dt, nullptr);
  EXPECT_NEAR(no_rate.pair_closing_mps, 0.0, 1e-9);
}
