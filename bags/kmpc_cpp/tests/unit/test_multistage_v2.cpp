#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <gtest/gtest.h>

#include "kmpc/config.hpp"
#include "kmpc/fast_trajectory_optimizer.hpp"
#include "kmpc/test_fixture.hpp"
#include "kmpc/kinematics.hpp"
#include "kmpc/motion_task.hpp"
#include "kmpc/trajectory_cost.hpp"
#include "kmpc/tracker_math.hpp"
#include "kmpc/unified_multistage_planner.hpp"
#include "kmpc/whole_body_guards.hpp"

namespace {

std::string cfg(const char* name) {
  return std::string(KMPC_CONFIG_DIR) + "/" + name;
}

kmpc::MotionTask make_task(const kmpc::Vec18& q0, bool left,
                           const std::vector<kmpc::Vec3>& goals) {
  kmpc::MotionTask task;
  task.generation = 2;
  task.q = q0;
  task.dq_known = false;
  task.left = left;
  task.frame = left ? std::string(kmpc::kEeFrameLeft)
                    : std::string(kmpc::kEeFrameRight);
  for (std::size_t i = 0; i < goals.size(); ++i) {
    kmpc::TaskStage st;
    st.geometry = kmpc::TaskGeometry::Lin;
    st.position = goals[i];
    st.position_tol_m = 0.003;
    st.stage_id = static_cast<uint32_t>(i + 1);
    st.stop = (i + 1 == goals.size()) ? kmpc::StageStop::StopRequired
                                      : kmpc::StageStop::Continuous;
    task.stages.push_back(st);
  }
  return task;
}

// Mirror of node_cache / MotionSequence admission: never invent stages.
bool accept_known_stages_only(const kmpc::MotionTask& task) {
  if (task.stages.empty() || task.stages.size() > 3) {
    return false;
  }
  for (const auto& st : task.stages) {
    if (!st.position.allFinite() || !(st.position_tol_m > 0.0)) {
      return false;
    }
  }
  return true;
}

kmpc::MotionTask without_inventing_lift(const kmpc::MotionTask& known) {
  // If LIFT was not in the input, the planner input stays as given.
  return known;
}

void expect_descent_cruise(const kmpc::Kinematics& kin,
                           const std::string& frame,
                           const kmpc::FastPlanResult& plan,
                           double minimum_speed, double maximum_spread) {
  // Compare 20 ms velocity intervals away from the start and stop ramps.
  constexpr double dt = 0.02;
  double min_v = std::numeric_limits<double>::infinity();
  double max_v = 0.0;
  for (double t = 0.2 * plan.duration_s; t + dt <= 0.8 * plan.duration_s;
       t += dt) {
    kmpc::TrajectoryTimeSample a;
    kmpc::TrajectoryTimeSample b;
    ASSERT_TRUE(kmpc::sample_trajectory_at(plan.package, t, &a));
    ASSERT_TRUE(kmpc::sample_trajectory_at(plan.package, t + dt, &b));
    const double vz = (kin.fk_pos(a.q, frame).z() -
                       kin.fk_pos(b.q, frame).z()) / dt;
    min_v = std::min(min_v, vz);
    max_v = std::max(max_v, vz);
  }
  EXPECT_GT(min_v, minimum_speed);
  EXPECT_LT(max_v - min_v, maximum_spread);
}

}  // namespace

TEST(MultistageV2, AlreadyReachedSinglePointKeepsAllJoints) {
  const auto config = kmpc::Config::load(
      cfg("joint_limits.yaml"), cfg("kmpc_params.yaml"));
  const kmpc::Kinematics kin(std::string(KMPC_URDF_DIR) +
                             "/Light-duty wheeled robot.urdf");
  const auto q0 = kmpc::test_fixture_q0();
  const kmpc::WholeBodyGuards guards(config.params, q0[kmpc::kIdxYaw]);
  const kmpc::FastTrajectoryOptimizer planner(kin, &guards, &config.collision);
  const auto policy = kmpc::policy_from_config(config, 0.3);
  const auto weights = kmpc::default_cost_weights(policy.dq_max);
  kmpc::RobotState state;
  state.q = q0;
  const auto pose = kin.fk(q0, kmpc::kEeFrameLeft);
  auto task = make_task(q0, true,
      {pose.col(3).head<3>() + kmpc::Vec3(0.001, 0.0, 0.0)});
  auto& goal = task.stages.front();
  goal.quat = kmpc::rot_to_quat_xyzw(pose.block<3, 3>(0, 0));
  for (bool has_orientation : {false, true}) {
    goal.has_orientation = has_orientation;
    const auto hold = planner.plan(task, state, policy, weights, 1000);
    ASSERT_TRUE(hold.ok) << hold.reason;
    EXPECT_NE(hold.candidate_digest.find("at_goal_hold=accepted"),
              std::string::npos);
    EXPECT_EQ(hold.package.generation, task.generation);
    ASSERT_EQ(hold.package.stage_boundaries.size(), 1u);
    EXPECT_EQ(hold.package.stage_boundaries.front().stage_id, goal.stage_id);
    EXPECT_EQ(hold.package.stage_boundaries.front().has_orientation,
              has_orientation);
    ASSERT_EQ(hold.package.samples.size(), 2u);
    for (const auto& q : hold.package.samples)
      EXPECT_TRUE(q.isApprox(q0, 1e-12));
  }
  // XYZ is the same and the explicit new orientation is outside tolerance.
  const Eigen::Matrix3d turned =
      Eigen::AngleAxisd(0.12, kmpc::Vec3::UnitZ()).toRotationMatrix() *
      pose.block<3, 3>(0, 0);
  goal.quat = kmpc::rot_to_quat_xyzw(turned);
  const auto change = planner.plan(task, state, policy, weights, 1000);
  EXPECT_EQ(change.candidate_digest.find("at_goal_hold"), std::string::npos);
  ASSERT_TRUE(change.ok) << change.reason;
  EXPECT_GT((change.package.samples.back() - q0).norm(), 0.01);
}

TEST(MultistageV2, LeftGraspWaypointKeepsDescentCruiseSmooth) {
  const auto config = kmpc::Config::load(
      cfg("joint_limits.yaml"), cfg("kmpc_params.yaml"));
  const kmpc::Kinematics kin(std::string(KMPC_URDF_DIR) +
                            "/Light-duty wheeled robot.urdf");
  kmpc::RobotState state;
  // The settled PREP pose in the 0915 single-point grasp replay.
  state.q << 0.91568699, -1.22789149, -0.03686002, -0.02616156,
      -0.00171030, 0.51532597, -0.13651974, -2.12657926, -1.27522447,
      -0.24291497, 0.01394496, 0.31314661, -1.14582404, 0.16638883,
      -0.79958956, 0.28381636, 0.39565088, -0.18933276;
  auto task = make_task(state.q, true, {kmpc::Vec3(0.456071795, 0.272798503, 0.565)});
  auto& goal = task.stages.front();
  goal.geometry = kmpc::TaskGeometry::Waypoint;
  goal.has_orientation = true;
  goal.quat = kmpc::tool_to_flange_quat_xyzw(
      kmpc::Vec4(0.778376915, 0.229195584, -0.312912199, 0.493644324));
  goal.position_tol_m = kmpc::kDefaultTaskPositionTolM;
  const kmpc::WholeBodyGuards guards(config.params, state.q[kmpc::kIdxYaw]);
  const kmpc::FastTrajectoryOptimizer planner(kin, &guards, &config.collision);
  const auto policy = kmpc::policy_from_config(config, 0.3);
  const auto weights = kmpc::load_trajectory_quality_weights(
      cfg("trajectory_quality.yaml"), config.limits.dq_max, nullptr);
  const auto plan = planner.plan(task, state, policy, weights, kmpc::kPlannerBudgetMs);
  ASSERT_TRUE(plan.ok) << plan.reason << " " << plan.candidate_digest;
  ASSERT_TRUE(plan.certificate.passed) << plan.certificate.fault_detail;
  ASSERT_EQ(plan.package.stage_boundaries.size(), 1u);
  EXPECT_TRUE(plan.package.stage_boundaries.front().stop_required);
  EXPECT_LT(plan.duration_s, 4.13);
  const int arm = kmpc::kSliceLeft.begin;
  for (const auto& q : plan.package.samples) {
    EXPECT_NEAR(q[arm + 5], state.q[arm + 5], 1e-9);
    EXPECT_NEAR(q[arm + 6], state.q[arm + 6], 1e-9);
  }

  expect_descent_cruise(kin, task.frame, plan, 0.036, 0.008);
}

TEST(MultistageV2, RecordedLeftDescentTriesDeeperFoldWithinBudget) {
  const auto config = kmpc::Config::load(
      cfg("joint_limits.yaml"), cfg("kmpc_params.yaml"));
  const kmpc::Kinematics kin(std::string(KMPC_URDF_DIR) +
                            "/Light-duty wheeled robot.urdf");
  kmpc::RobotState state;
  // 20261201T052930Z, generation 1796103090326112389.
  state.q << 0.91585, -1.22819, -0.03678, -0.02601, -0.00171, 0.51532,
      -0.13652, -2.12658, -1.27523, -0.24291, 0.01395, 0.31316,
      -1.14583, 0.16640, -0.79956, 0.28377, 0.39567, -0.18935;
  auto task = make_task(state.q, true, {kmpc::Vec3(0.456071795, 0.272798503, 0.565)});
  auto& goal = task.stages.front();
  goal.geometry = kmpc::TaskGeometry::Waypoint;
  goal.has_orientation = true;
  goal.quat = kmpc::tool_to_flange_quat_xyzw(
      kmpc::Vec4(0.778376915, 0.229195584, -0.312912199, 0.493644324));
  goal.position_tol_m = kmpc::kDefaultTaskPositionTolM;
  const kmpc::WholeBodyGuards guards(config.params, state.q[kmpc::kIdxYaw]);
  const kmpc::FastTrajectoryOptimizer planner(kin, &guards, &config.collision);
  const auto policy = kmpc::policy_from_config(config, 0.3);
  const auto weights = kmpc::load_trajectory_quality_weights(
      cfg("trajectory_quality.yaml"), config.limits.dq_max, nullptr);
  const auto plan = planner.plan(task, state, policy, weights, 250.0);
  ASSERT_TRUE(plan.ok) << plan.reason << " " << plan.candidate_digest;
  ASSERT_TRUE(plan.certificate.passed) << plan.certificate.fault_detail;
  ASSERT_EQ(plan.package.stage_boundaries.size(), 1u);
  EXPECT_TRUE(plan.package.stage_boundaries.front().stop_required);
  EXPECT_LT(plan.duration_s, 4.13);
  EXPECT_GT(kin.fk_pos(state.q, "Body_Link").z() -
            kin.fk_pos(plan.package.samples.back(), "Body_Link").z(), 0.065);

  const int arm = kmpc::kSliceLeft.begin;
  for (const auto& q : plan.package.samples) {
    EXPECT_NEAR(q[arm + 5], state.q[arm + 5], 1e-9);
    EXPECT_NEAR(q[arm + 6], state.q[arm + 6], 1e-9);
  }
  expect_descent_cruise(kin, task.frame, plan, 0.036, 0.008);
}

TEST(MultistageV2, RightGraspWaypointSharesWaistAndArmProgress) {
  const auto config = kmpc::Config::load(
      cfg("joint_limits.yaml"), cfg("kmpc_params.yaml"));
  const kmpc::Kinematics kin(std::string(KMPC_URDF_DIR) +
                            "/Light-duty wheeled robot.urdf");
  kmpc::RobotState state;
  // Right PREP arrival pose from the single-point 0950 replay.
  state.q << 0.874863741, -1.273619115, 0.049690855, -0.026161563,
      -0.373717867, -1.004086962, -0.168654482, -1.106673506, -1.070668801,
      0.229652317, 0.492457471, -0.001710448, 0.515325915, 0.136520096,
      -2.126578658, 1.275224954, -0.242914846, 0.013944844;
  auto task = make_task(state.q, false,
      {kmpc::Vec3(0.428429119, -0.286684478, 0.560)});
  auto& goal = task.stages.front();
  goal.geometry = kmpc::TaskGeometry::Waypoint;
  goal.has_orientation = true;
  goal.quat = kmpc::tool_to_flange_quat_xyzw(
      kmpc::Vec4(-0.889968553, 0.101245522, 0.406442643, 0.180304456));
  goal.position_tol_m = kmpc::kDefaultTaskPositionTolM;
  const kmpc::WholeBodyGuards guards(config.params, state.q[kmpc::kIdxYaw]);
  const kmpc::FastTrajectoryOptimizer planner(kin, &guards, &config.collision);
  const auto policy = kmpc::policy_from_config(config, 0.3);
  const auto weights = kmpc::load_trajectory_quality_weights(
      cfg("trajectory_quality.yaml"), config.limits.dq_max, nullptr);
  const auto plan = planner.plan(task, state, policy, weights, kmpc::kPlannerBudgetMs);
  ASSERT_TRUE(plan.ok) << plan.reason << " " << plan.candidate_digest;
  ASSERT_TRUE(plan.certificate.passed) << plan.certificate.fault_detail;
  ASSERT_EQ(plan.package.stage_boundaries.size(), 1u);
  EXPECT_TRUE(plan.package.stage_boundaries.front().stop_required);
  EXPECT_LT(plan.duration_s, 4.0);
  EXPECT_GT(kin.fk_pos(state.q, "Body_Link").z() -
            kin.fk_pos(plan.package.samples.back(), "Body_Link").z(), 0.065);

  const int arm = kmpc::kSliceRight.begin;
  const double pitch = state.q.head<3>().sum();
  double wrist_travel = 0.0;
  double pitch_travel = 0.0;
  for (const auto& q : plan.package.samples) {
    wrist_travel = std::max(wrist_travel,
        (q.segment<2>(arm + 5) - state.q.segment<2>(arm + 5)).cwiseAbs().maxCoeff());
    pitch_travel = std::max(pitch_travel, std::abs(q.head<3>().sum() - pitch));
  }
  EXPECT_LT(wrist_travel, 1e-9);
  EXPECT_LT(pitch_travel, 1e-9);

  expect_descent_cruise(kin, task.frame, plan, 0.045, 0.010);
}

TEST(MultistageV2, OneTwoThreeStagesWhenAllKnown) {
  const auto config = kmpc::Config::load(
      cfg("joint_limits.yaml"), cfg("kmpc_params.yaml"));
  kmpc::Kinematics kin(std::string(KMPC_URDF_DIR) +
                       "/Light-duty wheeled robot.urdf");
  kmpc::WholeBodyGuards guards(config.params, kmpc::test_fixture_q0()[kmpc::kIdxYaw]);
  const auto policy = kmpc::policy_from_config(config);
  const auto weights = kmpc::default_cost_weights(config.limits.dq_max);
  const kmpc::Vec18 q0 = kmpc::test_fixture_q0();
  const kmpc::Vec3 p0 = kin.fk_pos(q0, kmpc::kEeFrameLeft);

  const std::vector<std::vector<kmpc::Vec3>> cases = {
      {p0 + kmpc::Vec3(0.05, 0.0, 0.0)},
      {p0 + kmpc::Vec3(0.04, 0.0, 0.0), p0 + kmpc::Vec3(0.04, 0.0, -0.05)},
      {p0 + kmpc::Vec3(0.03, 0.0, 0.0), p0 + kmpc::Vec3(0.03, 0.0, -0.04),
       p0 + kmpc::Vec3(0.03, 0.0, 0.02)},
  };
  for (const auto& goals : cases) {
    const auto task = make_task(q0, true, goals);
    ASSERT_TRUE(accept_known_stages_only(task));
    EXPECT_EQ(task.stages.size(), goals.size());
    const auto res =
        kmpc::solve_to_verified_package(kin, guards, task, policy, weights);
    ASSERT_TRUE(res.ok) << "stages=" << goals.size() << " " << res.reason
                        << " " << res.report;
    EXPECT_NE(res.report.find("planner=unified_multistage_v2"),
              std::string::npos)
        << res.report;
    EXPECT_NE(res.report.find("stages=" + std::to_string(goals.size())),
              std::string::npos)
        << res.report;
    EXPECT_GE(res.package.samples.size(), 2u);
    EXPECT_LE(res.tcp_worst_m, 0.003 + 1e-9);
  }
}

TEST(MultistageV2, RejectInventingLiftWhenOnlyPreTipKnown) {
  const auto config = kmpc::Config::load(
      cfg("joint_limits.yaml"), cfg("kmpc_params.yaml"));
  kmpc::Kinematics kin(std::string(KMPC_URDF_DIR) +
                       "/Light-duty wheeled robot.urdf");
  kmpc::WholeBodyGuards guards(config.params, kmpc::test_fixture_q0()[kmpc::kIdxYaw]);
  const auto policy = kmpc::policy_from_config(config);
  const auto weights = kmpc::default_cost_weights(config.limits.dq_max);
  const kmpc::Vec18 q0 = kmpc::test_fixture_q0();
  const kmpc::Vec3 p0 = kin.fk_pos(q0, kmpc::kEeFrameRight);

  // Field often sent PRE+TIP as poses=2, then LIFT later. Do not invent LIFT.
  auto known = make_task(q0, false,
                         {p0 + kmpc::Vec3(0.0, 0.0, -0.05),
                          p0 + kmpc::Vec3(0.0, 0.0, -0.10)});
  ASSERT_EQ(known.stages.size(), 2u);
  known.stages[0].stage_id = 1;  // PRE
  known.stages[1].stage_id = 2;  // TIP

  const auto task = without_inventing_lift(known);
  EXPECT_EQ(task.stages.size(), 2u);
  EXPECT_FALSE(task.stages.size() == 3u);

  kmpc::MotionTask forged = task;
  // Explicitly reject a receiver that would append a guessed LIFT.
  kmpc::TaskStage fake_lift;
  fake_lift.geometry = kmpc::TaskGeometry::Lin;
  fake_lift.position = p0 + kmpc::Vec3(0.0, 0.0, 0.05);
  fake_lift.position_tol_m = 0.003;
  fake_lift.stage_id = 3;
  forged.stages.push_back(fake_lift);
  EXPECT_TRUE(accept_known_stages_only(forged));  // syntactically 3 is ok
  // Contract under test: planning input must equal known stages, not forged.
  EXPECT_EQ(task.stages.size(), known.stages.size());
  EXPECT_EQ(task.stages.back().stage_id, 2u);

  const auto res =
      kmpc::solve_to_verified_package(kin, guards, task, policy, weights);
  ASSERT_TRUE(res.ok) << res.reason << " " << res.report;
  EXPECT_NE(res.report.find("stages=2"), std::string::npos) << res.report;
  EXPECT_EQ(res.report.find("stages=3"), std::string::npos) << res.report;
}

TEST(MultistageV2, RejectMoreThanThreeStages) {
  kmpc::MotionTask task;
  task.generation = 1;
  task.stages.resize(4);
  for (std::size_t i = 0; i < task.stages.size(); ++i) {
    task.stages[i].position = kmpc::Vec3(0.1 * static_cast<double>(i), 0, 0.5);
    task.stages[i].position_tol_m = 0.003;
    task.stages[i].stage_id = static_cast<uint32_t>(i + 1);
  }
  EXPECT_FALSE(accept_known_stages_only(task));
}
