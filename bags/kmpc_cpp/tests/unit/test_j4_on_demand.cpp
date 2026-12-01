// J4 on demand: whole-body coordination while keeping cycle time and room
// for the next task.

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>

#include <gtest/gtest.h>

#include "kmpc/config.hpp"
#include "kmpc/constraint_policy.hpp"
#include "kmpc/fast_trajectory_optimizer.hpp"
#include "kmpc/offline_prep_entry.hpp"
#include "kmpc/kinematics.hpp"
#include "kmpc/motion_task.hpp"
#include "kmpc/trajectory_cost.hpp"
#include "kmpc/test_fixture.hpp"
#include "kmpc/tracker_math.hpp"
#include "kmpc/trajectory_package.hpp"
#include "kmpc/types.hpp"
#include "kmpc/whole_body_guards.hpp"

namespace {

kmpc::Vec18 q_from_deg(const double waist4[4], const double right7[7],
                       const double left7[7]) {
  kmpc::Vec18 q;
  for (int i = 0; i < 4; ++i) {
    q[i] = waist4[i] * kmpc::kPi / 180.0;
  }
  for (int i = 0; i < 7; ++i) {
    q[4 + i] = right7[i] * kmpc::kPi / 180.0;
  }
  for (int i = 0; i < 7; ++i) {
    q[11 + i] = left7[i] * kmpc::kPi / 180.0;
  }
  return q;
}

kmpc::MotionTask make_prep_lin_drop(const kmpc::Vec18& q0, bool left,
                                    const kmpc::Vec3& prep,
                                    const kmpc::Vec3& tip,
                                    const kmpc::Vec4& quat, uint64_t gen) {
  kmpc::MotionTask task;
  task.generation = gen;
  task.q = q0;
  task.left = left;
  task.frame = left ? kmpc::kEeFrameLeft : kmpc::kEeFrameRight;
  kmpc::TaskStage p0;
  p0.geometry = kmpc::TaskGeometry::Ptp;
  p0.position = prep;
  p0.has_orientation = true;
  p0.quat = quat;
  p0.position_tol_m = kmpc::kDefaultTaskPositionTolM;
  p0.orientation_tol_rad = 0.05;
  p0.stage_id = 0;
  p0.stop = kmpc::StageStop::Continuous;
  kmpc::TaskStage p1;
  p1.geometry = kmpc::TaskGeometry::Lin;
  p1.position = tip;
  p1.has_orientation = true;
  p1.quat = quat;
  p1.position_tol_m = kmpc::kDefaultTaskPositionTolM;
  p1.orientation_tol_rad = 0.05;
  p1.stage_id = 1;
  p1.stop = kmpc::StageStop::StopRequired;
  task.stages = {p0, p1};
  return task;
}

double j4_peak_deg(const kmpc::JointCurve& qs, double q0j) {
  double peak = 0.0;
  for (const auto& q : qs) {
    peak = std::max(peak, std::abs(q[kmpc::kIdxYaw] - q0j) * 180.0 / kmpc::kPi);
  }
  return peak;
}

}  // namespace

TEST(J4OnDemand, FieldSinglePointGraspReducesReversalsThroughTheLift) {
  const std::string config_dir = KMPC_CONFIG_DIR;
  const auto config = kmpc::Config::load(config_dir + "/joint_limits.yaml",
                                         config_dir + "/kmpc_params.yaml");
  const kmpc::Kinematics kin(std::string(KMPC_URDF_DIR) +
                             "/Light-duty wheeled robot.urdf");
  const kmpc::WholeBodyGuards guards(config.params, 0.0);
  const auto policy = kmpc::policy_from_config(config, 0.3);
  const auto weights = kmpc::load_trajectory_quality_weights(
      config_dir + "/trajectory_quality.yaml", config.limits.dq_max, nullptr);
  const kmpc::FastTrajectoryOptimizer opt(kin, &guards, &config.collision);
  kmpc::RobotState state;
  state.q << 0.69827, -0.87266, -0.17461, -0.02626, -0.00171, 0.51533,
      -0.13652, -2.12658, -1.27523, -0.24291, 0.01394, -0.00171,
      0.51533, 0.13652, -2.12658, 1.27523, -0.24291, 0.01395;
  state.fresh = true;
  kmpc::MotionTask task;
  task.left = true;
  task.frame = kmpc::kEeFrameLeft;
  kmpc::TaskStage goal;
  goal.geometry = kmpc::TaskGeometry::Lin;
  goal.has_orientation = true;
  goal.quat = kmpc::tool_to_flange_quat_xyzw(
      kmpc::Vec4(0.778376915, 0.229195584, -0.312912199, 0.493644324));
  goal.stop = kmpc::StageStop::StopRequired;
  const int arm = kmpc::kSliceLeft.begin;
  const double heights[] = {0.715, 0.565, 0.715};
  for (int i = 0; i < 3; ++i) {
    SCOPED_TRACE(i);
    goal.position = kmpc::Vec3(0.456071795, 0.272798503, heights[i]);
    task.generation = 1796016064413993911ULL + i;
    task.q = state.q;
    task.stages = {goal};
    const auto plan = opt.plan(task, state, policy, weights, kmpc::kPlannerBudgetMs);
    ASSERT_TRUE(plan.ok) << plan.reason;
    ASSERT_TRUE(plan.certificate.passed) << plan.certificate.fault_detail;
    EXPECT_TRUE(plan.certificate.task_path_ok);
    const auto& samples = plan.package.samples;
    if (i == 0) {
      EXPECT_LT(j4_peak_deg(samples, state.q[kmpc::kIdxYaw]), 23.0);
      EXPECT_LT(kmpc::rad_to_deg(kmpc::joint_path_foldback_rad(samples, arm + 5)), 20.0);
      EXPECT_LT(kmpc::rad_to_deg(kmpc::joint_path_foldback_rad(samples, arm + 6)), 12.0);
    }
    state.q = samples.back();
    EXPECT_LT(std::abs(state.q[kmpc::kIdxYaw]), policy.yaw_abs_max_rad - kmpc::deg_to_rad(0.5));
  }
}

TEST(J4OnDemand, FieldSinglePointPlacementStopsAtEachTarget) {
  const std::string config_dir = KMPC_CONFIG_DIR;
  const auto config = kmpc::Config::load(config_dir + "/joint_limits.yaml",
                                         config_dir + "/kmpc_params.yaml");
  const kmpc::Kinematics kin(std::string(KMPC_URDF_DIR) +
                             "/Light-duty wheeled robot.urdf");
  const kmpc::WholeBodyGuards guards(config.params, 0.0);
  const auto policy = kmpc::policy_from_config(config, 0.3);
  const auto weights = kmpc::load_trajectory_quality_weights(
      config_dir + "/trajectory_quality.yaml", config.limits.dq_max, nullptr);
  const kmpc::FastTrajectoryOptimizer opt(kin, &guards, &config.collision);
  kmpc::RobotState state;
  state.q << 0.34905, -0.34911, 0.00000, -0.02615, -2.76663, -0.93607,
      1.86431, -1.81010, -2.23603, -0.08285, -0.25028, 2.34329,
      -0.78733, -2.07931, -2.06683, 1.88531, -0.77886, -0.09538;
  state.fresh = true;
  kmpc::MotionTask task;
  task.left = true;
  task.frame = kmpc::kEeFrameLeft;
  kmpc::TaskStage goal;
  goal.geometry = kmpc::TaskGeometry::Lin;
  goal.has_orientation = true;
  goal.quat = kmpc::tool_to_flange_quat_xyzw(
      kmpc::Vec4(0.914958163, -0.014254729, -0.343611299, 0.211138909));
  goal.stop = kmpc::StageStop::StopRequired;
  const double targets[] = {0.344039, 0.584039, 0.344039};
  for (int i = 0; i < 3; ++i) {
    SCOPED_TRACE(i);
    task.generation = 1796024773736330392ULL + i;
    task.q = state.q;
    goal.position = kmpc::Vec3(targets[i], 0.326951, 0.590000);
    task.stages = {goal};
    const auto plan = opt.plan(task, state, policy, weights, kmpc::kPlannerBudgetMs);
    ASSERT_TRUE(plan.ok) << plan.reason << " " << plan.candidate_digest;
    ASSERT_TRUE(plan.certificate.passed) << plan.certificate.fault_detail;
    ASSERT_EQ(plan.package.stage_boundaries.size(), 1u);
    EXPECT_TRUE(plan.package.stage_boundaries.front().stop_required);
    EXPECT_LT(plan.certificate.worst_tcp_endpoint_m, goal.position_tol_m);
    EXPECT_LT(plan.certificate.worst_tcp_cross_track_m,
              kmpc::kDefaultLinRunwaySoftM);
    if (i > 0) {
      EXPECT_LT(plan.duration_s, 3.5);
      EXPECT_LT(j4_peak_deg(plan.package.samples, state.q[kmpc::kIdxYaw]), 1e-6);
    }
    state.q = plan.package.samples.back();
  }
}

TEST(J4OnDemand, FieldWaypointGraspAndPlacementFitFifteenSeconds) {
  const std::string config_dir = KMPC_CONFIG_DIR;
  const auto config = kmpc::Config::load(config_dir + "/joint_limits.yaml",
                                         config_dir + "/kmpc_params.yaml");
  const kmpc::Kinematics kin(std::string(KMPC_URDF_DIR) +
                             "/Light-duty wheeled robot.urdf");
  const kmpc::WholeBodyGuards guards(config.params, 0.0);
  const auto policy = kmpc::policy_from_config(config, 0.3);
  const auto weights = kmpc::load_trajectory_quality_weights(
      config_dir + "/trajectory_quality.yaml", config.limits.dq_max, nullptr);
  const kmpc::FastTrajectoryOptimizer opt(kin, &guards, &config.collision);

  for (bool grasp : {true, false}) {
    SCOPED_TRACE(grasp ? "grasp" : "placement");
    kmpc::RobotState state;
    if (grasp) {
      state.q << 0.69818, -0.87266, -0.17453, -0.02616, -0.00171, 0.51533,
          -0.13652, -2.12658, -1.27523, -0.24291, 0.01394, -0.00171,
          0.51533, 0.13652, -2.12658, 1.27523, -0.24291, 0.01395;
    } else {
      state.q << 0.34905, -0.34911, 0.00000, -0.02615, -2.76663, -0.93607,
          1.86431, -1.81010, -2.23603, -0.08285, -0.25028, 2.34329,
          -0.78733, -2.07931, -2.06683, 1.88531, -0.77886, -0.09538;
    }
    kmpc::MotionTask task;
    task.left = true;
    task.frame = kmpc::kEeFrameLeft;
    kmpc::TaskStage goal;
    goal.geometry = kmpc::TaskGeometry::Waypoint;
    goal.stop = kmpc::StageStop::StopRequired;
    goal.has_orientation = true;
    goal.quat = kmpc::tool_to_flange_quat_xyzw(grasp
        ? kmpc::Vec4(0.778376915, 0.229195584, -0.312912199, 0.493644324)
        : kmpc::Vec4(0.914958163, -0.014254729, -0.343611299, 0.211138909));
    double execution_seconds = 0.0;
    for (int i = 0; i < 3; ++i) {
      SCOPED_TRACE(i);
      task.q = state.q;
      ++task.generation;
      goal.position = grasp
          ? kmpc::Vec3(0.456071795, 0.272798503, i == 1 ? 0.565 : 0.715)
          : kmpc::Vec3(i == 1 ? 0.584039 : 0.344039, 0.326951, 0.590);
      task.stages = {goal};
      const auto plan = opt.plan(task, state, policy, weights, kmpc::kPlannerBudgetMs);
      ASSERT_TRUE(plan.ok) << plan.reason << " " << plan.candidate_digest;
      ASSERT_TRUE(plan.certificate.passed) << plan.certificate.fault_detail;
      EXPECT_EQ(plan.package.task_digest, kmpc::motion_task_digest(task));
      ASSERT_EQ(plan.package.stage_boundaries.size(), 1u);
      EXPECT_TRUE(plan.package.stage_boundaries.front().stop_required);
      EXPECT_LT(plan.certificate.worst_tcp_endpoint_m, goal.position_tol_m);
      if (i == 0) {
        EXPECT_NE(plan.candidate_digest.find("single_approach=z_fold"),
                  std::string::npos);
        EXPECT_LT(j4_peak_deg(plan.package.samples, state.q[kmpc::kIdxYaw]), 20.01);
        for (int j = kmpc::kSliceLeft.begin; j < kmpc::kNDof; ++j) {
          EXPECT_LT(kmpc::joint_path_foldback_rad(plan.package.samples, j), 1e-7);
        }
      } else {
        EXPECT_LT(plan.certificate.worst_tcp_cross_track_m,
                  kmpc::kDefaultLinRunwaySoftM);
        if (grasp && i == 1) {
          EXPECT_LT(j4_peak_deg(plan.package.samples, state.q[kmpc::kIdxYaw]), 10.01);
        }
      }
      execution_seconds += plan.duration_s;
      state.q = plan.package.samples.back();
    }
    EXPECT_LT(execution_seconds, 15.0);
  }
}

TEST(J4OnDemand, FieldSinglePointDropNearYawLimitLeavesRoomForLift) {
  const std::string config_dir = KMPC_CONFIG_DIR;
  const auto config = kmpc::Config::load(config_dir + "/joint_limits.yaml",
                                         config_dir + "/kmpc_params.yaml");
  const kmpc::Kinematics kin(std::string(KMPC_URDF_DIR) +
                             "/Light-duty wheeled robot.urdf");
  const kmpc::WholeBodyGuards guards(config.params, 0.0);
  const auto policy = kmpc::policy_from_config(config, 0.3);
  const auto weights = kmpc::load_trajectory_quality_weights(
      config_dir + "/trajectory_quality.yaml", config.limits.dq_max, nullptr);
  const kmpc::FastTrajectoryOptimizer opt(kin, &guards, &config.collision);
  kmpc::RobotState state;
  state.q << 0.92833, -1.46282, 0.22034, -0.50421, -0.00171, 0.51533,
      -0.13652, -2.12658, -1.27523, -0.24291, 0.01394, -1.17938,
      0.51604, 1.57292, -1.90474, 0.94033, 0.66917, -0.55996;
  state.fresh = true;
  kmpc::MotionTask task;
  task.left = true;
  task.frame = kmpc::kEeFrameLeft;
  kmpc::TaskStage goal;
  goal.geometry = kmpc::TaskGeometry::Lin;
  goal.has_orientation = true;
  goal.quat = kmpc::tool_to_flange_quat_xyzw(
      kmpc::Vec4(0.778376915, 0.229195584, -0.312912199, 0.493644324));
  goal.stop = kmpc::StageStop::StopRequired;
  for (const double z : {0.565, 0.715}) {
    SCOPED_TRACE(z);
    const double yaw_room = policy.yaw_abs_max_rad - std::abs(state.q[kmpc::kIdxYaw]);
    goal.position = kmpc::Vec3(0.456071795, 0.272798503, z);
    task.q = state.q;
    task.stages = {goal};
    const auto plan = opt.plan(task, state, policy, weights, kmpc::kPlannerBudgetMs);
    ASSERT_TRUE(plan.ok) << plan.reason;
    ASSERT_TRUE(plan.certificate.passed) << plan.certificate.fault_detail;
    for (const auto& sample : plan.package.samples) {
      EXPECT_LE(std::abs(sample[kmpc::kIdxYaw]),
                policy.yaw_abs_max_rad - 0.5 * yaw_room + kmpc::deg_to_rad(0.02));
    }
    state.q = plan.package.samples.back();
    state.q[kmpc::kIdxYaw] -= kmpc::deg_to_rad(0.01);
  }
  state.q << 0.99859, -1.74279, 0.60500, -0.523602770339934, -0.00171,
      0.51533, -0.13652, -2.12658, -1.27523, -0.24291, 0.01394, -1.34820,
      0.86731, 1.79191, -1.41858, 1.05154, 0.47945, -0.33752;
  task.q = state.q;
  const auto outside = opt.plan(task, state, policy, weights, kmpc::kPlannerBudgetMs);
  EXPECT_FALSE(outside.ok);
  EXPECT_EQ(outside.reason, "yaw_start_outside_task_box");
}

TEST(J4OnDemand, FieldR2LiftSharesHeightWithoutSpendingCycleTime) {
  const std::string config_dir = KMPC_CONFIG_DIR;
  const auto config = kmpc::Config::load(config_dir + "/joint_limits.yaml",
                                         config_dir + "/kmpc_params.yaml");
  const std::string urdf =
      std::string(KMPC_URDF_DIR) + "/Light-duty wheeled robot.urdf";
  const kmpc::Kinematics kin(urdf);
  const auto policy = kmpc::policy_from_config(config, 0.3);
  const auto weights = kmpc::load_trajectory_quality_weights(
      config_dir + "/trajectory_quality.yaml", policy.dq_max, nullptr);

  // Measured start and the unchanged-XY/orientation 150 mm lift from r2.
  kmpc::Vec18 q0;
  q0 << 0.90481, -1.53917, 0.34721, 0.05661, 1.95811, 1.28777, -2.00258,
      -0.91996, -1.51926, 0.11576, 0.22199, -0.00171, 0.51532, 0.13652,
      -2.12658, 1.27523, -0.24291, 0.01395;
  auto task = kmpc::motion_task_lin_from_prep(
      q0, false, kmpc::Vec3(0.428429119, -0.286684478, 0.710),
      kmpc::tool_to_flange_quat_xyzw(
          kmpc::Vec4(-0.785307554, 0.204189333, 0.328536754, 0.483386350)),
      1795424253147419747ULL);
  kmpc::seal_motion_task_identity(&task, urdf, false, policy);
  const kmpc::WholeBodyGuards guards(config.params, q0[kmpc::kIdxYaw]);
  const kmpc::FastTrajectoryOptimizer planner(kin, &guards, &config.collision);
  kmpc::RobotState state;
  state.q = q0;
  state.fresh = true;
  const auto lift = planner.plan(task, state, policy, weights,
                                 kmpc::kPlannerBudgetMs);
  ASSERT_TRUE(lift.ok) << lift.report;
  EXPECT_TRUE(lift.certificate.passed);
  EXPECT_EQ(lift.package.limits_digest, kmpc::limits_digest_of(policy));
  EXPECT_TRUE(lift.package.start_q.isApprox(q0, 1e-12));
  EXPECT_LT(lift.duration_s, 4.1551);  // Same x86 input before posture search.
  EXPECT_GT(lift.body_dz_m, 0.06);

  kmpc::JointCurve sent;
  for (const auto& probe : kmpc::trajectory_send_probe_grid(lift.package, 0.004)) {
    kmpc::TrajectoryTimeSample sample;
    ASSERT_TRUE(kmpc::sample_trajectory_at(lift.package, probe.curve_s, &sample));
    ASSERT_TRUE(sample.ok);
    sent.push_back(sample.q);
  }
  EXPECT_GT(j4_peak_deg(sent, q0[kmpc::kIdxYaw]), 0.01);
  EXPECT_LT(j4_peak_deg(sent, q0[kmpc::kIdxYaw]), 6.0);
  EXPECT_LE(kmpc::joint_path_foldback_rad(sent, kmpc::kIdxYaw) * 180.0 / kmpc::kPi,
            0.25 + 1e-6);
}

TEST(J4OnDemand, FieldR3LeftLiftDoesNotSpeedUpAgainAtTheEnd) {
  const std::string config_dir = KMPC_CONFIG_DIR;
  const auto config = kmpc::Config::load(config_dir + "/joint_limits.yaml",
                                         config_dir + "/kmpc_params.yaml");
  const std::string urdf =
      std::string(KMPC_URDF_DIR) + "/Light-duty wheeled robot.urdf";
  const kmpc::Kinematics kin(urdf);
  const auto policy = kmpc::policy_from_config(config, 0.3);
  const auto weights = kmpc::load_trajectory_quality_weights(
      config_dir + "/trajectory_quality.yaml", policy.dq_max, nullptr);
  kmpc::Vec18 q0;
  q0 << 0.92902, -1.54755, 0.31062, 0.00273, -0.00171, 0.51533, -0.13652,
      -2.12658, -1.27523, -0.24291, 0.01394, 0.71483, -1.20556, -0.16763,
      -0.72997, 0.62213, 0.40179, -0.07903;
  const auto task = kmpc::motion_task_lin_from_prep(
      q0, true, kmpc::Vec3(0.456071795, 0.272798503, 0.715),
      kmpc::tool_to_flange_quat_xyzw(
          kmpc::Vec4(0.778376915, 0.229195584, -0.312912199, 0.493644324)),
      1795438893981269056ULL);
  const kmpc::WholeBodyGuards guards(config.params, q0[kmpc::kIdxYaw]);
  const kmpc::FastTrajectoryOptimizer planner(kin, &guards, &config.collision);
  kmpc::RobotState state;
  state.q = q0;
  const auto lift = planner.plan(task, state, policy, weights, 1000);
  ASSERT_TRUE(lift.ok) << lift.reason << " " << lift.candidate_digest;
  EXPECT_NE(lift.candidate_digest.find("direct_lin=rise"), std::string::npos);
  EXPECT_LT(lift.certificate.worst_tcp_endpoint_m, 0.001);
  EXPECT_LT(lift.duration_s, 5.667);  // r3 on-robot motion duration.

  double min_tail_speed = 1.0;
  for (double t = lift.duration_s - .8; t + .04 <= lift.duration_s; t += .02) {
    kmpc::TrajectoryTimeSample a, b;
    ASSERT_TRUE(kmpc::sample_trajectory_at(lift.package, t - .04, &a, false));
    ASSERT_TRUE(kmpc::sample_trajectory_at(lift.package, t + .04, &b, false));
    const double speed = (kin.fk_pos(b.q, task.frame).z() -
                          kin.fk_pos(a.q, task.frame).z()) / .08;
    min_tail_speed = std::min(min_tail_speed, speed);
    EXPECT_GE(speed, 0.0);
    EXPECT_LE(speed - min_tail_speed, .002);
  }
}

TEST(J4OnDemand, FieldR3PlaceRetreatKeepsToolAndWristClose) {
  const std::string config_dir = KMPC_CONFIG_DIR;
  const auto config = kmpc::Config::load(config_dir + "/joint_limits.yaml",
                                         config_dir + "/kmpc_params.yaml");
  const kmpc::Kinematics kin(std::string(KMPC_URDF_DIR) +
                            "/Light-duty wheeled robot.urdf");
  const auto policy = kmpc::policy_from_config(config, 0.3);
  const auto weights = kmpc::load_trajectory_quality_weights(
      config_dir + "/trajectory_quality.yaml", policy.dq_max, nullptr);
  // Measured left placement endpoint before the duplicate target.
  kmpc::Vec18 q0;
  q0 << 1.00183, -1.74102, 0.39016, -0.02616, -2.76663, -0.93607, 1.86431,
      -1.81010, -2.23602, -0.08285, -0.25028, 0.87063, -1.32133, -1.31509,
      -0.90352, 2.35044, -0.34126, -0.03576;
  const auto task = kmpc::motion_task_lin_from_prep(
      q0, true, kmpc::Vec3(0.344039, 0.326951, 0.590),
      kmpc::tool_to_flange_quat_xyzw(
          kmpc::Vec4(0.914958163, -0.014254729, -0.343611299, 0.211138909)),
      1795438921460725190ULL);
  const kmpc::WholeBodyGuards guards(config.params, q0[kmpc::kIdxYaw]);
  const kmpc::FastTrajectoryOptimizer planner(kin, &guards, &config.collision);
  kmpc::RobotState state;
  state.q = q0;
  const auto retreat = planner.plan(task, state, policy, weights, 1000);
  ASSERT_TRUE(retreat.ok) << retreat.reason << " " << retreat.candidate_digest;
  EXPECT_LE(retreat.certificate.worst_tcp_cross_track_m,
            task.stages.back().position_tol_m);
  EXPECT_LE(j4_peak_deg(retreat.package.samples, q0[kmpc::kIdxYaw]), 8.01);
  const int j5 = kmpc::kSliceLeft.begin + 4;
  for (const auto& tick : kmpc::trajectory_send_probe_grid(retreat.package, .004)) {
    kmpc::TrajectoryTimeSample s;
    ASSERT_TRUE(kmpc::sample_trajectory_at(retreat.package, tick.curve_s, &s, false));
    EXPECT_LT(std::abs(s.q[j5] - q0[j5]), 0.10);
    const auto tf = kin.fk(s.q, task.frame);
    EXPECT_LE(kmpc::ori_error_xyzw(task.stages.back().quat,
        kmpc::rot_to_quat_xyzw(tf.block<3, 3>(0, 0))).norm(), 0.05);
  }
}

TEST(J4OnDemand, FieldR1HorizontalRetreatUsesSagittalWaist) {
  const std::string config_dir = KMPC_CONFIG_DIR;
  const auto config = kmpc::Config::load(config_dir + "/joint_limits.yaml",
                                         config_dir + "/kmpc_params.yaml");
  const kmpc::Kinematics kin(std::string(KMPC_URDF_DIR) +
                            "/Light-duty wheeled robot.urdf");
  const auto policy = kmpc::policy_from_config(config, 0.3);
  const auto weights = kmpc::load_trajectory_quality_weights(
      config_dir + "/trajectory_quality.yaml", policy.dq_max, nullptr);
  // robot03 20261124T072521Z, measured at retract goal submission.
  kmpc::Vec18 left_start, right_start;
  left_start << 1.001725, -1.741200, 0.390099, 0.102777, -2.766625, -0.936072,
      1.864308, -1.810100, -2.236025, -0.082853, -0.250279, 0.631199,
      -1.491972, -1.219459, -0.503011, 2.415272, -0.230782, 0.095024;
  right_start << 1.001654, -1.617271, 0.266230, 0.488693, -1.012404,
      -1.428730, 2.623496, -1.196462, -2.548986, -0.336791, -0.057793,
      2.766626, -0.936072, -1.864308, -1.810098, 2.236023, -0.082847, 0.250278;
  for (bool left : {true, false}) {
    SCOPED_TRACE(left ? "left retreat" : "right retreat");
    const auto& q0 = left ? left_start : right_start;
    const kmpc::Vec4 tool = left
        ? kmpc::Vec4(0.914958163, -0.014254729, -0.343611299, 0.211138909)
        : kmpc::Vec4(-0.851980633, 0.201084490, 0.138013856, 0.463299261);
    const auto task = kmpc::motion_task_lin_from_prep(
        q0, left, kmpc::Vec3(0.344039, left ? 0.326951 : -0.374951, 0.590),
        kmpc::tool_to_flange_quat_xyzw(tool), 1);
    const kmpc::WholeBodyGuards guards(config.params, q0[kmpc::kIdxYaw]);
    kmpc::RobotState state;
    state.q = q0;
    const auto retreat = kmpc::FastTrajectoryOptimizer(kin, &guards, &config.collision)
                             .plan(task, state, policy, weights, 1000);
    ASSERT_TRUE(retreat.ok) << retreat.reason << " " << retreat.candidate_digest;
    EXPECT_TRUE(retreat.certificate.passed);
    EXPECT_LT(retreat.certificate.worst_tcp_cross_track_m, 0.001);
    EXPECT_LT(retreat.certificate.worst_tcp_endpoint_m, 0.001);
    EXPECT_LT(retreat.duration_s, 3.0);
    const auto& finish = retreat.package.samples.back();
    EXPECT_GT(finish[1] - q0[1], 0.14);
    EXPECT_LT(kin.fk_pos(finish, "Body_Link").x() - kin.fk_pos(q0, "Body_Link").x(),
              -0.085);
    const int j5 = (left ? kmpc::kSliceLeft.begin : kmpc::kSliceRight.begin) + 4;
    double prev_x = kin.fk_pos(q0, task.frame).x();
    for (const auto& tick : kmpc::trajectory_send_probe_grid(retreat.package, .004)) {
      kmpc::TrajectoryTimeSample s;
      ASSERT_TRUE(kmpc::sample_trajectory_at(retreat.package, tick.curve_s, &s, false));
      EXPECT_NEAR(s.q[kmpc::kIdxYaw], q0[kmpc::kIdxYaw], 1e-6);
      EXPECT_NEAR(s.q[j5], q0[j5], 0.045);
      const double x = kin.fk_pos(s.q, task.frame).x();
      EXPECT_LE(x, prev_x + 2e-6);
      prev_x = x;
    }
  }
}

TEST(J4OnDemand, LevelPlacementReducesWristTravelAcrossPrepAndLin) {
  const std::string config_dir = KMPC_CONFIG_DIR;
  const auto config = kmpc::Config::load(config_dir + "/joint_limits.yaml",
                                         config_dir + "/kmpc_params.yaml");
  const kmpc::Kinematics kin(std::string(KMPC_URDF_DIR) +
                            "/Light-duty wheeled robot.urdf");
  const auto policy = kmpc::policy_from_config(config, 0.3);
  const auto weights = kmpc::load_trajectory_quality_weights(
      config_dir + "/trajectory_quality.yaml", policy.dq_max, nullptr);
  const auto q0 = kmpc::test_fixture_q0();
  const kmpc::WholeBodyGuards guards(config.params, q0[kmpc::kIdxYaw]);
  const kmpc::FastTrajectoryOptimizer planner(kin, &guards, &config.collision);
  kmpc::RobotState state;
  state.q = q0;
  for (bool left : {true, false}) {
    SCOPED_TRACE(left ? "left placement" : "right placement");
    const double y = left ? 0.326951 : -0.374951;
    const kmpc::Vec4 tool = left
        ? kmpc::Vec4(0.914958163, -0.014254729, -0.343611299, 0.211138909)
        : kmpc::Vec4(-0.851980633, 0.201084490, 0.138013856, 0.463299261);
    const auto task = make_prep_lin_drop(
        q0, left, kmpc::Vec3(0.344039, y, 0.590),
        kmpc::Vec3(0.584039, y, 0.590), kmpc::tool_to_flange_quat_xyzw(tool), 1);
    const auto place = planner.plan(task, state, policy, weights, 1000);
    ASSERT_TRUE(place.ok) << place.reason << " " << place.candidate_digest;
    EXPECT_TRUE(place.certificate.passed);
    EXPECT_LE(place.certificate.worst_tcp_endpoint_m,
              task.stages.back().position_tol_m);
    const int j5 = (left ? kmpc::kSliceLeft.begin : kmpc::kSliceRight.begin) + 4;
    Eigen::Vector3d previous = q0.segment<3>(j5);
    Eigen::Vector3d total = Eigen::Vector3d::Zero();
    ASSERT_EQ(place.package.stage_boundaries.size(), 2u);
    const double prep_time = kmpc::time_at_sample_index(
        place.package, place.package.stage_boundaries.front().sample_index);
    constexpr double kSendDt = 0.004;
    kmpc::Vec3 previous_tcp = kin.fk_pos(q0, task.frame);
    double min_entry_speed = std::numeric_limits<double>::infinity();
    for (const auto& tick : kmpc::trajectory_send_probe_grid(place.package, kSendDt)) {
      kmpc::TrajectoryTimeSample sample;
      ASSERT_TRUE(kmpc::sample_trajectory_at(place.package, tick.curve_s, &sample, false));
      const Eigen::Vector3d angles = sample.q.segment<3>(j5);
      total += (angles - previous).cwiseAbs();
      previous = angles;
      if (!left) {
        const kmpc::Vec3 tcp = kin.fk_pos(sample.q, task.frame);
        if (tick.curve_s >= prep_time - 0.26 && tick.curve_s <= prep_time + 0.42) {
          min_entry_speed = std::min(min_entry_speed, (tcp - previous_tcp).norm() / kSendDt);
        }
        previous_tcp = tcp;
      }
    }
    if (!left) {
      EXPECT_TRUE(std::isfinite(min_entry_speed));
      EXPECT_GT(min_entry_speed, 0.05);
    }
    total *= 180.0 / kmpc::kPi;
    EXPECT_LT(total[0], left ? 73.0 : 49.0);
    EXPECT_LT(total[1], left ? 20.0 : 24.0);
    EXPECT_LT(total[2], left ? 7.0 : 23.0);
  }
}

TEST(J4OnDemand, FieldR2TransferLeavesYawRoomForRepeatedTip) {
  const std::string config_dir = KMPC_CONFIG_DIR;
  const auto config = kmpc::Config::load(config_dir + "/joint_limits.yaml",
                                         config_dir + "/kmpc_params.yaml");
  const std::string urdf =
      std::string(KMPC_URDF_DIR) + "/Light-duty wheeled robot.urdf";
  const kmpc::Kinematics kin(urdf);
  const auto policy = kmpc::policy_from_config(config, 0.3);
  const auto weights = kmpc::load_trajectory_quality_weights(
      config_dir + "/trajectory_quality.yaml", policy.dq_max, nullptr);
  constexpr double rad_per_deg = kmpc::kPi / 180.0;

  // robot03 20261123T085507Z, place transfer after the two movej actions.
  kmpc::Vec18 q0;
  q0 << 0.34896, -0.34911, 0.00004, -0.02625, -2.34328, -0.78733,
      2.07932, -2.06684, -1.88534, -0.77890, 0.09540, 2.76663, -0.93607,
      -1.86431, -1.81010, 2.23602, -0.08285, 0.25028;
  auto task = make_prep_lin_drop(
      q0, false, kmpc::Vec3(0.344039, -0.374951, 0.590),
      kmpc::Vec3(0.584039, -0.374951, 0.590),
      kmpc::tool_to_flange_quat_xyzw(
          kmpc::Vec4(-0.851980633, 0.201084490, 0.138013856, 0.463299261)),
      1795424263463273672ULL);
  kmpc::seal_motion_task_identity(&task, urdf, false, policy);
  const kmpc::WholeBodyGuards guards(config.params, q0[kmpc::kIdxYaw]);
  kmpc::FastTrajectoryOptimizer planner(kin, &guards, &config.collision);
  kmpc::RobotState state;
  state.q = q0;
  state.fresh = true;
  const auto place = planner.plan(task, state, policy, weights,
                                  kmpc::kPlannerBudgetMs);
  ASSERT_TRUE(place.ok) << place.report;
  ASSERT_EQ(place.package.stage_boundaries.size(), 2u);
  EXPECT_TRUE(place.certificate.passed);
  EXPECT_TRUE(place.package.start_q.isApprox(q0, 1e-12));
  EXPECT_EQ(place.package.limits_digest, kmpc::limits_digest_of(policy));
  EXPECT_LE(place.duration_s, 14.555);
  EXPECT_GT(j4_peak_deg(place.package.samples, q0[kmpc::kIdxYaw]), 20.0);
  const auto prep_index = place.package.stage_boundaries.front().sample_index;
  ASSERT_LT(prep_index, place.package.samples.size());
  const auto& prep = place.package.samples[prep_index];
  const double torso_advance =
      kin.fk_pos(prep, "Body_Link").x() - kin.fk_pos(q0, "Body_Link").x();
  EXPECT_GT(torso_advance, 0.04);
  EXPECT_LT(prep[kmpc::kIdxYaw], 25.0 * rad_per_deg);
  EXPECT_LT(prep[kmpc::elbow_joint_index(false)], -73.0 * rad_per_deg);
  EXPECT_GT(place.package.time_law.ds_dt[prep_index], 0.0);
  EXPECT_NE(place.candidate_digest.find("placement_reference=left_like"),
            std::string::npos);
  for (const auto& q : place.package.samples) {
    EXPECT_LE(std::abs(q[kmpc::kIdxYaw]), 28.0 * rad_per_deg + 1e-7);
  }

  state.q = place.package.samples.back();
  state.q[kmpc::kIdxYaw] += 0.004 * rad_per_deg;
  task.q = state.q;
  task.stages = {task.stages.back()};
  ++task.generation;
  kmpc::seal_motion_task_identity(&task, urdf, false, policy);
  const auto repeat = planner.plan(task, state, policy, weights,
                                   kmpc::kPlannerBudgetMs);
  ASSERT_TRUE(repeat.ok) << repeat.report;
  EXPECT_TRUE(repeat.certificate.passed);
  EXPECT_LE(repeat.duration_s, 0.021);
}

TEST(J4OnDemand, RightGrasp_HoldsJ4WhenFeasible) {
  const auto config = kmpc::Config::load(
      std::string(KMPC_CONFIG_DIR) + "/joint_limits.yaml",
      std::string(KMPC_CONFIG_DIR) + "/kmpc_params.yaml");
  const std::string urdf =
      std::string(KMPC_URDF_DIR) + "/Light-duty wheeled robot.urdf";
  kmpc::Kinematics kin(urdf);
  kmpc::WholeBodyGuards guards(config.params,
                               kmpc::test_fixture_q0()[kmpc::kIdxYaw]);
  auto policy = kmpc::policy_from_config(config, 0.3);
  std::string weight_why;
  auto weights = kmpc::load_trajectory_quality_weights(
      std::string(KMPC_CONFIG_DIR) + "/trajectory_quality.yaml", policy.dq_max,
      &weight_why);

  const double waist4[4] = {40.0019, -50.0015, -10.0003, -1.4989};
  const double right7[7] = {-0.0980, 29.5260, -7.8219, -121.8440, -73.0651,
                            -13.9178, 0.7990};
  const double left7[7] = {-0.0980, 29.5260, 7.8220, -121.8440, 73.0653,
                           -13.9180, 0.7992};
  const kmpc::Vec18 q0 = q_from_deg(waist4, right7, left7);
  const kmpc::Vec4 flange_q = kmpc::tool_to_flange_quat_xyzw(
      kmpc::Vec4(0.0, 0.0, 0.003054, 0.999995));

  const kmpc::Vec3 prep(0.428429, -0.286684, 0.610);
  const kmpc::Vec3 tip(0.428429, -0.286684, 0.460);
  kmpc::MotionTask task;
  kmpc::Vec18 q_plan = q0;
  if (kmpc::offline_full_plan_from_q0()) {
    task = make_prep_lin_drop(q0, false, prep, tip, flange_q, 9001);
    kmpc::seal_motion_task_identity(&task, urdf, false, policy);
  } else {
    kmpc::Vec18 q_at_prep;
    std::string why;
    ASSERT_TRUE(kmpc::plan_handoff_to_prep(kin, &guards, policy, weights, urdf,
                                           false, q0, prep, flange_q, 9001,
                                           &q_at_prep, &why))
        << why;
    q_plan = q_at_prep;
    task = kmpc::motion_task_lin_from_prep(q_at_prep, false, tip, flange_q, 9001);
    kmpc::seal_motion_task_identity(&task, urdf, false, policy);
  }

  kmpc::FastTrajectoryOptimizer opt(kin, &guards);
  kmpc::RobotState st;
  st.q = q_plan;
  st.fresh = true;
  const auto plan = opt.plan(task, st, policy, weights, kmpc::kPlannerBudgetMs);
  if (!plan.ok) {
    std::printf("J4OnDemand hold_case ok=0 reason=%s report=%s\n",
                plan.reason.c_str(), plan.report.c_str());
  }
  if (!kmpc::offline_full_plan_from_q0()) {
    ASSERT_TRUE(plan.ok) << plan.reason;
  } else {
    // From q0 the shared Z path may be unreachable inside the pitch box.
    // That refusal is the contract: do not emit a non-Z package.
    const bool z_refused = plan.reason.rfind("z_squat:", 0) == 0 ||
                           plan.reason.rfind("z_waist_path:", 0) == 0;
    ASSERT_TRUE(plan.ok || plan.reason == "quality_rejected" || z_refused)
        << plan.reason;
    if (!plan.ok) {
      return;
    }
  }
  std::printf("J4OnDemand hold_case ok=1 total_ms=%.2f digest=%s\n",
              plan.total_ms, plan.candidate_digest.c_str());
  EXPECT_NE(plan.candidate_digest.find("j4_mode=soft_yaw"), std::string::npos);
  EXPECT_LE(plan.certificate.worst_tcp_endpoint_m,
            kmpc::kDefaultTaskPositionTolM + 1e-6);
}

TEST(J4OnDemand, LeftDrop150mm_HoldOrReleaseContract) {
  const auto config = kmpc::Config::load(
      std::string(KMPC_CONFIG_DIR) + "/joint_limits.yaml",
      std::string(KMPC_CONFIG_DIR) + "/kmpc_params.yaml");
  const std::string urdf =
      std::string(KMPC_URDF_DIR) + "/Light-duty wheeled robot.urdf";
  kmpc::Kinematics kin(urdf);
  kmpc::WholeBodyGuards guards(config.params,
                               kmpc::test_fixture_q0()[kmpc::kIdxYaw]);
  auto policy = kmpc::policy_from_config(config, 0.3);
  std::string weight_why;
  auto weights = kmpc::load_trajectory_quality_weights(
      std::string(KMPC_CONFIG_DIR) + "/trajectory_quality.yaml", policy.dq_max,
      &weight_why);

  kmpc::Vec18 q0;
  q0 << 0.69826, -0.87266, -0.17459, -0.02615, -0.00171, 0.51533, -0.13652,
      -2.12658, -1.27523, -0.24291, 0.01394, -0.00171, 0.51533, 0.13652,
      -2.12658, 1.27523, -0.24292, 0.01395;
  const kmpc::Vec4 tool_q(0.778376915, 0.229195584, -0.312912199, 0.493644324);
  const kmpc::Vec4 flange_q = kmpc::tool_to_flange_quat_xyzw(tool_q);

  const kmpc::Vec3 prep(0.456071795, 0.272798503, 0.715000000);
  const kmpc::Vec3 tip(0.456071795, 0.272798503, 0.565000000);
  kmpc::MotionTask task;
  kmpc::Vec18 q_plan = q0;
  if (kmpc::offline_full_plan_from_q0()) {
    setenv("KMPC_RETRY_INIT", "reseed", 1);
    task = make_prep_lin_drop(q0, true, prep, tip, flange_q, 9002);
    kmpc::seal_motion_task_identity(&task, urdf, false, policy);
  } else {
    kmpc::Vec18 q_at_prep;
    std::string why;
    ASSERT_TRUE(kmpc::plan_handoff_to_prep(kin, &guards, policy, weights, urdf,
                                           true, q0, prep, flange_q, 9002,
                                           &q_at_prep, &why))
        << why;
    q_plan = q_at_prep;
    task = kmpc::motion_task_lin_from_prep(q_at_prep, true, tip, flange_q, 9002);
    kmpc::seal_motion_task_identity(&task, urdf, false, policy);
  }

  kmpc::FastTrajectoryOptimizer opt(kin, &guards);
  kmpc::RobotState st;
  st.q = q_plan;
  st.fresh = true;
  const auto plan = opt.plan(task, st, policy, weights, kmpc::kPlannerBudgetMs);
  const double j4pk = j4_peak_deg(plan.package.samples, q0[kmpc::kIdxYaw]);
  double j1t = 0, j2t = 0, j3t = 0, pitch0 = 0, pitch1 = 0;
  if (plan.ok && plan.package.samples.size() >= 2) {
    const auto& a = plan.package.samples.front();
    const auto& b = plan.package.samples.back();
    j1t = std::abs(b[0] - a[0]) * 180.0 / kmpc::kPi;
    j2t = std::abs(b[1] - a[1]) * 180.0 / kmpc::kPi;
    j3t = std::abs(b[2] - a[2]) * 180.0 / kmpc::kPi;
    pitch0 = (a[0] + a[1] + a[2]) * 180.0 / kmpc::kPi;
    pitch1 = (b[0] + b[1] + b[2]) * 180.0 / kmpc::kPi;
  }
  if (plan.ok && plan.package.samples.size() >= 2) {
    const auto& a = plan.package.samples.front();
    const auto& b = plan.package.samples.back();
    std::printf(
        "J4OnDemand left_drop waist_deg start j1=%.2f j2=%.2f j3=%.2f j4=%.2f "
        "end j1=%.2f j2=%.2f j3=%.2f j4=%.2f pitch_sum %.2f->%.2f\n",
        a[0] * 180.0 / kmpc::kPi, a[1] * 180.0 / kmpc::kPi,
        a[2] * 180.0 / kmpc::kPi, a[3] * 180.0 / kmpc::kPi, b[0] * 180.0 / kmpc::kPi,
        b[1] * 180.0 / kmpc::kPi, b[2] * 180.0 / kmpc::kPi, b[3] * 180.0 / kmpc::kPi,
        pitch0, pitch1);
  }
  std::printf(
      "J4OnDemand left_drop ok=%d total_ms=%.2f j4pk_deg=%.2f "
      "waist_travel_j1=%.1f j2=%.1f j3=%.1f pitch %.1f->%.1f reason=%s\n",
      plan.ok ? 1 : 0, plan.total_ms, j4pk, j1t, j2t, j3t, pitch0, pitch1,
      plan.reason.c_str());
  if (kmpc::offline_full_plan_from_q0()) {
    ASSERT_TRUE(plan.ok) << plan.reason << " report=" << plan.report;
    EXPECT_NE(plan.report.find("segmented=1"), std::string::npos);
  } else {
    ASSERT_TRUE(plan.ok) << plan.reason;
  }
  EXPECT_LE(plan.certificate.worst_tcp_endpoint_m,
            kmpc::kDefaultTaskPositionTolM + 1e-6);
  EXPECT_LE(j4pk, policy.yaw_abs_max_rad * 180.0 / kmpc::kPi + 0.5);
}
