#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "kmpc/fast_trajectory_optimizer.hpp"
#include "kmpc/tracker_math.hpp"

namespace kmpc {
namespace {

Vec18 field_start() {
  Vec18 q;
  q << 0.6981290376366417, -0.8726553049333495, -0.17453825152161312,
      -0.026161562968393396, -0.0017102986968056998, 0.5153259652775903,
      -0.13651973611635804, -2.126579257692943, -1.2752244744218761,
      -0.24291496577261937, 0.01394496394212196, -0.0017104484996170166,
      0.51532591534332, 0.1365200956431052, -2.126578658481698,
      1.2752249537908726, -0.2429148459303703, 0.013944844099872905;
  return q;
}

TaskStage field_target(bool left, bool tip = false) {
  TaskStage target;
  target.geometry = TaskGeometry::Ptp;
  target.stop = StageStop::StopRequired;
  target.has_orientation = true;
  target.position = left
      ? Vec3(0.456071795, 0.272798503, tip ? 0.565 : 0.715)
      : Vec3(0.428429119, -0.286684478, tip ? 0.560 : 0.710);
  target.quat = tool_to_flange_quat_xyzw(left
      ? Vec4(0.778376915, 0.229195584, -0.312912199, 0.493644324)
      : Vec4(-0.889968553, 0.101245522, 0.406442643, 0.180304456));
  return target;
}

class DualArmPlannerTest : public testing::Test {
 protected:
  const std::string config_dir = KMPC_CONFIG_DIR;
  const std::string urdf = std::string(KMPC_URDF_DIR) +
                           "/Light-duty wheeled robot.urdf";
  const Config config = Config::load(config_dir + "/joint_limits.yaml",
                                     config_dir + "/kmpc_params.yaml");
  const Kinematics kin{urdf};
  const MotionConstraintPolicy policy = policy_from_config(config, 0.6);
  const TrajectoryCostWeights weights = load_trajectory_quality_weights(
      config_dir + "/trajectory_quality.yaml", config.limits.dq_max, nullptr);
  const WholeBodyGuards guards{config.params, field_start()[kIdxYaw]};
  const FastTrajectoryOptimizer optimizer{kin, &guards, &config.collision};

  MotionTask make_task(const Vec18& q, uint64_t generation, bool tip = false) const {
    MotionTask task;
    task.generation = generation;
    task.q = q;
    task.frame = kEeFrameLeft;
    task.stages = {field_target(true, tip)};
    task.right_target = field_target(false, tip);
    seal_motion_task_identity(&task, urdf, false, policy);
    return task;
  }

  void expect_pair_end(const MotionTask& task, const FastPlanResult& plan) const {
    ASSERT_TRUE(plan.ok) << plan.reason;
    EXPECT_EQ(plan.task_digest, motion_task_digest(task));
    EXPECT_EQ(plan.package.task_digest, plan.task_digest);
    ASSERT_TRUE(plan.package.left_target);
    ASSERT_TRUE(plan.package.right_target);
    ASSERT_EQ(plan.package.stage_boundaries.size(), 1u);
    EXPECT_TRUE(plan.package.stage_boundaries.front().stop_required);
    ASSERT_FALSE(plan.package.time_law.ds_dt.empty());
    EXPECT_EQ(plan.package.time_law.ds_dt.back(), 0.0);
    EXPECT_TRUE(plan.certificate.passed);
    EXPECT_TRUE(plan.certificate.self_collision_checked);
    ASSERT_GE(plan.package.samples.size(), 2u);
    EXPECT_TRUE(plan.package.samples.front().isApprox(task.q));
    TrajectoryTimeSample stop;
    ASSERT_TRUE(sample_trajectory_at(plan.package, plan.duration_s, &stop, false));
    for (const bool left : {true, false}) {
      const TaskStage& target = left ? task.stages.front() : *task.right_target;
      const auto pose = kin.fk(stop.q, left ? kEeFrameLeft : kEeFrameRight);
      EXPECT_LE((pose.col(3).head<3>() - target.position).norm(),
                target.position_tol_m);
      EXPECT_LE(ori_error_xyzw(target.quat,
                    rot_to_quat_xyzw(pose.block<3, 3>(0, 0))).norm(),
                target.orientation_tol_rad);
    }
  }

  void report_motion(const char* stage, const FastPlanResult& plan) const {
    ASSERT_TRUE(plan.ok) << plan.reason;
    constexpr double tick_s = 0.004;
    constexpr std::size_t window_ticks = 5;
    JointCurve sent;
    std::vector<Vec3, Eigen::aligned_allocator<Vec3>> left_tcp;
    std::vector<Vec3, Eigen::aligned_allocator<Vec3>> right_tcp;
    double pitch_peak = 0.0;
    double yaw_peak = 0.0;
    for (const auto& tick : trajectory_send_probe_grid(plan.package, tick_s)) {
      TrajectoryTimeSample sample;
      ASSERT_TRUE(sample_trajectory_at(plan.package, tick.curve_s, &sample, false));
      sent.push_back(sample.q);
      left_tcp.push_back(kin.fk_pos(sample.q, kEeFrameLeft));
      right_tcp.push_back(kin.fk_pos(sample.q, kEeFrameRight));
      pitch_peak = std::max(pitch_peak, std::abs(sample.q.head<3>().sum()));
      yaw_peak = std::max(yaw_peak,
          std::abs(sample.q[kIdxYaw] - plan.package.start_q[kIdxYaw]));
    }
    ASSERT_FALSE(sent.empty());
    double left_peak = 0.0;
    double right_peak = 0.0;
    double waist_peak = 0.0;
    double left_xy = 0.0;
    double right_xy = 0.0;
    constexpr double window_s = window_ticks * tick_s;
    for (std::size_t i = 0; i < sent.size(); ++i) {
      left_xy = std::max(left_xy, (left_tcp[i] - left_tcp.front()).head<2>().norm());
      right_xy = std::max(right_xy, (right_tcp[i] - right_tcp.front()).head<2>().norm());
      if (i < window_ticks) continue;
      left_peak = std::max(left_peak, (left_tcp[i] - left_tcp[i - window_ticks]).norm() / window_s);
      right_peak = std::max(right_peak, (right_tcp[i] - right_tcp[i - window_ticks]).norm() / window_s);
      waist_peak = std::max(waist_peak,
          (sent[i].head<kNWaist>() - sent[i - window_ticks].head<kNWaist>())
              .cwiseAbs().maxCoeff() / window_s);
    }
    std::cout << stage << " plan_ms=" << plan.total_ms
              << " duration_s=" << plan.duration_s
              << " body_dz_mm=" << 1000.0 * plan.body_dz_m
              << " pitch_start_deg=" << rad_to_deg(sent.front().head<3>().sum())
              << " pitch_stop_deg=" << rad_to_deg(sent.back().head<3>().sum())
              << " pitch_abs_peak_deg=" << rad_to_deg(pitch_peak)
              << " j4_peak_deg=" << rad_to_deg(yaw_peak)
              << " left_j6_fold_deg=" << rad_to_deg(joint_path_foldback_rad(sent, kSliceLeft.begin + 5))
              << " left_j7_fold_deg=" << rad_to_deg(joint_path_foldback_rad(sent, kSliceLeft.begin + 6))
              << " right_j6_fold_deg=" << rad_to_deg(joint_path_foldback_rad(sent, kSliceRight.begin + 5))
              << " right_j7_fold_deg=" << rad_to_deg(joint_path_foldback_rad(sent, kSliceRight.begin + 6))
              << " left_tcp_peak_mm_s=" << 1000.0 * left_peak
              << " right_tcp_peak_mm_s=" << 1000.0 * right_peak
              << " waist_joint_peak_deg_s=" << rad_to_deg(waist_peak)
              << " left_tcp_xy_mm=" << 1000.0 * left_xy
              << " right_tcp_xy_mm=" << 1000.0 * right_xy
              << '\n';
  }
};

TEST_F(DualArmPlannerTest, FieldPairSharesOneCertifiedTrajectory) {
  RobotState state;
  state.q = field_start();
  const MotionTask prep = make_task(state.q, 1);
  const auto first = optimizer.plan(prep, state, policy, weights, kPlannerBudgetMs);
  expect_pair_end(prep, first);
  ASSERT_TRUE(first.ok);
  report_motion("PREP", first);
  state.q = first.package.samples.back();
  const MotionTask tip = make_task(state.q, 2, true);
  const auto second = optimizer.plan(tip, state, policy, weights, kPlannerBudgetMs);
  expect_pair_end(tip, second);
  report_motion("TIP", second);
}

TEST_F(DualArmPlannerTest, InvalidOrUnreachableRightDoesNotYieldLeftPackage) {
  RobotState state;
  state.q = field_start();
  auto task = make_task(state.q, 1);
  const auto digest = motion_task_digest(task);
  task.right_target->position.x() += 10.0;
  EXPECT_NE(motion_task_digest(task), digest);
  auto result = optimizer.plan(task, state, policy, weights, kPlannerBudgetMs);
  EXPECT_FALSE(result.ok);
  EXPECT_TRUE(result.package.samples.empty());
  task.right_target->geometry = TaskGeometry::Lin;
  result = optimizer.plan(task, state, policy, weights, kPlannerBudgetMs);
  EXPECT_EQ(result.reason, "invalid_dual_point");
  EXPECT_FALSE(result.package.certificate.passed);
}

}  // namespace
}  // namespace kmpc
