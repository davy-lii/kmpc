#include <chrono>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <memory>
#include <string>
#include <thread>

#include <gtest/gtest.h>

#include "kmpc/config.hpp"
#include "kmpc/constraint_policy.hpp"
#include "kmpc/fast_trajectory_optimizer.hpp"
#include "kmpc/j4_action_direction.hpp"
#include "kmpc/kinematics.hpp"
#include "kmpc/motion_task.hpp"
#include "kmpc/planner_worker.hpp"
#include "kmpc/segmented_plan.hpp"
#include "kmpc/test_fixture.hpp"
#include "kmpc/tracker_math.hpp"
#include "kmpc/trajectory_cost.hpp"
#include "kmpc/trajectory_follower.hpp"
#include "kmpc/trajectory_validator.hpp"
#include "kmpc/types.hpp"
#include "kmpc/whole_body_guards.hpp"
#include "kmpc/z_squat_shape.hpp"

namespace {

kmpc::MotionTask make_prep_lin(const kmpc::Vec18& q0, bool left,
                               const kmpc::Vec3& prep, const kmpc::Vec3& tip,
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
  p0.stage_id = 0;
  p0.stop = kmpc::StageStop::Continuous;
  kmpc::TaskStage p1;
  p1.geometry = kmpc::TaskGeometry::Lin;
  p1.position = tip;
  p1.has_orientation = true;
  p1.quat = quat;
  p1.stage_id = 1;
  p1.stop = kmpc::StageStop::StopRequired;
  task.stages = {p0, p1};
  return task;
}

void print_case_metrics(const char* tag, const kmpc::MotionTask& task,
                        const kmpc::FastPlanResult& plan,
                        const kmpc::Kinematics& kin, bool left) {
  if (!plan.ok) {
    std::printf("%s ok=0 reason=%s\n", tag, plan.reason.c_str());
    return;
  }
  const auto& pkg = plan.package;
  const std::size_t prep_idx =
      pkg.stage_boundaries.empty() ? pkg.samples.size() / 2
                                   : pkg.stage_boundaries[0].sample_index;
  kmpc::JointCurve sent;
  if (pkg.time_law.ok && !pkg.samples.empty()) {
    for (const auto& probe : kmpc::trajectory_send_probe_grid(pkg, 0.004)) {
      kmpc::TrajectoryTimeSample s;
      if (kmpc::sample_trajectory_at(pkg, probe.curve_s, &s, false) && s.ok) {
        sent.push_back(s.q);
      }
    }
  }
  std::vector<kmpc::StageBoundary> sent_bounds =
      kmpc::stage_boundaries_on_send_grid(pkg, 0.004);
  const auto rep = kmpc::check_j4_action_direction(
      sent, left, 2, &sent_bounds,
      task.j4_action_dir.active ? &task.j4_action_dir : nullptr);
  const int elbow = kmpc::elbow_joint_index(left);
  const double pitch0 =
      (pkg.samples.front().head<3>().sum()) * 180.0 / kmpc::kPi;
  const double pitchE =
      (pkg.samples.back().head<3>().sum()) * 180.0 / kmpc::kPi;
  double pitch_peak = 0.0;
  for (const auto& q : sent) {
    pitch_peak =
        std::max(pitch_peak, std::abs(q.head<3>().sum()) * 180.0 / kmpc::kPi);
  }
  const auto body0 = kin.fk_pos(pkg.samples.front(), "Body_Link");
  const auto bodyE = kin.fk_pos(pkg.samples.back(), "Body_Link");
  const auto zchk = kmpc::check_z_squat_shape(task, pkg, kin, prep_idx);
  std::printf(
      "%s ok=1 ms=%.1f z=%d dz_mm=%.1f pitch %.2f->%.2f peak=%.2f "
      "waist_j4 %.3f->%.3f->%.3f fold=%.4f elbow_j4 %.3f->%.3f->%.3f fold=%.4f "
      "j4_cert=%d\n",
      tag, plan.total_ms, zchk.checked && zchk.ok ? 1 : 0,
      plan.body_dz_m * 1000.0, pitch0, pitchE, pitch_peak,
      rep.waist.q_start_rad * 180 / kmpc::kPi,
      rep.waist.q_seam_rad * 180 / kmpc::kPi,
      rep.waist.q_end_rad * 180 / kmpc::kPi, rep.waist.fold_rad * 180 / kmpc::kPi,
      rep.elbow.q_start_rad * 180 / kmpc::kPi,
      rep.elbow.q_seam_rad * 180 / kmpc::kPi,
      rep.elbow.q_end_rad * 180 / kmpc::kPi,
      rep.elbow.fold_rad * 180 / kmpc::kPi, rep.ok ? 1 : 0);
  (void)body0;
  (void)bodyE;
  (void)elbow;
}

}  // namespace

TEST(J4ActionDirection, LeftGraspClassicFoldFailsValidator) {
  kmpc::JointCurve samples;
  samples.resize(3);
  for (auto& q : samples) {
    q.setZero();
  }
  samples[0][kmpc::kIdxYaw] = -1.5 * kmpc::kPi / 180.0;
  samples[1][kmpc::kIdxYaw] = -10.81 * kmpc::kPi / 180.0;
  samples[2][kmpc::kIdxYaw] = 6.83 * kmpc::kPi / 180.0;
  std::vector<kmpc::StageBoundary> b;
  kmpc::StageBoundary b0;
  b0.sample_index = 1;
  b0.stop_required = false;
  kmpc::StageBoundary b1;
  b1.sample_index = 2;
  b1.stop_required = true;
  b = {b0, b1};
  const auto rep =
      kmpc::check_j4_action_direction(samples, true, 2, &b, nullptr);
  EXPECT_FALSE(rep.ok);
  EXPECT_GT(rep.waist.fold_rad, kmpc::kJ4ActionFoldMaxRad);
}

TEST(J4ActionDirection, FourMockEyePrepLinPlanner) {
  if (!std::getenv("KMPC_J4_FOUR_CASE")) {
    GTEST_SKIP() << "set KMPC_J4_FOUR_CASE=1 for full four-case planner replay";
  }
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

  const kmpc::Vec18 q0 = kmpc::test_fixture_q0();
  kmpc::FastTrajectoryOptimizer opt(kin, &guards, &config.collision);
  kmpc::RobotState st;
  st.q = q0;
  struct Case {
    const char* tag;
    bool left;
    kmpc::Vec3 prep;
    kmpc::Vec3 tip;
    kmpc::Vec4 quat;
    uint64_t gen;
  };
  const Case cases[] = {
      {"L_grasp", true, {0.456071795, 0.272798503, 0.715},
       {0.456071795, 0.272798503, 0.565},
       kmpc::tool_to_flange_quat_xyzw(kmpc::Vec4(0.778376915, 0.229195584,
                                                 -0.312912199, 0.493644324)),
       12001},
      {"R_grasp", false, {0.428429119, -0.286684478, 0.710},
       {0.428429119, -0.286684478, 0.560},
       kmpc::tool_to_flange_quat_xyzw(kmpc::Vec4(-0.889968553, 0.101245522,
                                                 0.406442643, 0.180304456)),
       12002},
      {"L_place", true, {0.344039, 0.326951, 0.590},
       {0.584039, 0.326951, 0.590},
       kmpc::tool_to_flange_quat_xyzw(kmpc::Vec4(0.914958163, -0.014254729,
                                                 -0.343611299, 0.211138909)),
       12003},
      {"R_place", false, {0.344039, -0.374951, 0.590},
       {0.584039, -0.374951, 0.590},
       kmpc::tool_to_flange_quat_xyzw(kmpc::Vec4(-0.851980633, 0.201084490,
                                                 0.138013856, 0.463299261)),
       12004},
  };
  for (const auto& c : cases) {
    auto task = make_prep_lin(q0, c.left, c.prep, c.tip, c.quat, c.gen);
    const auto plan =
        opt.plan(task, st, policy, weights, kmpc::kPlannerBudgetMs);
    print_case_metrics(c.tag, task, plan, kin, c.left);
    EXPECT_TRUE(plan.ok) << c.tag << " " << plan.reason;
    EXPECT_TRUE(plan.certificate.j4_stage_mono_ok) << c.tag;
    EXPECT_TRUE(plan.certificate.j4_action.ok) << c.tag;
    if (plan.ok) {
      kmpc::JointCurve sent;
      for (const auto& probe :
           kmpc::trajectory_send_probe_grid(plan.package, 0.004)) {
        kmpc::TrajectoryTimeSample s;
        if (kmpc::sample_trajectory_at(plan.package, probe.curve_s, &s, false) &&
            s.ok) {
          sent.push_back(s.q);
        }
      }
      const auto exec = kmpc::check_j4_action_direction(
          sent, c.left, 2, &plan.package.stage_boundaries,
          task.j4_action_dir.active ? &task.j4_action_dir : nullptr);
      EXPECT_TRUE(exec.ok) << c.tag;
      EXPECT_LT(exec.waist.fold_rad, 0.01 * kmpc::kPi / 180.0) << c.tag;
      EXPECT_LT(exec.elbow.fold_rad, 0.01 * kmpc::kPi / 180.0) << c.tag;

      kmpc::TrajectoryFollower follower(kin, &guards, policy);
      std::string adopt_why;
      ASSERT_TRUE(follower.adopt(plan.package, task.q, kmpc::Vec18::Zero(), false,
                                 kmpc::kAdoptStartQTolRad, 0.5, &adopt_why))
          << c.tag << " " << adopt_why;
      bool arrived = false;
      bool acked = !plan.package.stage_boundaries.empty() &&
                   !plan.package.stage_boundaries.back().wait_for_external_ack;
      std::string ack_why = acked ? "ack_not_requested" : "";
      for (int i = 0; i < 8000 && !arrived; ++i) {
        const auto tick = follower.step(follower.last().q_follow, 0.02);
        if (tick.action == kmpc::FollowerAction::ProtectStop ||
            tick.action == kmpc::FollowerAction::NeedReplan ||
            tick.action == kmpc::FollowerAction::Brake) {
          ack_why = tick.reason;
          break;
        }
        if (follower.waiting_ack()) {
          acked = follower.on_stage_ack(task.generation, follower.waiting_stage_id(),
                                       true, tick.q_follow, &ack_why);
          arrived = acked;
          break;
        }
        if (tick.action == kmpc::FollowerAction::Arrived) {
          arrived = true;
        }
      }
      std::printf("%s send_arrived=%d ack=%d ack_why=%s\n", c.tag, arrived ? 1 : 0,
                  acked ? 1 : 0, ack_why.c_str());
      EXPECT_TRUE(arrived) << c.tag << " " << ack_why;
    }
  }

  kmpc::PlannerWorker worker(urdf, config);
  worker.start();
  for (const auto& c : cases) {
    auto worker_task = make_prep_lin(q0, c.left, c.prep, c.tip, c.quat, c.gen);
    kmpc::seal_motion_task_identity(&worker_task, urdf, false, policy);
    worker.submit_snapshot(worker_task, st, policy, weights, kmpc::kPlannerBudgetMs);
    kmpc::FastPlanResult worker_plan;
    bool got = false;
    for (int i = 0; i < 400 && !got; ++i) {
      if (worker.try_take(worker_plan)) {
        got = true;
        break;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    EXPECT_TRUE(got) << c.tag;
    EXPECT_TRUE(worker_plan.ok) << c.tag << " " << worker_plan.reason;
    if (!got || !worker_plan.ok) {
      continue;
    }
    kmpc::TrajectoryFollower follower(kin, &guards, policy);
    std::string why;
    EXPECT_TRUE(follower.adopt(worker_plan.package, q0, kmpc::Vec18::Zero(), false,
                               0.002, 0.5, &why))
        << c.tag << " " << why;
    bool arrived = false;
    std::string ack_why = "ack_not_requested";
    for (int i = 0; i < 8000 && !arrived; ++i) {
      const auto tick = follower.step(follower.last().q_follow, 0.02);
      if (tick.action == kmpc::FollowerAction::ProtectStop ||
          tick.action == kmpc::FollowerAction::NeedReplan ||
          tick.action == kmpc::FollowerAction::Brake) {
        ack_why = tick.reason;
        break;
      }
      if (follower.waiting_ack()) {
        arrived = follower.on_stage_ack(c.gen, follower.waiting_stage_id(), true,
                                        tick.q_follow, &ack_why);
        break;
      }
      if (tick.action == kmpc::FollowerAction::Arrived) {
        arrived = true;
      }
    }
    std::printf("%s worker_arrived=%d ack_why=%s\n", c.tag, arrived ? 1 : 0,
                ack_why.c_str());
    EXPECT_TRUE(arrived) << c.tag << " " << ack_why;
  }
  worker.stop();
}

TEST(J4ActionDirection, Gate0KnownPathTimeCert) {
  if (!std::getenv("KMPC_J4_FOUR_CASE")) {
    GTEST_SKIP() << "set KMPC_J4_FOUR_CASE=1";
  }
  const auto config = kmpc::Config::load(
      std::string(KMPC_CONFIG_DIR) + "/joint_limits.yaml",
      std::string(KMPC_CONFIG_DIR) + "/kmpc_params.yaml");
  const std::string urdf =
      std::string(KMPC_URDF_DIR) + "/Light-duty wheeled robot.urdf";
  kmpc::Kinematics kin(urdf);
  auto policy = kmpc::policy_from_config(config, 0.3);
  std::string weight_why;
  auto weights = kmpc::load_trajectory_quality_weights(
      std::string(KMPC_CONFIG_DIR) + "/trajectory_quality.yaml", policy.dq_max,
      &weight_why);
  std::ifstream f(KMPC_GATE0_WITNESS_PATH);
  ASSERT_TRUE(f.good());
  int count = 0;
  f >> count;
  ASSERT_EQ(count, 4);
  for (int c = 0; c < count; ++c) {
    std::string name;
    int left = 0;
    int prep = 0;
    int size = 0;
    f >> name >> left >> prep >> size;
    kmpc::MotionTask task;
    task.left = left != 0;
    task.frame = task.left ? kmpc::kEeFrameLeft : kmpc::kEeFrameRight;
    task.generation = static_cast<uint64_t>(13000 + c);
    task.stages.resize(2);
    kmpc::JointCurve samples(static_cast<std::size_t>(size));
    std::vector<kmpc::StageBoundary> bounds;
    for (int i = 0; i < 2; ++i) {
      auto& stg = task.stages[static_cast<std::size_t>(i)];
      for (int j = 0; j < 3; ++j) {
        f >> stg.position[j];
      }
      for (int j = 0; j < 4; ++j) {
        f >> stg.quat[j];
      }
      stg.geometry = i == 0 ? kmpc::TaskGeometry::Ptp : kmpc::TaskGeometry::Lin;
      stg.stop = i == 0 ? kmpc::StageStop::Continuous : kmpc::StageStop::StopRequired;
      stg.stage_id = static_cast<uint32_t>(i);
      stg.has_orientation = true;
      kmpc::StageBoundary b;
      b.sample_index = i == 0 ? static_cast<std::size_t>(prep)
                              : static_cast<std::size_t>(size - 1);
      b.stage_id = stg.stage_id;
      b.stop_required = i == 1;
      b.has_orientation = true;
      b.position_tol_m = stg.position_tol_m;
      b.orientation_tol_rad = stg.orientation_tol_rad;
      bounds.push_back(b);
    }
    for (auto& q : samples) {
      for (int j = 0; j < 18; ++j) {
        f >> q[j];
      }
    }
    task.q = samples.front();
    kmpc::WholeBodyGuards guards(config.params, task.q[kmpc::kIdxYaw]);
    const auto t0 = std::chrono::steady_clock::now();
    const auto cert = kmpc::time_and_certify_joint_path(
        kin, guards, task, policy, weights, samples, bounds, &config.collision,
        kmpc::kPlannerBudgetMs);
    const double ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0)
                          .count();
    std::printf("gate0 %s ok=%d ms=%.1f law=%.1f cert=%.1f n=%zu reason=%s\n",
                name.c_str(), cert.ok ? 1 : 0, ms, cert.time_law_ms,
                cert.certify_ms, samples.size(), cert.reason.c_str());
    EXPECT_TRUE(cert.ok) << name << " " << cert.reason;
  }
}

namespace {

struct GraspCase {
  const char* tag;
  bool left;
  kmpc::Vec3 prep;
  kmpc::Vec3 tip;
  kmpc::Vec4 quat;
  double prep_drop_max_mm;
  double tip_drop_max_mm;
};

const GraspCase kFourCases[] = {
    {"L_grasp", true, {0.456071795, 0.272798503, 0.715},
     {0.456071795, 0.272798503, 0.565},
     kmpc::tool_to_flange_quat_xyzw(
         kmpc::Vec4(0.778376915, 0.229195584, -0.312912199, 0.493644324)),
     190.0, 250.0},
    {"R_grasp", false, {0.428429119, -0.286684478, 0.710},
     {0.428429119, -0.286684478, 0.560},
     kmpc::tool_to_flange_quat_xyzw(
         kmpc::Vec4(-0.889968553, 0.101245522, 0.406442643, 0.180304456)),
     190.0, 250.0},
    {"L_place", true, {0.344039, 0.326951, 0.590},
     {0.584039, 0.326951, 0.590},
     kmpc::tool_to_flange_quat_xyzw(
         kmpc::Vec4(0.914958163, -0.014254729, -0.343611299, 0.211138909)),
     190.0, 260.0},
    {"R_place", false, {0.344039, -0.374951, 0.590},
     {0.584039, -0.374951, 0.590},
     kmpc::tool_to_flange_quat_xyzw(
         kmpc::Vec4(-0.851980633, 0.201084490, 0.138013856, 0.463299261)),
     190.0, 250.0},
};

struct PlannerBench {
  kmpc::Config config;
  std::unique_ptr<kmpc::Kinematics> kin;
  std::unique_ptr<kmpc::WholeBodyGuards> guards;
  kmpc::MotionConstraintPolicy policy;
  kmpc::TrajectoryCostWeights weights;
  kmpc::Vec18 q0 = kmpc::Vec18::Zero();
  kmpc::RobotState state;
};

PlannerBench make_bench() {
  PlannerBench b;
  b.config = kmpc::Config::load(
      std::string(KMPC_CONFIG_DIR) + "/joint_limits.yaml",
      std::string(KMPC_CONFIG_DIR) + "/kmpc_params.yaml");
  b.kin = std::make_unique<kmpc::Kinematics>(std::string(KMPC_URDF_DIR) +
                                             "/Light-duty wheeled robot.urdf");
  b.q0 = kmpc::test_fixture_q0();
  b.guards = std::make_unique<kmpc::WholeBodyGuards>(b.config.params,
                                                     b.q0[kmpc::kIdxYaw]);
  b.policy = kmpc::policy_from_config(b.config, 0.3);
  std::string why;
  b.weights = kmpc::load_trajectory_quality_weights(
      std::string(KMPC_CONFIG_DIR) + "/trajectory_quality.yaml", b.policy.dq_max,
      &why);
  b.state.q = b.q0;
  return b;
}

double body_drop_mm(const kmpc::Kinematics& kin, const kmpc::Vec18& q0,
                    const kmpc::Vec18& q) {
  return (kin.fk_pos(q0, "Body_Link").z() - kin.fk_pos(q, "Body_Link").z()) *
         1000.0;
}

}  // namespace

TEST(J4ActionDirection, FourCaseBodyDropStaysNearGate0) {
  PlannerBench bench = make_bench();
  kmpc::FastTrajectoryOptimizer opt(*bench.kin, bench.guards.get(),
                                    &bench.config.collision);
  for (const auto& c : kFourCases) {
    const auto task =
        make_prep_lin(bench.q0, c.left, c.prep, c.tip, c.quat, 14001);
    const auto plan =
        opt.plan(task, bench.state, bench.policy, bench.weights, kmpc::kPlannerBudgetMs);
    ASSERT_TRUE(plan.ok) << c.tag << " " << plan.reason;
    ASSERT_GE(plan.package.samples.size(), 2u) << c.tag;
    const std::size_t prep_idx =
        plan.package.stage_boundaries.empty()
            ? plan.package.samples.size() / 2
            : plan.package.stage_boundaries[0].sample_index;
    const double prep_mm =
        body_drop_mm(*bench.kin, bench.q0, plan.package.samples[prep_idx]);
    const double tip_mm =
        body_drop_mm(*bench.kin, bench.q0, plan.package.samples.back());
    const int elbow = kmpc::elbow_joint_index(c.left);
    const double elbow_deg =
        (plan.package.samples.back()[elbow] - bench.q0[elbow]) * 180.0 / kmpc::kPi;
    const int j6 = c.left ? 16 : 9;
    const int j7 = c.left ? 17 : 10;
    auto span_deg = [&](int joint) {
      double lo = 1e9;
      double hi = -1e9;
      for (const auto& q : plan.package.samples) {
        lo = std::min(lo, q[joint]);
        hi = std::max(hi, q[joint]);
      }
      return (hi - lo) * 180.0 / kmpc::kPi;
    };
    double lin_lo = 1e9;
    double lin_hi = -1e9;
    for (std::size_t i = prep_idx; i < plan.package.samples.size(); ++i) {
      lin_lo = std::min(lin_lo, plan.package.samples[i][j7]);
      lin_hi = std::max(lin_hi, plan.package.samples[i][j7]);
    }
    const double lin_j7_deg = (lin_hi - lin_lo) * 180.0 / kmpc::kPi;
    const std::size_t early = std::max<std::size_t>(1, prep_idx / 4);
    const double early_mm =
        body_drop_mm(*bench.kin, bench.q0, plan.package.samples[early]);
    const double early_body_frac = prep_mm > 1.0 ? early_mm / prep_mm : 1.0;
    const std::string frame(c.left ? kmpc::kEeFrameLeft : kmpc::kEeFrameRight);
    const auto p0 = bench.kin->fk_pos(bench.q0, frame);
    const auto pe = bench.kin->fk_pos(plan.package.samples[early], frame);
    const auto pp = bench.kin->fk_pos(plan.package.samples[prep_idx], frame);
    const double hand_den = std::max(1e-6, (pp - p0).norm());
    const double early_hand_frac = (pe - p0).norm() / hand_den;
    std::printf(
        "%s prep_drop_mm=%.1f tip_drop_mm=%.1f elbow_delta_deg=%.1f "
        "j6_span_deg=%.2f j7_span_deg=%.2f lin_j7_deg=%.2f "
        "early_body_frac=%.2f early_hand_frac=%.2f work_margin_deg=%.2f "
        "tcp_mm=%.2f gap_mm=%.1f ms=%.1f\n",
        c.tag, prep_mm, tip_mm, elbow_deg, span_deg(j6), span_deg(j7),
        lin_j7_deg, early_body_frac, early_hand_frac,
        plan.min_work_margin_rad * 180.0 / kmpc::kPi,
        plan.certificate.worst_tcp_endpoint_m * 1000.0,
        plan.certificate.self_collision_min_gap_m * 1000.0, plan.total_ms);
    // Floors are this task's own share of the hand drop, not a witness height.
    EXPECT_GT(prep_mm, 8.0) << c.tag;
    EXPECT_LT(prep_mm, c.prep_drop_max_mm) << c.tag;
    EXPECT_GT(tip_mm, 20.0) << c.tag;
    EXPECT_LT(tip_mm, c.tip_drop_max_mm) << c.tag;
    EXPECT_GT(elbow_deg, 25.0) << c.tag << " elbow stayed folded";
    EXPECT_GT(early_body_frac, 0.20) << c.tag << " torso still waits";
    EXPECT_GT(early_body_frac + 0.05, 0.45 * early_hand_frac)
        << c.tag << " arm reaches before the torso drops";
    if (std::string(c.tag).find("grasp") != std::string::npos) {
      const auto& pkg = plan.package;
      const auto& seam = pkg.samples[prep_idx];
      const double prep_time = kmpc::time_at_sample_index(pkg, prep_idx);
      const double half_degree = 0.5 * kmpc::kPi / 180.0;
      const int arm = c.left ? kmpc::kSliceLeft.begin : kmpc::kSliceRight.begin;
      double waist_start = -1.0;
      double arm_start = -1.0;
      double max_wrist_excursion = 0.0;
      for (const auto& tick : kmpc::trajectory_send_probe_grid(pkg, 0.004)) {
        kmpc::TrajectoryTimeSample s;
        ASSERT_TRUE(kmpc::sample_trajectory_at(pkg, tick.curve_s, &s, false));
        ASSERT_TRUE(s.ok);
        if (tick.curve_s >= prep_time) {
          max_wrist_excursion = std::max(
              max_wrist_excursion, (s.q - seam).segment<2>(j6).cwiseAbs().maxCoeff());
          continue;
        }
        const kmpc::Vec18 delta = s.q - bench.q0;
        if (waist_start < 0.0 && delta.head<3>().cwiseAbs().maxCoeff() >= half_degree) {
          waist_start = tick.send_s;
        }
        if (arm_start < 0.0 && delta.segment<7>(arm).cwiseAbs().maxCoeff() >= half_degree) {
          arm_start = tick.send_s;
        }
      }
      EXPECT_LE(max_wrist_excursion, 0.08 + 1e-8) << c.tag;
      ASSERT_GE(waist_start, 0.0) << c.tag;
      ASSERT_GE(arm_start, 0.0) << c.tag;
      EXPECT_NEAR(waist_start, arm_start, 0.25) << c.tag;
    }
    EXPECT_TRUE(plan.certificate.self_collision_ok) << c.tag;
    EXPECT_GT(plan.certificate.self_collision_min_gap_m, 0.03) << c.tag;
  }
}

TEST(J4ActionDirection, FieldLeftGraspUsesSmallJ1ThroughTheDescent) {
  PlannerBench bench = make_bench();
  const auto& c = kFourCases[0];
  const int j1 = kmpc::kSliceLeft.begin;
  const kmpc::FastTrajectoryOptimizer opt(*bench.kin, bench.guards.get(),
                                          &bench.config.collision);
  struct FieldInput {
    const char* name;
    bool second_capture;
    double target_dz_m;
    double start_squat_deg;
    double start_j1_deg;
  };
  const FieldInput inputs[] = {
      {"1796005221088123722", false, 0.0, 0.0, 0.0},
      {"1796005266787104590", true, 0.0, 0.0, 0.0},
      {"target 6 mm higher", false, 0.006, 0.0, 0.0},
      {"start squat 2 deg deeper, shoulder 4 deg ahead", false, 0.0, 2.0, 4.0},
  };
  for (const auto& input : inputs) {
    SCOPED_TRACE(input.name);
    auto& q = bench.state.q;
    q << 0.69830, -0.87264, -0.17454, -0.02613, -0.00171, 0.51533,
        -0.13652, -2.12658, -1.27523, -0.24291, 0.01394, -0.00171,
        0.51533, 0.13652, -2.12658, 1.27523, -0.24291, 0.01395;
    if (input.second_capture) {
      q.head<4>() << 0.69821, -0.87266, -0.17455, -0.02615;
      q[j1 + 1] = 0.51532;
    }
    q[0] += kmpc::deg_to_rad(input.start_squat_deg);
    q[1] -= kmpc::deg_to_rad(input.start_squat_deg);
    q[j1] += kmpc::deg_to_rad(input.start_j1_deg);
    bench.guards->set_yaw_pref(q[kmpc::kIdxYaw]);
    const kmpc::Vec3 target_offset(0.0, 0.0, input.target_dz_m);
    const auto task = make_prep_lin(q, c.left, c.prep + target_offset,
                                   c.tip + target_offset, c.quat, 14003);
    const auto plan = opt.plan(task, bench.state, bench.policy, bench.weights,
                               kmpc::kPlannerBudgetMs);
    ASSERT_TRUE(plan.ok) << plan.reason;
    ASSERT_TRUE(plan.certificate.passed);
    const auto& pkg = plan.package;
    ASSERT_EQ(pkg.stage_boundaries.size(), 2u);
    const auto& prep = pkg.stage_boundaries.front();
    EXPECT_FALSE(prep.stop_required);
    const double early_drop =
        body_drop_mm(*bench.kin, q, pkg.samples[prep.sample_index / 4]);
    const double prep_drop =
        body_drop_mm(*bench.kin, q, pkg.samples[prep.sample_index]);
    const double tip_drop = body_drop_mm(*bench.kin, q, pkg.samples.back());
    EXPECT_GT(early_drop, 10.0);
    EXPECT_GT(prep_drop, 40.0);
    EXPECT_GT(tip_drop, prep_drop);

    double j1_peak = 0.0;
    double outward_m = 0.0;
    const double start_y = bench.kin->fk_pos(q, task.frame).y();
    for (const auto& tick : kmpc::trajectory_send_probe_grid(pkg, 0.004)) {
      kmpc::TrajectoryTimeSample s;
      ASSERT_TRUE(kmpc::sample_trajectory_at(pkg, tick.curve_s, &s, false));
      ASSERT_TRUE(s.ok);
      j1_peak = std::max(j1_peak, std::abs(s.q[j1] - q[j1]));
      outward_m = std::max(outward_m,
                           bench.kin->fk_pos(s.q, task.frame).y() - start_y);
    }
    EXPECT_LE(kmpc::rad_to_deg(j1_peak), 41.0);
    EXPECT_LT(outward_m, 0.020);
    std::printf("field_left_grasp input=%s J1_peak_deg=%.2f outward_mm=%.2f prep_drop_mm=%.2f "
                "tip_drop_mm=%.2f duration_s=%.3f plan_ms=%.1f\n",
                input.name, kmpc::rad_to_deg(j1_peak), outward_m * 1000.0,
                prep_drop, tip_drop, plan.duration_s, plan.total_ms);
  }
}

TEST(J4ActionDirection, LiftedLeftHighPlaceUsesShortShoulderBranch) {
  PlannerBench bench = make_bench();
  auto& q = bench.state.q;
  // Last send sample of the 350 mm grasp and 1075 mm upright transfer.
  q << 0.178505, -0.200149, 0.154421, -0.163923, -0.001710299, 0.515325965,
      -0.136519736, -2.126579258, 1.275224474, -0.242914966, 0.013944964,
      -2.92137, 1.53906, 1.93712, 0.58513, 1.58741, -0.123425, -0.130131;
  bench.state.fresh = true;
  bench.policy = kmpc::policy_from_config(bench.config, 0.6);
  bench.guards->set_yaw_pref(q[kmpc::kIdxYaw]);
  kmpc::MotionTask task;
  task.q = q;
  task.left = true;
  task.frame = kmpc::kEeFrameLeft;
  kmpc::TaskStage goal;
  goal.geometry = kmpc::TaskGeometry::Waypoint;
  goal.position = kmpc::Vec3(0.344039, 0.326951, 1.49);
  goal.quat = kFourCases[2].quat;
  goal.has_orientation = true;
  goal.stop = kmpc::StageStop::StopRequired;
  task.stages = {goal};
  const kmpc::FastTrajectoryOptimizer opt(*bench.kin, bench.guards.get(),
                                          &bench.config.collision);
  const auto plan = opt.plan(task, bench.state, bench.policy, bench.weights,
                             kmpc::kPlannerBudgetMs);
  ASSERT_TRUE(plan.ok) << plan.reason;
  ASSERT_TRUE(plan.certificate.passed);
  const int arm = kmpc::kSliceLeft.begin;
  EXPECT_LT(plan.package.samples.back()[arm + 1], 0.0);
  double peak = 0.0;
  for (const auto& tick : kmpc::trajectory_send_probe_grid(plan.package, 0.004)) {
    kmpc::TrajectoryTimeSample s;
    ASSERT_TRUE(kmpc::sample_trajectory_at(plan.package, tick.curve_s, &s, false));
    ASSERT_TRUE(s.ok);
    peak = std::max(peak, std::abs(s.q[arm] - q[arm]));
  }
  const double direct_place_j1 = -2.04656;
  EXPECT_LE(peak, std::abs(direct_place_j1 - q[arm]));
  std::printf("lifted_left_high_place J1_peak_deg=%.2f J2_end_deg=%.2f "
              "duration_s=%.3f plan_ms=%.1f\n",
              kmpc::rad_to_deg(peak), kmpc::rad_to_deg(plan.package.samples.back()[arm + 1]),
              plan.duration_s, plan.total_ms);
}

TEST(J4ActionDirection, FieldRightGraspCertifiesTheVerticalDescent) {
  PlannerBench bench = make_bench();
  auto& q = bench.state.q;
  q << 0.69833, -0.87262, -0.17453, -0.02616, -0.00171, 0.51533,
      -0.13652, -2.12658, -1.27523, -0.24291, 0.01394, -0.00171,
      0.51533, 0.13652, -2.12658, 1.27523, -0.24291, 0.01395;
  const auto& c = kFourCases[1];
  const auto flange = kmpc::tool_to_flange_quat_xyzw(
      kmpc::Vec4(-0.785307554, 0.204189333, 0.328536754, 0.483386350));
  const auto weights = kmpc::load_trajectory_quality_weights(
      std::string(KMPC_CONFIG_DIR) + "/trajectory_quality.yaml",
      bench.config.limits.dq_max, nullptr);
  const kmpc::FastTrajectoryOptimizer opt(*bench.kin, bench.guards.get(),
                                          &bench.config.collision);
  for (const double lift_m : {0.0, 0.006}) {
    SCOPED_TRACE(lift_m);
    const kmpc::Vec3 offset(0.0, 0.0, lift_m);
    const auto task = make_prep_lin(q, false, c.prep + offset, c.tip + offset,
                                    flange, 1796005312403567273ULL);
    const auto plan = opt.plan(task, bench.state, bench.policy, weights,
                               kmpc::kPlannerBudgetMs);
    ASSERT_TRUE(plan.ok) << plan.reason;
    EXPECT_TRUE(plan.certificate.passed) << plan.certificate.fault_detail;
    EXPECT_TRUE(plan.certificate.j4_action.ok);
    const auto& pkg = plan.package;
    ASSERT_EQ(pkg.stage_boundaries.size(), 2u);
    EXPECT_FALSE(pkg.stage_boundaries.front().stop_required);
    EXPECT_TRUE(pkg.stage_boundaries.back().stop_required);
    const auto pose = bench.kin->fk(pkg.samples.back(), task.frame);
    const auto& tip = task.stages.back();
    EXPECT_LE((pose.col(3).head<3>() - tip.position).norm(), tip.position_tol_m);
    const double orientation_error = kmpc::ori_error_xyzw(
        flange, kmpc::rot_to_quat_xyzw(pose.block<3, 3>(0, 0))).norm();
    EXPECT_LE(orientation_error, tip.orientation_tol_rad);
  }
}

TEST(J4ActionDirection, AtTargetSingleLinKeepsTheMeasuredPosture) {
  PlannerBench bench = make_bench();
  kmpc::MotionTask task;
  task.generation = 14002;
  task.frame = kmpc::kEeFrameLeft;
  task.q = bench.q0;
  const auto pose = bench.kin->fk(task.q, task.frame);
  auto& stage = task.stages.emplace_back();
  stage.geometry = kmpc::TaskGeometry::Lin;
  stage.stop = kmpc::StageStop::StopRequired;
  stage.position = pose.col(3).head<3>() + kmpc::Vec3(0.004, 0.0, 0.0);
  stage.quat = kmpc::rot_to_quat_xyzw(pose.block<3, 3>(0, 0));
  stage.has_orientation = true;
  const auto plan = kmpc::FastTrajectoryOptimizer(
                        *bench.kin, bench.guards.get(), &bench.config.collision)
                        .plan(task, bench.state, bench.policy, bench.weights,
                              kmpc::kPlannerBudgetMs);
  ASSERT_TRUE(plan.ok) << plan.reason;
  EXPECT_TRUE(plan.certificate.passed);
  EXPECT_EQ(plan.package.generation, task.generation);
  EXPECT_EQ(plan.package.task_digest, kmpc::motion_task_digest(task));
  for (const auto& q : plan.package.samples) {
    EXPECT_TRUE(q.isApprox(task.q, 0.0));
  }
  kmpc::TrajectoryFollower follower(*bench.kin, bench.guards.get(), bench.policy);
  ASSERT_TRUE(follower.adopt(plan.package, task.q, kmpc::Vec18::Zero(), false));
  bool arrived = false;
  for (int tick = 0; tick < 30 && !arrived; ++tick) {
    const double stamp = 100.0 + tick * 0.02;
    const auto result = follower.step(
        task.q, 0.02, stamp, stamp,
        std::min(tick * 0.02, plan.package.time_law.duration_s));
    EXPECT_TRUE(result.q_follow.isApprox(task.q, 0.0));
    arrived = result.action == kmpc::FollowerAction::Arrived;
  }
  EXPECT_TRUE(arrived);
}

TEST(J4ActionDirection, ExplicitElbowSignIsNotReplaced) {
  PlannerBench bench = make_bench();
  const auto& c = kFourCases[0];
  auto task = make_prep_lin(bench.q0, c.left, c.prep, c.tip, c.quat, 14011);
  const int elbow = kmpc::elbow_joint_index(true);
  task.j4_action_dir.active = true;
  task.j4_action_dir.waist_yaw_sign = 0;
  task.j4_action_dir.elbow_sign = -1;
  task.j4_action_dir.waist_yaw_anchor_rad = bench.q0[kmpc::kIdxYaw];
  task.j4_action_dir.elbow_anchor_rad = bench.q0[elbow];
  kmpc::FastTrajectoryOptimizer opt(*bench.kin, bench.guards.get(),
                                    &bench.config.collision);
  const auto plan =
      opt.plan(task, bench.state, bench.policy, bench.weights, kmpc::kPlannerBudgetMs);
  const double delta = plan.ok ? plan.package.samples.back()[elbow] - bench.q0[elbow]
                               : 0.0;
  std::printf("explicit_elbow ok=%d delta_deg=%.2f reason=%s\n", plan.ok ? 1 : 0,
              delta * 180.0 / kmpc::kPi, plan.reason.c_str());
  EXPECT_FALSE(plan.ok && delta > 0.05) << plan.reason;
}

TEST(J4ActionDirection, ShortBudgetFailsBeforeSuccess) {
  PlannerBench bench = make_bench();
  const auto& c = kFourCases[0];
  const auto task = make_prep_lin(bench.q0, c.left, c.prep, c.tip, c.quat, 14021);
  kmpc::FastTrajectoryOptimizer opt(*bench.kin, bench.guards.get(),
                                    &bench.config.collision);
  const auto plan = opt.plan(task, bench.state, bench.policy, bench.weights, 0.0);
  std::printf("budget0 ok=%d hit=%d ms=%.1f reason=%s\n", plan.ok ? 1 : 0,
              plan.deadline_hit ? 1 : 0, plan.total_ms, plan.reason.c_str());
  EXPECT_FALSE(plan.ok);
  EXPECT_TRUE(plan.deadline_hit);
  EXPECT_NE(plan.reason.find("deadline"), std::string::npos) << plan.reason;
  EXPECT_LT(plan.total_ms, 20.0);
}

TEST(J4ActionDirection, PrepAckKeepsTheBoundary) {
  PlannerBench bench = make_bench();
  const auto& c = kFourCases[0];
  auto task = make_prep_lin(bench.q0, c.left, c.prep, c.tip, c.quat, 14031);
  task.stages[0].stop = kmpc::StageStop::StopRequired;
  task.stages[0].wait_for_external_ack = true;
  kmpc::FastTrajectoryOptimizer opt(*bench.kin, bench.guards.get(),
                                    &bench.config.collision);
  const auto plan =
      opt.plan(task, bench.state, bench.policy, bench.weights, kmpc::kPlannerBudgetMs);
  std::printf("prep_ack ok=%d reason=%s\n", plan.ok ? 1 : 0, plan.reason.c_str());
  ASSERT_TRUE(plan.ok) << plan.reason;
  ASSERT_FALSE(plan.package.stage_boundaries.empty());
  EXPECT_TRUE(plan.package.stage_boundaries[0].stop_required);
  EXPECT_TRUE(plan.package.stage_boundaries[0].wait_for_external_ack);

  kmpc::JointCurve sent;
  const auto grid =
      kmpc::trajectory_send_probe_grid(plan.package, 0.004);
  for (const auto& probe : grid) {
    kmpc::TrajectoryTimeSample s;
    if (kmpc::sample_trajectory_at(plan.package, probe.curve_s, &s, false) &&
        s.ok) {
      sent.push_back(s.q);
    }
  }
  ASSERT_GT(sent.size(), 200u);
  const auto send_bounds =
      kmpc::stage_boundaries_on_send_grid(plan.package, 0.004);
  ASSERT_FALSE(send_bounds.empty());
  EXPECT_GT(send_bounds[0].sample_index, sent.size() / 4)
      << "ACK seam must map to send-grid index, not path knot index";
  const auto exec = kmpc::check_j4_action_direction(
      sent, c.left, 2, &send_bounds, nullptr);
  EXPECT_GE(exec.waist.block_i1 + 1, sent.size() - 3);
  EXPECT_GE(exec.elbow.block_i1 + 1, sent.size() - 3);
}

TEST(J4ActionDirection, AckLinTailReverseIsScannedToTheLastSample) {
  PlannerBench bench = make_bench();
  const auto& c = kFourCases[0];
  auto task = make_prep_lin(bench.q0, c.left, c.prep, c.tip, c.quat, 14032);
  task.stages[0].stop = kmpc::StageStop::StopRequired;
  task.stages[0].wait_for_external_ack = true;
  kmpc::FastTrajectoryOptimizer opt(*bench.kin, bench.guards.get(),
                                    &bench.config.collision);
  const auto plan =
      opt.plan(task, bench.state, bench.policy, bench.weights, kmpc::kPlannerBudgetMs);
  ASSERT_TRUE(plan.ok) << plan.reason;
  kmpc::JointCurve sent;
  const auto grid = kmpc::trajectory_send_probe_grid(plan.package, 0.004);
  for (const auto& probe : grid) {
    kmpc::TrajectoryTimeSample s;
    if (kmpc::sample_trajectory_at(plan.package, probe.curve_s, &s, false) &&
        s.ok) {
      sent.push_back(s.q);
    }
  }
  ASSERT_GT(sent.size(), 200u);
  const auto send_bounds =
      kmpc::stage_boundaries_on_send_grid(plan.package, 0.004);
  ASSERT_FALSE(send_bounds.empty());
  const std::size_t seam = send_bounds[0].sample_index;
  ASSERT_LT(seam + 30, sent.size());
  const int elbow = kmpc::elbow_joint_index(c.left);
  const std::size_t i0 = sent.size() - 20;
  const std::size_t mid = i0 + 10;
  for (std::size_t i = i0 + 1; i <= mid; ++i) {
    sent[i][elbow] = sent[i - 1][elbow] + 0.01;
  }
  for (std::size_t i = mid + 1; i < sent.size(); ++i) {
    sent[i][elbow] = sent[i - 1][elbow] - 0.01;
  }
  const auto exec = kmpc::check_j4_action_direction(
      sent, c.left, 2, &send_bounds, nullptr);
  EXPECT_FALSE(exec.ok);
  EXPECT_GT(exec.elbow.first_violation, static_cast<int>(seam));
  EXPECT_GE(exec.elbow.block_i1 + 1, sent.size() - 3);

  auto reversed = plan.package;
  ASSERT_FALSE(reversed.stage_boundaries.empty());
  const std::size_t knot_seam = reversed.stage_boundaries[0].sample_index;
  ASSERT_GT(reversed.samples.size(), knot_seam + 8);
  kmpc::MotionTask cert_task = task;
  cert_task.j4_action_dir.active = true;
  cert_task.j4_action_dir.waist_yaw_anchor_rad =
      reversed.samples.front()[kmpc::kIdxYaw];
  cert_task.j4_action_dir.elbow_anchor_rad = reversed.samples.front()[elbow];
  const double waist_net = reversed.samples.back()[kmpc::kIdxYaw] -
                           reversed.samples.front()[kmpc::kIdxYaw];
  const double elbow_net =
      reversed.samples.back()[elbow] - reversed.samples.front()[elbow];
  cert_task.j4_action_dir.waist_yaw_sign =
      std::abs(waist_net) < 1e-4 ? 0 : (waist_net > 0.0 ? 1 : -1);
  cert_task.j4_action_dir.elbow_sign =
      std::abs(elbow_net) < 1e-4 ? 0 : (elbow_net > 0.0 ? 1 : -1);
  const std::size_t k0 = reversed.samples.size() - 12;
  const std::size_t kmid = k0 + 6;
  for (std::size_t i = k0 + 1; i <= kmid; ++i) {
    reversed.samples[i][elbow] = reversed.samples[i - 1][elbow] + 0.01;
  }
  for (std::size_t i = kmid + 1; i < reversed.samples.size(); ++i) {
    reversed.samples[i][elbow] = reversed.samples[i - 1][elbow] - 0.01;
  }
  const auto cert = kmpc::validate_actual_q_of_t(
      reversed, cert_task, bench.policy, *bench.kin, bench.guards.get(),
      &bench.config.collision);
  EXPECT_FALSE(cert.passed);
  EXPECT_FALSE(cert.j4_stage_mono_ok) << cert.first_fault;
  EXPECT_GT(cert.j4_action.elbow.first_violation, static_cast<int>(seam));
  EXPECT_GE(cert.j4_action.elbow.block_i1 + 1, sent.size() - 3);
}
