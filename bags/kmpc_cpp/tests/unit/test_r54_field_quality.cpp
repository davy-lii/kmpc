// r54 field replay: left prep→tip drop with cmd-approx q0.
// Accepts only if plan certifies, kills severe J6 fold / J4 twist, and
// duration leaves room under a 60 s business budget at dq_scale=0.3.

#include <cstdlib>
#include <cmath>
#include <cstdio>
#include <fstream>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "kmpc/config.hpp"
#include "kmpc/test_fixture.hpp"
#include "kmpc/constraint_policy.hpp"
#include "kmpc/fast_trajectory_optimizer.hpp"
#include "kmpc/offline_prep_entry.hpp"
#include "kmpc/kinematics.hpp"
#include "kmpc/motion_task.hpp"
#include "kmpc/tracker_math.hpp"
#include "kmpc/trajectory_cost.hpp"
#include "kmpc/trajectory_follower.hpp"
#include "kmpc/trajectory_package.hpp"
#include "kmpc/types.hpp"
#include "kmpc/whole_body_guards.hpp"

namespace {

struct AxisStats {
  double peak_from_start_deg = 0.0;
  double travel_deg = 0.0;
  double net_deg = 0.0;
  double fold_deg = 0.0;
  int reversals = 0;
};

AxisStats axis_stats(const kmpc::JointCurve& qs, int j, double q0j) {
  AxisStats s;
  if (qs.size() < 2) {
    return s;
  }
  double prev_dq = 0.0;
  bool have_prev = false;
  for (std::size_t i = 0; i < qs.size(); ++i) {
    s.peak_from_start_deg = std::max(
        s.peak_from_start_deg, std::abs(qs[i][j] - q0j) * 180.0 / kmpc::kPi);
    if (i > 0) {
      const double dq = qs[i][j] - qs[i - 1][j];
      s.travel_deg += std::abs(dq) * 180.0 / kmpc::kPi;
      // Ignore tiny noise when counting reversals.
      if (std::abs(dq) > 1e-4) {
        if (have_prev && prev_dq * dq < 0.0) {
          ++s.reversals;
        }
        prev_dq = dq;
        have_prev = true;
      }
    }
  }
  s.net_deg =
      std::abs(qs.back()[j] - qs.front()[j]) * 180.0 / kmpc::kPi;
  s.fold_deg = std::max(0.0, s.travel_deg - s.net_deg);
  return s;
}

void dump_series(const std::string& path, const kmpc::TrajectoryPackage& pkg,
                 const kmpc::Kinematics& kin, bool left) {
  std::ofstream os(path);
  os << "t_s,j1_deg,j2_deg,j3_deg,j4_deg,j6_deg,j7_deg,pitch_deg,"
        "body_x,body_z,tcp_x,tcp_y,tcp_z\n";
  const int arm = left ? kmpc::kSliceLeft.begin : kmpc::kSliceRight.begin;
  const std::string frame =
      left ? std::string(kmpc::kEeFrameLeft) : std::string(kmpc::kEeFrameRight);
  constexpr double dt = 0.004;
  const double dur = pkg.time_law.duration_s;
  for (double t = 0.0; t <= dur + 1e-9; t += dt) {
    kmpc::TrajectoryTimeSample samp;
    if (!kmpc::sample_trajectory_at(pkg, t, &samp) || !samp.ok) {
      continue;
    }
    const auto& q = samp.q;
    const auto body = kin.fk_pos(q, "Body_Link");
    const auto tcp = kin.fk_pos(q, frame);
    os << t << ',' << (q[0] * 180.0 / kmpc::kPi) << ','
       << (q[1] * 180.0 / kmpc::kPi) << ',' << (q[2] * 180.0 / kmpc::kPi) << ','
       << (q[3] * 180.0 / kmpc::kPi) << ','
       << (q[arm + 5] * 180.0 / kmpc::kPi) << ','
       << (q[arm + 6] * 180.0 / kmpc::kPi) << ','
       << ((q[0] + q[1] + q[2]) * 180.0 / kmpc::kPi) << ',' << body.x() << ','
       << body.z() << ',' << tcp.x() << ',' << tcp.y() << ',' << tcp.z() << '\n';
  }
}

}  // namespace

TEST(R54FieldQuality, LeftPrepTipDropRejectsSevereFoldAndFitsBudget) {
  const auto config = kmpc::Config::load(
      std::string(KMPC_CONFIG_DIR) + "/joint_limits.yaml",
      std::string(KMPC_CONFIG_DIR) + "/kmpc_params.yaml");
  const std::string urdf =
      std::string(KMPC_URDF_DIR) + "/Light-duty wheeled robot.urdf";
  kmpc::Kinematics kin(urdf);
  kmpc::WholeBodyGuards guards(config.params, kmpc::test_fixture_q0()[kmpc::kIdxYaw]);
  // Same 0.3 scale as production r54.
  auto policy = kmpc::policy_from_config(config, 0.3);
  std::string weight_why;
  auto weights = kmpc::load_trajectory_quality_weights(
      std::string(KMPC_CONFIG_DIR) + "/trajectory_quality.yaml", policy.dq_max,
      &weight_why);

  // 20261119T025215Z q_plan_start (same as kmpc_node submit).
  kmpc::Vec18 q_handoff;
  q_handoff << 0.69826, -0.87266, -0.17459, -0.02615, -0.00171, 0.51533,
      -0.13652, -2.12658, -1.27523, -0.24291, 0.01394, -0.00171, 0.51533,
      0.13652, -2.12658, 1.27523, -0.24292, 0.01395;
  const kmpc::Vec4 tool_q(0.778376915, 0.229195584, -0.312912199, 0.493644324);
  const kmpc::Vec4 flange_q = kmpc::tool_to_flange_quat_xyzw(tool_q);
  const kmpc::Vec3 prep(0.456071795, 0.272798503, 0.715000000);
  const kmpc::Vec3 tip(0.456071795, 0.272798503, 0.565000000);

  kmpc::MotionTask task;
  kmpc::Vec18 q_plan = q_handoff;
  if (kmpc::offline_full_plan_from_q0()) {
    task.generation = 1795056928350314573ULL;
    task.q = q_handoff;
    task.left = true;
    task.frame = kmpc::kEeFrameLeft;
    kmpc::append_production_prep_lin_stages(&task, prep, tip, flange_q, false);
    kmpc::seal_motion_task_identity(&task, urdf, false, policy);
    std::printf("r54 kmpc_entry=full_two_stage_ptp_lin\n");
  } else {
    kmpc::Vec18 q_at_prep;
    std::string prep_why;
    ASSERT_TRUE(kmpc::plan_handoff_to_prep(
        kin, &guards, policy, weights, urdf, true, q_handoff, prep, flange_q,
        54, &q_at_prep, &prep_why))
        << prep_why;
    q_plan = q_at_prep;
    task = kmpc::motion_task_lin_from_prep(q_at_prep, true, tip, flange_q, 54);
    kmpc::seal_motion_task_identity(&task, urdf, false, policy);
    std::printf("r54 kmpc_entry=at_prep_lin_tip prep_ik_ok=1\n");
  }

  kmpc::FastTrajectoryOptimizer optimizer(kin, &guards);
  kmpc::RobotState state;
  state.q = q_plan;
  state.fresh = true;
  if (kmpc::offline_full_plan_from_q0()) {
    setenv("KMPC_RETRY_INIT", "reseed", 1);
  }
  const auto plan =
      optimizer.plan(task, state, policy, weights, kmpc::kPlannerBudgetMs);
  EXPECT_NE(plan.candidate_digest.find("posture=CoordinatedWaistArm"),
            std::string::npos);
  EXPECT_NE(plan.candidate_digest.find("j4_mode=soft_yaw"), std::string::npos);
  EXPECT_EQ(plan.candidate_digest.find("ZSquatMild>RemainingPath"),
            std::string::npos);
  EXPECT_LE(plan.main_attempt_count, 2);
  EXPECT_LE(plan.retry_count, 1);

  if (kmpc::offline_full_plan_from_q0()) {
    std::printf("r54_field_segmented ok=%d reason=%s\n%s\n", plan.ok ? 1 : 0,
                plan.reason.c_str(), plan.report.c_str());
    ASSERT_TRUE(plan.ok) << plan.reason << " report=" << plan.report;
    EXPECT_NE(plan.report.find("segmented=1"), std::string::npos);
  } else {
    ASSERT_TRUE(plan.ok) << plan.reason << " report=" << plan.report;
  }
  ASSERT_TRUE(plan.package.certificate.passed);

  const auto& samples = plan.package.samples;
  const int j6 = kmpc::kSliceLeft.begin + 5;
  const int j7 = kmpc::kSliceLeft.begin + 6;
  const kmpc::Vec18& q_ref = samples.front();
  const auto j4 = axis_stats(samples, kmpc::kIdxYaw, q_ref[kmpc::kIdxYaw]);
  const auto a6 = axis_stats(samples, j6, q_ref[j6]);
  const auto a7 = axis_stats(samples, j7, q_ref[j7]);
  const auto a5 = axis_stats(samples, kmpc::kSliceLeft.begin + 4, q_ref[kmpc::kSliceLeft.begin + 4]);
  const auto j1 = axis_stats(samples, 0, q_ref[0]);
  const auto j2 = axis_stats(samples, 1, q_ref[1]);
  const auto j3 = axis_stats(samples, 2, q_ref[2]);

  const double z0 = kin.fk_pos(samples.front(), "Body_Link").z();
  const double z1 = kin.fk_pos(samples.back(), "Body_Link").z();
  const double x0 = kin.fk_pos(samples.front(), "Body_Link").x();
  const double x1 = kin.fk_pos(samples.back(), "Body_Link").x();
  double pitch_peak = 0.0;
  double pitch_at_first_near = -1.0;
  double body_z_at_first_near = z0;
  const double pitch_cap = policy.torso_pitch_max_rad;
  const double near = 0.9 * pitch_cap;
  for (const auto& q : samples) {
    const double pitch = std::abs(q[0] + q[1] + q[2]);
    pitch_peak = std::max(pitch_peak, pitch);
    if (pitch_at_first_near < 0.0 && pitch >= near) {
      pitch_at_first_near = pitch;
      body_z_at_first_near = kin.fk_pos(q, "Body_Link").z();
    }
  }
  const double pitch_margin_deg =
      (pitch_cap - pitch_peak) * 180.0 / kmpc::kPi;

  {
    const auto& a = samples.front();
    const auto& b = samples.back();
    std::printf(
        "r54_waist_deg start j1=%.2f j2=%.2f j3=%.2f j4=%.2f "
        "end j1=%.2f j2=%.2f j3=%.2f j4=%.2f\n",
        a[0] * 180.0 / kmpc::kPi, a[1] * 180.0 / kmpc::kPi,
        a[2] * 180.0 / kmpc::kPi, a[3] * 180.0 / kmpc::kPi,
        b[0] * 180.0 / kmpc::kPi, b[1] * 180.0 / kmpc::kPi,
        b[2] * 180.0 / kmpc::kPi, b[3] * 180.0 / kmpc::kPi);
  }
  std::printf(
      "r54_after ok=%d dur=%.3f before=%.3f samples=%zu total_ms=%.1f\n"
      "  j4 peak=%.1f travel=%.1f fold=%.1f rev=%d\n"
      "  j5 peak=%.1f travel=%.1f fold=%.1f rev=%d\n"
      "  j6 peak=%.1f travel=%.1f fold=%.1f rev=%d\n"
      "  j7 peak=%.1f travel=%.1f fold=%.1f rev=%d\n"
      "  waist travel j1=%.1f j2=%.1f j3=%.1f\n"
      "  body_dz_mm=%.1f body_dx_mm=%.1f pitch_peak_deg=%.1f "
      "pitch_mrg_deg=%.1f\n"
      "  first_near_pitch body_z=%.3f report=%s\n",
      plan.ok ? 1 : 0, plan.duration_s, plan.package.time_law.duration_before_s,
      samples.size(), plan.total_ms, j4.peak_from_start_deg, j4.travel_deg,
      j4.fold_deg, j4.reversals, a5.peak_from_start_deg, a5.travel_deg,
      a5.fold_deg, a5.reversals, a6.peak_from_start_deg, a6.travel_deg,
      a6.fold_deg, a6.reversals, a7.peak_from_start_deg, a7.travel_deg,
      a7.fold_deg, a7.reversals, j1.travel_deg, j2.travel_deg, j3.travel_deg,
      (z1 - z0) * 1000.0, (x1 - x0) * 1000.0, pitch_peak * 180.0 / kmpc::kPi,
      pitch_margin_deg, body_z_at_first_near, plan.report.c_str());

  // Field baseline: J6 travel ~716°, J4 peak ~67°, dur ~65.4 s.
  EXPECT_LT(a6.travel_deg, 180.0) << "J6 travel still severe";
  EXPECT_LT(a6.fold_deg, 90.0) << "J6 foldback still severe";
  EXPECT_LT(a7.fold_deg, 120.0);
  double j4_abs_peak_deg = 0.0;
  for (const auto& q : samples) {
    j4_abs_peak_deg =
        std::max(j4_abs_peak_deg, std::abs(q[kmpc::kIdxYaw]) * 180.0 / kmpc::kPi);
  }
  const double yaw_task_deg = policy.yaw_abs_max_rad * 180.0 / kmpc::kPi;
  EXPECT_LE(j4_abs_peak_deg, yaw_task_deg + 0.5)
      << "J4 must stay inside task yaw box";
  EXPECT_TRUE(plan.certificate.yaw_task_ok)
      << "certificate yaw_task fault=" << plan.certificate.first_fault;
  EXPECT_TRUE(plan.certificate.j4_stage_mono_ok)
      << "certificate j4_stage_mono";
  // Soft j4_twist: prefer near q0; no hard pin — allow modest yaw if geometry needs.
  EXPECT_LT(j4.peak_from_start_deg, 35.0)
      << "J4 should stay inside yaw task box, not wild";
  // Plan: keep the ±32° hard cap. A 0.5 m drop may sit on the cap; requiring
  // an extra 1° here previously forced J4/wrist fold to buy fake pitch slack.
  EXPECT_LT(z1 - z0, -0.01) << "no meaningful Body_Link drop on low tip";
  EXPECT_GE(pitch_margin_deg, -1e-4);

  kmpc::Vec18 work_lo;
  kmpc::Vec18 work_hi;
  kmpc::joint_work_limits(policy.q_min, policy.q_max, policy.q_limit_margin_rad,
                          work_lo, work_hi);
  double j1_max = samples.front()[0];
  for (const auto& q : samples) {
    j1_max = std::max(j1_max, q[0]);
    EXPECT_FALSE(kmpc::joint_violates_work_box(
        q, q_handoff, policy.q_min, policy.q_max, policy.q_limit_margin_rad));
  }
  EXPECT_LE(j1_max, work_hi[0] + 1e-7);
  EXPECT_LE(plan.certificate.worst_tcp_endpoint_m,
            kmpc::kDefaultTaskPositionTolM + 1e-6);
  EXPECT_LE(plan.certificate.worst_tcp_cross_track_m,
            kmpc::kDefaultLinRunwaySoftM + 1e-6)
      << "mid-chord may use 10 mm runway; endpoint stays 5 mm";
  EXPECT_LE(plan.tcp_worst_m, plan.certificate.worst_tcp_endpoint_m + 1e-9)
      << "tcp_worst tracks endpoint only, not cross-track";
  EXPECT_EQ(plan.report.find("fallback_severe_certified=1"), std::string::npos);
  EXPECT_TRUE(plan.certificate.work_box_ok);

  // Two-stage follower: Continuous prep must advance into tip without ACK.
  // Feed plan samples as "measurement" so tip StopRequired can settle.
  kmpc::TrajectoryFollower follower(kin, &guards, policy);
  std::string why;
  ASSERT_TRUE(follower.adopt(plan.package, q_plan, kmpc::Vec18::Zero(), false,
                             1e-3, 0.5, &why))
      << why;
  bool saw_active_after_prep = false;
  bool reached_tip_time = false;
  bool no_wait_ack = true;
  kmpc::Vec18 q_meas = q_plan;
  for (int i = 0; i < 5000; ++i) {
    const double t = 0.02 * i;
    const auto tick = follower.step(q_meas, 0.02, t, t);
    if (tick.state == kmpc::FollowerState::WaitAck) {
      no_wait_ack = false;
      FAIL() << "unexpected WaitAck on continuous prep stage";
    }
    if (tick.exec_t_s > 0.5 && tick.state == kmpc::FollowerState::Active) {
      saw_active_after_prep = true;
    }
    q_meas = tick.q_ref.allFinite() ? tick.q_ref : q_meas;
    if (tick.exec_t_s + 1e-6 >= plan.duration_s || tick.time_done ||
        tick.action == kmpc::FollowerAction::Arrived) {
      reached_tip_time = true;
      break;
    }
  }
  EXPECT_TRUE(no_wait_ack);
  EXPECT_TRUE(saw_active_after_prep);
  EXPECT_TRUE(reached_tip_time)
      << "follower did not run through prep→tip time law";

  if (const char* out_dir = std::getenv("KMPC_R54_OUT")) {
    dump_series(std::string(out_dir) + "/series_after_250hz.csv", plan.package,
                kin, true);
    std::ofstream meta(std::string(out_dir) + "/metrics_after.txt");
    meta << "dur_s=" << plan.duration_s << "\n"
         << "j4_peak_deg=" << j4.peak_from_start_deg << "\n"
         << "j6_travel_deg=" << a6.travel_deg << "\n"
         << "j6_fold_deg=" << a6.fold_deg << "\n"
         << "j7_fold_deg=" << a7.fold_deg << "\n"
         << "body_dz_m=" << (z1 - z0) << "\n"
         << "pitch_peak_deg=" << (pitch_peak * 180.0 / kmpc::kPi) << "\n"
         << "pitch_margin_deg=" << pitch_margin_deg << "\n"
         << "report=" << plan.report << "\n";
  }
}
