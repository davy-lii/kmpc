#include "kmpc/dual_arm_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <sstream>

#include "kmpc/self_collision.hpp"
#include "kmpc/time_parameterizer.hpp"
#include "kmpc/tracker_math.hpp"
#include "kmpc/z_squat_shape.hpp"

namespace kmpc {
namespace {

using Clock = std::chrono::steady_clock;

bool valid_dual_point(const TaskStage& stage) {
  return stage.geometry == TaskGeometry::Ptp &&
         stage.stop == StageStop::StopRequired && !stage.wait_for_external_ack &&
         stage.position.allFinite() && stage.quat.allFinite() &&
         (!stage.has_orientation || stage.quat.norm() > 1e-6) &&
         std::isfinite(stage.position_tol_m) && stage.position_tol_m > 0.0 &&
         std::isfinite(stage.orientation_tol_rad) && stage.orientation_tol_rad > 0.0;
}

uint32_t dual_path_id(const JointCurve& samples) {
  uint32_t hash = 2166136261u;
  for (const Vec18& q : samples) {
    for (int i = 0; i < kNDof; ++i) {
      hash ^= static_cast<uint32_t>(std::llround(q[i] * 1e6));
      hash *= 16777619u;
    }
  }
  return hash == 0 ? 1u : hash;
}

uint64_t model_digest(const std::string& identity) {
  uint64_t hash = 14695981039346656037ull;
  for (unsigned char c : identity) {
    hash ^= c;
    hash *= 1099511628211ull;
  }
  return hash;
}

JointCurve joint_curve(const Kinematics& kin, const Vec18& start,
                       const Vec18& end, bool early_fold) {
  constexpr int intervals = 32;
  double waist_ratio = 1.0;
  if (early_fold) {
    const double z0 = kin.fk_pos(start, "Body_Link").z();
    const double drop = z0 - kin.fk_pos(end, "Body_Link").z();
    const double early_z = z0 - kZSquatEarlyPrepDropShare * drop;
    constexpr double quarter = 0.25;
    const Vec18 delta = end - start;
    if (drop > 0.0 && kin.fk_pos(start + quarter * delta, "Body_Link").z() > early_z) {
      double lo = quarter;
      double hi = 1.0;
      for (int i = 0; i < 12; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (kin.fk_pos(start + mid * delta, "Body_Link").z() > early_z) {
          lo = mid;
        } else {
          hi = mid;
        }
      }
      waist_ratio = quarter * (1.0 - hi) / (hi * (1.0 - quarter));
    }
  }
  JointCurve curve;
  curve.reserve(intervals + 1);
  curve.push_back(start);
  for (int i = 1; i < intervals; ++i) {
    const double s = static_cast<double>(i) / intervals;
    Vec18 q = start + s * (end - start);
    const double w = s / (s + waist_ratio * (1.0 - s));
    q.head<3>() = start.head<3>() + w * (end.head<3>() - start.head<3>());
    curve.push_back(q);
  }
  curve.push_back(end);
  return curve;
}

}  // namespace

FastPlanResult plan_dual_arm_point(
    const Kinematics& kin, const WholeBodyGuards* guards,
    const CollisionSpec* collision, const MotionTask& task,
    const RobotState& state, const MotionConstraintPolicy& policy,
    double deadline_ms) {
  const auto started = Clock::now();
  const auto deadline = deadline_ms < 0.0
      ? Clock::time_point::max()
      : started + std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double, std::milli>(deadline_ms));
  FastPlanResult result;
  result.generation = task.generation;
  result.task_digest = motion_task_digest(task);
  const auto finish = [&] {
    result.total_ms = std::chrono::duration<double, std::milli>(
        Clock::now() - started).count();
    if (Clock::now() >= deadline) {
      result.ok = false;
      result.package = TrajectoryPackage{};
      result.certificate = TrajectoryCertificate{};
      result.reason = "deadline";
      result.deadline_hit = true;
    }
    return std::move(result);
  };
  if (Clock::now() >= deadline) return finish();
  if (!task.right_target || !task.left || task.frame != kEeFrameLeft ||
      task.stages.size() != 1 || !valid_dual_point(task.stages.front()) ||
      !valid_dual_point(*task.right_target) ||
      task.stages.front().stage_id != task.right_target->stage_id ||
      task.j4_action_dir.active || task.waist_z.active || !task.seed_knots.empty()) {
    result.reason = "invalid_dual_point";
    return finish();
  }
  if (!state.fresh || !state.q.allFinite() ||
      (state.dq_known && !state.dq.allFinite()) ||
      joint_violates_hard_box(state.q, policy.q_min, policy.q_max)) {
    result.reason = "invalid_dual_start";
    return finish();
  }
  if (!guards || !collision || !collision->enable || collision->pairs.empty()) {
    result.reason = "dual_collision_unavailable";
    return finish();
  }
  const CollisionSpec cross_arm = dual_arm_collision_spec(*collision);
  if (!cross_arm.enable || cross_arm.pairs.empty()) {
    result.reason = "dual_collision_unavailable";
    return finish();
  }

  MotionTask left = task;
  left.right_target.reset();
  left.q = state.q;
  left.dq = state.dq;
  left.dq_known = state.dq_known;
  MotionTask right = left;
  right.left = false;
  right.frame = kEeFrameRight;
  right.stages = {*task.right_target};

  // With no orientation contract, use the starting flange orientation as a
  // seed for the existing pose IK. Certification still uses the caller's goal.
  for (MotionTask* arm : {&left, &right}) {
    if (!arm->stages.front().has_orientation) {
      const auto pose = kin.fk(state.q, arm->frame);
      arm->stages.front().quat = rot_to_quat_xyzw(pose.block<3, 3>(0, 0));
    }
  }
  const bool left_descends = squat_shape_required(left, kin);
  const bool right_descends = squat_shape_required(right, kin);
  const bool shared_descent = left_descends && right_descends;

  result.reason = "dual_point_unreachable";
  JointCurve tried_waists;
  const auto try_waist = [&](const Vec18& waist_seed) {
    if (Clock::now() >= deadline ||
        std::any_of(tried_waists.begin(), tried_waists.end(), [&](const Vec18& q) {
          return (q.head<kNWaist>() - waist_seed.head<kNWaist>()).cwiseAbs().maxCoeff() <= 1e-6;
        })) {
      return false;
    }
    tried_waists.push_back(waist_seed);
    ++result.candidates_tried;
    Vec18 seed = state.q;
    seed.head<kNWaist>() = waist_seed.head<kNWaist>();
    if (joint_violates_effective_work_box(seed, state.q, policy) ||
        joint_violates_yaw_task_box(seed, policy)) {
      return false;
    }
    MotionTask left_seed = left;
    MotionTask right_seed = right;
    left_seed.q = seed;
    right_seed.q = seed;
    Vec18 left_end;
    Vec18 right_end;
    if (!solve_fixed_waist_endpoint(kin, left_seed, policy, &left_end, &collision->wrist) ||
        Clock::now() >= deadline ||
        !solve_fixed_waist_endpoint(kin, right_seed, policy, &right_end, &collision->wrist) ||
        Clock::now() >= deadline) {
      return false;
    }
    Vec18 end = seed;
    end.segment<kNArm>(kSliceLeft.begin) = left_end.segment<kNArm>(kSliceLeft.begin);
    end.segment<kNArm>(kSliceRight.begin) = right_end.segment<kNArm>(kSliceRight.begin);

    TrajectoryPackage package;
    package.generation = task.generation;
    package.start_q = state.q;
    package.start_dq = state.dq;
    package.start_dq_known = state.dq_known;
    package.task_digest = result.task_digest;
    package.model_digest = model_digest(task.model_digest);
    package.limits_digest = limits_digest_of(policy);
    package.left_target = task.stages.front();
    package.right_target = task.right_target;
    package.samples = joint_curve(kin, state.q, end, shared_descent);
    const std::size_t last = package.samples.size() - 1;
    const auto& stage = task.stages.front();
    package.stage_boundaries = {{
        last, stage.stage_id, true, false, stage.position_tol_m,
        stage.orientation_tol_rad, stage.has_orientation}};
    if (!paired_targets_reached(package, kin, package.samples.back())) {
      result.reason = "dual_endpoint_outside_tolerance";
      return false;
    }

    if (shared_descent) {
      for (const MotionTask* arm : {&left, &right}) {
        const auto shape = check_prep_z_squat_shape(*arm, package, kin, last);
        if (shape.checked && !shape.ok) {
          result.reason = "dual_z_squat:" + shape.detail;
          return false;
        }
      }
    }

    const auto timing_start = Clock::now();
    package.time_law = TimeParameterizer().compute(
        package.samples, policy, package.stage_boundaries, &kin, collision,
        nullptr, &deadline, 1.0, {}, TimeLawProfile::JointRateEnvelope);
    result.time_law_ms += std::chrono::duration<double, std::milli>(
        Clock::now() - timing_start).count();
    if (!package.time_law.ok) {
      result.reason = "dual_time_law:" + package.time_law.reason;
      return false;
    }
    const auto certify_start = Clock::now();
    auto cert = validate_actual_q_of_t(
        package, left, policy, kin, guards, collision, &deadline);
    const auto record_certify_time = [&] {
      result.certify_ms += std::chrono::duration<double, std::milli>(
          Clock::now() - certify_start).count();
    };
    if (!cert.passed) {
      record_certify_time();
      result.reason = std::string("dual_left:") + cert.first_fault;
      return false;
    }
    const auto right_cert = validate_actual_q_of_t(
        package, right, policy, kin, guards, &cross_arm, &deadline);
    record_certify_time();
    if (!right_cert.passed) {
      result.reason = std::string("dual_right:") + right_cert.first_fault;
      return false;
    }

    // Take the more restrictive result from each certificate. The first
    // checks original collisions and the second checks all cross-arm pairs.
    cert.min_joint_margin_rad = std::min(cert.min_joint_margin_rad, right_cert.min_joint_margin_rad);
    cert.min_work_margin_rad = std::min(cert.min_work_margin_rad, right_cert.min_work_margin_rad);
    cert.min_pitch_margin_rad = std::min(cert.min_pitch_margin_rad, right_cert.min_pitch_margin_rad);
    cert.worst_tcp_endpoint_m = std::max(cert.worst_tcp_endpoint_m, right_cert.worst_tcp_endpoint_m);
    cert.self_collision_min_gap_m = std::min(cert.self_collision_min_gap_m,
                                            right_cert.self_collision_min_gap_m);
    package.path_id = dual_path_id(package.samples);
    package.certificate.passed = true;
    package.certificate.continuous_certified = false;
    package.certificate.sampled_only = true;
    package.certificate.coverage = cert.coverage_note;
    package.certificate.min_joint_margin_rad = cert.min_joint_margin_rad;
    package.certificate.min_work_margin_rad = cert.min_work_margin_rad;
    package.certificate.min_pitch_margin_rad = cert.min_pitch_margin_rad;
    package.certificate.worst_tcp_endpoint_m = cert.worst_tcp_endpoint_m;
    package.certificate.first_fault = cert.first_fault;

    const Vec3 body_delta = kin.fk_pos(end, "Body_Link") -
                            kin.fk_pos(state.q, "Body_Link");
    std::ostringstream diag;
    diag << "dual_ptp candidates=" << result.candidates_tried
         << " tip_mm=" << 1000.0 * cert.worst_tcp_endpoint_m
         << " min_gap_mm=" << 1000.0 * cert.self_collision_min_gap_m
         << " body_dz_mm=" << 1000.0 * body_delta.z();
    result.candidate_digest = diag.str();
    package.quality_report = result.candidate_digest;
    result.ok = true;
    result.reason = package.planner;
    result.generation = package.generation;
    result.model_digest = package.model_digest;
    result.limits_digest = package.limits_digest;
    result.duration_s = package.time_law.duration_s;
    result.software_limited = package.time_law.software_limited;
    result.tcp_worst_m = cert.worst_tcp_endpoint_m;
    result.min_hard_margin_rad = cert.min_joint_margin_rad;
    result.min_work_margin_rad = cert.min_work_margin_rad;
    result.body_dx_m = body_delta.x();
    result.body_dz_m = body_delta.z();
    result.certificate = std::move(cert);
    result.package = std::move(package);
    return true;
  };

  if (!shared_descent && try_waist(state.q)) return finish();
  if (task.waist_locked) return finish();

  const double initial_pitch = state.q.head<3>().sum();
  // Start with the shallower Z-fold used for ordinary approach poses. A
  // paired PTP names just the current goals, so use extra waist travel only
  // when a shallower whole-body pose cannot serve both hands.
  for (const double share : {kZSquatPrepShare, 0.18, 0.24}) {
    for (const MotionTask* arm : {&left, &right}) {
      if (Clock::now() >= deadline) return finish();
      if (!squat_shape_required(*arm, kin)) continue;
      WaistZPath waist;
      if (!build_shared_z_waist_path(kin, *arm, policy, share,
                                    kZSquatTipShare, 0.0, &waist, nullptr)) {
        continue;
      }
      Vec18 seed = state.q;
      seed.head<3>() = Eigen::Map<const Vec3>(waist.q_prep);
      // The waist hint ranks its height, so it can contain extra pitch.
      // Keep the measured pitch when probing the shallow Z fold.
      seed[2] = initial_pitch - seed[0] - seed[1];
      if (try_waist(seed)) return finish();
    }
  }
  // A deeper fold or small pitch adjustment may still reach both goals.
  for (double pitch_offset : {0.0, 4.0, -4.0, 8.0, -8.0}) {
    for (const MotionTask* arm : {&left, &right}) {
      if (!squat_shape_required(*arm, kin)) continue;
      for (double share : {kZSquatTipShare, 0.40, 0.50, 0.65}) {
        if (Clock::now() >= deadline) return finish();
        WaistZPath waist;
        if (!build_single_descent_waist_path(kin, *arm, policy, share,
                initial_pitch + deg_to_rad(pitch_offset), &waist)) continue;
        Vec18 seed = state.q;
        seed.head<3>() = Eigen::Map<const Vec3>(waist.q_tip);
        if (try_waist(seed)) return finish();
      }
    }
    for (const MotionTask* arm : {&left, &right}) {
      if (Clock::now() >= deadline) return finish();
      const auto poses = search_single_approach_poses(
          kin, *arm, policy, deg_to_rad(pitch_offset), deadline, false);
      for (const auto& seed : poses) {
        if (try_waist(seed)) return finish();
      }
    }
  }
  return finish();
}

}  // namespace kmpc
