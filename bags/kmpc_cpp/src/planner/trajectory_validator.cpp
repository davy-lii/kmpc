#include "kmpc/trajectory_validator.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <vector>

#include "kmpc/collision_query.hpp"
#include "kmpc/j4_action_direction.hpp"
#include "kmpc/self_collision.hpp"
#include "kmpc/constraint_policy.hpp"
#include "kmpc/tracker_math.hpp"

namespace kmpc {
namespace {

constexpr double kLegacyHardTubeM = 0.20;
// Grasp path contract measured from the action start, independent of the
// absolute shoulder angle and the hardware joint box.
constexpr double kLeftGraspJ1ExcursionRad = kPi / 2.0;

bool left_grasp_j1_exceeds_excursion(const Vec18& start, const Vec18& q) {
  const int j1 = kSliceLeft.begin;
  return std::abs(q[j1] - start[j1]) > kLeftGraspJ1ExcursionRad;
}

void note(const char** fault, const char* why) {
  if (*fault == nullptr) {
    *fault = why;
  }
}

double pitch_abs(const Vec18& q) { return std::abs(q[0] + q[1] + q[2]); }

// Distance from p to segment ab; returns distance and the clamped parameter.
double segment_distance(const Vec3& p, const Vec3& a, const Vec3& b) {
  const Vec3 ab = b - a;
  const double ab2 = ab.squaredNorm();
  if (ab2 < 1e-16) {
    return (p - b).norm();
  }
  const double t = std::clamp((p - a).dot(ab) / ab2, 0.0, 1.0);
  return (p - (a + t * ab)).norm();
}

void note_tcp_cross_track_diag(TrajectoryCertificate* out, std::size_t stage,
                               double cross_m, double t_s, double s,
                               const char* source) {
  if (out->tcp_fault_stage < 0 || cross_m >= out->worst_tcp_cross_track_m) {
    out->tcp_fault_stage = static_cast<int>(stage);
    out->tcp_fault_t_s = t_s;
    out->tcp_fault_s = s;
    out->tcp_fault_source = source;
    std::ostringstream os;
    os.setf(std::ios::fixed);
    os.precision(3);
    os << "stage=" << stage << " worst_mm=" << (cross_m * 1000.0)
       << " t_s=" << t_s << " s=" << s << " source=" << source;
    out->fault_detail = os.str();
  }
}

}  // namespace

std::size_t stage_for_sample_point(
    std::size_t sample_i, std::size_t nstage,
    const std::vector<StageBoundary>* boundaries) {
  if (nstage == 0) {
    return 0;
  }
  if (boundaries == nullptr || boundaries->empty()) {
    return std::min(sample_i, nstage - 1);
  }
  for (std::size_t s = 0; s < boundaries->size() && s < nstage; ++s) {
    if (sample_i <= (*boundaries)[s].sample_index) {
      return s;
    }
  }
  return nstage - 1;
}

std::size_t stage_for_sample_span(std::size_t span_left_i, std::size_t nstage,
                                  const std::vector<StageBoundary>* boundaries) {
  if (nstage == 0) {
    return 0;
  }
  return stage_for_sample_point(span_left_i + 1, nstage, boundaries);
}

std::size_t stage_for_curve_progress(
    double s, std::size_t n_samples, std::size_t nstage,
    const std::vector<StageBoundary>* boundaries) {
  if (n_samples < 2 || nstage == 0) {
    return 0;
  }
  const double prog =
      std::clamp(s, 0.0, 1.0) * static_cast<double>(n_samples - 1);
  const std::size_t sample_i = static_cast<std::size_t>(std::floor(prog + 1e-12));
  const std::size_t sample_right =
      std::min(sample_i + 1, n_samples - 1);
  const double frac = prog - static_cast<double>(sample_i);
  if (frac > 1e-9 && sample_right > sample_i) {
    return stage_for_sample_span(sample_i, nstage, boundaries);
  }
  return stage_for_sample_point(sample_i, nstage, boundaries);
}

bool lin_is_short_vertical(const Vec3& start, const TaskStage& stage) {
  const Vec3 delta = stage.position - start;
  // A measured start can give an upward lift a slight lean. Keep its tool
  // orientation contract when the horizontal component is <= 5% of the rise.
  // This only selects the orientation mode. The line and its tolerance are
  // still measured against the actual start and target.
  const double horizontal_m =
      std::max(stage.position_tol_m, 0.05 * std::max(0.0, delta.z()));
  return stage.geometry == TaskGeometry::Lin &&
         std::abs(delta.z()) >= 0.02 && std::abs(delta.z()) <= 0.25 &&
         delta.head<2>().norm() <= horizontal_m;
}

bool lin_holds_tool_orientation(const Vec3& start, const Vec4& start_quat,
                                const TaskStage& stage) {
  const Vec3 delta = stage.position - start;
  const double axial_distance = std::abs(delta.x());
  const bool straight_axial = axial_distance >= 0.02 && axial_distance <= 0.30 &&
      delta.tail<2>().norm() <= std::max(stage.position_tol_m, 0.05 * axial_distance);
  return stage.geometry == TaskGeometry::Lin && stage.has_orientation &&
         (lin_is_short_vertical(start, stage) || straight_axial) &&
         ori_error_xyzw(stage.quat, start_quat).norm() <=
             std::min(stage.orientation_tol_rad, TaskStage{}.orientation_tol_rad);
}

bool is_vertical_prep_lin_grasp(const MotionTask& task) {
  if (task.stages.size() != 2) {
    return false;
  }
  const TaskStage& prep = task.stages.front();
  const TaskStage& tip = task.stages.back();
  return prep.geometry == TaskGeometry::Ptp && prep.has_orientation &&
         tip.position.z() < prep.position.z() &&
         lin_is_short_vertical(prep.position, tip) &&
         lin_holds_tool_orientation(prep.position, prep.quat, tip);
}

TrajectoryCertificate validate_path(
    const MotionTask& task, const JointCurve& samples,
    const MotionConstraintPolicy& policy, const Kinematics& kin,
    const WholeBodyGuards* guards,
    const std::vector<StageBoundary>* stage_boundaries,
    const CollisionSpec* collision) {
  TrajectoryCertificate out;
  out.coverage = PathCoverage::DiscreteSamples;
  out.continuous_certified = false;
  out.com_model = "not_checked";
  out.min_joint_margin_rad = 0.0;
  out.min_pitch_margin_rad = 0.0;
  const char* fault = nullptr;

  if (samples.size() < 2) {
    out.first_fault = "too_few_samples";
    return out;
  }
  if (task.stages.empty()) {
    out.first_fault = "stage_count_not_supported";
    return out;
  }
  const std::string_view frame = task.left ? kEeFrameLeft : kEeFrameRight;
  const std::size_t nstage = task.stages.size();
  // Polyline vertices: certified start TCP, then one endpoint per stage.
  std::vector<Vec3, Eigen::aligned_allocator<Vec3>> poly;
  poly.reserve(nstage + 1);
  poly.push_back(kin.fk_pos(samples.front(), frame));
  for (const TaskStage& stage : task.stages) {
    if (stage.geometry == TaskGeometry::FollowCurve) {
      out.first_fault = "follow_curve_not_implemented";
      return out;
    }
    if (!(stage.position_tol_m > 0.0) ||
        !std::isfinite(stage.position_tol_m)) {
      out.first_fault = "bad_task_tol";
      return out;
    }
    // LIN uses the task tolerance only. The 0.20 m hard tube is retired.
    if (stage.geometry == TaskGeometry::Lin &&
        stage.position_tol_m >= kLegacyHardTubeM) {
      out.first_fault = "lin_tol_is_legacy_hard_tube";
      return out;
    }
    if (!stage.position.allFinite()) {
      out.first_fault = "bad_task_tol";
      return out;
    }
    poly.push_back(stage.position);
  }

  // Joint hard box + pitch + CoM + TCP in one pass so FK/CoM cache hits the
  // same q (coverage unchanged).
  out.hard_box_ok = true;
  out.work_box_ok = true;
  out.pitch_ok = true;
  const double start_abs = pitch_abs(samples.front());
  const double task_tcp_dz_m =
      task_stages_tcp_dz_m(kin.fk_pos(samples.front(), frame).z(), task.stages);
  const double plan_cap = pitch_planning_cap_rad(policy.torso_pitch_max_rad,
                                                 start_abs, task_tcp_dz_m);
  const double pitch_bound = pitch_abs_bound(plan_cap, start_abs, false);
  out.min_joint_margin_rad = joint_hard_margin_rad(
      samples.front(), policy.q_min, policy.q_max);
  out.min_work_margin_rad = joint_work_margin_rad(
      samples.front(), samples.front(), policy.q_min, policy.q_max,
      policy.q_limit_margin_rad);
  out.min_pitch_margin_rad = pitch_bound - start_abs;
  out.com_checked = guards != nullptr;
  out.com_ok = guards != nullptr;
  out.com_model = guards == nullptr ? "not_checked" : "xy_work_rectangle";
  if (guards == nullptr) {
    note(&fault, "com_not_checked");
  }
  out.task_path_ok = true;
  const bool limit_left_j1 = task.left && is_vertical_prep_lin_grasp(task);
  std::vector<Vec3, Eigen::aligned_allocator<Vec3>> tcps;
  tcps.reserve(samples.size());
  for (const Vec18& q : samples) {
    if (limit_left_j1 && left_grasp_j1_exceeds_excursion(samples.front(), q)) {
      note(&fault, "left_grasp_j1_excursion");
    }
    const double joint_margin =
        joint_hard_margin_rad(q, policy.q_min, policy.q_max);
    out.min_joint_margin_rad = std::min(out.min_joint_margin_rad, joint_margin);
    if (joint_violates_hard_box(q, policy.q_min, policy.q_max)) {
      out.hard_box_ok = false;
      note(&fault, "joint");
    }
    const double work_margin = joint_work_margin_rad(
        q, samples.front(), policy.q_min, policy.q_max,
        policy.q_limit_margin_rad);
    out.min_work_margin_rad = std::min(out.min_work_margin_rad, work_margin);
    if (joint_violates_effective_work_box(q, samples.front(), policy)) {
      out.work_box_ok = false;
      note(&fault, "work_box");
    }
    if (joint_violates_yaw_task_box(q, policy)) {
      out.yaw_task_ok = false;
      note(&fault, "yaw_task");
      if (out.fault_detail.empty()) {
        std::ostringstream os;
        os.setf(std::ios::fixed);
        os.precision(4);
        os << "yaw_rad=" << q[kIdxYaw] << " limit="
           << policy.yaw_abs_max_rad;
        out.fault_detail = os.str();
      }
    }
    const double pa = pitch_abs(q);
    const double pitch_margin = pitch_bound - pa;
    out.min_pitch_margin_rad = std::min(out.min_pitch_margin_rad, pitch_margin);
    if (!(pitch_margin >= -kPitchRoundEpsRad) || !q.head<3>().allFinite()) {
      out.pitch_ok = false;
      note(&fault, "pitch");
    }
    if (guards != nullptr) {
      if (!q.allFinite() || !guards->com_xy_inside(kin.com(q))) {
        out.com_ok = false;
        note(&fault, "com");
      }
    }
    tcps.push_back(kin.fk_pos(q, frame));
  }
  const bool use_boundaries =
      stage_boundaries != nullptr && !stage_boundaries->empty();
  for (std::size_t i = 0; i < tcps.size(); ++i) {
    const Vec3& p = tcps[i];
    std::size_t seg = 0;
    double best = 1e30;
    if (use_boundaries) {
      seg = stage_for_sample_point(i, nstage, stage_boundaries);
      best = segment_distance(p, poly[seg], poly[seg + 1]);
    } else {
      for (std::size_t s = 0; s < nstage; ++s) {
        const double d = segment_distance(p, poly[s], poly[s + 1]);
        if (d < best) {
          best = d;
          seg = s;
        }
      }
    }
    const TaskStage& stage = task.stages[seg];
    // PTP cross-track is diagnostic only — do not pollute the geometry metric.
    if (stage.geometry == TaskGeometry::Lin) {
      out.worst_tcp_cross_track_m =
          std::max(out.worst_tcp_cross_track_m, best);
    }
    if (stage.geometry == TaskGeometry::Lin &&
        best > stage.position_tol_m) {
      const double s_frac = samples.size() <= 1
                                ? 0.0
                                : static_cast<double>(i) /
                                      static_cast<double>(samples.size() - 1);
      note_tcp_cross_track_diag(&out, seg, best, /*t_s=*/-1.0, s_frac,
                                "knot_samples");
    }
  }
  for (std::size_t s = 0; s + 1 < nstage; ++s) {
    double reached = 1e30;
    if (use_boundaries && s < stage_boundaries->size()) {
      const std::size_t bi = (*stage_boundaries)[s].sample_index;
      if (bi < tcps.size()) {
        reached = (tcps[bi] - poly[s + 1]).norm();
      }
    } else {
      for (const Vec3& p : tcps) {
        reached = std::min(reached, (p - poly[s + 1]).norm());
      }
    }
    if (reached > task.stages[s].position_tol_m) {
      out.task_path_ok = false;
      note(&fault, "tcp_stage_endpoint");
    }
  }
  out.worst_tcp_endpoint_m = (tcps.back() - poly.back()).norm();
  if (out.worst_tcp_endpoint_m > task.stages.back().position_tol_m) {
    out.task_path_ok = false;
    note(&fault, "tcp_endpoint");
  }

  // Orientation, only where the stage asks for it, at the stage endpoint.
  for (std::size_t s = 0; s < nstage; ++s) {
    const TaskStage& stage = task.stages[s];
    if (!stage.has_orientation) {
      continue;
    }
    std::size_t best_i = tcps.size() - 1;
    if (use_boundaries && s < stage_boundaries->size()) {
      best_i = std::min((*stage_boundaries)[s].sample_index, tcps.size() - 1);
    } else if (s + 1 < nstage) {
      double reached = 1e30;
      for (std::size_t i = 0; i < tcps.size(); ++i) {
        const double d = (tcps[i] - poly[s + 1]).norm();
        if (d < reached) {
          reached = d;
          best_i = i;
        }
      }
    }
    const auto pose = kin.fk(samples[best_i], frame);
    const double oe = ori_error_xyzw(
        stage.quat, rot_to_quat_xyzw(pose.block<3, 3>(0, 0))).norm();
    if (!(oe <= stage.orientation_tol_rad)) {
      out.task_path_ok = false;
      note(&fault, "tcp_orientation");
    }
  }

  const bool j4_gate = task.j4_action_dir.active ||
                       j4_continuous_prep_lin_block(nstage, stage_boundaries);
  if (j4_gate) {
    out.j4_action = check_j4_action_direction(
        samples, task.left, nstage, stage_boundaries,
        task.j4_action_dir.active ? &task.j4_action_dir : nullptr);
    out.j4_stage_mono_ok = out.j4_action.ok;
    if (!out.j4_stage_mono_ok) {
      out.task_path_ok = false;
      note(&fault, "j4_action_direction");
      const std::string jd = j4_action_direction_fault_detail(out.j4_action);
      if (!jd.empty()) {
        out.fault_detail = jd;
      }
    }
  } else {
    out.j4_stage_mono_ok = true;
  }

  if (collision != nullptr && collision->enable) {
    out.self_collision_checked = true;
    std::string col_fault;
    std::string closest;
    if (!curve_samples_clear(samples, kin, *collision, &out.self_collision_min_gap_m,
                             &closest, &col_fault)) {
      out.self_collision_ok = false;
      note(&fault, "self_collision_plan");
      out.fault_detail = col_fault;
    } else {
      out.self_collision_ok = true;
    }
  }

  out.passed = fault == nullptr && out.hard_box_ok && out.work_box_ok &&
               out.yaw_task_ok && out.j4_stage_mono_ok && out.pitch_ok &&
               out.com_checked && out.com_ok && out.task_path_ok &&
               (!out.self_collision_checked || out.self_collision_ok);
  out.first_fault = fault == nullptr ? "ok" : fault;
  return out;
}

TrajectoryCertificate validate_discrete_trajectory(
    const MotionTask& task, const JointCurve& samples,
    const MotionConstraintPolicy& policy, const Kinematics& kin,
    const WholeBodyGuards* guards,
    const std::vector<StageBoundary>* stage_boundaries) {
  if (task.stages.empty()) {
    TrajectoryCertificate out;
    out.first_fault = "stage_count_not_supported";
    return out;
  }
  return validate_path(task, samples, policy, kin, guards, stage_boundaries);
}

TrajectoryCertificate validate_actual_q_of_t(
    const TrajectoryPackage& package, const MotionTask& task,
    const MotionConstraintPolicy& policy, const Kinematics& kin,
    const WholeBodyGuards* guards, const CollisionSpec* collision,
    const std::chrono::steady_clock::time_point* deadline) {
  TrajectoryCertificate out =
      validate_path(task, package.samples, policy, kin, guards,
                    &package.stage_boundaries, collision);
  const char* fault = nullptr;
  if (out.first_fault != nullptr && out.first_fault[0] != '\0' &&
      std::string(out.first_fault) != "ok") {
    fault = out.first_fault;
  }
  // The executed interpolation follows s(t): it must be monotone in both.
  const TimeLawTable& law = package.time_law;
  bool law_ok = true;
  if (law.s.size() != law.t_s.size()) {
    law_ok = false;
    note(&fault, "time_law_size");
  } else if (!law.s.empty()) {
    if (law.s.front() < -1e-9 || law.s.back() > 1.0 + 1e-9) {
      law_ok = false;
      note(&fault, "time_law_range");
    }
    for (std::size_t i = 1; i < law.s.size(); ++i) {
      if (law.s[i] < law.s[i - 1] - 1e-12) {
        law_ok = false;
        note(&fault, "time_law_s_not_monotone");
        break;
      }
    }
    for (std::size_t i = 1; i < law.t_s.size(); ++i) {
      if (law.t_s[i] < law.t_s[i - 1] - 1e-9) {
        law_ok = false;
        note(&fault, "time_law_t_not_monotone");
        break;
      }
    }
  }
  if (!(law.duration_s >= 0.0) || !std::isfinite(law.duration_s)) {
    law_ok = false;
    note(&fault, "time_law_duration");
  }

  // Sample the *actual* executable Hermite q(t) at the 250 Hz send period.
  // Offline sampling + online supervisor guard ≠ continuous certification.
  bool exec_ok = true;
  constexpr double kSendDt = 0.004;
  std::vector<Vec18, Eigen::aligned_allocator<Vec18>> qs;
  std::vector<double> ts;
  if (law_ok && package.samples.size() >= 2 && law.duration_s > 0.0) {
    const std::string_view frame = task.left ? kEeFrameLeft : kEeFrameRight;
    const std::size_t nstage = task.stages.size();
    const bool limit_left_j1 = task.left && is_vertical_prep_lin_grasp(task);
    std::vector<Vec3, Eigen::aligned_allocator<Vec3>> poly;
    poly.reserve(nstage + 1);
    const auto start_pose = kin.fk(package.samples.front(), frame);
    const double start_abs = pitch_abs(package.samples.front());
    const double task_tcp_dz_m = task_stages_tcp_dz_m(start_pose(2, 3), task.stages);
    const double plan_cap = pitch_planning_cap_rad(
        policy.torso_pitch_max_rad, start_abs, task_tcp_dz_m);
    const double pitch_bound = pitch_abs_bound(plan_cap, start_abs, /*for_gate=*/true);
    poly.push_back(start_pose.col(3).head<3>());
    std::vector<bool> hold_orientation;
    hold_orientation.reserve(nstage);
    for (std::size_t i = 0; i < nstage; ++i) {
      const TaskStage& stage = task.stages[i];
      bool hold = false;
      if (stage.geometry == TaskGeometry::Lin && stage.has_orientation) {
        const std::size_t start_index =
            i == 0 || i > package.stage_boundaries.size()
                ? 0
                : package.stage_boundaries[i - 1].sample_index;
        if (start_index < package.samples.size()) {
          const auto pose = start_index == 0
                                ? start_pose
                                : kin.fk(package.samples[start_index], frame);
          hold = lin_holds_tool_orientation(
              pose.col(3).head<3>(), rot_to_quat_xyzw(pose.block<3, 3>(0, 0)),
              stage);
        }
      }
      hold_orientation.push_back(hold);
      poly.push_back(stage.position);
    }

    // Sample Hermite q(t) on the real 250 Hz send grid. Derivatives come from
    // that send sequence (finite differences), not from the h=1e-3 probe inside
    // sample_trajectory_at — that probe is too noisy for hard accel/jerk gates.
    const int n_check =
        std::max(1, static_cast<int>(std::ceil(law.duration_s / kSendDt)));
    qs.reserve(static_cast<std::size_t>(n_check) + 2);
    ts.reserve(static_cast<std::size_t>(n_check) + 2);
    auto push_sample = [&](double t, double send_t) -> bool {
      if (!ts.empty() && send_t <= ts.back() + 1e-12) {
        return true;  // skip duplicate endpoint / stalled clock
      }
      TrajectoryTimeSample samp;
      // q-only: dq/ddq for exec gates come from the send-period finite
      // differences below — avoid 3× Hermite probes per tick.
      if (!sample_trajectory_at(package, t, &samp, /*need_derivatives=*/false) ||
          !samp.ok) {
        note(&fault, "exec_sample_fail");
        return false;
      }
      if (limit_left_j1 &&
          left_grasp_j1_exceeds_excursion(package.samples.front(), samp.q)) {
        note(&fault, "left_grasp_j1_excursion");
        return false;
      }
      if (joint_violates_hard_box(samp.q, policy.q_min, policy.q_max)) {
        note(&fault, "exec_hard_box");
        return false;
      }
      if (joint_violates_effective_work_box(samp.q, package.samples.front(),
                                            policy)) {
        note(&fault, "exec_work_box");
        return false;
      }
      if (joint_violates_yaw_task_box(samp.q, policy)) {
        note(&fault, "exec_yaw_task");
        return false;
      }
      if (policy.torso_pitch_max_rad > 0.0) {
        const double pitch = samp.q[0] + samp.q[1] + samp.q[2];
        if (!pitch_abs_ok(std::abs(pitch), plan_cap, start_abs,
                          /*for_gate=*/true)) {
          note(&fault, "exec_pitch");
          if (out.fault_detail.empty()) {
            std::ostringstream os;
            os.setf(std::ios::fixed);
            os.precision(4);
            os << "t_s=" << samp.t_s << " s=" << samp.s << " pitch_rad="
               << pitch << " bound_rad=" << pitch_bound
               << " plan_cap=" << plan_cap << " tcp_dz_m=" << task_tcp_dz_m
               << " start_abs=" << start_abs;
            out.fault_detail = os.str();
          }
          return false;
        }
      }
      // Reuse this FK for CoM + TCP so the Hermite tick is evaluated once.
      const auto tcp_pose = kin.fk(samp.q, frame);
      const Vec3 tcp = tcp_pose.col(3).head<3>();
      if (guards != nullptr && !guards->com_xy_inside(kin.com(samp.q))) {
        note(&fault, "exec_com");
        return false;
      }
      if (nstage > 0 && !poly.empty()) {
        const std::size_t seg = stage_for_curve_progress(
            samp.s, package.samples.size(), nstage,
            &package.stage_boundaries);
        const double cross =
            segment_distance(tcp, poly[seg], poly[seg + 1]);
        const TaskStage& stage = task.stages[seg];
        if (stage.geometry == TaskGeometry::Lin) {
          if (hold_orientation[seg] &&
              !(ori_error_xyzw(stage.quat,
                                rot_to_quat_xyzw(tcp_pose.block<3, 3>(0, 0)))
                    .norm() <= stage.orientation_tol_rad)) {
            // Keep the send grid intact so direction and velocity checks
            // still see the whole trajectory.
            note(&fault, "exec_lin_orientation");
          }
          out.worst_tcp_cross_track_m =
              std::max(out.worst_tcp_cross_track_m, cross);
          if (cross > stage.position_tol_m) {
            // Aligned translation uses the task tube during execution. Other
            // LIN tasks retain their existing soft runway between endpoints.
            if (hold_orientation[seg]) {
              note(&fault, "exec_tcp_cross_track");
              out.task_path_ok = false;
            }
            note_tcp_cross_track_diag(&out, seg, cross, samp.t_s, samp.s,
                                      "hermite_exec");
            // Keep scanning for worst deviation; velocity gates still run.
          }
        }
      }
      qs.push_back(samp.q);
      ts.push_back(send_t);
      return true;
    };
    // Shared with the time parameterizer: internal STOP/ACK hold and
    // restart have the same derivative contract as package start/end.
    for (const auto& probe : trajectory_send_probe_grid(package, kSendDt)) {
      if (deadline != nullptr && std::chrono::steady_clock::now() > *deadline) {
        note(&fault, "deadline");
        exec_ok = false;
        break;
      }
      if (!push_sample(probe.curve_s, probe.send_s)) {
        exec_ok = false;
        break;
      }
    }
    // Match SafetySupervisor 250 Hz boxes exactly (incl. software_limited
    // effective accel/jerk). Never use a looser offline margin than online.
    if (exec_ok) {
      for (std::size_t i = 1; i < qs.size(); ++i) {
        const double dt = std::max(ts[i] - ts[i - 1], 1e-4);
        for (int j = 0; j < kNDof; ++j) {
          const double dq_max = std::max(policy.dq_max[j], 1e-6);
          const double step = qs[i][j] - qs[i - 1][j];
          if (std::abs(step) > dq_max * dt + 1e-9) {
            exec_ok = false;
            note(&fault, "exec_step");
            break;
          }
        }
        if (!exec_ok) {
          break;
        }
      }
    }
    if (exec_ok) {
      for (std::size_t i = 2; i < qs.size(); ++i) {
        const double dt1 = std::max(ts[i] - ts[i - 1], 1e-4);
        const double dt0 = std::max(ts[i - 1] - ts[i - 2], 1e-4);
        for (int j = 0; j < kNDof; ++j) {
          const double dq_max = std::max(policy.dq_max[j], 1e-6);
          const double ddq_pol = std::max(policy.ddq_max[j], 1e-6);
          const double ddq_soft =
              policy.a_max_calibrated ? ddq_pol
                                      : std::max(ddq_pol, dq_max / 0.02);
          const double v1 = (qs[i][j] - qs[i - 1][j]) / dt1;
          const double v0 = (qs[i - 1][j] - qs[i - 2][j]) / dt0;
          // Same gate as SafetySupervisor: |dv| <= 4 * ddq_soft * dt.
          if (std::abs(v1 - v0) > 4.0 * ddq_soft * dt1 + 1e-6) {
            exec_ok = false;
            note(&fault, "exec_ddq");
            break;
          }
        }
        if (!exec_ok) {
          break;
        }
      }
    }
    if (exec_ok && qs.size() >= 2) {
      const bool j4_gate =
          task.j4_action_dir.active ||
          j4_continuous_prep_lin_block(nstage, &package.stage_boundaries);
      if (j4_gate) {
        const std::vector<StageBoundary> send_bounds =
            stage_boundaries_on_send_grid(package, kSendDt);
        const auto j4_exec = check_j4_action_direction(
            qs, task.left, nstage, &send_bounds,
            task.j4_action_dir.active ? &task.j4_action_dir : nullptr);
        out.j4_action = j4_exec;
        out.j4_stage_mono_ok = j4_exec.ok;
        if (!j4_exec.ok) {
          exec_ok = false;
          note(&fault, "exec_j4_action_direction");
          const std::string jd = j4_action_direction_fault_detail(j4_exec);
          if (!jd.empty()) {
            out.fault_detail = jd;
          }
        }
      }
    }
    if (exec_ok) {
      for (std::size_t i = 3; i < qs.size(); ++i) {
        const double dt2 = std::max(ts[i] - ts[i - 1], 1e-4);
        const double dt1 = std::max(ts[i - 1] - ts[i - 2], 1e-4);
        const double dt0 = std::max(ts[i - 2] - ts[i - 3], 1e-4);
        for (int j = 0; j < kNDof; ++j) {
          const double dq_max = std::max(policy.dq_max[j], 1e-6);
          const double ddq_pol = std::max(policy.ddq_max[j], 1e-6);
          const double ddq_soft =
              policy.a_max_calibrated ? ddq_pol
                                      : std::max(ddq_pol, dq_max / 0.02);
          const double j_pol = std::max(policy.dddq_max[j], 1e-6);
          const double j_soft =
              policy.j_max_calibrated ? j_pol
                                      : std::max(j_pol, ddq_soft / 0.02);
          const double v2 = (qs[i][j] - qs[i - 1][j]) / dt2;
          const double v1 = (qs[i - 1][j] - qs[i - 2][j]) / dt1;
          const double v0 = (qs[i - 2][j] - qs[i - 3][j]) / dt0;
          const double a1 = (v2 - v1) / dt2;
          const double a0 = (v1 - v0) / dt1;
          // Same gate as SafetySupervisor: |da| <= 16 * j_soft * dt.
          if (std::abs(a1 - a0) > 16.0 * j_soft * dt2 + 1e-3) {
            exec_ok = false;
            note(&fault, "exec_jerk");
            break;
          }
        }
        if (!exec_ok) {
          break;
        }
      }
    }
    // Sampling proves discrete send feasibility under online guard only.
    out.coverage = PathCoverage::AdaptiveSampledWithOnlineGuard;
    out.coverage_note = "sampled+online_guard;hermite_q_of_t_at_250hz";
    out.continuous_certified = false;
    if (!policy.j_max_calibrated) {
      out.coverage_note += ";jerk_source=" + law.jerk_source;
    }
    if (law.software_limited) {
      out.coverage_note += ";software_limited";
    }
    if (!out.fault_detail.empty()) {
      out.coverage_note += ";" + out.fault_detail;
    }
  }

  if (collision != nullptr && collision->enable && exec_ok && law_ok && !qs.empty()) {
    out.self_collision_checked = true;
    SelfCollision guard(kin, *collision);
    for (std::size_t i = 0; i < qs.size(); ++i) {
      if (deadline != nullptr && std::chrono::steady_clock::now() > *deadline) {
        out.self_collision_ok = false;
        note(&fault, "deadline");
        out.fault_detail = "self_collision_deadline";
        break;
      }
      // The certificate uses position clearance. Closing speed is evaluated
      // by the sending gate and is not needed here.
      const CollisionReport rep = guard.measure(qs[i], kSendDt);
      if (rep.inside_stop || rep.wrist_limit) {
        out.self_collision_ok = false;
        note(&fault, rep.wrist_limit && !rep.inside_stop
                         ? "wrist_fold_limit"
                         : "self_collision_exec_interval");
        std::ostringstream os;
        if (rep.wrist_limit && !rep.inside_stop) {
          os << "wrist_fold_limit:t_s=" << ts[i]
             << ":name=" << rep.wrist_name << ":slack_rad=" << rep.wrist_slack;
        } else {
          os << "self_collision_exec:t_s=" << ts[i]
             << ":pair=" << rep.closest << ":gap_m=" << rep.min_gap;
        }
        out.fault_detail = os.str();
        break;
      }
      out.self_collision_min_gap_m = std::min(out.self_collision_min_gap_m, rep.min_gap);
    }
  }

  if (deadline != nullptr && std::chrono::steady_clock::now() > *deadline) {
    note(&fault, "deadline");
    exec_ok = false;
  }

  // fault may be set by Hermite TCP after a green densify path — always
  // recompute passed from the live fault pointer.
  out.passed = fault == nullptr && law_ok && exec_ok && out.hard_box_ok &&
               out.work_box_ok && out.j4_stage_mono_ok && out.pitch_ok &&
               out.com_checked && out.com_ok && out.task_path_ok &&
               (!out.self_collision_checked || out.self_collision_ok);
  out.first_fault = fault == nullptr ? "ok" : fault;
  return out;
}

}  // namespace kmpc
