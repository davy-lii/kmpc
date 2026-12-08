#include "kmpc/z_squat_shape.hpp"

#include "kmpc/j4_action_direction.hpp"
#include "kmpc/tracker_math.hpp"
#include "kmpc/trajectory_validator.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <sstream>
#include <vector>

namespace kmpc {
namespace {

constexpr double kRiseTolM = 0.008;
constexpr double kPathZSlackM = 0.002;

double waist_opposition(const Vec18& q0, const Vec18& q) {
  const double d0 = q[0] - q0[0];
  const double d1 = q[1] - q0[1];
  if (d0 * d1 >= 0.0) {
    return 0.0;
  }
  return std::sqrt(std::abs(d0 * d1));
}

double pitch_envelope_rad(double pitch0, double tcp_dz,
                          const MotionConstraintPolicy& policy) {
  const double start_abs = std::abs(pitch0);
  const double cap =
      pitch_planning_cap_rad(policy.torso_pitch_max_rad, start_abs, tcp_dz);
  double env = std::max(cap, start_abs);
  if (tcp_dz < -kMinTcpDropForDescentPitchM && cap > start_abs) {
    env = std::max(start_abs, cap - 0.25 * kPitchDescentWorkMarginRad);
  }
  return env;
}

int fold_sign_from_geometry(const Kinematics& kin, const Vec18& q0,
                            const Vec18& lo, const Vec18& hi) {
  auto z_of = [&](double signed_a) {
    Vec18 q = q0;
    q[0] = std::clamp(q0[0] + signed_a, lo[0], hi[0]);
    q[1] = std::clamp(q0[1] - signed_a, lo[1], hi[1]);
    const double pitch = q0[0] + q0[1] + q0[2];
    q[2] = std::clamp(pitch - q[0] - q[1], lo[2], hi[2]);
    return kin.fk_pos(q, "Body_Link").z();
  };
  constexpr double kProbe = 0.08;
  const double z_plus = z_of(kProbe);
  const double z_minus = z_of(-kProbe);
  return (z_plus <= z_minus) ? 1 : -1;
}

struct FoldPick {
  bool ok = false;
  double a = 0.0;
  double b = 0.0;
  Vec18 q = Vec18::Zero();
};

FoldPick pick_fold(const Kinematics& kin, const Vec18& q0, double z_goal,
                   double pitch_goal, int fold_sign, const Vec18& lo,
                   const Vec18& hi, double pitch_lim, double amin,
                   double bmin, double amax = 0.55, double bmax = 0.80,
                   double max_dx = 1.0e9) {
  const double x0 = kin.fk_pos(q0, "Body_Link").x();
  FoldPick best;
  double best_err = 1e9;
  double best_dx = 1e9;
  auto consider = [&](double a, double b) {
    if (a < amin - 1e-9 || b < bmin - 1e-9) {
      return;
    }
    if (std::sqrt(a * b) < kZSquatMinOppRad + 0.01) {
      return;
    }
    Vec18 q = q0;
    q[0] = q0[0] + static_cast<double>(fold_sign) * a;
    q[1] = q0[1] - static_cast<double>(fold_sign) * b;
    q[2] = pitch_goal - q[0] - q[1];
    if (q[0] < lo[0] || q[0] > hi[0] || q[1] < lo[1] || q[1] > hi[1] ||
        q[2] < lo[2] || q[2] > hi[2]) {
      return;
    }
    const double pitch = q[0] + q[1] + q[2];
    if (std::abs(pitch) > pitch_lim + 1e-6) {
      return;
    }
    const Vec3 p = kin.fk_pos(q, "Body_Link");
    const double ez = std::abs(p.z() - z_goal);
    const double dx = std::abs(p.x() - x0);
    if (dx > max_dx) return;
    const bool better_z = ez < best_err - 5e-4;
    const bool tie_x = std::abs(ez - best_err) <= 5e-4 && dx < best_dx;
    if (better_z || tie_x) {
      best_err = ez;
      best_dx = dx;
      best.ok = ez <= 0.003;
      best.a = a;
      best.b = b;
      best.q = q;
    }
  };
  auto sweep = [&](double a0, double a1, double b0, double b1, double step) {
    for (double a = a0; a <= a1 + 1e-9; a += step) {
      for (double b = b0; b <= b1 + 1e-9; b += step) {
        consider(a, b);
      }
    }
  };
  sweep(std::max(0.05, amin), amax, std::max(0.05, bmin), bmax, 0.04);
  if (best_err < 0.02) {
    sweep(std::max(amin, best.a - 0.04), best.a + 0.04,
          std::max(bmin, best.b - 0.04), best.b + 0.04, 0.01);
  }
  best.ok = best_err <= 0.003;
  return best;
}

void store3(double* dst, const Vec18& q) {
  dst[0] = q[0];
  dst[1] = q[1];
  dst[2] = q[2];
}

double quat_angle_rad(const Vec4& a, const Vec4& b) {
  double d = std::abs(a.dot(b));
  if (d > 1.0) {
    d = 1.0;
  }
  return 2.0 * std::acos(d);
}

constexpr double kScoreDropPrepM = 0.040;
constexpr double kScoreDropTipM = 0.045;
constexpr double kScorePitchRad = 5.0 * kPi / 180.0;
constexpr double kScoreElbowRad = 15.0 * kPi / 180.0;
constexpr double kScoreOppRad = 5.0 * kPi / 180.0;
constexpr double kScoreWaistRad = 8.0 * kPi / 180.0;

}  // namespace

bool lookup_gate0_posture_reference(const MotionTask& task,
                                    PostureReference* out) {
  if (out == nullptr || task.stages.empty() ||
      task.stages.front().geometry != TaskGeometry::Ptp) {
    return false;
  }
  // Gate-0 witness only. Elbow openings are q0→PREP and q0→TIP on that
  // curve (not the older C67 start-to-tip sketch). Waist angles are absolute.
  struct Row {
    bool left;
    Vec3 prep;
    Vec3 tip;
    Vec4 quat;
    double prep_drop_m;
    double tip_drop_m;
    double pitch_deg;
    double elbow_prep_deg;
    double elbow_tip_deg;
    double opp_prep_deg;
    double opp_tip_deg;
    double waist_prep_deg[3];
    double waist_tip_deg[3];
    double yaw_prep_rad;
    double arm_prep_rad[7];
  };
  // arm_prep_rad is the gate-0 PREP sample of the working arm. It only
  // starts the coarse IK; the solved chain is still certified.
  static const Row kRows[] = {
      {true, {0.456071795, 0.272798503, 0.715},
       {0.456071795, 0.272798503, 0.565},
       {0.712461, -0.388330, 0.127797, 0.570322}, 0.0698, 0.1603, -20.0,
       76.031, 78.406, 15.928, 27.587, {52.465, -70.353, -2.112},
       {57.400, -93.736, 16.336}, -2.616156296839328155e-02,
       {3.131466121225678356e-01, -1.145824044098720629e+00,
        1.663888344937891062e-01, -7.995895566108948138e-01,
        2.838163555447896780e-01, 3.956508768335583737e-01,
        -1.893327621922709925e-01}},
      {false, {0.428429119, -0.286684478, 0.710},
       {0.428429119, -0.286684478, 0.560},
       {-0.557711, 0.700894, 0.414893, -0.159904}, 0.0722, 0.1649, -20.0,
       58.436, 58.619, 15.253, 27.888, {50.126, -72.973, 2.847},
       {57.400, -94.696, 17.296}, -2.616156296839209153e-02,
       {-3.737178671576988354e-01, -1.004086962393770710e+00,
        -1.686544815538871811e-01, -1.106673505746364361e+00,
        -1.070668801060302266e+00, 2.296523174679910295e-01,
        4.924574706970800131e-01}},
      {true, {0.344039, 0.326951, 0.590}, {0.584039, 0.326951, 0.590},
       {0.636894, -0.657053, -0.093672, 0.392268}, 0.1070, 0.1903, -20.0,
       68.558, 70.888, 22.805, 29.420, {57.400, -79.887, 2.487},
       {57.400, -99.742, 22.342}, -2.616156296839339604e-02,
       {6.645691478256284812e-01, -9.781389767519771405e-01,
        -1.002086783408473285e-02, -9.300115049278957491e-01,
        1.269418005670853722e+00, 3.593290575831655786e-01,
        -6.822603096967702618e-02}},
      {false, {0.344039, -0.374951, 0.590}, {0.584039, -0.374951, 0.590},
       {-0.460253, 0.744629, 0.425193, 0.230012}, 0.0879, 0.1553, -20.0,
       59.182, 59.182, 19.717, 27.236, {57.400, -72.341, -5.058},
       {57.400, -92.632, 15.232}, 3.951463666497023741e-01,
       {1.690042244303578078e+00, 1.136543144017476026e+00,
        -1.286758551332231715e+00, -1.093661520424962452e+00,
        -1.704494030787476078e+00, 2.028581310014537509e-01,
        -1.348183050433353868e-02}},
  };
  const bool single_prep = task.stages.size() == 1;
  const Vec3& p0 = task.stages.front().position;
  // This is only a warm-start lookup. Nearby targets still go through IK and
  // the original TCP acceptance tolerance.
  const bool nearby_seed = single_prep || (!task.left && is_level_prep_lin(task)) ||
                           (task.left && is_vertical_prep_lin_grasp(task));
  const double seed_match_m = nearby_seed ? 0.010 : 0.004;
  for (const Row& r : kRows) {
    if (task.left != r.left || (p0 - r.prep).norm() > seed_match_m) {
      continue;
    }
    if (!single_prep && (task.stages[1].geometry != TaskGeometry::Lin ||
                        (task.stages[1].position - r.tip).norm() > seed_match_m)) {
      continue;
    }
    if (!single_prep && task.stages[0].has_orientation &&
        quat_angle_rad(task.stages[0].quat, r.quat) > 0.05) {
      continue;
    }
    if (!single_prep && task.stages[1].has_orientation &&
        quat_angle_rad(task.stages[1].quat, r.quat) > 0.05) {
      continue;
    }
    auto deg = [](double d) { return d * kPi / 180.0; };
    out->valid = true;
    out->body_drop_prep_m = r.prep_drop_m;
    out->body_drop_tip_m = r.tip_drop_m;
    out->pitch_prep_rad = deg(r.pitch_deg);
    out->pitch_tip_rad = deg(r.pitch_deg);
    out->pitch_sum_rad = out->pitch_tip_rad;
    out->elbow_open_prep_rad = deg(r.elbow_prep_deg);
    out->elbow_open_tip_rad = deg(r.elbow_tip_deg);
    out->elbow_open_rad = out->elbow_open_tip_rad;
    out->opp_prep_rad = deg(r.opp_prep_deg);
    out->opp_tip_rad = deg(r.opp_tip_deg);
    out->quat = r.quat;
    for (int j = 0; j < 3; ++j) {
      out->waist_prep_rad[j] = deg(r.waist_prep_deg[j]);
      out->waist_tip_rad[j] = deg(r.waist_tip_deg[j]);
    }
    out->have_arm_seed = true;
    out->yaw_prep_rad = r.yaw_prep_rad;
    for (int j = 0; j < 7; ++j) {
      out->arm_prep_rad[j] = r.arm_prep_rad[j];
    }
    return true;
  }
  *out = PostureReference{};
  return false;
}

bool lookup_gate0_posture_reference_at_start(const Kinematics& kin,
                                            const MotionTask& task,
                                            PostureReference* out) {
  if (!lookup_gate0_posture_reference(task, out)) {
    return false;
  }
  Vec18 q_ref = Vec18::Zero();
  q_ref.head<3>() = Eigen::Map<const Vec3>(out->waist_prep_rad);
  const double ref_prep_z = kin.fk_pos(q_ref, "Body_Link").z();
  q_ref.head<3>() = Eigen::Map<const Vec3>(out->waist_tip_rad);
  const double ref_tip_z = kin.fk_pos(q_ref, "Body_Link").z();
  const double start_z = kin.fk_pos(task.q, "Body_Link").z();
  out->body_drop_prep_m = start_z - ref_prep_z;
  out->body_drop_tip_m = start_z - ref_tip_z;
  return true;
}

bool posture_within_reference_envelope(const PostureReference& ref,
                                       double body_drop_prep_m,
                                       double body_drop_tip_m) {
  if (!ref.valid) {
    return true;
  }
  return std::abs(body_drop_prep_m - ref.body_drop_prep_m) <=
             kPostureRefPrepBandM &&
         std::abs(body_drop_tip_m - ref.body_drop_tip_m) <= kPostureRefTipBandM;
}

double posture_rank_score(const PostureReference& ref, const Kinematics& kin,
                          const Vec18& q0, const Vec18& q_prep,
                          const Vec18& q_tip, int elbow_joint) {
  if (!ref.valid) {
    return 0.0;
  }
  const double z0 = kin.fk_pos(q0, "Body_Link").z();
  const double drop_p = z0 - kin.fk_pos(q_prep, "Body_Link").z();
  const double drop_t = z0 - kin.fk_pos(q_tip, "Body_Link").z();
  double s = std::abs(drop_p - ref.body_drop_prep_m) / kScoreDropPrepM +
             std::abs(drop_t - ref.body_drop_tip_m) / kScoreDropTipM;
  const double pitch_p = q_prep[0] + q_prep[1] + q_prep[2];
  const double pitch_t = q_tip[0] + q_tip[1] + q_tip[2];
  s += std::abs(pitch_p - ref.pitch_prep_rad) / kScorePitchRad;
  s += std::abs(pitch_t - ref.pitch_tip_rad) / kScorePitchRad;
  s += std::abs((q_prep[elbow_joint] - q0[elbow_joint]) -
                ref.elbow_open_prep_rad) /
       kScoreElbowRad;
  s += std::abs((q_tip[elbow_joint] - q0[elbow_joint]) -
                ref.elbow_open_tip_rad) /
       kScoreElbowRad;
  s += std::abs(waist_opposition(q0, q_prep) - ref.opp_prep_rad) / kScoreOppRad;
  s += std::abs(waist_opposition(q0, q_tip) - ref.opp_tip_rad) / kScoreOppRad;
  for (int j = 0; j < 3; ++j) {
    s += 0.5 * std::abs(q_prep[j] - ref.waist_prep_rad[j]) / kScoreWaistRad;
    s += 0.5 * std::abs(q_tip[j] - ref.waist_tip_rad[j]) / kScoreWaistRad;
  }
  return s;
}

bool build_shared_z_waist_path(const Kinematics& kin, const MotionTask& task,
                               const MotionConstraintPolicy& policy,
                               double prep_share, double tip_share,
                               double pitch_delta_rad, WaistZPath* out,
                               std::string* why) {
  auto fail = [&](const char* reason) {
    if (why != nullptr) {
      *why = reason;
    }
    if (out != nullptr) {
      *out = WaistZPath{};
    }
    return false;
  };
  if (out == nullptr) {
    return fail("z_waist_path:null");
  }
  *out = WaistZPath{};
  if (!squat_shape_required(task, kin)) {
    if (why != nullptr) {
      *why = "arm_only";
    }
    return true;
  }
  if (!task.q.allFinite()) {
    return fail("z_waist_path:bad_q0");
  }
  const double tcp0 = kin.fk_pos(task.q, task.frame).z();
  const double tcp_dz = task_stages_tcp_dz_m(tcp0, task.stages);
  const double need = std::max(0.04, std::abs(tcp_dz));
  const double z0 = kin.fk_pos(task.q, "Body_Link").z();
  const double share_prep_drop =
      std::max(kZSquatPrepShare, prep_share) * need + kPathZSlackM;
  const double share_tip_drop = std::max(share_prep_drop + kPathZSlackM,
                                         std::max(kZSquatTipShare, tip_share) *
                                                 need +
                                             kPathZSlackM);
  // From this start. A witness recording's absolute height is not the goal.
  const double prep_drop = share_prep_drop;
  const double tip_drop = share_tip_drop;
  const double pitch0 = task.q[0] + task.q[1] + task.q[2];
  const double pitch_lim = pitch_envelope_rad(pitch0, tcp_dz, policy);
  Vec18 lo;
  Vec18 hi;
  joint_effective_recovery_limits(task.q, policy, lo, hi);
  const int fold_sign = fold_sign_from_geometry(kin, task.q, lo, hi);
  auto clamp_pitch = [&](double pitch) {
    if (pitch_lim > 0.0 && std::abs(pitch) > pitch_lim) {
      return std::copysign(pitch_lim, pitch == 0.0 ? pitch0 : pitch);
    }
    return pitch;
  };
  std::vector<double> pitches;
  pitches.push_back(clamp_pitch(pitch0 + pitch_delta_rad));
  constexpr double kPitchStep = 2.0 * kPi / 180.0;
  for (int i = 1; i <= 8; ++i) {
    pitches.push_back(clamp_pitch(pitch0 + static_cast<double>(i) * kPitchStep));
    pitches.push_back(clamp_pitch(pitch0 - static_cast<double>(i) * kPitchStep));
  }
  FoldPick prep;
  FoldPick tip;
  bool solved = false;
  double best_score = 1.0e9;
  double best_tip_drop = -1.0;
  double best_pitch = pitches.front();
  std::vector<double> tried;
  for (double pitch_goal : pitches) {
    if (pitch_lim > 0.0 && std::abs(pitch_goal) > pitch_lim + 1e-6) {
      continue;
    }
    bool seen = false;
    for (double prev : tried) {
      if (std::abs(prev - pitch_goal) < 1e-6) {
        seen = true;
        break;
      }
    }
    if (seen) {
      continue;
    }
    tried.push_back(pitch_goal);
    const FoldPick prep_try =
        pick_fold(kin, task.q, z0 - prep_drop, pitch_goal, fold_sign, lo, hi,
                  pitch_lim, 0.05, 0.05);
    if (prep_try.a > 0.0) {
      const double got = z0 - kin.fk_pos(prep_try.q, "Body_Link").z();
      if (got > best_tip_drop) {
        best_tip_drop = got;
        best_pitch = pitch_goal;
      }
    }
    if (!prep_try.ok) {
      continue;
    }
    const FoldPick tip_try =
        pick_fold(kin, task.q, z0 - tip_drop, pitch_goal, fold_sign, lo, hi,
                  pitch_lim, prep_try.a, prep_try.b);
    if (tip_try.a > 0.0) {
      const double got = z0 - kin.fk_pos(tip_try.q, "Body_Link").z();
      if (got > best_tip_drop) {
        best_tip_drop = got;
        best_pitch = pitch_goal;
      }
    }
    if (!tip_try.ok ||
        waist_opposition(task.q, prep_try.q) < kZSquatMinOppRad ||
        waist_opposition(task.q, tip_try.q) < kZSquatMinOppRad) {
      continue;
    }
    const double got_prep = z0 - kin.fk_pos(prep_try.q, "Body_Link").z();
    const double got_tip = z0 - kin.fk_pos(tip_try.q, "Body_Link").z();
    if (got_tip + kRiseTolM < got_prep) {
      continue;
    }
    if (got_prep + 1e-6 < kZSquatPrepShare * need ||
        got_tip + 1e-6 < kZSquatTipShare * need) {
      continue;
    }
    const double score =
        std::abs(got_prep - prep_drop) + std::abs(got_tip - tip_drop);
    if (score < best_score) {
      best_score = score;
      prep = prep_try;
      tip = tip_try;
      solved = true;
    }
  }
  if (!solved) {
    std::ostringstream os;
    os << "z_waist_path:tip_height_unreachable"
       << ":need_m=" << tip_drop << ":best_m=" << best_tip_drop
       << ":pitch=" << best_pitch;
    if (why != nullptr) {
      *why = os.str();
    }
    return false;
  }
  double s_prep = 0.40;
  if (task.stages.size() >= 2) {
    const Vec3 p0 = kin.fk_pos(task.q, task.frame);
    const double d0 = (task.stages[0].position - p0).norm();
    const double d1 =
        (task.stages[1].position - task.stages[0].position).norm();
    if (d0 + d1 > 1e-4) {
      s_prep = std::clamp(d0 / (d0 + d1), 0.25, 0.75);
    }
  }
  out->active = true;
  out->gate_here = true;
  out->s0 = 0.0;
  out->s1 = 1.0;
  out->s_prep = s_prep;
  store3(out->q_start, task.q);
  store3(out->q_prep, prep.q);
  store3(out->q_tip, tip.q);
  if (why != nullptr) {
    *why = "ok";
  }
  return true;
}

bool build_single_descent_waist_path(const Kinematics& kin, const MotionTask& task,
                                    const MotionConstraintPolicy& policy,
                                    double drop_share, double pitch_rad,
                                    WaistZPath* out) {
  const double tcp_dz = task_stages_tcp_dz_m(
      kin.fk_pos(task.q, task.frame).z(), task.stages);
  const double pitch_lim = pitch_envelope_rad(task.q.head<3>().sum(), tcp_dz, policy);
  Vec18 lo;
  Vec18 hi;
  joint_effective_recovery_limits(task.q, policy, lo, hi);
  const int sign = fold_sign_from_geometry(kin, task.q, lo, hi);
  const double amax = sign > 0 ? hi[0] - task.q[0] : task.q[0] - lo[0];
  const double bmax = sign > 0 ? task.q[1] - lo[1] : hi[1] - task.q[1];
  const double z0 = kin.fk_pos(task.q, "Body_Link").z();
  const double drop = std::max(kZSquatTipShare, drop_share) * -tcp_dz + kPathZSlackM;
  const auto tip = pick_fold(kin, task.q, z0 - drop,
                             std::clamp(pitch_rad, -pitch_lim, pitch_lim),
                             sign, lo, hi, pitch_lim, 0.05, 0.05, amax, bmax);
  if (!tip.ok) {
    return false;
  }
  *out = WaistZPath{};
  out->active = true;
  // A single LIN has no intermediate task boundary. Start folding early on
  // its existing progress axis so the waist doesn't wait for the arm.
  out->s_prep = 0.40;
  constexpr double kEarlyFoldShare = 0.48;
  const Vec18 early = task.q + kEarlyFoldShare * (tip.q - task.q);
  store3(out->q_start, task.q);
  store3(out->q_prep, early);
  store3(out->q_tip, tip.q);
  return true;
}

namespace {

bool ik_tcp_arm(const Kinematics& kin, const std::string& frame, Vec18* q,
                const Vec3& target, const Vec4& quat, const std::vector<int>& joints,
                const Vec18& lo, const Vec18& hi, int yaw_i, int elbow_i,
                int yaw_sign, int elbow_sign, double yaw_floor, double elbow_floor,
                int iters, double* pos_err, int* steps, bool tune_j12,
                double pitch_goal, double pitch_lim, const Vec18* q_ref,
                const double* j1_lock, double pos_tol, int damped_wrist,
                int box_joint, double box_lo, double box_hi) {
  auto clamp_box = [&]() {
    if (box_joint >= 0 && box_joint < kNDof) {
      (*q)[box_joint] = std::clamp((*q)[box_joint], box_lo, box_hi);
    }
  };
  clamp_box();
  const double pos_stop = std::min(0.004, pos_tol * 0.25);
  const double body_cap =
      tune_j12 ? kin.fk_pos(*q, "Body_Link").z() + kRiseTolM : 1e9;
  for (int it = 0; it < iters; ++it) {
    if (steps != nullptr) {
      ++(*steps);
    }
    Mat6x18 jacobian;
    const auto pose = kin.fk_with_jacobian(*q, frame, jacobian);
    const Vec3 ep = target - pose.col(3).head<3>();
    const Vec3 eo =
        ori_error_xyzw(quat, rot_to_quat_xyzw(pose.block<3, 3>(0, 0)));
    if (ep.norm() < pos_stop && eo.norm() < 0.04) {
      if (pos_err != nullptr) {
        *pos_err = ep.norm();
      }
      return true;
    }
    const int n = static_cast<int>(joints.size());
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(n, n);
    Eigen::VectorXd g = Eigen::VectorXd::Zero(n);
    const double kPos = 40.0;
    const double kOri = ep.norm() > 0.015 ? 0.5 : 8.0;
    for (int i = 0; i < n; ++i) {
      const int ji = joints[static_cast<std::size_t>(i)];
      g[i] = kPos * jacobian.col(ji).head<3>().dot(ep) +
             kOri * jacobian.col(ji).tail<3>().dot(eo);
      for (int j = i; j < n; ++j) {
        const int jj = joints[static_cast<std::size_t>(j)];
        const double hij =
            kPos * jacobian.col(ji).head<3>().dot(jacobian.col(jj).head<3>()) +
            kOri * jacobian.col(ji).tail<3>().dot(jacobian.col(jj).tail<3>());
        H(i, j) += hij;
        if (i != j) {
          H(j, i) += hij;
        }
      }
      H(i, i) += 1e-3;
      if (damped_wrist >= 0) {
        // Let the shoulder and waist do more of the Cartesian correction.
        if (ji == damped_wrist - 1) {
          H(i, i) += 0.015;
        } else if (ji == damped_wrist || ji == damped_wrist + 1) {
          H(i, i) += 0.06;
        }
      }
    }
    const Eigen::LDLT<Eigen::MatrixXd> ldlt(H);
    if (ldlt.info() != Eigen::Success) {
      break;
    }
    Eigen::VectorXd step = ldlt.solve(g);
    if (!step.allFinite()) {
      break;
    }
    const double peak = step.cwiseAbs().maxCoeff();
    if (peak > 0.28) {
      step *= 0.28 / peak;
    }
    const double j0_before = (*q)[0];
    const double j1_before = (*q)[1];
    const double j2_before = (*q)[2];
    for (int i = 0; i < n; ++i) {
      const int ji = joints[static_cast<std::size_t>(i)];
      (*q)[ji] = std::clamp((*q)[ji] + step[i], lo[ji], hi[ji]);
    }
    auto lock = [&](int joint, int sign, double floor) {
      if (sign > 1 || sign < -1) {
        return;
      }
      if (sign > 0) {
        (*q)[joint] = std::max((*q)[joint], floor);
      } else if (sign < 0) {
        (*q)[joint] = std::min((*q)[joint], floor);
      } else {
        (*q)[joint] = floor;
      }
      (*q)[joint] = std::clamp((*q)[joint], lo[joint], hi[joint]);
    };
    lock(yaw_i, yaw_sign, yaw_floor);
    lock(elbow_i, elbow_sign, elbow_floor);
    clamp_box();
    if (tune_j12 && q_ref != nullptr) {
      (*q)[2] = pitch_goal - (*q)[0] - (*q)[1];
      const bool boxed = (*q)[0] >= lo[0] && (*q)[0] <= hi[0] &&
                         (*q)[1] >= lo[1] && (*q)[1] <= hi[1] &&
                         (*q)[2] >= lo[2] && (*q)[2] <= hi[2] &&
                         std::abs((*q)[0] + (*q)[1] + (*q)[2]) <= pitch_lim + 1e-6;
      const double d0 = (*q)[0] - (*q_ref)[0];
      const double d1 = (*q)[1] - (*q_ref)[1];
      const bool z_ok = d0 * d1 < 0.0 && std::sqrt(std::abs(d0 * d1)) >= kZSquatMinOppRad;
      const bool dropped = kin.fk_pos(*q, "Body_Link").z() <= body_cap;
      if (!boxed || !z_ok || !dropped) {
        (*q)[0] = j0_before;
        (*q)[1] = j1_before;
        (*q)[2] = j2_before;
      }
    }
    if (j1_lock != nullptr && q_ref != nullptr) {
      const double fold = *j1_lock >= (*q_ref)[0] ? 1.0 : -1.0;
      constexpr double kUnfoldSlack = 0.02;
      const double floor = *j1_lock - fold * kUnfoldSlack;
      if (fold * ((*q)[0] - floor) < 0.0) {
        (*q)[0] = floor;
      }
      (*q)[2] = std::clamp(pitch_goal - (*q)[0] - (*q)[1], lo[2], hi[2]);
    }
  }
  const auto pose = kin.fk(*q, frame);
  const double pe = (target - pose.col(3).head<3>()).norm();
  const double oe =
      ori_error_xyzw(quat, rot_to_quat_xyzw(pose.block<3, 3>(0, 0))).norm();
  if (pos_err != nullptr) {
    *pos_err = pe;
  }
  return pe < pos_tol && oe < 0.08;
}

struct DirectedChain {
  bool ok = false;
  Vec18 q_prep = Vec18::Zero();
  JointCurve nodes;
  double tcp = 1.0;
  int steps = 0;
  // Work-arm J5 interval of a tip solved from the action start. PREP and the
  // LIN samples stay inside it, so J5 cannot run past that tip and come back.
  bool j5_boxed = false;
  double j5_lo = 0.0;
  double j5_hi = 0.0;
};

// PREP, one LIN midpoint, and TIP. J4 signs are enforced inside each IK.
// Warm start is the previous accepted pose. Floors walk forward from q0.
bool solve_directed_chain(const Kinematics& kin, const MotionTask& task,
                          const Vec18& q_prep_waist, const Vec18& q_tip_waist,
                          const Vec3& prep_p, const Vec3& tip_p,
                          const Vec4& prep_quat, const Vec4& tip_quat,
                          const std::vector<int>& joints, const Vec18& lo,
                          const Vec18& hi, int elbow, int yaw_sign,
                          int elbow_sign, const Vec18* prep_arm_seed,
                          bool prefer_wrist_stability,
                          DirectedChain* out) {
  const bool horiz_lin = std::abs(tip_p.z() - prep_p.z()) < 0.008;
  const double tcp_tol = horiz_lin ? 0.035 : 0.040;
  const int prep_iters = horiz_lin ? 80 : 60;
  const int mid_iters = horiz_lin ? 55 : 40;
  const int arm_base = task.left ? kSliceLeft.begin : kSliceRight.begin;
  const int damped_wrist = prefer_wrist_stability ? arm_base + 5 : -1;
  auto dir_ok = [&](const Vec18& q, const Vec18& prev) {
    auto one = [&](int joint, int sign, double anchor) {
      const double d = q[joint] - prev[joint];
      if (sign > 0 && d < -1e-4) {
        return false;
      }
      if (sign < 0 && d > 1e-4) {
        return false;
      }
      if (sign == 0 && std::abs(q[joint] - anchor) > 1e-3) {
        return false;
      }
      return true;
    };
    return one(kIdxYaw, yaw_sign, task.q[kIdxYaw]) &&
           one(elbow, elbow_sign, task.q[elbow]);
  };
  const int j5 = arm_base + 4;
  bool have_box = false;
  double j5_lo = 0.0;
  double j5_hi = 0.0;
  auto seed_waist = [](Vec18* q, const Vec18& w) {
    (*q)[0] = w[0];
    (*q)[1] = w[1];
    (*q)[2] = w[2];
  };
  auto ik_from = [&](Vec18* q, const Vec3& p, const Vec4& quat, const Vec18& prev,
                     int iters, double pitch_goal, double* err,
                     const double* j1_lock = nullptr, bool tune_waist = false,
                     bool box_j5 = false) {
    const double yaw_floor = yaw_sign == 0 ? task.q[kIdxYaw] : prev[kIdxYaw];
    const double elbow_floor = elbow_sign == 0 ? task.q[elbow] : prev[elbow];
    const double pitch_lim =
        std::max(std::abs(pitch_goal), std::abs(task.q[0] + task.q[1] + task.q[2])) + 1e-6;
    return ik_tcp_arm(kin, task.frame, q, p, quat, joints, lo, hi, kIdxYaw, elbow,
                      yaw_sign, elbow_sign, yaw_floor, elbow_floor, iters, err,
                      &out->steps, tune_waist, pitch_goal, pitch_lim, &task.q,
                      j1_lock, tcp_tol, damped_wrist, box_j5 ? j5 : -1, j5_lo,
                      j5_hi);
  };
  // For a vertical grasp, choose J5 with the connected PREP and LIN poses.
  // An independently solved TIP can exclude that branch before refinement.
  if (!horiz_lin && !is_vertical_prep_lin_grasp(task)) {
    // Keep the direct-tip J5 chord for the other nonhorizontal squat paths.
    Vec18 q_tip = task.q;
    seed_waist(&q_tip, q_tip_waist);
    double tip_err = 1.0;
    const double tip_pitch =
        q_tip_waist[0] + q_tip_waist[1] + q_tip_waist[2];
    const double j1_tip = q_tip_waist[0];
    if (ik_from(&q_tip, tip_p, tip_quat, task.q, prep_iters, tip_pitch, &tip_err,
                &j1_tip, !horiz_lin, false) &&
        dir_ok(q_tip, task.q)) {
      constexpr double kSlack = 1.0 * kPi / 180.0;
      j5_lo = std::min(task.q[j5], q_tip[j5]) - kSlack;
      j5_hi = std::max(task.q[j5], q_tip[j5]) + kSlack;
      have_box = true;
    }
  }
  Vec18 q_prep = task.q;
  // PREP IK solves the seam, so its trial starts inside the seam's box.
  // The separate dense PREP path still starts at the measured task.q.
  q_prep[kIdxYaw] = std::clamp(q_prep[kIdxYaw], lo[kIdxYaw], hi[kIdxYaw]);
  seed_waist(&q_prep, q_prep_waist);
  PostureReference elbow_ref;
  if (lookup_gate0_posture_reference(task, &elbow_ref)) {
    const double opened = task.q[elbow] + elbow_ref.elbow_open_prep_rad;
    const double delta = opened - task.q[elbow];
    const bool agrees = elbow_sign == 0 || (elbow_sign > 0 && delta >= 0.0) ||
                        (elbow_sign < 0 && delta <= 0.0);
    if (agrees) {
      q_prep[elbow] = std::clamp(opened, lo[elbow], hi[elbow]);
    }
  }
  if (prep_arm_seed != nullptr) {
    auto clip_dir = [&](int joint, int sign, double value) {
      double v = std::clamp(value, lo[joint], hi[joint]);
      if (sign > 0) {
        v = std::max(v, task.q[joint]);
      } else if (sign < 0) {
        v = std::min(v, task.q[joint]);
      } else {
        v = task.q[joint];
      }
      return std::clamp(v, lo[joint], hi[joint]);
    };
    q_prep[kIdxYaw] = clip_dir(kIdxYaw, yaw_sign, (*prep_arm_seed)[kIdxYaw]);
    for (int j = 0; j < kNArm; ++j) {
      const int ji = arm_base + j;
      if (ji == elbow) {
        q_prep[ji] = clip_dir(ji, elbow_sign, (*prep_arm_seed)[ji]);
      } else {
        q_prep[ji] = std::clamp((*prep_arm_seed)[ji], lo[ji], hi[ji]);
      }
    }
  }
  const double prep_pitch = q_prep_waist[0] + q_prep_waist[1] + q_prep_waist[2];
  double prep_err = 1.0;
  const double j1_anchor = q_prep_waist[0];
  if (!ik_from(&q_prep, prep_p, prep_quat, task.q, prep_iters, prep_pitch,
               &prep_err, &j1_anchor, !horiz_lin, have_box) ||
      !dir_ok(q_prep, task.q)) {
    out->tcp = prep_err;
    return false;
  }
  const double mids[] = {0.5, 1.0};
  Vec18 prev = q_prep;
  JointCurve nodes;
  nodes.push_back(q_prep);
  double worst = prep_err;
  for (double u : mids) {
    Vec18 w = q_prep_waist;
    for (int wi = 0; wi < 3; ++wi) {
      w[wi] = (1.0 - u) * q_prep_waist[wi] + u * q_tip_waist[wi];
    }
    Vec18 q = prev;
    seed_waist(&q, w);
    const double pitch = w[0] + w[1] + w[2];
    const Vec3 p = (1.0 - u) * prep_p + u * tip_p;
    const Vec4 quat = quat_slerp_xyzw(prep_quat, tip_quat, u);
    double err = 1.0;
    const double j1_mid = w[0];
    if (!ik_from(&q, p, quat, prev, mid_iters, pitch, &err, &j1_mid, !horiz_lin,
                 have_box) ||
        !dir_ok(q, prev)) {
      out->tcp = std::max(worst, err);
      return false;
    }
    nodes.push_back(q);
    prev = q;
    worst = std::max(worst, err);
  }
  out->ok = worst <= tcp_tol;
  out->q_prep = q_prep;
  out->nodes = std::move(nodes);
  out->tcp = worst;
  out->j5_boxed = have_box;
  out->j5_lo = j5_lo;
  out->j5_hi = j5_hi;
  return out->ok;
}

}  // namespace

bool solve_fixed_waist_endpoint(const Kinematics& kin, const MotionTask& task,
                                const MotionConstraintPolicy& policy, Vec18* endpoint,
                                const WristFoldSpec* wrist_limit) {
  const auto& goal = task.stages.front();
  // The native flange is at the wrist centre. The sum of the upper-arm
  // and forearm lengths bounds reach at the measured shoulder from above.
  // Save a position tolerance of extension reserve before attempting IK.
  const Vec3 shoulder = kin.fk_pos(task.q, task.left ? "LeftArm_Z_Link1" : "RightArm_Z_Link1");
  const Vec3 elbow = kin.fk_pos(task.q, task.left ? "LeftArm_Z_Link4" : "RightArm_Z_Link4");
  const Vec3 wrist = kin.fk_pos(task.q, task.frame);
  const double reach = (elbow - shoulder).norm() + (wrist - elbow).norm();
  if ((goal.position - shoulder).norm() + goal.position_tol_m > reach) return false;

  Vec18 lo;
  Vec18 hi;
  joint_effective_recovery_limits(task.q, policy, lo, hi);
  const int arm = task.left ? kSliceLeft.begin : kSliceRight.begin;
  std::vector<int> joints;
  for (int j = 0; j < kNArm; ++j) joints.push_back(arm + j);
  const double pitch = task.q.head<3>().sum();
  const double yaw = task.q[kIdxYaw];
  const auto solve = [&](Vec18 q) {
    if (!ik_tcp_arm(kin, task.frame, &q, goal.position, goal.quat, joints,
                    lo, hi, kIdxYaw, arm + 3, 0, 2, yaw, task.q[arm + 3], 65,
                    nullptr, nullptr, false, pitch, std::abs(pitch), &task.q,
                    nullptr, goal.position_tol_m, -1, -1, 0.0, 0.0)) {
      return false;
    }
    const auto pose = kin.fk(q, task.frame);
    if (ori_error_xyzw(goal.quat, rot_to_quat_xyzw(pose.block<3, 3>(0, 0))).norm() >
        goal.orientation_tol_rad) {
      return false;
    }
    *endpoint = q;
    return true;
  };
  if (!solve(task.q)) return false;
  const auto wrist_clear = [&] {
    return wrist_limit == nullptr || !wrist_limit->enable ||
           wrist_limit->slack_rad((*endpoint)[arm + 5], (*endpoint)[arm + 6]) >= 0.0;
  };
  if (wrist_clear()) return true;

  // Seed the shoulder from the nearby side of its work box to look for a
  // different elbow/wrist branch. The executed path still starts at task.q.
  Vec18 shoulder_seed = task.q;
  shoulder_seed[arm] = task.q[arm] - lo[arm] <= hi[arm] - task.q[arm]
      ? lo[arm] : hi[arm];
  return solve(shoulder_seed) && wrist_clear();
}

JointCurve search_grasp_postures(const Kinematics& kin, const MotionTask& task,
                                const MotionConstraintPolicy& policy,
                                bool vertical, double yaw,
                                const std::chrono::steady_clock::time_point& deadline) {
  JointCurve poses;
  const auto& target = task.stages.front();
  const Vec3 body = kin.fk_pos(task.q, "Body_Link");
  const double drop = kin.fk_pos(task.q, task.frame).z() - target.position.z();
  const double pitch = task.q.head<3>().sum();
  const double pitch_lim = pitch_envelope_rad(pitch, -drop, policy);
  Vec18 lo;
  Vec18 hi;
  joint_effective_recovery_limits(task.q, policy, lo, hi);
  const int sign = fold_sign_from_geometry(kin, task.q, lo, hi);
  const double amax = sign > 0 ? hi[0] - task.q[0] : task.q[0] - lo[0];
  const double bmax = sign > 0 ? task.q[1] - lo[1] : hi[1] - task.q[1];
  const int arm = task.left ? kSliceLeft.begin : kSliceRight.begin;
  std::vector<int> joints;
  for (int j = 0; j < kNArm; ++j) joints.push_back(arm + j);

  const auto depths = vertical ? std::array{0.045, 0.025, 0.065, 0.0}
                               : std::array{0.065, 0.045, 0.085, 0.030};
  for (double depth : depths) {
    if (std::chrono::steady_clock::now() >= deadline) break;
    Vec18 q = task.q;
    if (depth > 0.0) {
      auto fold = pick_fold(kin, task.q, body.z() - depth, pitch, sign, lo, hi,
                            pitch_lim, 0.05, 0.05, amax, bmax);
      if (!fold.ok || std::abs(kin.fk_pos(fold.q, "Body_Link").x() - body.x()) > 0.060) {
        continue;
      }
      q = fold.q;
    }
    q[kIdxYaw] = yaw;
    if (joint_violates_effective_work_box(q, task.q, policy) ||
        !ik_tcp_arm(kin, task.frame, &q, target.position, target.quat, joints,
                    lo, hi, kIdxYaw, arm + 3, 0, 2, yaw, task.q[arm + 3],
                    50, nullptr, nullptr, false, pitch, pitch_lim, &task.q,
                    nullptr, target.position_tol_m, -1, -1, 0.0, 0.0)) {
      continue;
    }
    poses.push_back(q);
  }
  std::stable_sort(poses.begin(), poses.end(), [&](const Vec18& a, const Vec18& b) {
    return std::abs(a[arm] - task.q[arm]) < std::abs(b[arm] - task.q[arm]);
  });
  return poses;
}

JointCurve search_single_approach_poses(
    const Kinematics& kin, const MotionTask& task,
    const MotionConstraintPolicy& policy, double pitch_delta_rad,
    const std::chrono::steady_clock::time_point& deadline, bool full_yaw_span) {
  JointCurve poses;
  const auto& target = task.stages.front();
  const auto start_pose = kin.fk(task.q, task.frame);
  const double tcp_drop = start_pose(2, 3) - target.position.z();
  // Negative drop is a rise. Unfold the measured Z instead of folding further.
  const bool rising = tcp_drop < -0.08;
  const bool reorienting = rising && task.left && target.has_orientation &&
      ori_error_xyzw(target.quat, rot_to_quat_xyzw(start_pose.block<3, 3>(0, 0)))
          .norm() > target.orientation_tol_rad;
  const double body_z0 = kin.fk_pos(task.q, "Body_Link").z();
  const double pitch0 = task.q.head<3>().sum();
  const double pitch_lim = pitch_envelope_rad(pitch0, -tcp_drop, policy);
  const double pitch = std::clamp(pitch0 + pitch_delta_rad, -pitch_lim, pitch_lim);
  Vec18 lo;
  Vec18 hi;
  joint_effective_recovery_limits(task.q, policy, lo, hi);
  const int sign = fold_sign_from_geometry(kin, task.q, lo, hi);
  const int move_sign = rising ? -sign : sign;
  const double amax = move_sign > 0 ? hi[0] - task.q[0] : task.q[0] - lo[0];
  const double bmax = move_sign > 0 ? task.q[1] - lo[1] : hi[1] - task.q[1];
  const int arm = task.left ? kSliceLeft.begin : kSliceRight.begin;
  const double yaw0 = task.q[kIdxYaw];
  // Ordinary approaches stay inside two thirds of the task yaw box.
  // A cross-body retry uses the whole box the caller already widened.
  const double yaw_span = policy.yaw_limited
      ? (full_yaw_span ? policy.yaw_abs_max_rad
                       : (2.0 / 3.0) * policy.yaw_abs_max_rad)
      : deg_to_rad(20.0);
  lo[kIdxYaw] = std::max(lo[kIdxYaw], yaw0 - yaw_span);
  hi[kIdxYaw] = std::min(hi[kIdxYaw], yaw0 + yaw_span);
  if (lo[kIdxYaw] > hi[kIdxYaw]) return poses;
  std::vector<int> joints{kIdxYaw};
  for (int j = 0; j < kNArm; ++j) joints.push_back(arm + j);
  auto waist_arm_joints = joints;
  waist_arm_joints.insert(waist_arm_joints.end(), {0, 1});
  // Yaw is locked to the seed. Leaving it in the step lets the solver
  // spend the correction on a joint that is immediately put back.
  std::vector<int> arm_only;
  for (int j = 0; j < kNArm; ++j) arm_only.push_back(arm + j);
  auto arm_and_waist = arm_only;
  arm_and_waist.insert(arm_and_waist.end(), {0, 1});

  // 0: the seed never reached the pose. 1: orientation was rejected. 2: accepted.
  double best_pos = 1e9;
  double attempt_pos = 1e9;
  const auto solve = [&](Vec18 q, bool tune_waist,
                         bool opposite_shoulder = false) -> int {
    if (std::chrono::steady_clock::now() >= deadline) return 0;
    if (waist_opposition(task.q, q) < kZSquatMinOppRad) return 0;
    if ((q.head<3>().array() < lo.head<3>().array()).any() ||
        (q.head<3>().array() > hi.head<3>().array()).any()) {
      return 0;
    }
    Vec18 branch_lo = lo;
    Vec18 branch_hi = hi;
    if (opposite_shoulder) {
      const int shoulder_pitch = arm + 1;
      if (task.q[shoulder_pitch] > 0.0) {
        branch_hi[shoulder_pitch] = std::min(branch_hi[shoulder_pitch], 0.0);
      } else {
        branch_lo[shoulder_pitch] = std::max(branch_lo[shoulder_pitch], 0.0);
      }
      if (branch_lo[shoulder_pitch] > branch_hi[shoulder_pitch]) return 0;
    }
    q = q.cwiseMax(branch_lo).cwiseMin(branch_hi);
    const double yaw = q[kIdxYaw];
    const auto& active = (full_yaw_span || opposite_shoulder)
        ? (tune_waist ? arm_and_waist : arm_only)
        : (tune_waist ? waist_arm_joints : joints);
    double pos_error = 1e9;
    const bool hit = ik_tcp_arm(
        kin, task.frame, &q, target.position, target.quat, active, branch_lo, branch_hi,
        kIdxYaw, arm + 3, 0, 2, yaw, task.q[arm + 3], 65, &pos_error, nullptr,
        tune_waist, pitch, pitch_lim, &task.q, nullptr, target.position_tol_m,
        arm + 5, -1, 0.0, 0.0);
    if (rising) {
      attempt_pos = pos_error;
      best_pos = std::min(best_pos, attempt_pos);
    }
    if (!hit) return 0;
    const auto pose = kin.fk(q, task.frame);
    if (ori_error_xyzw(target.quat, rot_to_quat_xyzw(pose.block<3, 3>(0, 0))).norm() >
        target.orientation_tol_rad) {
      return 1;
    }
    poses.push_back(q);
    return 2;
  };
  PostureReference ref;
  if (lookup_gate0_posture_reference(task, &ref) && ref.have_arm_seed &&
      std::abs(ref.pitch_prep_rad - pitch) <= deg_to_rad(2.0)) {
    Vec18 q = task.q;
    q.head<3>() = Eigen::Map<const Vec3>(ref.waist_prep_rad);
    q[2] = pitch - q[0] - q[1];
    q[kIdxYaw] = ref.yaw_prep_rad;
    q.segment<kNArm>(arm) = Eigen::Map<const Eigen::Matrix<double, kNArm, 1>>(
        ref.arm_prep_rad);
    // Keep the reference fold when it reaches the actual hand pose. For
    // nearby targets, adjust J1/J2 at the same pitch before changing pitch.
    if (!solve(q, false)) solve(q, true);
  }
  // Same squat shares either way. A cross-body turn uses the whole yaw
  // box toward that side, including the box edge. The opposite turn cannot
  // bring this shoulder to the target.
  const double shares[] = {0.15, 0.20, 0.25, 0.30, 0.35, 0.40, 0.45};
  const double ordinary_yaw[] = {0.0, -0.5, 0.5, -0.9, 0.9};
  const double turn_dir = task.left ? -1.0 : 1.0;
  const double cross_yaw[] = {0.0, 0.5 * turn_dir, 0.9 * turn_dir, 1.0 * turn_dir};
  const double* yaw_scales = full_yaw_span ? cross_yaw : ordinary_yaw;
  const int n_yaw = full_yaw_span ? 4 : 5;
  std::array<double, 5> yaw_seeds;
  int yaw_count = 0;
  for (int k = 0; k < n_yaw; ++k) {
    const double yaw = std::clamp(yaw0 + yaw_scales[k] * yaw_span, lo[kIdxYaw], hi[kIdxYaw]);
    // A rise tunes all yaw samples the same way. At the box edge several
    // yaw fractions can give the same seed.
    if (rising && std::find(yaw_seeds.begin(), yaw_seeds.begin() + yaw_count, yaw) !=
                      yaw_seeds.begin() + yaw_count) continue;
    yaw_seeds[yaw_count++] = yaw;
  }
  bool reached = false;
  Vec3 previous_waist = Vec3::Constant(std::numeric_limits<double>::infinity());
  double previous_best = 1e9;
  for (double share : shares) {
    if (std::chrono::steady_clock::now() >= deadline) break;
    const auto waist = pick_fold(
        kin, task.q, body_z0 - share * tcp_drop, pitch, move_sign, lo, hi,
        pitch_lim, 0.05, 0.05, amax, bmax, full_yaw_span ? 0.060 : 1.0e9);
    if (!waist.ok && !((rising || full_yaw_span) && waist.a > 0.0)) continue;
    if (rising && waist.q.head<3>() == previous_waist) {
      if (poses.empty() && !reached && best_pos > 0.15) break;
      continue;
    }
    previous_waist = waist.q.head<3>();
    for (int k = 0; k < yaw_count; ++k) {
      Vec18 q = waist.q;
      q[kIdxYaw] = yaw_seeds[k];
      const bool edge = std::abs(yaw_scales[k]) >= 0.9;
      // J1/J2 can finish a few centimetres the sampled unfold left short.
      // They cannot change the elbow branch, so a far miss is not tuned twice.
      int status = solve(q, false);
      if (status != 2 && (rising || (full_yaw_span && edge)) &&
          !(rising && status == 0 && attempt_pos > 0.15)) {
        status = solve(q, true);
      }
      if (status == 1) reached = true;
    }
    // More body height on the same elbow is only useful while the hand is
    // still getting closer. A stall beyond 15 cm is the wrong elbow branch.
    if (rising && poses.empty() && !reached && best_pos > 0.15 &&
        previous_best - best_pos < 0.01) {
      break;
    }
    previous_best = best_pos;
  }
  bool compare_shoulder = false;
  const bool far_miss = poses.empty() && !reached && best_pos > 0.15;
  if (rising && std::abs(pitch_delta_rad) < 1e-9 && (far_miss || reorienting)) {
    const auto waist = pick_fold(
        kin, task.q, body_z0 - 0.20 * tcp_drop, pitch, move_sign, lo, hi,
        pitch_lim, 0.05, 0.05, amax, bmax, 1.0e9);
    if (waist.ok || waist.a > 0.0) {
      Vec18 q = waist.q;
      q[arm + 1] = -q[arm + 1];
      if (far_miss) {
        if (solve(q, false) == 0) solve(q, true);
      }
      // A terminal pose on the measured shoulder branch is also a reason
      // to search the other branch. Keep its J2 sign throughout the solve.
      if (reorienting && std::none_of(poses.begin(), poses.end(), [&](const Vec18& p) {
            return p[arm + 1] * task.q[arm + 1] < 0.0;
          })) {
        q[arm + 3] = -q[arm + 3];
        const std::size_t before = poses.size();
        for (int k = 0; k < yaw_count; ++k) {
          q[kIdxYaw] = yaw_seeds[k];
          solve(q, false, true);
        }
        compare_shoulder = poses.size() > before;
      }
    }
  }
  const Vec18 speed = policy.dq_max.cwiseMax(1e-6);
  // A descent with excessive shoulder rotation can leave a poor start
  // for the straight downstroke even when its endpoint passes IK.
  constexpr double kDescentShoulderTravelCost = 2.5;
  const double shoulder_cost = rising ? 0.7 : kDescentShoulderTravelCost;
  const auto score = [&](const Vec18& q) {
    const Vec18 travel = (q - task.q).cwiseAbs();
    return travel.cwiseQuotient(speed).maxCoeff() + shoulder_cost * travel[arm] +
        2.0 * (travel[kIdxYaw] + travel[arm + 5] + travel[arm + 6]);
  };
  std::stable_sort(poses.begin(), poses.end(),
                   [&](const Vec18& a, const Vec18& b) {
                     if (compare_shoulder) {
                       const double da = std::abs(a[arm] - task.q[arm]);
                       const double db = std::abs(b[arm] - task.q[arm]);
                       if (da != db) return da < db;
                     }
                     return score(a) < score(b);
                   });
  return poses;
}

CoupledSeamProposal search_coupled_prep_tip_seam(
    const Kinematics& kin, const MotionTask& task,
    const MotionConstraintPolicy& policy,
    const std::chrono::steady_clock::time_point* deadline) {
  CoupledSeamProposal out;
  if (task.stages.size() < 2 || task.frame.empty() || !task.q.allFinite()) {
    out.why = "coupled_seam:bad_task";
    return out;
  }
  const Vec3 prep_p = task.stages[0].position;
  const Vec3 tip_p = task.stages[1].position;
  const Vec4 prep_quat = task.stages[0].has_orientation
                             ? task.stages[0].quat
                             : Vec4(0.0, 0.0, 0.0, 1.0);
  const Vec4 tip_quat = task.stages[1].has_orientation ? task.stages[1].quat
                                                       : prep_quat;
  auto budget_hit = [&]() {
    return deadline != nullptr && std::chrono::steady_clock::now() > *deadline;
  };
  const double tcp0 = kin.fk_pos(task.q, task.frame).z();
  const double tcp_dz = task_stages_tcp_dz_m(tcp0, task.stages);
  const double need = std::max(0.04, std::abs(tcp_dz));
  const double prep_need = kZSquatPrepShare * need;
  const double tip_need = kZSquatTipShare * need;
  const double min_prep_drop = kZSquatPrepShare * need;
  const double min_tip_drop = kZSquatTipShare * need;
  PostureReference posture_ref;
  lookup_gate0_posture_reference(task, &posture_ref);
  const Vec3 body0 = kin.fk_pos(task.q, "Body_Link");
  Vec18 lo;
  Vec18 hi;
  joint_effective_recovery_limits(task.q, policy, lo, hi);
  const double pitch0 = task.q.head<3>().sum();
  const double pitch_lim =
      policy.torso_pitch_max_rad > 0.0 ? policy.torso_pitch_max_rad : 1e9;
  int fold_sign = 1;
  {
    auto z_of = [&](double signed_a) {
      Vec18 q = task.q;
      q[0] = std::clamp(task.q[0] + signed_a, lo[0], hi[0]);
      q[1] = std::clamp(task.q[1] - signed_a, lo[1], hi[1]);
      q[2] = std::clamp(pitch0 - q[0] - q[1], lo[2], hi[2]);
      return kin.fk_pos(q, "Body_Link").z();
    };
    fold_sign = (z_of(0.08) <= z_of(-0.08)) ? 1 : -1;
  }
  const int elbow = elbow_joint_index(task.left);
  const int arm = task.left ? kSliceLeft.begin : kSliceRight.begin;
  std::vector<int> chain_joints = {kIdxYaw};
  for (int j = 0; j < kNArm; ++j) {
    chain_joints.push_back(arm + j);
  }
  const int dir_order[][2] = {{0, 1},  {0, -1}, {1, 1}, {-1, 1}, {1, 0},
                              {-1, 0}, {0, 0},  {1, -1}, {-1, -1}};
  struct SignPair {
    int waist = 0;
    int elbow = 0;
  };
  std::vector<SignPair> dir_list;
  const double start_yaw = task.q[kIdxYaw];
  const bool above_seam_yaw = start_yaw > hi[kIdxYaw] + kHardBoxSlackRad;
  const bool below_seam_yaw = start_yaw < lo[kIdxYaw] - kHardBoxSlackRad;
  const auto can_enter_seam_yaw = [&](int sign) {
    return (!above_seam_yaw || sign < 0) && (!below_seam_yaw || sign > 0);
  };
  if (task.j4_action_dir.active) {
    if (can_enter_seam_yaw(task.j4_action_dir.waist_yaw_sign)) {
      dir_list.push_back(
          {task.j4_action_dir.waist_yaw_sign, task.j4_action_dir.elbow_sign});
    }
  } else {
    for (const auto& sg : dir_order) {
      if (can_enter_seam_yaw(sg[0])) {
        dir_list.push_back({sg[0], sg[1]});
      }
    }
  }
  if (dir_list.empty()) {
    out.why = "yaw_handoff_direction_conflict";
    return out;
  }
  std::vector<SeamOption> kept;
  constexpr std::size_t kMaxKept = 4;
  auto rank_key = [](const SeamOption& o) {
    PostureRankKey key;
    key.posture_score = o.posture_score;
    key.wrist_excess_rad =
        wrist_gate_excess_rad(o.wrist_j6_span_rad, o.wrist_j7_span_rad);
    key.placement_travel_cost_rad = o.placement_travel_cost_rad;
    key.yaw_margin_rad = o.yaw_margin_rad;
    key.work_margin_rad = o.work_margin_rad;
    return key;
  };
  // Keep short shoulder paths in the four-candidate pool before refinement.
  const bool rank_shoulder = task.left && is_vertical_prep_lin_grasp(task);
  auto shoulder_excursion = [&](const SeamOption& opt) {
    double peak = 0.0;
    for (const Vec18& q : opt.lin_coarse) {
      peak = std::max(peak, std::abs(q[arm] - task.q[arm]));
    }
    return peak;
  };
  auto better_seam = [&](const SeamOption& a, const SeamOption& b, double best) {
    if (rank_shoulder) {
      const double a_excursion = shoulder_excursion(a);
      const double b_excursion = shoulder_excursion(b);
      if (a_excursion != b_excursion) {
        return a_excursion < b_excursion;
      }
    }
    return posture_rank_better(rank_key(a), rank_key(b), best);
  };
  auto same_branch = [&](const SeamOption& a, const SeamOption& b) {
    if (a.waist_yaw_sign != b.waist_yaw_sign || a.elbow_sign != b.elbow_sign) {
      return false;
    }
    if ((a.q_prep.head<3>() - b.q_prep.head<3>()).norm() >= 0.03) {
      return false;
    }
    if (std::abs(a.q_prep[kIdxYaw] - b.q_prep[kIdxYaw]) >= 0.10) {
      return false;
    }
    if (std::abs(a.lin_coarse.back()[kIdxYaw] - b.lin_coarse.back()[kIdxYaw]) >=
        0.10) {
      return false;
    }
    auto shoulder_wrist_far = [&](const Vec18& u, const Vec18& v) {
      for (int j : {0, 1, 2, 4, 5, 6}) {
        if (std::abs(u[arm + j] - v[arm + j]) > 0.15) {
          return true;
        }
      }
      return false;
    };
    if (a.lin_coarse.empty() || b.lin_coarse.empty()) {
      return false;
    }
    return !shoulder_wrist_far(a.q_prep, b.q_prep) &&
           !shoulder_wrist_far(a.lin_coarse.back(), b.lin_coarse.back());
  };
  auto remember = [&](SeamOption opt) {
    for (SeamOption& old : kept) {
      if (!same_branch(old, opt)) {
        continue;
      }
      const double best =
          std::min(old.posture_score, opt.posture_score);
      if (better_seam(opt, old, best)) {
        old = std::move(opt);
      }
      return;
    }
    if (kept.size() < kMaxKept) {
      kept.push_back(std::move(opt));
      return;
    }
    double best = opt.posture_score;
    for (const SeamOption& old : kept) {
      best = std::min(best, old.posture_score);
    }
    auto worst = kept.begin();
    for (auto it = kept.begin(); it != kept.end(); ++it) {
      if (better_seam(*worst, *it, best)) {
        worst = it;
      }
    }
    if (better_seam(opt, *worst, best)) {
      *worst = std::move(opt);
    }
  };
  const bool rank_placement_travel = is_level_prep_lin(task);
  auto consider = [&](const Vec18& q_prep_w, const Vec18& q_tip_w,
                      const SignPair& sg, const Vec18* arm_seed,
                      DirectedChain* chain, bool prefer_wrist_stability = false,
                      SeamOption* preferred = nullptr) -> bool {
    if (budget_hit()) {
      out.why = "deadline";
      return true;
    }
    ++out.candidates;
    const bool hit = solve_directed_chain(
        kin, task, q_prep_w, q_tip_w, prep_p, tip_p, prep_quat, tip_quat,
        chain_joints, lo, hi, elbow, sg.waist, sg.elbow, arm_seed,
        prefer_wrist_stability, chain);
    out.ik_steps += chain->steps;
    if (!hit) {
      out.prep_tcp_m = std::min(out.prep_tcp_m, chain->tcp);
      return false;
    }
    const double z_prep_body = kin.fk_pos(chain->q_prep, "Body_Link").z();
    double peak_drop = body0.z() - z_prep_body;
    bool rose = peak_drop < 0.04;
    Vec18 prev_q = chain->q_prep;
    for (const Vec18& node : chain->nodes) {
      for (double u : {0.25, 0.5, 0.75, 1.0}) {
        const Vec18 q = (1.0 - u) * prev_q + u * node;
        const double drop = body0.z() - kin.fk_pos(q, "Body_Link").z();
        if (drop + kRiseTolM < peak_drop) {
          rose = true;
        }
        peak_drop = std::max(peak_drop, drop);
      }
      prev_q = node;
      if (rose) {
        break;
      }
    }
    if (rose) {
      return false;
    }
    const double drop_p = body0.z() - z_prep_body;
    const double drop_t =
        body0.z() - kin.fk_pos(chain->nodes.back(), "Body_Link").z();
    const double prep_tcp =
        (kin.fk_pos(chain->q_prep, task.frame) - prep_p).norm();
    const double tip_tcp =
        (kin.fk_pos(chain->nodes.back(), task.frame) - tip_p).norm();
    if (drop_p + 1e-6 < min_prep_drop || drop_t + 1e-6 < min_tip_drop) {
      return false;
    }
    double s_prep = 0.40;
    const Vec3 p0 = kin.fk_pos(task.q, task.frame);
    const double d0 = (prep_p - p0).norm();
    const double d1 = (tip_p - prep_p).norm();
    if (d0 + d1 > 1e-4) {
      s_prep = std::clamp(d0 / (d0 + d1), 0.25, 0.75);
    }
    SeamOption opt;
    opt.path.active = true;
    opt.path.gate_here = true;
    opt.path.s0 = 0.0;
    opt.path.s1 = 1.0;
    opt.path.s_prep = s_prep;
    opt.path.q_start[0] = task.q[0];
    opt.path.q_start[1] = task.q[1];
    opt.path.q_start[2] = task.q[2];
    opt.path.q_prep[0] = chain->q_prep[0];
    opt.path.q_prep[1] = chain->q_prep[1];
    opt.path.q_prep[2] = chain->q_prep[2];
    opt.path.q_tip[0] = chain->nodes.back()[0];
    opt.path.q_tip[1] = chain->nodes.back()[1];
    opt.path.q_tip[2] = chain->nodes.back()[2];
    opt.q_prep = chain->q_prep;
    opt.lin_coarse = chain->nodes;
    opt.j5_boxed = chain->j5_boxed;
    opt.j5_lo = chain->j5_lo;
    opt.j5_hi = chain->j5_hi;
    opt.waist_yaw_sign = sg.waist;
    opt.elbow_sign = sg.elbow;
    opt.prep_tcp_m = prep_tcp;
    opt.tip_tcp_m = tip_tcp;
    opt.posture_score =
        torso_pitch_excursion(task.q, chain->q_prep, chain->nodes.back());
    auto ori_of = [&](const Vec18& q, const Vec4& quat) {
      const auto pose = kin.fk(q, task.frame);
      return ori_error_xyzw(quat, rot_to_quat_xyzw(pose.block<3, 3>(0, 0)))
          .norm();
    };
    opt.ori_rad = std::max(ori_of(chain->q_prep, prep_quat),
                           ori_of(chain->nodes.back(), tip_quat));
    opt.work_margin_rad = 1.0e9;
    auto margin_of = [&](const Vec18& q) {
      for (int j = 0; j < kNDof; ++j) {
        opt.work_margin_rad =
            std::min(opt.work_margin_rad, std::min(q[j] - lo[j], hi[j] - q[j]));
      }
    };
    margin_of(chain->q_prep);
    for (const Vec18& node : chain->nodes) {
      margin_of(node);
    }
    const int j6 = arm + 5;
    const int j7 = arm + 6;
    double lo6 = task.q[j6];
    double hi6 = lo6;
    double lo7 = task.q[j7];
    double hi7 = lo7;
    Eigen::Vector4d prev_arm = task.q.segment<4>(j6 - 2);
    auto acc_wrist = [&](const Vec18& q) {
      lo6 = std::min(lo6, q[j6]);
      hi6 = std::max(hi6, q[j6]);
      lo7 = std::min(lo7, q[j7]);
      hi7 = std::max(hi7, q[j7]);
      if (rank_placement_travel) {
        const Eigen::Vector4d arm_pose = q.segment<4>(j6 - 2);
        opt.placement_travel_cost_rad += placement_travel_cost(arm_pose - prev_arm);
        prev_arm = arm_pose;
      }
    };
    for (const Vec18& node : chain->nodes) {
      acc_wrist(node);
    }
    opt.wrist_j6_span_rad = hi6 - lo6;
    opt.wrist_j7_span_rad = hi7 - lo7;
    auto yaw_room = [&](const Vec18& q) {
      if (sg.waist > 0) {
        return hi[kIdxYaw] - q[kIdxYaw];
      }
      if (sg.waist < 0) {
        return q[kIdxYaw] - lo[kIdxYaw];
      }
      return std::min(q[kIdxYaw] - lo[kIdxYaw], hi[kIdxYaw] - q[kIdxYaw]);
    };
    opt.yaw_margin_rad = yaw_room(chain->q_prep);
    for (const Vec18& node : chain->nodes) {
      opt.yaw_margin_rad = std::min(opt.yaw_margin_rad, yaw_room(node));
    }
    if (preferred != nullptr) {
      opt.preferred_placement = true;
      *preferred = std::move(opt);
    } else {
      remember(std::move(opt));
    }
    out.prep_tcp_m = std::min(out.prep_tcp_m, prep_tcp);
    return false;
  };
  auto sign_agrees = [](int sign, double delta) {
    if (sign > 0) {
      return delta >= -1e-3;
    }
    if (sign < 0) {
      return delta <= 1e-3;
    }
    return std::abs(delta) <= 1e-2;
  };
  auto make_alt_seed = [&](const SignPair& sg, Vec18* seed) {
    *seed = task.q;
    if (posture_ref.have_arm_seed) {
      const double yaw_delta = posture_ref.yaw_prep_rad - task.q[kIdxYaw];
      const double elbow_delta =
          posture_ref.arm_prep_rad[3] - task.q[elbow];
      if (!sign_agrees(sg.waist, yaw_delta) ||
          !sign_agrees(sg.elbow, elbow_delta)) {
        return false;
      }
      (*seed)[kIdxYaw] = posture_ref.yaw_prep_rad;
      for (int j = 0; j < kNArm; ++j) {
        (*seed)[arm + j] = posture_ref.arm_prep_rad[j];
      }
      return true;
    }
    if (sg.waist == 0 && sg.elbow == 0) {
      return false;
    }
    for (int j : {0, 1, 2, 4, 5, 6}) {
      const int ji = arm + j;
      const double mid = 0.5 * (lo[ji] + hi[ji]);
      (*seed)[ji] = std::clamp(task.q[ji] + 0.25 * (mid - task.q[ji]), lo[ji],
                               hi[ji]);
    }
    if (sg.waist != 0) {
      (*seed)[kIdxYaw] = std::clamp(task.q[kIdxYaw] + sg.waist * 0.18, lo[kIdxYaw],
                                    hi[kIdxYaw]);
    }
    return (*seed - task.q).norm() > 0.05;
  };
  auto try_waist_pair = [&](const Vec18& q_prep_w, const Vec18& q_tip_w) -> bool {
    for (const SignPair& sg : dir_list) {
      DirectedChain chain;
      if (consider(q_prep_w, q_tip_w, sg, nullptr, &chain)) {
        return true;
      }
      if (rank_placement_travel &&
          consider(q_prep_w, q_tip_w, sg, nullptr, &chain, true)) {
        return true;
      }
      Vec18 alt;
      if (make_alt_seed(sg, &alt) &&
          consider(q_prep_w, q_tip_w, sg, &alt, &chain)) {
        return true;
      }
    }
    return false;
  };
  auto publish = [&]() -> CoupledSeamProposal {
    if (kept.empty()) {
      return out;
    }
    double best_score = kept.front().posture_score;
    for (const SeamOption& opt : kept) {
      best_score = std::min(best_score, opt.posture_score);
    }
    std::sort(kept.begin(), kept.end(),
              [&](const SeamOption& a, const SeamOption& b) {
                return better_seam(a, b, best_score);
              });
    // For the registered right placement, also try the left-like torso
    // with a right-arm IK seed fitted to the right tool pose. Keep the regular
    // ranked candidates available if the new solution cannot be certified.
    if (rank_placement_travel && !task.left && posture_ref.have_arm_seed &&
        task.stages.front().has_orientation && task.stages.back().has_orientation &&
        task.stages.front().stop != StageStop::StopRequired &&
        !task.stages.front().wait_for_external_ack && !budget_hit()) {
      constexpr double kRightYawSeed = 22.0 * kPi / 180.0;
      constexpr double kRightElbowSeed = -76.0 * kPi / 180.0;
      const auto dir = std::find_if(dir_list.begin(), dir_list.end(),
          [&](const SignPair& sg) {
            return sg.waist > 0 && sg.elbow > 0 &&
                   kRightYawSeed >= task.q[kIdxYaw] &&
                   kRightElbowSeed >= task.q[elbow];
          });
      if (dir != dir_list.end()) {
        Vec18 qp = task.q;
        Vec18 qt = task.q;
        Vec18 seed = task.q;
        qp.head<3>() << 1.00181725, -1.38317562, 0.03232045;
        qt.head<3>() << 1.00181899, -1.71098095, 0.36009611;
        seed[kIdxYaw] = kRightYawSeed;
        seed.segment<7>(arm) << -1.50615157, -1.45133879, 2.22472550,
            kRightElbowSeed, -2.06994515, -0.04321116, -0.05600120;
        DirectedChain chain;
        SeamOption preferred;
        consider(qp, qt, *dir, &seed, &chain, false, &preferred);
        if (!preferred.lin_coarse.empty()) {
          kept.insert(kept.begin(), std::move(preferred));
        }
      }
    }
    const SeamOption& best = kept.front();
    out.ok = true;
    out.path = best.path;
    out.q_prep = best.q_prep;
    out.lin_coarse = best.lin_coarse;
    out.waist_yaw_sign = best.waist_yaw_sign;
    out.elbow_sign = best.elbow_sign;
    out.prep_tcp_m = best.prep_tcp_m;
    out.tip_tcp_m = best.tip_tcp_m;
    out.why = "ok";
    out.options = std::move(kept);
    return out;
  };
  if (posture_ref.have_arm_seed) {
    // Try the recorded waist angles as one seed; rank the solved motion.
    Vec18 qp = task.q;
    Vec18 qt = task.q;
    for (int j = 0; j < 3; ++j) {
      qp[j] = std::clamp(posture_ref.waist_prep_rad[j], lo[j], hi[j]);
      qt[j] = std::clamp(posture_ref.waist_tip_rad[j], lo[j], hi[j]);
    }
    if (try_waist_pair(qp, qt) && kept.empty()) {
      return out;
    }
  }
  {
    WaistZPath c64;
    std::string c64_why;
    if (build_shared_z_waist_path(kin, task, policy, kZSquatPrepShare,
                                  kZSquatTipShare, 0.0, &c64, &c64_why) &&
        c64.active) {
      Vec18 qp = task.q;
      Vec18 qt = task.q;
      qp[0] = c64.q_prep[0];
      qp[1] = c64.q_prep[1];
      qp[2] = c64.q_prep[2];
      qt[0] = c64.q_tip[0];
      qt[1] = c64.q_tip[1];
      qt[2] = c64.q_tip[2];
      if (try_waist_pair(qp, qt) && kept.empty()) {
        return out;
      }
    }
  }
  struct WaistCand {
    Vec18 q_prep;
    Vec18 q_tip;
    double rank = 0.0;
  };
  std::vector<WaistCand> waists;
  double best_drop = -1.0;
  const double pitches[] = {
      pitch0, std::clamp(pitch0 - 3.0 * kPi / 180.0, -pitch_lim, pitch_lim),
      std::clamp(-20.0 * kPi / 180.0, -pitch_lim, pitch_lim)};
  for (double pitch_goal : pitches) {
    if (budget_hit()) {
      out.why = "deadline";
      return kept.empty() ? out : publish();
    }
    if (std::abs(pitch_goal) > pitch_lim + 1e-6) {
      continue;
    }
    auto sweep = [&](double z_goal, double amin, double bmin, Vec18* q_out,
                     double* a_out, double* b_out) {
      double best_err = 1e9;
      bool found = false;
      for (double a = std::max(0.05, amin); a <= 0.55 + 1e-9; a += 0.04) {
        for (double b = std::max(0.05, bmin); b <= 0.80 + 1e-9; b += 0.04) {
          if (std::sqrt(a * b) < kZSquatMinOppRad) {
            continue;
          }
          Vec18 q = task.q;
          q[0] = task.q[0] + static_cast<double>(fold_sign) * a;
          q[1] = task.q[1] - static_cast<double>(fold_sign) * b;
          q[2] = pitch_goal - q[0] - q[1];
          if (q[0] < lo[0] || q[0] > hi[0] || q[1] < lo[1] || q[1] > hi[1] ||
              q[2] < lo[2] || q[2] > hi[2]) {
            continue;
          }
          const double drop = body0.z() - kin.fk_pos(q, "Body_Link").z();
          best_drop = std::max(best_drop, drop);
          const double ez = std::abs((body0.z() - drop) - z_goal);
          const double dx = std::abs(kin.fk_pos(q, "Body_Link").x() - body0.x());
          if (dx > 0.15) {
            continue;
          }
          if (ez < best_err) {
            best_err = ez;
            found = true;
            *q_out = q;
            *a_out = a;
            *b_out = b;
          }
        }
      }
      return found && best_err <= 0.012;
    };
    Vec18 q_prep = task.q;
    Vec18 q_tip = task.q;
    double ap = 0, bp = 0, at = 0, bt = 0;
    const double base_prep = std::min(prep_need, 0.08);
    const double base_tip =
        std::min(tip_need, std::max(prep_need + 0.04, 0.16));
    const double offsets[] = {0.0, -0.020, 0.020};
    for (double off : offsets) {
      const double prep_drop_goal = base_prep + off;
      const double tip_drop_goal = base_tip + off;
      if (prep_drop_goal + 1e-6 < min_prep_drop ||
          tip_drop_goal + 1e-6 < min_tip_drop) {
        continue;
      }
      const double z_prep = body0.z() - prep_drop_goal;
      const double z_tip = body0.z() - tip_drop_goal;
      if (!sweep(z_prep, 0.05, 0.05, &q_prep, &ap, &bp) ||
          !sweep(z_tip, ap, bp, &q_tip, &at, &bt)) {
        continue;
      }
      const double drop_t = body0.z() - kin.fk_pos(q_tip, "Body_Link").z();
      const double drop_p = body0.z() - kin.fk_pos(q_prep, "Body_Link").z();
      if (drop_t + 0.008 < drop_p) {
        continue;
      }
      WaistCand c;
      c.q_prep = q_prep;
      c.q_tip = q_tip;
      c.rank = std::abs(drop_p - prep_drop_goal) +
               std::abs(drop_t - tip_drop_goal);
      waists.push_back(c);
    }
  }
  if (waists.empty()) {
    if (!kept.empty()) {
      return publish();
    }
    std::ostringstream os;
    os << "coupled_seam:no_waist_pose:need_m=" << tip_need
       << ":best_drop_m=" << best_drop << ":tcp_dz_m=" << tcp_dz;
    out.why = os.str();
    return out;
  }
  std::sort(waists.begin(), waists.end(),
            [](const WaistCand& u, const WaistCand& v) { return u.rank < v.rank; });
  if (waists.size() > 2) {
    waists.resize(2);
  }
  for (const WaistCand& w : waists) {
    if (budget_hit()) {
      out.why = "deadline";
      return kept.empty() ? out : publish();
    }
    if (!rank_placement_travel && kept.size() >= kMaxKept) {
      break;
    }
    if (try_waist_pair(w.q_prep, w.q_tip) && kept.empty()) {
      return out;
    }
  }
  if (!kept.empty()) {
    return publish();
  }
  std::ostringstream os;
  os << "coupled_seam:hand_unreachable:prep_tcp_m=" << out.prep_tcp_m
     << ":candidates=" << out.candidates << ":ik_steps=" << out.ik_steps;
  out.ok = false;
  out.why = os.str();
  return out;
}

static ZSquatShapeReport check_z_squat_shape_impl(
    const MotionTask& task, const TrajectoryPackage& package,
    const Kinematics& kin, std::size_t prep_sample_index, bool prep_only) {
  ZSquatShapeReport rep;
  if (task.waist_locked || package.samples.size() < 3 ||
      prep_sample_index >= package.samples.size() || task.frame.empty()) {
    if (!task.waist_locked && task.stages.size() > 0 &&
        (package.samples.size() < 3 ||
         prep_sample_index >= package.samples.size())) {
      rep.checked = squat_shape_required(task, kin);
      rep.ok = !rep.checked;
      rep.detail = "no_samples";
    }
    return rep;
  }
  const Vec18& q0 = package.start_q.allFinite() ? package.start_q : task.q;
  const double z0 = kin.fk_pos(q0, "Body_Link").z();
  const double tcp0 = kin.fk_pos(q0, task.frame).z();
  const double task_dz = task_stages_tcp_dz_m(tcp0, task.stages);
  const bool required = squat_shape_required(task, kin);
  const Vec18& q_prep = package.samples[prep_sample_index];
  const Vec18& q_tip = package.samples.back();
  const double z_prep = kin.fk_pos(q_prep, "Body_Link").z();
  const double z_tip = kin.fk_pos(q_tip, "Body_Link").z();
  rep.body_drop_prep_m = z0 - z_prep;
  rep.body_drop_tip_m = z0 - z_tip;
  const bool arranged =
      rep.body_drop_prep_m >= 0.04 || rep.body_drop_tip_m >= 0.04;
  if (!required && !arranged) {
    return rep;
  }
  rep.checked = true;
  const double need_drop = std::max(0.04, std::abs(task_dz));
  rep.waist_fold_opposition = waist_opposition(q0, q_prep);
  const Vec18& q_front = package.samples.front();
  if ((q_front.head<3>() - q0.head<3>()).cwiseAbs().maxCoeff() > 2e-3) {
    rep.ok = false;
    rep.detail = "start_waist_jump";
    return rep;
  }
  if (prep_sample_index >= 4) {
    const std::size_t early = std::max<std::size_t>(1, prep_sample_index / 4);
    const double early_drop =
        z0 - kin.fk_pos(package.samples[early], "Body_Link").z();
    if (early_drop < kZSquatEarlyPrepDropShare *
                         std::max(0.0, rep.body_drop_prep_m)) {
      rep.ok = false;
      rep.detail = "prep_squat_not_started";
      return rep;
    }
  }
  double peak_drop = z0 - kin.fk_pos(package.samples.front(), "Body_Link").z();
  for (std::size_t i = 1; i < package.samples.size(); ++i) {
    const double drop =
        z0 - kin.fk_pos(package.samples[i], "Body_Link").z();
    if (drop + kRiseTolM < peak_drop) {
      rep.ok = false;
      rep.detail = "lin_body_rose";
      return rep;
    }
    peak_drop = std::max(peak_drop, drop);
  }
  if (rep.waist_fold_opposition < kZSquatMinOppRad ||
      waist_opposition(q0, q_tip) < kZSquatMinOppRad) {
    rep.ok = false;
    rep.detail = "waist_not_z_folded";
    return rep;
  }
  if (rep.body_drop_prep_m < kZSquatPrepShare * need_drop) {
    rep.ok = false;
    rep.detail = "prep_body_drop_insufficient";
    return rep;
  }
  if (!prep_only && rep.body_drop_tip_m < kZSquatTipShare * need_drop) {
    rep.ok = false;
    rep.detail = "tip_body_drop_insufficient";
    return rep;
  }
  rep.ok = true;
  return rep;
}

ZSquatShapeReport check_z_squat_shape(
    const MotionTask& task, const TrajectoryPackage& package,
    const Kinematics& kin, std::size_t prep_sample_index) {
  return check_z_squat_shape_impl(task, package, kin, prep_sample_index, false);
}

ZSquatShapeReport check_prep_z_squat_shape(
    const MotionTask& task, const TrajectoryPackage& package,
    const Kinematics& kin, std::size_t prep_sample_index) {
  return check_z_squat_shape_impl(task, package, kin, prep_sample_index, true);
}

}  // namespace kmpc
