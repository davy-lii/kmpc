#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <string>
#include <vector>

#include "kmpc/constraint_policy.hpp"
#include "kmpc/kinematics.hpp"
#include "kmpc/motion_task.hpp"
#include "kmpc/trajectory_package.hpp"
#include "kmpc/types.hpp"

namespace kmpc {

// Acceptance lines for the four-task comparison. Targets sit slightly past
// these so a joint-linear sample still clears the gate.
inline constexpr double kZSquatMinOppRad = 0.04;
inline constexpr double kZSquatPrepShare = 0.12;
inline constexpr double kZSquatEarlyPrepDropShare = 0.20;
inline constexpr double kZSquatTipShare = 0.32;

// True when the task expects meaningful torso height sharing (not arm-only).
inline bool squat_shape_required(const MotionTask& task, const Kinematics& kin) {
  if (task.waist_locked || task.stages.empty() || task.frame.empty()) {
    return false;
  }
  const double tcp0 = kin.fk_pos(task.q, task.frame).z();
  const double tcp_dz = task_stages_tcp_dz_m(tcp0, task.stages);
  return tcp_dz < -0.02;
}

// J1–J3 at absolute progress s on the start → prep → tip polyline.
inline void sample_waist_z(const WaistZPath& path, double s, double* j1,
                           double* j2, double* j3) {
  auto lerp3 = [](const double* u, const double* v, double t, double* o) {
    const double a = std::clamp(t, 0.0, 1.0);
    for (int i = 0; i < 3; ++i) {
      o[i] = (1.0 - a) * u[i] + a * v[i];
    }
  };
  double out[3] = {0.0, 0.0, 0.0};
  const double ss = std::clamp(s, 0.0, 1.0);
  if (path.s_prep >= 1.0 - 1e-9) {
    lerp3(path.q_start, path.q_tip, ss, out);
  } else if (ss <= path.s_prep) {
    const double den = std::max(path.s_prep, 1e-9);
    lerp3(path.q_start, path.q_prep, ss / den, out);
  } else {
    const double den = std::max(1.0 - path.s_prep, 1e-9);
    lerp3(path.q_prep, path.q_tip, (ss - path.s_prep) / den, out);
  }
  *j1 = out[0];
  *j2 = out[1];
  *j3 = out[2];
}

// Build one J1/J2/J3 polyline for the whole task. False only when a squat is
// required and no pose meets the drop, the Z fold, and the pitch/joint box.
// prep_share/tip_share are fractions of the task TCP drop (0.12 / 0.32).
// pitch_delta_rad is added to the measured pitch before clamping into the
// planning envelope; 0 keeps the starting pitch.
bool build_shared_z_waist_path(const Kinematics& kin, const MotionTask& task,
                               const MotionConstraintPolicy& policy,
                               double prep_share, double tip_share,
                               double pitch_delta_rad, WaistZPath* out,
                               std::string* why);

// A long standalone descent can need more waist travel than the shared
// PREP/TIP search window. Use the measured start and the same position limits.
bool build_single_descent_waist_path(const Kinematics& kin, const MotionTask& task,
                                    const MotionConstraintPolicy& policy,
                                    double drop_share, double pitch_rad,
                                    WaistZPath* out);

// Solve one native flange pose with the measured shoulder kept stationary.
bool solve_fixed_waist_endpoint(const Kinematics& kin, const MotionTask& task,
                                const MotionConstraintPolicy& policy, Vec18* endpoint,
                                const WristFoldSpec* wrist_limit = nullptr);

// Endpoint postures for one grasp approach or short descent. The caller
// supplies the yaw to keep; this search does not add a Cartesian line.
JointCurve search_grasp_postures(const Kinematics& kin, const MotionTask& task,
                                const MotionConstraintPolicy& policy,
                                bool vertical, double yaw,
                                const std::chrono::steady_clock::time_point& deadline);

JointCurve search_single_approach_poses(
    const Kinematics& kin, const MotionTask& task,
    const MotionConstraintPolicy& policy, double pitch_delta_rad,
    const std::chrono::steady_clock::time_point& deadline,
    bool full_yaw_span = false);

// One coarse PREP→LIN chain. Coarse success only means the chain is worth a
// constrained refine; it is not the selected plan.
struct SeamOption {
  WaistZPath path;
  Vec18 q_prep = Vec18::Zero();
  JointCurve lin_coarse;
  int waist_yaw_sign = 0;
  int elbow_sign = 0;
  double prep_tcp_m = 1.0;
  double tip_tcp_m = 1.0;
  double ori_rad = 1.0;
  double work_margin_rad = 0.0;
  double posture_score = 1.0e9;
  double wrist_j6_span_rad = 0.0;
  double wrist_j7_span_rad = 0.0;
  double placement_travel_cost_rad = 0.0;
  double yaw_margin_rad = 0.0;
  bool preferred_placement = false;
  // J5 and J7 of a tip reached from the action start. The chain stays inside.
  bool j5_boxed = false;
  double j5_lo = 0.0;
  double j5_hi = 0.0;
};

// Ranked coarse chains for one task. Scalar fields mirror options.front().
// candidates/ik_steps count the search, including chains that were not kept.
struct CoupledSeamProposal {
  bool ok = false;
  WaistZPath path;
  Vec18 q_prep = Vec18::Zero();
  JointCurve lin_coarse;
  int waist_yaw_sign = 0;
  int elbow_sign = 0;
  double prep_tcp_m = 1.0;
  double tip_tcp_m = 1.0;
  int candidates = 0;
  int ik_steps = 0;
  std::string why;
  std::vector<SeamOption> options;
};

CoupledSeamProposal search_coupled_prep_tip_seam(
    const Kinematics& kin, const MotionTask& task,
    const MotionConstraintPolicy& policy,
    const std::chrono::steady_clock::time_point* deadline = nullptr);

struct ZSquatShapeReport {
  bool checked = false;
  bool ok = true;
  double body_drop_prep_m = 0.0;
  double body_drop_tip_m = 0.0;
  double waist_fold_opposition = 0.0;
  std::string detail;
};

// Confirmed action posture (e.g. gate0 witness). Arm and yaw values are a
// search seed only. Squat depth is the task's own drop from the actual start,
// not this recording's absolute height.
struct PostureReference {
  bool valid = false;
  double body_drop_prep_m = 0.0;
  double body_drop_tip_m = 0.0;
  // Tip pitch and q0→TIP elbow opening. Kept so older call sites stay valid.
  double pitch_sum_rad = 0.0;
  double elbow_open_rad = 0.0;
  double pitch_prep_rad = 0.0;
  double pitch_tip_rad = 0.0;
  double elbow_open_prep_rad = 0.0;
  double elbow_open_tip_rad = 0.0;
  double opp_prep_rad = 0.0;
  double opp_tip_rad = 0.0;
  double waist_prep_rad[3] = {0.0, 0.0, 0.0};
  double waist_tip_rad[3] = {0.0, 0.0, 0.0};
  Vec4 quat = Vec4(0.0, 0.0, 0.0, 1.0);
  // Gate-0 PREP yaw and working-arm joints. A search seed only.
  bool have_arm_seed = false;
  double yaw_prep_rad = 0.0;
  double arm_prep_rad[7] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
};

// Existing mock quality lines. Ranking uses the excess over each axis.
// They are not a new hard reject.
inline constexpr double kWristJ6GateRad = 0.70;
inline constexpr double kWristJ7GateRad = 0.58;
// Maximum extra total torso pitch excursion (rad) for comparable poses.
inline constexpr double kPostureQualityWindow = 0.12;

inline double torso_pitch_excursion(const Vec18& start, const Vec18& prep,
                                    const Vec18& tip) {
  const double pitch_start = start.head<3>().sum();
  return std::abs(prep.head<3>().sum() - pitch_start) +
         std::abs(tip.head<3>().sum() - pitch_start);
}

inline double wrist_gate_excess_rad(double j6_span_rad, double j7_span_rad) {
  return std::max(0.0, j6_span_rad - kWristJ6GateRad) +
         std::max(0.0, j7_span_rad - kWristJ7GateRad);
}

inline bool is_level_prep_lin(const MotionTask& task) {
  if (task.stages.size() != 2 || task.stages[0].geometry != TaskGeometry::Ptp ||
      task.stages[1].geometry != TaskGeometry::Lin) {
    return false;
  }
  const Vec3 delta = task.stages[1].position - task.stages[0].position;
  return std::abs(delta.z()) < 0.008 && delta.head<2>().norm() > 0.02;
}

// Penalize elbow and forearm travel along with both wrist axes.
inline double placement_travel_cost(const Eigen::Vector4d& delta) {
  return 0.3 * std::abs(delta[0]) + 0.4 * std::abs(delta[1]) +
         std::abs(delta[2]) + std::abs(delta[3]);
}

struct PostureRankKey {
  double posture_score = 1.0e9;
  double wrist_excess_rad = 0.0;
  double placement_travel_cost_rad = 0.0;
  double yaw_margin_rad = 0.0;
  double work_margin_rad = 0.0;
};

// Pitch defines the window. Within it, prefer the wrist passing its quality
// line, less arm travel and enough room to move. Quantize beforehand so the
// same pair orders consistently during candidate retention and sorting.
inline bool posture_rank_better(const PostureRankKey& a, const PostureRankKey& b,
                                double best_score) {
  const double window = best_score + kPostureQualityWindow;
  const bool a_near = a.posture_score <= window + 1e-12;
  const bool b_near = b.posture_score <= window + 1e-12;
  if (a_near != b_near) {
    return a_near;
  }
  if (a_near) {
    if (a.wrist_excess_rad != b.wrist_excess_rad) {
      return a.wrist_excess_rad < b.wrist_excess_rad;
    }
    const double a_travel = std::round(a.placement_travel_cost_rad * 1e4);
    const double b_travel = std::round(b.placement_travel_cost_rad * 1e4);
    if (a_travel != b_travel) {
      return a_travel < b_travel;
    }
    const double a_room = std::round(a.work_margin_rad * 1e4);
    const double b_room = std::round(b.work_margin_rad * 1e4);
    if (a_room != b_room) {
      return a_room > b_room;
    }
    const double a_yaw = std::round(a.yaw_margin_rad * 1e4);
    const double b_yaw = std::round(b.yaw_margin_rad * 1e4);
    if (a_yaw != b_yaw) {
      return a_yaw > b_yaw;
    }
  }
  return a.posture_score < b.posture_score;
}

inline constexpr double kPostureRefPrepBandM = 0.040;
inline constexpr double kPostureRefTipBandM = 0.045;

bool lookup_gate0_posture_reference(const MotionTask& task,
                                    PostureReference* out);

double posture_rank_score(const PostureReference& ref, const Kinematics& kin,
                          const Vec18& q0, const Vec18& q_prep,
                          const Vec18& q_tip, int elbow_joint);

bool lookup_gate0_posture_reference_at_start(const Kinematics& kin,
                                            const MotionTask& task,
                                            PostureReference* out);

bool posture_within_reference_envelope(const PostureReference& ref,
                                       double body_drop_prep_m,
                                       double body_drop_tip_m);

// Validate PREP seam and full path for visible Z-fold when squat is required.
ZSquatShapeReport check_z_squat_shape(
    const MotionTask& task, const TrajectoryPackage& package,
    const Kinematics& kin, std::size_t prep_sample_index);

ZSquatShapeReport check_prep_z_squat_shape(
    const MotionTask& task, const TrajectoryPackage& package,
    const Kinematics& kin, std::size_t prep_sample_index);

}  // namespace kmpc
