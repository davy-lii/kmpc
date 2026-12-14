#pragma once
// Geometric task. No target-height pose switch lives here.

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/StdVector>

#include "kmpc/constraint_policy.hpp"
#include "kmpc/types.hpp"

namespace kmpc {

enum class TaskGeometry {
  Lin = 0,
  Ptp = 1,
  FollowCurve = 2,
  // A compatibility PoseArray with only one pose carries no geometry.
  Waypoint = 3,
};

enum class StageStop {
  Continuous = 0,
  StopRequired = 1,
};

struct TaskStage {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  TaskGeometry geometry = TaskGeometry::Lin;
  Vec3 position = Vec3::Zero();
  bool has_orientation = false;
  Vec4 quat = Vec4(0.0, 0.0, 0.0, 1.0);
  // Endpoint / line tolerance asked by the task. Not the old 0.20 m hard tube.
  double position_tol_m = kDefaultTaskPositionTolM;
  double orientation_tol_rad = 0.05;
  StageStop stop = StageStop::Continuous;
  bool wait_for_external_ack = false;
  uint32_t stage_id = 0;
};

// Shared J1–J3 Z-fold sampled on absolute progress s ∈ [0, 1].
// s0/s1 is the window this solve owns (PREP or LIN). Inactive = unlocked waist.
struct WaistZPath {
  bool active = false;
  // Full-span solves check the shape here. Segment solves leave it false;
  // the joined package is checked once against the original task.
  bool gate_here = true;
  double s0 = 0.0;
  double s1 = 1.0;
  double s_prep = 1.0;
  double q_start[3] = {0.0, 0.0, 0.0};
  double q_prep[3] = {0.0, 0.0, 0.0};
  double q_tip[3] = {0.0, 0.0, 0.0};
  // Body_Link height of the full action start, and the drop this segment's
  // endpoint must keep. Negative leaves the refine step unchecked.
  double body_z0_m = -1.0;
  double min_endpoint_drop_m = -1.0;
};

// Per continuous grasp/place action: waist yaw + work-arm elbow J4 signs.
// arm_chord keeps work-arm J5 inside the start→direct-tip interval. J5 is the
// axis that ran past the tip on the squat and came back. chord_j6/j7, when
// set, hold the LIN wrist near the PREP pose so that return does not move
// to J6/J7.
struct J4ActionDirection {
  bool active = false;
  int waist_yaw_sign = 0;
  int elbow_sign = 0;
  double waist_yaw_anchor_rad = 0.0;
  double elbow_anchor_rad = 0.0;
  bool arm_chord = false;
  bool chord_j6 = false;
  bool chord_j7 = false;
  Vec18 q_chord_a = Vec18::Zero();
  Vec18 q_chord_b = Vec18::Zero();
};

// Work-arm joints that the 20261126T060939Z squat/reach sent back on themselves.
inline bool work_arm_chord_joint(int arm_begin, int joint) {
  const int rel = joint - arm_begin;
  return rel == 4 || rel == 6;
}

inline void stamp_arm_chord(J4ActionDirection* d, const Vec18& q0,
                            const Vec18& q_tip) {
  if (d == nullptr) {
    return;
  }
  d->arm_chord = true;
  d->q_chord_a = q0;
  d->q_chord_b = q_tip;
}

inline void clamp_work_arm_chord(const J4ActionDirection& d, int arm_begin,
                                 Vec18* q) {
  if (!d.arm_chord || q == nullptr) {
    return;
  }
  for (int rel : {4, 5, 6}) {
    if (rel == 5 && !d.chord_j6) {
      continue;
    }
    if (rel == 6 && !d.chord_j7) {
      continue;
    }
    const int j = arm_begin + rel;
    const double lo = std::min(d.q_chord_a[j], d.q_chord_b[j]);
    const double hi = std::max(d.q_chord_a[j], d.q_chord_b[j]);
    (*q)[j] = std::clamp((*q)[j], lo, hi);
  }
}

// Vertical descent intent for pitch-margin / z-squat (PREP→LIN: net q0→goal
// can be ~0 while a LIN segment still drops).
inline double task_stages_tcp_dz_m(
    double tcp_start_z,
    const std::vector<TaskStage, Eigen::aligned_allocator<TaskStage>>& stages) {
  if (stages.empty() || !std::isfinite(tcp_start_z)) {
    return 0.0;
  }
  double seg_worst = 0.0;
  double prev_z = tcp_start_z;
  for (const TaskStage& st : stages) {
    if (st.position.allFinite()) {
      const double dz = st.position.z() - prev_z;
      if (st.geometry == TaskGeometry::Lin) {
        seg_worst = std::min(seg_worst, dz);
      }
      prev_z = st.position.z();
    }
  }
  const double net = stages.back().position.z() - tcp_start_z;
  return std::min(seg_worst, net);
}

struct MotionTask {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  uint64_t generation = 0;
  Vec18 q = Vec18::Zero();
  Vec18 dq = Vec18::Zero();
  bool dq_known = false;
  bool left = true;
  bool waist_locked = false;
  // Legacy soft hint. The planner no longer drives squat from this value;
  // a required squat uses waist_z instead. Negative = unset.
  double torso_drop_frac = -1.0;
  WaistZPath waist_z;
  J4ActionDirection j4_action_dir;
  // Optional joint-space warm start. Not mixed into motion_task_digest.
  std::vector<Vec18, Eigen::aligned_allocator<Vec18>> seed_knots;
  std::string frame;
  std::string model_digest;
  std::vector<TaskStage, Eigen::aligned_allocator<TaskStage>> stages;
  // One simultaneous right-hand endpoint paired with the single left stage.
  std::optional<TaskStage> right_target;
};

struct RobotState {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Vec18 q = Vec18::Zero();
  Vec18 dq = Vec18::Zero();
  bool dq_known = false;
  double timestamp_s = 0.0;
  bool fresh = true;
};

inline uint64_t motion_task_digest(const MotionTask& task) {
  uint64_t h = 14695981039346656037ull;
  auto mix = [&](uint64_t v) {
    h ^= v;
    h *= 1099511628211ull;
  };
  auto mixd = [&](double v) {
    uint64_t bits = 0;
    static_assert(sizeof(bits) == sizeof(v), "double 8");
    std::memcpy(&bits, &v, sizeof(bits));
    mix(bits);
  };
  auto mix_str = [&](const std::string& s) {
    mix(static_cast<uint64_t>(s.size()));
    for (unsigned char c : s) {
      mix(static_cast<uint64_t>(c));
    }
  };
  mix(task.generation);
  mix(task.left ? 1u : 0u);
  mix(task.waist_locked ? 1u : 0u);
  mix_str(task.frame);
  mix_str(task.model_digest);
  mix(static_cast<uint64_t>(task.stages.size()));
  const auto mix_stage = [&](const TaskStage& st) {
    mix(static_cast<uint64_t>(st.geometry));
    mix(st.stage_id);
    mix(st.has_orientation ? 1u : 0u);
    mix(static_cast<uint64_t>(st.stop));
    mix(st.wait_for_external_ack ? 1u : 0u);
    mixd(st.position.x());
    mixd(st.position.y());
    mixd(st.position.z());
    mixd(st.quat.x());
    mixd(st.quat.y());
    mixd(st.quat.z());
    mixd(st.quat.w());
    mixd(st.position_tol_m);
    mixd(st.orientation_tol_rad);
  };
  for (const auto& st : task.stages) {
    mix_stage(st);
  }
  if (task.right_target) {
    mix(0x4455414cULL);
    mix_stage(*task.right_target);
  }
  return h;
}

}  // namespace kmpc
