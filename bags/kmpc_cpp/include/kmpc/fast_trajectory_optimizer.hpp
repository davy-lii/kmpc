#pragma once
// unified_multistage_v2 offline/runtime optimizer.
// Multi-stage knots (K<=16), active 11 DoF (waist + task arm), Gauss-Newton
// iterations whose subproblem carries hard joint box / pitch / TCP stage
// target rows. The solved knots are never re-posed afterwards: densify is
// joint interpolation only, and the certified package is what validation
// sees. No direction sign hard gate, no smooth_reversal patch.

#include <array>
#include <string>

#include "kmpc/config.hpp"
#include "kmpc/constraint_policy.hpp"
#include "kmpc/kinematics.hpp"
#include "kmpc/motion_task.hpp"
#include "kmpc/trajectory_cost.hpp"
#include "kmpc/trajectory_package.hpp"
#include "kmpc/trajectory_validator.hpp"
#include "kmpc/whole_body_guards.hpp"

namespace kmpc {

// Production async plan wall budget (hard abort). 10 ms is NOT a reject gate.
inline constexpr double kPlannerBudgetMs = 1000.0;
// Soft perf statistic only — logged as over_10ms; never rejects.
inline constexpr double kPlannerPerfStatMs = 10.0;

struct SquatApproachHistory {
  struct Entry {
    uint64_t task_key = 0;
    uint64_t limits_key = 0;
    uint64_t generation = 0;
    Vec18 start = Vec18::Zero();
    Vec18 endpoint = Vec18::Zero();
    double pitch_offset_deg = 0.0;
    double duration_s = 0.0;
  };
  std::array<Entry, 8> entries{};
  std::size_t next = 0;
};

struct FastPlanResult {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  bool ok = false;
  std::string reason;
  std::string report;
  // One-line attempt summary (task/posture/timings/fail/retry). Logged once per
  // plan; not a 250 Hz stream. Legacy name candidate_digest kept for ROS adopt.
  std::string candidate_digest;
  std::string approach_diag;
  TrajectoryPackage package;
  TrajectoryCertificate certificate;
  int iterations = 0;
  // Wall-clock phase breakdown (steady_clock). Sum ≈ total_ms; report_ms is
  // post-cert quality string work and is still inside the measured plan call.
  double seed_ik_ms = 0.0;
  double sqp_ms = 0.0;
  double densify_ms = 0.0;
  double time_law_ms = 0.0;
  double optimize_ms = 0.0;  // seed+sqp+densify+time_law
  double certify_ms = 0.0;   // FK/CoM/Hermite exec certification
  double report_ms = 0.0;
  double total_ms = 0.0;
  double tcp_worst_m = 0.0;
  double min_hard_margin_rad = 0.0;
  double min_work_margin_rad = 0.0;
  double body_dx_m = 0.0;
  double body_dz_m = 0.0;
  double body_minus_leg_dx_m = 0.0;
  double duration_s = 0.0;
  int chosen_seed = -1;
  // Legacy: equals main_attempt_count (1–2), not multi-posture candidates.
  int candidates_tried = 0;
  int main_attempt_count = 0;
  int retry_count = 0;
  std::string retry_reason;
  bool deadline_hit = false;
  bool software_limited = true;
  // PlannerWorker submit sequence that produced this result.
  uint64_t submit_seq = 0;
  uint64_t task_digest = 0;
  uint64_t model_digest = 0;
  uint64_t limits_digest = 0;
  uint64_t generation = 0;
};

class FastTrajectoryOptimizer {
 public:
  // guards == nullptr is allowed, but the certificate then cannot pass
  // (CoM reports not_checked), so ok is false by construction.
  FastTrajectoryOptimizer(const Kinematics& kin, const WholeBodyGuards* guards,
                          const CollisionSpec* collision = nullptr)
      : kin_(kin), guards_(guards), collision_(collision) {}

  // deadline_ms == 0 is an exhausted budget and returns immediately.
  // deadline_ms < 0 means no wall-clock deadline.
  FastPlanResult plan(const MotionTask& task, const RobotState& state,
                      const MotionConstraintPolicy& policy,
                      const TrajectoryCostWeights& weights,
                      double deadline_ms) const;

  // Single V2Solver pass (no PREP/LIN segmented dispatch).
  FastPlanResult plan_monolithic(
      const MotionTask& task, const RobotState& state,
      const MotionConstraintPolicy& policy,
      const TrajectoryCostWeights& weights, double deadline_ms) const;

  // Knots + densify only. Samples and stage boundaries are filled; time law
  // and 250 Hz certification are left to the caller.
  FastPlanResult plan_joint_samples(
      const MotionTask& task, const RobotState& state,
      const MotionConstraintPolicy& policy,
      const TrajectoryCostWeights& weights, double deadline_ms) const;

 private:
  FastPlanResult plan_monolithic_with_yaw_search(
      const MotionTask& task, const RobotState& state,
      const MotionConstraintPolicy& policy, const TrajectoryCostWeights& weights,
      double deadline_ms, double yaw_search_rad) const;

  const Kinematics& kin_;
  const WholeBodyGuards* guards_;
  const CollisionSpec* collision_ = nullptr;
  mutable SquatApproachHistory squat_history_;
};

}  // namespace kmpc
