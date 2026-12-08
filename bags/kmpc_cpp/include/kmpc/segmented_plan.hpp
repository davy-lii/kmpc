#pragma once

#include "kmpc/fast_trajectory_optimizer.hpp"
#include "kmpc/motion_task.hpp"
#include "kmpc/time_parameterizer.hpp"
#include "kmpc/whole_body_guards.hpp"

namespace kmpc {

inline bool is_two_stage_prep_lin(const MotionTask& task) {
  return task.stages.size() == 2 &&
         task.stages[0].geometry == TaskGeometry::Ptp &&
         task.stages[1].geometry == TaskGeometry::Lin;
}

// PREP (PTP) then LIN from q_prep. Continuous PREP solves joint paths only,
// splices once, then one time law and one 250 Hz certificate.
// collision is the same spec PlannerWorker holds; null skips that certificate.
FastPlanResult plan_two_stage_prep_lin(
    const Kinematics& kin, const WholeBodyGuards& guards, const MotionTask& task,
    const RobotState& state, const MotionConstraintPolicy& policy,
    const TrajectoryCostWeights& weights, double deadline_ms,
    const CollisionSpec* collision = nullptr);

// Endpoint posture for one high grasp approach or short descent. The joint
// path may arc. It does not add a Cartesian line or per-sample orientation IK.
FastPlanResult plan_fixed_waist_endpoint(
    const Kinematics& kin, const WholeBodyGuards& guards, const MotionTask& task,
    const MotionConstraintPolicy& policy, const TrajectoryCostWeights& weights,
    double deadline_ms, const CollisionSpec* collision);

FastPlanResult plan_grasp_posture(const Kinematics& kin, const WholeBodyGuards& guards,
                                 const MotionTask& task,
                                 const MotionConstraintPolicy& policy,
                                 const TrajectoryCostWeights& weights, bool vertical,
                                 double deadline_ms, const CollisionSpec* collision);

// A single approach uses only the current hand target. It stops before any
// incoming request can start the next segment.
FastPlanResult plan_single_squat_approach(
    const Kinematics& kin, const WholeBodyGuards& guards, const MotionTask& task,
    const MotionConstraintPolicy& policy, const TrajectoryCostWeights& weights,
    double deadline_ms, const CollisionSpec* collision,
    bool full_yaw_span = false, SquatApproachHistory* history = nullptr);

// Same final time law + 250 Hz certificate used after the PREP/LIN splice.
// samples are path nodes; stage_boundaries.sample_index indexes those nodes.
FastPlanResult time_and_certify_joint_path(
    const Kinematics& kin, const WholeBodyGuards& guards, const MotionTask& task,
    const MotionConstraintPolicy& policy, const TrajectoryCostWeights& weights,
    const JointCurve& samples, const std::vector<StageBoundary>& boundaries,
    const CollisionSpec* collision = nullptr, double deadline_ms = -1.0,
    TimeLawProfile profile = TimeLawProfile::Default);

}  // namespace kmpc
