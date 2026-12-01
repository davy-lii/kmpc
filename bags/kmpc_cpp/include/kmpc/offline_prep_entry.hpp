#pragma once
// Offline tests mirror ROS v2: one plan with PTP PREP (Continuous) + LIN TIP.
// If production later plans PREP and TIP separately, match that in tests.
// KMPC_OFFLINE_AT_PREP_LIN_ONLY=1 — contrast path: external PREP, LIN→TIP only.

#include <cstdlib>
#include <cstring>
#include <string>

#include "kmpc/constraint_policy.hpp"
#include "kmpc/fast_trajectory_optimizer.hpp"
#include "kmpc/motion_task.hpp"
#include "kmpc/trajectory_package.hpp"
#include "kmpc/whole_body_guards.hpp"

namespace kmpc {

// True when offline should match current kmpc_node two-point map (default).
inline bool offline_at_prep_lin_only() {
  const char* only = std::getenv("KMPC_OFFLINE_AT_PREP_LIN_ONLY");
  if (only != nullptr && only[0] != '0' && std::strcmp(only, "false") != 0 &&
      std::strcmp(only, "FALSE") != 0) {
    return true;
  }
  const char* legacy = std::getenv("KMPC_OFFLINE_FULL_FROM_Q0");
  if (legacy != nullptr && (legacy[0] == '0' || std::strcmp(legacy, "false") == 0 ||
                            std::strcmp(legacy, "FALSE") == 0)) {
    return true;
  }
  return false;
}

inline bool offline_full_plan_from_q0() { return !offline_at_prep_lin_only(); }

inline bool plan_handoff_to_prep(const Kinematics& kin, WholeBodyGuards* guards,
                                 const MotionConstraintPolicy& policy,
                                 const TrajectoryCostWeights& weights,
                                 const std::string& urdf, bool left,
                                 const Vec18& q_handoff, const Vec3& prep,
                                 const Vec4& quat, uint64_t gen,
                                 Vec18* q_at_prep, std::string* why = nullptr) {
  MotionTask task;
  task.generation = gen;
  task.q = q_handoff;
  task.left = left;
  task.frame = left ? std::string(kEeFrameLeft) : std::string(kEeFrameRight);
  TaskStage st;
  st.stage_id = 1;
  st.geometry = TaskGeometry::Ptp;
  st.position = prep;
  st.has_orientation = true;
  st.quat = quat;
  st.position_tol_m = kDefaultTaskPositionTolM;
  st.orientation_tol_rad = 0.05;
  st.stop = StageStop::Continuous;
  task.stages.push_back(st);
  seal_motion_task_identity(&task, urdf, false, policy);
  RobotState state;
  state.q = q_handoff;
  state.fresh = true;
  const auto plan = FastTrajectoryOptimizer(kin, guards).plan(
      task, state, policy, weights, kPlannerBudgetMs);
  if (!plan.ok) {
    if (why != nullptr) {
      *why = plan.reason;
    }
    return false;
  }
  if (plan.package.samples.empty()) {
    if (why != nullptr) {
      *why = "prep_arrival_empty";
    }
    return false;
  }
  *q_at_prep = plan.package.samples.back();
  return true;
}

inline void append_lin_tip_stage(MotionTask* task, const Vec3& tip,
                                 const Vec4& quat, uint32_t stage_id = 1,
                                 bool wait_ack = false) {
  TaskStage st;
  st.stage_id = stage_id;
  st.geometry = TaskGeometry::Lin;
  st.position = tip;
  st.has_orientation = true;
  st.quat = quat;
  st.position_tol_m = kDefaultTaskPositionTolM;
  st.orientation_tol_rad = 0.05;
  st.stop = StageStop::StopRequired;
  st.wait_for_external_ack = wait_ack;
  task->stages.push_back(st);
}

inline MotionTask motion_task_lin_from_prep(const Vec18& q_at_prep, bool left,
                                            const Vec3& tip, const Vec4& quat,
                                            uint64_t gen, bool wait_ack = false) {
  MotionTask task;
  task.generation = gen;
  task.q = q_at_prep;
  task.left = left;
  task.frame = left ? std::string(kEeFrameLeft) : std::string(kEeFrameRight);
  append_lin_tip_stage(&task, tip, quat, 1, wait_ack);
  return task;
}

inline void append_production_prep_lin_stages(MotionTask* task, const Vec3& prep,
                                              const Vec3& tip, const Vec4& quat,
                                              bool ack_on_tip = false) {
  TaskStage prep_st;
  prep_st.geometry = TaskGeometry::Ptp;
  prep_st.position = prep;
  prep_st.has_orientation = true;
  prep_st.quat = quat;
  prep_st.position_tol_m = kDefaultTaskPositionTolM;
  prep_st.orientation_tol_rad = 0.05;
  prep_st.stage_id = 0;
  prep_st.stop = StageStop::Continuous;
  task->stages.push_back(prep_st);
  append_lin_tip_stage(task, tip, quat, 1, ack_on_tip);
}

}  // namespace kmpc