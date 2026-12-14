#pragma once

#include "kmpc/fast_trajectory_optimizer.hpp"

namespace kmpc {

// One paired PTP stop. Both flange goals are certified against the same
// executable joint curve before a package is exposed to the caller.
FastPlanResult plan_dual_arm_point(
    const Kinematics& kin, const WholeBodyGuards* guards,
    const CollisionSpec* collision, const MotionTask& task,
    const RobotState& state, const MotionConstraintPolicy& policy,
    double deadline_ms);

}  // namespace kmpc
