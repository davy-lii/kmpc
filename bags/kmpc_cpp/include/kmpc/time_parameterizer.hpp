#pragma once
// Monotone scalar time law s(t) for an already-certified joint curve.
// Velocity / accel / jerk caps come from the MotionConstraintPolicy.
// When device a/j limits are not calibrated the table is marked
// software_limited and carries the policy source strings.

#include <chrono>
#include <string_view>
#include <vector>

#include "kmpc/collision_query.hpp"
#include "kmpc/constraint_policy.hpp"
#include "kmpc/kinematics.hpp"
#include "kmpc/trajectory_package.hpp"
#include "kmpc/types.hpp"

namespace kmpc {

enum class TimeLawProfile {
  Default,
  CartesianLinEntry,
  SmoothLinearStops,
  JointRateEnvelope,
  ShortDescent,
  LinearJointStop,
};

class TimeParameterizer {
 public:
  // samples: certified geometric curve. policy: dq/ddq/dddq caps.
  // stage_boundaries: stop_required / wait_ack entries force zero rate.
  // For a continuous two-stage approach, lin_rate_scale tapers the PREP
  // tail into a lower rate ceiling carried through LIN.
  // CartesianLinEntry blends the approach ceiling in TCP speed.
  // A single rest-to-stop stage uses one coarse ramp-cruise-ramp.
  // SmoothLinearStops uses one ramp at each end of a direct retreat.
  // JointRateEnvelope follows local caps when a single approach has a
  // steep early waist fold and a gentler remainder.
  // ShortDescent uses local caps and the unamplified software jerk estimate.
  // LinearJointStop uses a bounded S-curve for uniformly sampled joint lines.
  // When kin and ee_frame are set, each stage's index-rate cap also tracks
  // that stage's median TCP speed at the joint-rate cap so a high-gain knot cannot
  // make a TCP spike. Scales by measured Hermite@250Hz over-limit ratios
  // (not blind 1.25×). Result.ok=false when the final check still exceeds caps.
  TimeLawTable compute(
      const JointCurve& samples, const MotionConstraintPolicy& policy,
      const std::vector<StageBoundary>& stage_boundaries,
      const Kinematics* kin = nullptr,
      const CollisionSpec* collision = nullptr,
      const CollisionBrakeParams* brake = nullptr,
      const std::chrono::steady_clock::time_point* deadline = nullptr,
      double lin_rate_scale = 1.0,
      std::string_view ee_frame = {},
      TimeLawProfile profile = TimeLawProfile::Default) const;
};

}  // namespace kmpc
