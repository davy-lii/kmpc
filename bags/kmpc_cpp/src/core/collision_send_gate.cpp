#include "kmpc/collision_send_gate.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace kmpc {

void CollisionSendGate::update_before_send(
    const Kinematics& kin, const CollisionSpec& spec,
    const CollisionBrakeParams& params, const TrajectoryPackage& package,
    double exec_t_s, const Vec18& q_at_t, const Vec18& qdot_at_t) {
  if (locked()) {
    progress_scale_ = 0.0;
    return;
  }
  if (!spec.enable) {
    mode_ = CollisionSendMode::Normal;
    progress_scale_ = 1.0;
    return;
  }
  const CollisionStateQuery q =
      check_state(kin, spec, q_at_t, &qdot_at_t, 0.004);
  if (q.status == CollisionClearance::Unknown) {
    return;
  }
  if (q.status == CollisionClearance::TooClose &&
      std::strcmp(q.reason, "wrist_fold_limit") == 0) {
    mode_ = CollisionSendMode::Locked;
    lock_reason_ = "wrist_fold_limit";
    progress_scale_ = 0.0;
    latched_stop_ = true;
    return;
  }
  if (q.status == CollisionClearance::TooClose &&
      std::strcmp(q.reason, "inside_d_stop") == 0) {
    mode_ = CollisionSendMode::Locked;
    lock_reason_ = "self_collision_stop_inside";
    progress_scale_ = 0.0;
    latched_stop_ = true;
    return;
  }
  if (q.status == CollisionClearance::TooClose && q.approaching) {
    if (q.min_gap_m < spec.d_stop) {
      mode_ = CollisionSendMode::Locked;
      lock_reason_ = "self_collision_stop_inside";
      progress_scale_ = 0.0;
      latched_stop_ = true;
      return;
    }
    mode_ = CollisionSendMode::Braking;
    const double hard = spec.d_stop + params.position_sync_error_m;
    const double margin = std::max(q.min_gap_m - hard, 0.0);
    const double need =
        std::max(q.pair_closing_mps, spec.xi * 0.25) * params.reaction_plus_stop_s;
    progress_scale_ =
        need < 1e-6 ? 0.0 : std::clamp(margin / need, 0.0, 1.0);
    if (progress_scale_ < 0.02) {
      mode_ = CollisionSendMode::Stopped;
      progress_scale_ = 0.0;
      if (!latched_stop_) {
        latched_stop_ = true;
        lock_reason_ = "self_collision_protect_stop";
      }
    }
    return;
  }
  if (q.min_gap_m < spec.d_influence && q.approaching) {
    mode_ = CollisionSendMode::Limiting;
    const double hard = spec.d_stop + params.position_sync_error_m;
    progress_scale_ = std::clamp(
        (q.min_gap_m - hard) / std::max(spec.d_influence - hard, 1e-6), 0.15,
        1.0);
    return;
  }
  mode_ = CollisionSendMode::Normal;
  progress_scale_ = 1.0;
  (void)package;
  (void)exec_t_s;
}

}  // namespace kmpc