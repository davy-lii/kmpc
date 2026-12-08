#include "kmpc/collision_query.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>

#include "kmpc/self_collision.hpp"

namespace kmpc {

CollisionStateQuery check_state(const Kinematics& kin, const CollisionSpec& spec,
                                const Vec18& q, const Vec18* qdot, double dt) {
  CollisionStateQuery out;
  if (!spec.enable || spec.pairs.empty()) {
    out.status = CollisionClearance::Unknown;
    out.reason = "collision_disabled";
    return out;
  }
  if (!q.allFinite()) {
    out.status = CollisionClearance::Unknown;
    out.reason = "q_non_finite";
    return out;
  }
  SelfCollision guard(kin, spec);
  const CollisionReport rep = guard.measure(q, dt, qdot);
  out.min_gap_m = rep.min_gap;
  out.closest_pair = rep.closest;
  out.pair_closing_mps = rep.pair_closing_mps;
  out.hard_clearance_m = spec.d_stop;
  out.stop_margin_m =
      std::max(spec.xi, 1e-3) * 0.5 + CollisionBrakeParams{}.position_sync_error_m;
  out.approaching = out.pair_closing_mps > 1e-6;
  if (rep.inside_stop) {
    out.status = CollisionClearance::TooClose;
    out.reason = "inside_d_stop";
    return out;
  }
  if (rep.wrist_limit) {
    out.status = CollisionClearance::TooClose;
    out.reason = "wrist_fold_limit";
    return out;
  }
  if (out.approaching &&
      out.min_gap_m <
          out.hard_clearance_m + out.stop_margin_m + spec.d_influence * 0.1) {
    out.status = CollisionClearance::TooClose;
    out.reason = "stop_margin_insufficient";
    return out;
  }
  out.status = CollisionClearance::Clear;
  out.reason = "ok";
  return out;
}

bool curve_samples_clear(const JointCurve& samples, const Kinematics& kin,
                         const CollisionSpec& spec, double* min_gap_m,
                         std::string* closest_pair, std::string* fault) {
  if (!spec.enable || spec.pairs.empty()) {
    return true;
  }
  SelfCollision guard(kin, spec);
  double gmin = 1.0e9;
  std::string close;
  for (std::size_t i = 0; i < samples.size(); ++i) {
    const CollisionReport rep = guard.measure_clearance(samples[i], 0.02);
    if (rep.min_gap < gmin) {
      gmin = rep.min_gap;
      close = rep.closest;
    }
    if (rep.inside_stop || rep.wrist_limit) {
      if (min_gap_m) {
        *min_gap_m = rep.min_gap;
      }
      if (closest_pair) {
        *closest_pair = rep.wrist_limit && !rep.inside_stop ? rep.wrist_name
                                                           : rep.closest;
      }
      if (fault) {
        std::ostringstream os;
        if (rep.wrist_limit && !rep.inside_stop) {
          os << "wrist_fold_limit:k=" << i << ":name=" << rep.wrist_name
             << ":slack_rad=" << rep.wrist_slack;
        } else {
          os << "self_collision_plan:k=" << i << ":pair=" << rep.closest
             << ":gap_m=" << rep.min_gap;
        }
        *fault = os.str();
      }
      return false;
    }
  }
  if (min_gap_m) {
    *min_gap_m = gmin;
  }
  if (closest_pair) {
    *closest_pair = close;
  }
  return true;
}

void apply_collision_caps_to_node_rates(
    const JointCurve& samples, const Kinematics& kin,
    const CollisionSpec& spec, const CollisionBrakeParams& params,
    std::vector<double>* node_rate_ds_dt) {
  if (node_rate_ds_dt == nullptr || samples.size() < 2 || !spec.enable) {
    return;
  }
  const std::size_t n = samples.size();
  if (node_rate_ds_dt->size() != n) {
  node_rate_ds_dt->resize(n);
    for (std::size_t i = 0; i < n; ++i) {
    if (!std::isfinite((*node_rate_ds_dt)[i]) || (*node_rate_ds_dt)[i] <= 0.0) {
      (*node_rate_ds_dt)[i] = 1.0;
      }
    }
  }
  SelfCollision guard(kin, spec);
  const double hard = spec.d_stop + params.position_sync_error_m;
  const double warn = spec.d_influence;
  for (std::size_t i = 0; i < n; ++i) {
    Vec18 qdot = Vec18::Zero();
    if (i + 1 < n) {
      qdot = samples[i + 1] - samples[i];
    } else if (i > 0) {
      qdot = samples[i] - samples[i - 1];
    }
    const CollisionReport rep = guard.measure(samples[i], 0.02, &qdot);
    if (rep.min_gap >= warn + params.limit_hysteresis_m) {
      continue;
    }
    double scale = 1.0;
    if (rep.inside_stop) {
      scale = 0.0;
    } else if (rep.pair_closing_mps > 1e-6) {
      const double margin = std::max(rep.min_gap - hard, 0.0);
      const double need = rep.pair_closing_mps * params.reaction_plus_stop_s;
      if (margin < need) {
        scale = std::clamp(margin / std::max(need, 1e-6), 0.0, 1.0);
      }
    } else if (rep.min_gap < warn) {
      scale = std::clamp((rep.min_gap - hard) / std::max(warn - hard, 1e-6),
                         0.05, 1.0);
    }
    (*node_rate_ds_dt)[i] = std::min((*node_rate_ds_dt)[i], scale);
    if (i + 1 < n) {
      (*node_rate_ds_dt)[i + 1] =
          std::min((*node_rate_ds_dt)[i + 1], scale);
    }
  }
  for (std::size_t i = 1; i < n; ++i) {
    (*node_rate_ds_dt)[i] =
        std::min((*node_rate_ds_dt)[i], (*node_rate_ds_dt)[i - 1] + 0.25);
  }
  for (std::size_t i = n - 1; i-- > 0;) {
    (*node_rate_ds_dt)[i] =
        std::min((*node_rate_ds_dt)[i], (*node_rate_ds_dt)[i + 1] + 0.25);
  }
}

}  // namespace kmpc
