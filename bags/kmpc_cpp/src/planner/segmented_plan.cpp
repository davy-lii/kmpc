#include "kmpc/segmented_plan.hpp"

#include "kmpc/collision_query.hpp"
#include "kmpc/j4_action_direction.hpp"
#include "kmpc/self_collision.hpp"
#include "kmpc/time_parameterizer.hpp"
#include "kmpc/tracker_math.hpp"
#include "kmpc/trajectory_cost.hpp"
#include "kmpc/trajectory_validator.hpp"
#include "kmpc/unified_multistage_planner.hpp"
#include "kmpc/z_squat_shape.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <sstream>

namespace kmpc {
namespace {

uint64_t digest_of_string(const std::string& s) {
  uint64_t h = 14695981039346656037ull;
  for (unsigned char c : s) {
    h ^= static_cast<uint64_t>(c);
    h *= 1099511628211ull;
  }
  return h;
}

std::vector<std::pair<int, int>> j4_direction_trials() {
  // Ordered for standard grasp/place; expanded only while budget remains.
  return {{0, 1},  {0, -1}, {0, 0}, {1, 1}, {-1, 1},
          {1, 0},  {-1, 0}, {1, -1}, {-1, -1}};
}

J4ActionDirection make_j4_action_dir(const Vec18& q0, bool left, int waist_sign,
                                     int elbow_sign) {
  J4ActionDirection d;
  d.active = true;
  d.waist_yaw_sign = waist_sign;
  d.elbow_sign = elbow_sign;
  d.waist_yaw_anchor_rad = q0[kIdxYaw];
  d.elbow_anchor_rad = q0[elbow_joint_index(left)];
  return d;
}

// Search and refine inside the handoff window. PREP alone may begin in the
// gap to the hardware task box, and then only head inward.
constexpr double kYawHandoffInsetRad = 2.0 * kPi / 180.0;

MotionConstraintPolicy yaw_handoff_policy(const MotionConstraintPolicy& policy) {
  auto handoff = policy;
  if (policy.yaw_limited && policy.yaw_abs_max_rad > 0.0) {
    const double inset = std::min(kYawHandoffInsetRad, policy.yaw_abs_max_rad / 2.0);
    handoff.yaw_abs_max_rad -= inset;
  }
  return handoff;
}

int yaw_handoff_inward_sign(double yaw, const MotionConstraintPolicy& handoff) {
  if (!handoff.yaw_limited || handoff.yaw_abs_max_rad <= 0.0) {
    return 0;
  }
  if (yaw > handoff.yaw_abs_max_rad + kHardBoxSlackRad) {
    return -1;
  }
  return yaw < -handoff.yaw_abs_max_rad - kHardBoxSlackRad ? 1 : 0;
}

MotionConstraintPolicy yaw_prep_geometry_policy(
    const MotionConstraintPolicy& policy, const MotionConstraintPolicy& handoff,
    double start_yaw, int inward_sign) {
  if (inward_sign == 0) {
    return handoff;
  }
  auto prep = policy;
  const double inner = handoff.yaw_abs_max_rad;
  const double margin = std::max(0.0, prep.q_limit_margin_rad);
  // Reuse the ordinary joint recovery box to preserve the measured PREP start.
  // The other side already uses the inner window during PREP refinement.
  prep.q_min[kIdxYaw] =
      std::max(policy.q_min[kIdxYaw], std::min(start_yaw, -inner - margin));
  prep.q_max[kIdxYaw] =
      std::min(policy.q_max[kIdxYaw], std::max(start_yaw, inner + margin));
  return prep;
}

uint32_t path_id_of_samples(const JointCurve& samples) {
  uint32_t h = 2166136261u;
  for (const auto& q : samples) {
    for (int i = 0; i < kNDof; ++i) {
      const auto bits = static_cast<uint32_t>(std::llround(q[i] * 1e6));
      h ^= bits;
      h *= 16777619u;
    }
  }
  return h;
}

Vec18 neutral_from_policy(const MotionConstraintPolicy& policy) {
  Vec18 q = Vec18::Zero();
  for (int j = 0; j < kNDof; ++j) {
    q[j] = 0.5 * (policy.q_min[j] + policy.q_max[j]);
  }
  return q;
}

constexpr std::size_t kLevelPrepTailKnots = 16;
constexpr double kLevelLinRateScale = 0.75;

// Bend the free PREP tail toward the first LIN chord while keeping the waypoint.
void align_prep_tail(JointCurve* samples, std::size_t seam, bool left, bool level) {
  const std::size_t span =
      std::min(level ? kLevelPrepTailKnots : std::size_t{30}, seam);
  if (span < 3 || seam + 1 >= samples->size()) return;
  const Vec18 incoming = (*samples)[seam] - (*samples)[seam - 1];
  const Vec18 outgoing = (*samples)[seam + 1] - (*samples)[seam];
  if (incoming.norm() < 1e-8 || outgoing.norm() < 1e-8) return;
  Vec18 change = outgoing - incoming;
  if (!level) {
    change = outgoing.normalized() * incoming.norm() - incoming;
    change[kIdxYaw] = 0.0;
    change[elbow_joint_index(left)] = 0.0;
  }
  // Level approaches match the full tangent. The joined certificate still
  // enforces both directional joints and can reject an infeasible blend.
  // Vertical grasps keep that end slope on J1–J3. The old lobe reached -0.25
  // and stalled the height polyline while the hand was still fast; this one
  // bottoms near -0.13. A still shallower lobe raised the seam acceleration,
  // and shallowing the level lobe dropped the place TCP floor, so level
  // keeps the old blend.
  for (std::size_t i = 1; i < span; ++i) {
    const double u = static_cast<double>(i) / span;
    const double blend = u * u * (u - 1.0);
    const double arm = span * blend * (level ? 1.0 : u);
    Vec18 delta = arm * change;
    if (!level) {
      const double u3 = u * u * u;
      double u12 = u3 * u3;
      u12 *= u12;
      delta.head<3>() = (span * 0.1 * (u12 * u - u3)) * change.head<3>();
    }
    (*samples)[seam - span + i] += delta;
  }
}

struct PlacementEntrySpeed {
  double prep_floor_m_s = 0.0;
  double lin_target_m_s = 0.0;

  bool limited() const {
    return lin_target_m_s > 0.0 && prep_floor_m_s < lin_target_m_s;
  }
};

PlacementEntrySpeed estimate_placement_entry_speed(
    const JointCurve& samples, std::size_t seam, const Kinematics& kin,
    const MotionTask& task, const Vec18& speeds) {
  if (seam < 3 || seam + 2 >= samples.size()) return {};
  const Vec3 at = kin.fk_pos(samples[seam], task.frame);
  const Vec3 outgoing = kin.fk_pos(samples[seam + 2], task.frame) - at;
  const Vec3 before = at - kin.fk_pos(samples[seam - 2], task.frame);
  const std::size_t start = seam - std::min(seam, kLevelPrepTailKnots);
  JointCurve aligned(samples.begin() + start, samples.begin() + seam + 3);
  const std::size_t local_seam = seam - start;
  align_prep_tail(&aligned, local_seam, task.left, true);
  const Vec3 after = at - kin.fk_pos(aligned[local_seam - 2], task.frame);
  const bool use_aligned = before.norm() > 1e-8 && after.norm() > 1e-8 &&
      after.normalized().dot(outgoing) > before.normalized().dot(outgoing);
  const Vec18 rate = speeds.cwiseMax(1e-6).cwiseInverse();
  auto estimate = [&](const Vec18& a, const Vec18& b, double distance) {
    const double dt = (b - a).cwiseAbs().cwiseProduct(rate).maxCoeff();
    return dt > 1e-8 ? distance / dt : std::numeric_limits<double>::infinity();
  };
  auto at_index = [&](std::size_t i) -> const Vec18& {
    return use_aligned ? aligned[i - start] : samples[i];
  };
  double floor = std::numeric_limits<double>::infinity();
  Vec3 prev = kin.fk_pos(at_index(start), task.frame);
  for (std::size_t i = start + 1; i <= seam; ++i) {
    const Vec3 next = kin.fk_pos(at_index(i), task.frame);
    floor = std::min(floor, estimate(at_index(i - 1), at_index(i),
                                    (next - prev).norm()));
    prev = next;
  }
  const double lin = estimate(samples[seam], samples[seam + 2], outgoing.norm());
  if (!std::isfinite(floor) || !std::isfinite(lin)) return {};
  return {floor, kLevelLinRateScale * lin};
}

struct SeamMotion {
  Vec3 waist_accel = Vec3::Zero();
  Vec3 waist_jerk = Vec3::Zero();
  double tcp_floor = 0.0;
  double tcp_accel = 0.0;
  double tcp_jerk = 0.0;
};

constexpr double kSendPeriodS = 0.004;
constexpr double kSeamBeforeS = 0.26;
constexpr double kSeamAfterS = 0.42;

// A continuous PREP has no hold before this window. Use the same 4 ms clock
// and position interpolant as the sender, including the LIN side of the join.
bool measure_seam_motion(const TrajectoryPackage& pkg, std::size_t start,
                         std::size_t seam, const Kinematics& kin,
                         const MotionTask& task,
                         std::chrono::steady_clock::time_point deadline,
                         SeamMotion* motion) {
  constexpr double dt = kSendPeriodS;
  const double seam_s = time_at_sample_index(pkg, seam);
  const double begin_s = std::min(time_at_sample_index(pkg, start), seam_s - kSeamBeforeS);
  const int first = std::max(0, static_cast<int>(begin_s / dt) - 3);
  const int last = static_cast<int>(
      std::min(seam_s + kSeamAfterS, pkg.time_law.duration_s - 3.0 * dt) / dt);
  if (last <= first + 3 || last * dt <= seam_s) return false;

  Vec3 prev_q = Vec3::Zero(), prev_dq = Vec3::Zero(), prev_ddq = Vec3::Zero();
  Vec3 prev_tcp = Vec3::Zero();
  double prev_speed = 0.0, prev_accel = 0.0;
  motion->tcp_floor = std::numeric_limits<double>::infinity();
  for (int tick = first; tick <= last; ++tick) {
    if (std::chrono::steady_clock::now() >= deadline) return false;
    const double t = tick * dt;
    TrajectoryTimeSample sample;
    if (!sample_trajectory_at(pkg, t, &sample, false)) return false;
    const Vec3 q = sample.q.head<3>();
    const Vec3 dq = (q - prev_q) / dt;
    const Vec3 ddq = (dq - prev_dq) / dt;
    const Vec3 tcp = kin.fk_pos(sample.q, task.frame);
    const double speed = (tcp - prev_tcp).norm() / dt;
    const double accel = (speed - prev_speed) / dt;
    if (tick >= first + 3) {
      motion->waist_accel = motion->waist_accel.cwiseMax(ddq.cwiseAbs());
      motion->waist_jerk = motion->waist_jerk.cwiseMax(((ddq - prev_ddq) / dt).cwiseAbs());
      motion->tcp_accel = std::max(motion->tcp_accel, std::abs(accel));
      motion->tcp_jerk = std::max(motion->tcp_jerk, std::abs(accel - prev_accel) / dt);
    }
    if (tick > first && t >= seam_s - kSeamBeforeS) {
      motion->tcp_floor = std::min(motion->tcp_floor, speed);
    }
    prev_q = q;
    prev_dq = dq;
    prev_ddq = ddq;
    prev_tcp = tcp;
    prev_speed = speed;
    prev_accel = accel;
  }
  return std::isfinite(motion->tcp_floor);
}

void smooth_place_waist(FastPlanResult& base, std::size_t seam,
                        const Kinematics& kin, const WholeBodyGuards& guards,
                        const MotionTask& task, const MotionConstraintPolicy& policy,
                        const TrajectoryCostWeights& weights,
                        const CollisionSpec* collision,
                        std::chrono::steady_clock::time_point deadline) {
  const double seam_s = time_at_sample_index(base.package, seam);
  const double window_s = std::min(0.65, 0.45 * seam_s);
  std::size_t start = seam;
  while (start > 0 && time_at_sample_index(base.package, start) > seam_s - window_s) {
    --start;
  }
  const std::size_t span = seam - start;
  const auto& path = base.package.samples;
  if (span < 4 || seam + 1 >= path.size()) return;
  const Vec3 incoming = path[seam].head<3>() - path[seam - 1].head<3>();
  const Vec3 outgoing = path[seam + 1].head<3>() - path[seam].head<3>();
  // Close only a fraction of the chord gap. Full matching can move the
  // impulse from the waist to the TCP, especially at the higher speed scale.
  const Vec3 change = 0.10 * (outgoing - incoming);
  if (change.cwiseAbs().maxCoeff() < 1e-6) return;

  JointCurve candidate = path;
  for (std::size_t i = 1; i < span; ++i) {
    const double u = static_cast<double>(i) / span;
    candidate[start + i].head<3>() += span * u * u * u * (u - 1.0) * change;
  }
  if (straighten_axis_turnback_regressed(path, candidate)) return;
  const bool unlimited = deadline == std::chrono::steady_clock::time_point::max();
  const double remaining = unlimited ? -1.0 : std::chrono::duration<double, std::milli>(
      deadline - std::chrono::steady_clock::now()).count();
  if (!unlimited && remaining <= 0.0) return;
  auto trial = time_and_certify_joint_path(kin, guards, task, policy, weights,
      candidate, base.package.stage_boundaries, collision, remaining);
  if (!trial.ok || trial.duration_s > base.duration_s + kSendPeriodS) return;

  SeamMotion before, after;
  if (measure_seam_motion(base.package, start, seam, kin, task, deadline, &before) &&
      measure_seam_motion(trial.package, start, seam, kin, task, deadline, &after) &&
      std::chrono::steady_clock::now() < deadline &&
      after.waist_accel.maxCoeff() < 0.9 * before.waist_accel.maxCoeff() &&
      (after.waist_accel.array() <= before.waist_accel.array()).all() &&
      (after.waist_jerk.array() <= before.waist_jerk.array()).all() &&
      after.tcp_accel <= 1.05 * before.tcp_accel &&
      after.tcp_jerk <= 1.10 * before.tcp_jerk &&
      after.tcp_floor >= 0.95 * before.tcp_floor) {
    trial.candidate_digest = base.candidate_digest + " waist_seam=smoothed";
    base = std::move(trial);
  }
}

// The LIN waist chord is several times the PREP chord, and the time law has
// already braked on the short-chord side. That is the valley-then-needle.
// Ramp only the braking tail up to the LIN chord. The extra displacement
// comes from the PREP cruise after the squat has started, so the tail is not carved out.
// Seam pose and every LIN knot stay put.
bool spread_waist_chords_across_prep_tail(JointCurve* samples, std::size_t seam,
                                           bool protect_squat_start) {
  if (samples == nullptr || seam < 24 || seam + 1 >= samples->size()) {
    return false;
  }
  constexpr std::size_t kRamp = 8;
  const std::size_t ramp = std::min(kRamp, seam / 3);
  const std::size_t w = seam - ramp;
  if (w < 8) {
    return false;
  }
  bool changed = false;
  for (int j = 0; j < 3; ++j) {
    const double end_in = (*samples)[seam][j] - (*samples)[seam - 1][j];
    const double end_out = (*samples)[seam + 1][j] - (*samples)[seam][j];
    if (!(std::abs(end_out) > 1e-5) || end_in * end_out <= 0.0) {
      continue;
    }
    if (std::abs(end_out) < 1.35 * std::max(std::abs(end_in), 1e-6)) {
      continue;
    }
    std::vector<double> chord(ramp);
    for (std::size_t k = 0; k < ramp; ++k) {
      chord[k] = (*samples)[w + k + 1][j] - (*samples)[w + k][j];
    }
    const double anchor = chord.front();
    std::vector<double> desired(ramp);
    double sum_c = 0.0;
    double sum_d = 0.0;
    for (std::size_t k = 0; k < ramp; ++k) {
      const double u = static_cast<double>(k + 1) / static_cast<double>(ramp);
      const double s = u * u * (3.0 - 2.0 * u);
      desired[k] = anchor + (end_out - anchor) * s;
      sum_c += chord[k];
      sum_d += desired[k];
    }
    const double extra = sum_d - sum_c;
    if (!(std::abs(extra) > 1e-5)) {
      continue;
    }
    // Grasps fail check_z_squat_shape if the body drop has not started by
    // seam/4. Level places already satisfy that with the original prefix.
    const std::size_t freeze = protect_squat_start
        ? std::max<std::size_t>(1, seam / 4) : 1;
    if (w <= freeze + 4) {
      continue;
    }
    const double tax = extra / static_cast<double>(w - freeze);
    double alpha = 1.0;
    for (std::size_t i = freeze + 1; i <= w; ++i) {
      const double c = (*samples)[i][j] - (*samples)[i - 1][j];
      const double delta = -tax;
      if (std::abs(c) < 1e-8) {
        if (std::abs(delta) > 1e-6) {
          alpha = 0.0;
        }
        continue;
      }
      const double updated = c + delta;
      if (c * updated < 0.0) {
        alpha = std::min(alpha, 0.45 * (-c / delta));
      } else if (std::abs(updated) < 0.82 * std::abs(c)) {
        const double keep = std::copysign(0.82 * std::abs(c), c);
        alpha = std::min(alpha, (keep - c) / delta);
      }
    }
    alpha = std::clamp(alpha, 0.0, 1.0);
    if (alpha < 0.35) {
      continue;
    }
    const double applied = alpha * tax;
    std::vector<double> q(seam + 1);
    for (std::size_t i = 0; i <= seam; ++i) {
      q[i] = (*samples)[i][j];
    }
    double cursor = q[freeze];
    for (std::size_t i = freeze + 1; i < seam; ++i) {
      double step = q[i] - q[i - 1];
      if (i <= w) {
        step -= applied;
      } else {
        const std::size_t k = i - w - 1;
        step = chord[k] + alpha * (desired[k] - chord[k]);
      }
      cursor += step;
      (*samples)[i][j] = cursor;
    }
    changed = true;
  }
  return changed;
}

// Peak waist speed just after the seam, divided by the following plateau.
double waist_seam_overshoot(const TrajectoryPackage& pkg, std::size_t seam) {
  constexpr double dt = kSendPeriodS;
  const double seam_s = time_at_sample_index(pkg, seam);
  if (!(seam_s > 0.0) || pkg.time_law.duration_s < seam_s + 0.3) {
    return 1.0;
  }
  double peak = 0.0;
  double sum = 0.0;
  int count = 0;
  Vec3 prev = Vec3::Zero();
  bool has = false;
  const double end = std::min(pkg.time_law.duration_s, seam_s + 0.70);
  for (double t = seam_s; t <= end; t += dt) {
    TrajectoryTimeSample sample;
    if (!sample_trajectory_at(pkg, t, &sample, false) || !sample.ok) {
      break;
    }
    if (has) {
      const double speed = (sample.q.head<3>() - prev).norm() / dt;
      if (t <= seam_s + 0.16) {
        peak = std::max(peak, speed);
      } else if (t >= seam_s + 0.28) {
        sum += speed;
        ++count;
      }
    }
    prev = sample.q.head<3>();
    has = true;
  }
  if (count < 8 || !(peak > 0.0)) {
    return 1.0;
  }
  const double plateau = sum / static_cast<double>(count);
  return plateau > 1e-4 ? peak / plateau : 1.0;
}

// Use the tightest axis to estimate the shortest travel time for a chord.
// Compare PREP interiors, leaving the deliberately blended tail out.
struct PrepSpeedEstimate {
  double floor_m_s = 1.0e9;
  double peak_m_s = 0.0;
  double min_travel_s = 0.0;
};

PrepSpeedEstimate estimate_prep_speed(const JointCurve& samples,
                                      std::size_t seam, const Kinematics& kin,
                                      const MotionTask& task,
                                      const Vec18& speed_limits) {
  PrepSpeedEstimate out;
  constexpr std::size_t kIntervals = 20;
  Vec18 prev = samples.front();
  Vec3 prev_tcp = kin.fk_pos(prev, task.frame);
  for (std::size_t i = 1; i <= kIntervals; ++i) {
    const Vec18& q = samples[i * seam / kIntervals];
    const Vec3 tcp = kin.fk_pos(q, task.frame);
    const double dt = (q - prev).cwiseAbs().cwiseQuotient(speed_limits).maxCoeff();
    if (dt > 1e-8) {
      const double speed = (tcp - prev_tcp).norm() / dt;
      out.min_travel_s += dt;
      out.peak_m_s = std::max(out.peak_m_s, speed);
      if (i >= 3 && i <= 16) {
        out.floor_m_s = std::min(out.floor_m_s, speed);
      }
    }
    prev = q;
    prev_tcp = tcp;
  }
  return out;
}

bool improve_free_prep(JointCurve* samples, std::size_t seam,
                       const Kinematics& kin, const MotionTask& task,
                       const Vec18& speed_limits) {
  if (seam < 20) return false;
  const auto original = estimate_prep_speed(*samples, seam, kin, task, speed_limits);
  if (!(original.floor_m_s < 1.0e9)) return false;
  const int arm = task.left ? kSliceLeft.begin : kSliceRight.begin;
  double best_floor = original.floor_m_s * 1.02;
  JointCurve best;
  // A small phase displacement on a proximal axis changes the available TCP
  // motion without changing world endpoints or the yaw/elbow path. The bump
  // and its first two derivatives vanish at both ends.
  for (int j = arm; j < arm + 3; ++j) {
    const double range = (*samples)[seam][j] - samples->front()[j];
    for (const double phase : {-0.10, -0.05, 0.05, 0.10}) {
      const double offset = std::clamp(phase * range, -0.08, 0.08);
      if (std::abs(offset) < 1e-5) continue;
      JointCurve candidate = *samples;
      const double direction = std::copysign(1.0, range);
      bool direction_preserved = true;
      for (std::size_t i = 1; i <= seam; ++i) {
        // Preserve the initial departure and the already aligned PREP tail.
        const double fraction = static_cast<double>(i) / seam;
        const double u = std::clamp((fraction - 0.10) / 0.70, 0.0, 1.0);
        const double bump = 4.0 * u * (1.0 - u);
        candidate[i][j] += offset * bump * bump * bump;
        const double baseline_step =
            direction * ((*samples)[i][j] - (*samples)[i - 1][j]);
        const double step = direction * (candidate[i][j] - candidate[i - 1][j]);
        if (step < std::min(0.0, baseline_step) - 1e-9) {
          direction_preserved = false;
          break;
        }
      }
      if (!direction_preserved) continue;
      const auto trial = estimate_prep_speed(candidate, seam, kin, task, speed_limits);
      if (trial.floor_m_s > best_floor &&
          trial.min_travel_s <= original.min_travel_s * 1.005 &&
          trial.peak_m_s <= original.peak_m_s * 1.02) {
        best_floor = trial.floor_m_s;
        best = std::move(candidate);
      }
    }
  }
  if (best.empty()) return false;
  *samples = std::move(best);
  return true;
}

bool improve_lin_midpoint(JointCurve* samples, std::size_t seam,
                          const Kinematics& kin, const MotionTask& task,
                          const Vec18& speed_limits) {
  const JointCurve& base = *samples;
  if (base.size() - seam < 7) return false;
  const TaskStage& stage = task.stages.back();
  const Vec3 p0 = kin.fk_pos(base[seam], task.frame);
  const Vec3 line = stage.position - p0;
  const double length_sq = line.squaredNorm();
  if (length_sq < 1e-6) return false;

  // Measure the two joint tangents at equal Cartesian distance around the
  // interior IK target. Knot index is unreliable after densification.
  std::vector<double> progress(base.size() - seam, 0.0);
  for (std::size_t i = 1; i < progress.size(); ++i) {
    progress[i] = line.dot(kin.fk_pos(base[seam + i], task.frame) - p0) / length_sq;
    if (progress[i] < progress[i - 1]) return false;
  }
  const auto at = [&](double u) {
    return static_cast<std::size_t>(
        std::lower_bound(progress.begin(), progress.end(), u) - progress.begin());
  };
  const std::size_t before = at(0.35);
  const std::size_t middle = at(0.50);
  const std::size_t after = at(0.65);
  if (before >= middle || middle >= after || after >= progress.size()) return false;

  const auto tangent_change = [&](const JointCurve& q) {
    const Vec18 in = (q[seam + middle] - q[seam + before]) /
                     (progress[middle] - progress[before]);
    const Vec18 out = (q[seam + after] - q[seam + middle]) /
                      (progress[after] - progress[middle]);
    return (out - in).cwiseQuotient(speed_limits).norm();
  };
  const double original = tangent_change(base);
  if (original < 1e-6) return false;

  for (const double strength : {0.5, 0.25}) {
    JointCurve candidate = base;
    bool in_tube = true;
    for (std::size_t i = 1; i + 1 < progress.size(); ++i) {
      const double u = progress[i];
      const double x = (u - 0.5) / 0.3;
      if (std::abs(x) >= 1.0) continue;
      const double bump = 1.0 - x * x;
      Vec18 correction = (1.0 - u) * base[seam] + u * base.back() - base[seam + i];
      // Preserve the solved lower waist and the directed waist-yaw/elbow axes.
      correction.head<kNWaist>().setZero();
      correction[elbow_joint_index(task.left)] = 0.0;
      candidate[seam + i] += strength * bump * bump * bump * correction;
      const Vec3 point = kin.fk_pos(candidate[seam + i], task.frame);
      const double projection = line.dot(point - p0) / length_sq;
      if ((point - p0 - projection * line).norm() > stage.position_tol_m) {
        in_tube = false;
        break;
      }
    }
    if (in_tube && tangent_change(candidate) < 0.95 * original) {
      *samples = std::move(candidate);
      return true;
    }
  }
  return false;
}

bool join_prep_lin_packages(
    const TrajectoryPackage& prep_pkg, const TrajectoryPackage& lin_pkg,
    const MotionTask& full_task, const MotionConstraintPolicy& policy,
    const MotionConstraintPolicy& handoff,
    const TrajectoryCostWeights& weights, const Kinematics& kin,
    const WholeBodyGuards& guards,
    const CollisionSpec* collision, double deadline_ms, FastPlanResult* out,
    std::string* why) {
  if (prep_pkg.samples.empty() || lin_pkg.samples.empty()) {
    if (why != nullptr) {
      *why = "empty_segment";
    }
    return false;
  }
  const Vec18& q_prep = prep_pkg.samples.back();
  const double seam_q =
      (lin_pkg.samples.front() - q_prep).cwiseAbs().maxCoeff();
  if (seam_q > 1e-3) {
    if (why != nullptr) {
      *why = "seam_mismatch";
    }
    return false;
  }
  if (handoff.yaw_limited && handoff.yaw_abs_max_rad > 0.0) {
    const double inner = handoff.yaw_abs_max_rad;
    const double start_yaw = full_task.q[kIdxYaw];
    const double prep_lo = std::min(-inner, start_yaw) - kHardBoxSlackRad;
    const double prep_hi = std::max(inner, start_yaw) + kHardBoxSlackRad;
    const bool prep_boxed = std::all_of(
        prep_pkg.samples.begin(), prep_pkg.samples.end(), [&](const Vec18& q) {
          return q[kIdxYaw] >= prep_lo && q[kIdxYaw] <= prep_hi;
        });
    const bool lin_boxed = std::none_of(
        lin_pkg.samples.begin(), lin_pkg.samples.end(), [&](const Vec18& q) {
          return joint_violates_yaw_task_box(q, handoff);
        });
    // Joint interpolation stays inside each knot pair's range. The joined
    // certificate below still checks the original hard box and J4 direction.
    if (!prep_boxed || joint_violates_yaw_task_box(q_prep, handoff) || !lin_boxed) {
      if (why != nullptr) {
        *why = "yaw_handoff_margin";
      }
      return false;
    }
  }

  TrajectoryPackage pkg;
  pkg.samples = prep_pkg.samples;
  const std::size_t seam = pkg.samples.size() - 1;
  pkg.samples.insert(pkg.samples.end(), lin_pkg.samples.begin() + 1,
                     lin_pkg.samples.end());

  if (!prep_pkg.stage_boundaries.empty()) {
    StageBoundary b0 = prep_pkg.stage_boundaries.back();
    if (!full_task.stages.empty()) {
      b0.stop_required = full_task.stages[0].stop == StageStop::StopRequired;
      b0.wait_for_external_ack = full_task.stages[0].wait_for_external_ack;
    } else {
      b0.stop_required = false;
      b0.wait_for_external_ack = false;
    }
    pkg.stage_boundaries.push_back(b0);
  }
  if (!lin_pkg.stage_boundaries.empty()) {
    StageBoundary b1 = lin_pkg.stage_boundaries.back();
    b1.sample_index += seam;
    if (full_task.stages.size() > 1) {
      b1.stage_id = full_task.stages[1].stage_id;
    }
    pkg.stage_boundaries.push_back(b1);
  }

  const auto started = std::chrono::steady_clock::now();
  const Vec3 seam_tcp = kin.fk_pos(q_prep, full_task.frame);
  const bool vertical_grasp =
      lin_holds_tool_orientation(
          seam_tcp, full_task.stages.front().quat, full_task.stages.back()) &&
      full_task.stages.back().position.z() < seam_tcp.z() &&
      lin_is_short_vertical(seam_tcp, full_task.stages.back());
  const bool level = is_level_prep_lin(full_task);
  const bool align_approach = pkg.stage_boundaries.size() == 2 &&
      !pkg.stage_boundaries.front().stop_required &&
      !pkg.stage_boundaries.front().wait_for_external_ack &&
      (vertical_grasp || level);
  if (align_approach) {
    JointCurve aligned = pkg.samples;
    align_prep_tail(&aligned, seam, full_task.left, level);
    if (seam >= 3 && seam + 2 < aligned.size()) {
      const Vec3 outgoing = kin.fk_pos(aligned[seam + 2], full_task.frame) - seam_tcp;
      const Vec3 before = seam_tcp - kin.fk_pos(pkg.samples[seam - 2], full_task.frame);
      const Vec3 after = seam_tcp - kin.fk_pos(aligned[seam - 2], full_task.frame);
      if (after.norm() > 1e-8 && before.norm() > 1e-8 &&
          after.normalized().dot(outgoing) > before.normalized().dot(outgoing)) {
        *out = time_and_certify_joint_path(
            kin, guards, full_task, policy, weights, aligned, pkg.stage_boundaries,
            collision, deadline_ms);
      }
    }
  }
  if (!out->ok) {
    const double used_ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - started).count();
    *out = time_and_certify_joint_path(
        kin, guards, full_task, policy, weights, pkg.samples, pkg.stage_boundaries,
        collision, deadline_ms < 0.0 ? -1.0 : std::max(0.0, deadline_ms - used_ms));
  }
  if (!out->ok) {
    if (why != nullptr) {
      *why = out->reason;
    }
    return false;
  }
  // Retain the fully certified result while evaluating a bounded geometry
  // refinement. A budget miss or any original certificate rejection keeps it.
  const double join_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
  if (align_approach && (deadline_ms < 0.0 || deadline_ms > 2.0 * join_ms + 10.0)) {
    JointCurve candidate = out->package.samples;
    const Vec18 speeds = policy.dq_max.cwiseMax(1e-6);
    const bool prep_improved = level && improve_free_prep(&candidate, seam, kin,
                                                         full_task, speeds);
    const bool lin_improved = improve_lin_midpoint(&candidate, seam, kin,
                                                 full_task, speeds);
    if (prep_improved || lin_improved) {
      const double elapsed = std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - started).count();
      const double remaining = deadline_ms < 0.0
          ? -1.0 : std::max(0.0, deadline_ms - elapsed);
      auto trial = time_and_certify_joint_path(
          kin, guards, full_task, policy, weights, candidate,
          pkg.stage_boundaries, collision, remaining);
      // Keep the original segment time to within one sender tick.
      if (trial.ok && trial.duration_s <= out->duration_s + kSendPeriodS) {
        trial.candidate_digest =
            std::string(" prep_speed_floor=") + (prep_improved ? "improved" : "kept") +
            " lin_mid_tangent=" + (lin_improved ? "improved" : "kept");
        *out = std::move(trial);
      }
    }
  }
  const double elapsed = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
  if (align_approach && level &&
      (deadline_ms < 0.0 || deadline_ms - elapsed > out->total_ms + 10.0)) {
    const auto deadline = deadline_ms < 0.0 ? std::chrono::steady_clock::time_point::max()
        : started + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
            std::chrono::duration<double, std::milli>(deadline_ms - 10.0));
    smooth_place_waist(*out, seam, kin, guards, full_task, policy, weights,
                      collision, deadline);

    // Retiming the chosen path keeps the geometry comparison independent.
    const double remaining = deadline_ms < 0.0 ? -1.0
        : std::chrono::duration<double, std::milli>(
            deadline - std::chrono::steady_clock::now()).count();
    if (deadline_ms < 0.0 || remaining > out->total_ms) {
      auto trial = time_and_certify_joint_path(
          kin, guards, full_task, policy, weights, out->package.samples,
          out->package.stage_boundaries, collision, remaining,
          TimeLawProfile::CartesianLinEntry);
      SeamMotion before, after;
      if (trial.ok &&
          measure_seam_motion(out->package, seam, seam, kin, full_task, deadline, &before) &&
          measure_seam_motion(trial.package, seam, seam, kin, full_task, deadline, &after) &&
          after.tcp_accel < before.tcp_accel &&
          after.tcp_jerk <= 1.10 * before.tcp_jerk &&
          after.tcp_floor >= 0.98 * before.tcp_floor) {
        trial.candidate_digest = out->candidate_digest + " tcp_entry=smoothed";
        trial.time_law_ms += out->time_law_ms;
        trial.certify_ms += out->certify_ms;
        *out = std::move(trial);
      }
    }
  }
  if (align_approach && out->ok) {
    const double left_ms = deadline_ms < 0.0
        ? 1.0e9
        : deadline_ms - std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - started).count();
    if (left_ms > out->total_ms + 10.0) {
      JointCurve candidate = out->package.samples;
      const double before_over = waist_seam_overshoot(out->package, seam);
      const bool spread = spread_waist_chords_across_prep_tail(&candidate, seam, !level);
      const bool turnback = spread &&
          straighten_axis_turnback_regressed(out->package.samples, candidate);
      if (before_over > 1.06 && spread && !turnback) {
        const auto chord_deadline = deadline_ms < 0.0
            ? std::chrono::steady_clock::time_point::max()
            : started + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                  std::chrono::duration<double, std::milli>(deadline_ms - 5.0));
        auto trial = time_and_certify_joint_path(
            kin, guards, full_task, policy, weights, candidate,
            out->package.stage_boundaries, collision,
            deadline_ms < 0.0 ? -1.0 : std::max(0.0, left_ms - 5.0),
            level ? TimeLawProfile::CartesianLinEntry : TimeLawProfile::Default);
        SeamMotion before_motion;
        SeamMotion after_motion;
        const double after_over = trial.ok ? waist_seam_overshoot(trial.package, seam) : -1.0;
        const bool measured =
            measure_seam_motion(out->package, seam > 4 ? seam - 4 : 0, seam, kin,
                                full_task, chord_deadline, &before_motion) &&
            trial.ok &&
            measure_seam_motion(trial.package, seam > 4 ? seam - 4 : 0, seam, kin,
                                full_task, chord_deadline, &after_motion);
        if (trial.ok &&
            trial.duration_s <= out->duration_s + 0.28 &&
            after_over <= 1.05 &&
            measured &&
            (!level || after_motion.tcp_floor >= 0.050) &&
            after_motion.tcp_floor >= 0.90 * before_motion.tcp_floor &&
            after_motion.tcp_jerk <= 1.60 * std::max(before_motion.tcp_jerk, 1e-6) &&
            (after_motion.waist_accel.array() <=
             before_motion.waist_accel.array() * 1.25).all()) {
          trial.candidate_digest = out->candidate_digest + " waist_chord=spread";
          trial.time_law_ms += out->time_law_ms;
          trial.certify_ms += out->certify_ms;
          *out = std::move(trial);
        }
      }
    }
  }
  if (why != nullptr) {
    *why = "ok";
  }
  return true;
}

void advance_early_squat(const Kinematics& kin, double body_z0,
                         JointCurve& samples) {
  const std::size_t intervals = samples.size() - 1;
  if (intervals < 4) return;
  const std::size_t early = intervals / 4;
  const double drop = body_z0 - kin.fk_pos(samples.back(), "Body_Link").z();
  const bool rising = drop <= 1e-4;
  const double travel = std::abs(drop);
  const double required = kZSquatEarlyPrepDropShare * travel;
  const double early_body = rising
      ? kin.fk_pos(samples[early], "Body_Link").z() - body_z0
      : body_z0 - kin.fk_pos(samples[early], "Body_Link").z();
  if (travel <= 1e-4 || early_body >= required) return;

  const double s_early = static_cast<double>(early) / intervals;
  const double remaining = 1.0 - s_early;
  const Vec3 waist_start = samples.front().head<3>();
  const Vec3 waist_travel = samples.back().head<3>() - waist_start;
  double lo = s_early;
  double hi = s_early + 1.5 * s_early * remaining * remaining;
  Vec18 probe = samples[early];
  for (int i = 0; i < 10; ++i) {
    const double w = 0.5 * (lo + hi);
    probe.head<3>() = waist_start + w * waist_travel;
    const double moved = rising ? kin.fk_pos(probe, "Body_Link").z() - body_z0
                                : body_z0 - kin.fk_pos(probe, "Body_Link").z();
    if (moved >= required) {
      hi = w;
    } else {
      lo = w;
    }
  }
  // Advance the early fold without changing the start or the endpoint.
  const double ratio = s_early * (1.0 - hi) / (hi * remaining);
  for (std::size_t i = 1; i < intervals; ++i) {
    const double s = static_cast<double>(i) / intervals;
    const double w = s / (s + ratio * (1.0 - s));
    samples[i].head<3>() = waist_start + w * waist_travel;
  }
}

}  // namespace

static FastPlanResult time_and_certify_joint_path_impl(
    const Kinematics& kin, const WholeBodyGuards& guards, const MotionTask& task,
    const MotionConstraintPolicy& policy, const TrajectoryCostWeights& weights,
    const JointCurve& samples, const std::vector<StageBoundary>& boundaries,
    const CollisionSpec* collision, double deadline_ms,
    TimeLawProfile profile, bool prep_only,
    double* coarse_duration_s = nullptr) {
  FastPlanResult out;
  const auto t0 = std::chrono::steady_clock::now();
  std::chrono::steady_clock::time_point deadline_tp;
  const std::chrono::steady_clock::time_point* deadline = nullptr;
  if (deadline_ms == 0.0) {
    out.reason = "deadline";
    out.deadline_hit = true;
    return out;
  }
  if (deadline_ms > 0.0) {
    deadline_tp = t0 + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                           std::chrono::duration<double, std::milli>(deadline_ms));
    deadline = &deadline_tp;
  }
  if (samples.size() < 2) {
    out.reason = "empty_segment";
    return out;
  }
  TrajectoryPackage pkg;
  pkg.generation = task.generation;
  pkg.left = task.left;
  pkg.start_q = task.q;
  pkg.start_dq = task.dq;
  pkg.start_dq_known = task.dq_known;
  pkg.planner = "unified_multistage_v2";
  pkg.task_digest = motion_task_digest(task);
  pkg.model_digest = digest_of_string(task.model_digest);
  pkg.limits_digest = limits_digest_of(policy);
  pkg.samples = samples;
  pkg.stage_boundaries = boundaries;
  pkg.path_id = path_id_of_samples(pkg.samples);

  const auto t_law = std::chrono::steady_clock::now();
  auto timing_policy = policy;
  double lin_rate_scale = 1.0;
  if (is_two_stage_prep_lin(task) && squat_shape_required(task, kin)) {
    // Soften torso acceleration in the shared time law. The package identity
    // and hard certificate still use the original job limits.
    constexpr double kSquatWaistAccelJerkScale = 0.25;
    timing_policy.ddq_max.head<3>() *= kSquatWaistAccelJerkScale;
    timing_policy.dddq_max.head<3>() *= kSquatWaistAccelJerkScale;
    timing_policy.accel_source += "+squat_waist";
    timing_policy.jerk_source += "+squat_waist";
    if (is_level_prep_lin(task)) {
      lin_rate_scale = kLevelLinRateScale;
    }
  }
  TimeParameterizer parameterizer;
  pkg.time_law = parameterizer.compute(pkg.samples, timing_policy,
                                      pkg.stage_boundaries, &kin, collision,
                                      nullptr, deadline, lin_rate_scale,
                                      task.frame, profile);
  // Preserve the coarse duration for posture ranking. Vary the progress
  // rate on the selected geometry and keep the original law if the faster
  // schedule cannot be certified on the 250 Hz send grid.
  TimeLawTable coarse_law;
  if (coarse_duration_s != nullptr && pkg.time_law.ok) {
    *coarse_duration_s = pkg.time_law.duration_s;
    auto envelope = parameterizer.compute(pkg.samples, timing_policy,
        pkg.stage_boundaries, &kin, collision, nullptr, deadline,
        lin_rate_scale, task.frame, TimeLawProfile::JointRateEnvelope);
    if (envelope.ok && envelope.duration_s < pkg.time_law.duration_s) {
      coarse_law = std::move(pkg.time_law);
      pkg.time_law = std::move(envelope);
    }
  }
  out.time_law_ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t_law)
                        .count();
  if (!pkg.time_law.ok) {
    out.reason = "time_law:" + pkg.time_law.reason;
    out.deadline_hit = pkg.time_law.reason == "deadline";
    out.total_ms = std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - t0)
                       .count();
    return out;
  }

  const auto t_cert = std::chrono::steady_clock::now();
  TrajectoryCertificate cert = validate_actual_q_of_t(
      pkg, task, policy, kin, &guards, collision, deadline);
  if (!cert.passed && coarse_law.ok) {
    pkg.time_law = std::move(coarse_law);
    cert = validate_actual_q_of_t(pkg, task, policy, kin, &guards, collision,
                                  deadline);
  }
  out.certify_ms = std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - t_cert)
                       .count();
  if (!cert.passed) {
    out.reason = !cert.fault_detail.empty()
                     ? std::string(cert.first_fault) + ":" + cert.fault_detail
                     : std::string(cert.first_fault);
    out.deadline_hit = out.reason.find("deadline") != std::string::npos;
    out.total_ms = std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - t0)
                       .count();
    return out;
  }

  std::vector<int> sample_ends;
  sample_ends.push_back(0);
  for (const StageBoundary& b : pkg.stage_boundaries) {
    sample_ends.push_back(static_cast<int>(b.sample_index));
  }
  const Vec18 q_neutral = neutral_from_policy(policy);
  PathCostBreakdown soft = evaluate_path_cost(
      pkg.samples, q_neutral, policy, weights, kin, task.left, &guards,
      &sample_ends);
  soft.task_tcp_dz_m = task_stages_tcp_dz_m(
      kin.fk_pos(task.q, task.frame).z(), task.stages);
  const double pitch_cap =
      policy.torso_pitch_max_rad > 0.0 ? policy.torso_pitch_max_rad : 1e9;
  const PathQualityMetrics quality = evaluate_path_quality(
      pkg.samples, task.q, task.left, policy, soft, pitch_cap, &sample_ends);
  if (quality.severe_foldback) {
    out.reason = "quality_rejected";
    out.total_ms = std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - t0)
                       .count();
    return out;
  }
  const std::size_t prep_idx =
      boundaries.empty() ? samples.size() / 3
                         : std::min(boundaries.front().sample_index,
                                    samples.size() - 1);
  const auto z_rep = prep_only ? check_prep_z_squat_shape(task, pkg, kin, prep_idx)
                              : check_z_squat_shape(task, pkg, kin, prep_idx);
  if (z_rep.checked && !z_rep.ok) {
    out.reason = std::string("z_squat:") + z_rep.detail;
    out.total_ms = std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - t0)
                       .count();
    return out;
  }
  if (deadline != nullptr && std::chrono::steady_clock::now() > *deadline) {
    out.ok = false;
    out.reason = "deadline";
    out.deadline_hit = true;
    out.total_ms = std::chrono::duration<double, std::milli>(
                       std::chrono::steady_clock::now() - t0)
                       .count();
    return out;
  }

  out.ok = true;
  out.reason = "unified_multistage_v2";
  out.package = std::move(pkg);
  out.certificate = cert;
  out.package.certificate.passed = true;
  out.task_digest = out.package.task_digest;
  out.model_digest = out.package.model_digest;
  out.limits_digest = out.package.limits_digest;
  out.generation = task.generation;
  out.tcp_worst_m = cert.worst_tcp_endpoint_m;
  out.min_hard_margin_rad = cert.min_joint_margin_rad;
  out.min_work_margin_rad = cert.min_work_margin_rad;
  out.duration_s = out.package.time_law.duration_s;
  out.software_limited = out.package.time_law.software_limited;
  out.body_dz_m = soft.body_dz_m;
  out.total_ms = std::chrono::duration<double, std::milli>(
                     std::chrono::steady_clock::now() - t0)
                     .count();
  return out;
}

FastPlanResult time_and_certify_joint_path(
    const Kinematics& kin, const WholeBodyGuards& guards, const MotionTask& task,
    const MotionConstraintPolicy& policy, const TrajectoryCostWeights& weights,
    const JointCurve& samples, const std::vector<StageBoundary>& boundaries,
    const CollisionSpec* collision, double deadline_ms, TimeLawProfile profile) {
  return time_and_certify_joint_path_impl(kin, guards, task, policy, weights,
                                         samples, boundaries, collision,
                                         deadline_ms, profile, false);
}

FastPlanResult plan_fixed_waist_endpoint(
    const Kinematics& kin, const WholeBodyGuards& guards, const MotionTask& task,
    const MotionConstraintPolicy& policy, const TrajectoryCostWeights& weights,
    double deadline_ms, const CollisionSpec* collision) {
  FastPlanResult result;
  result.reason = "fixed_waist_no_pose";
  if (deadline_ms == 0.0) return result;
  const auto start = std::chrono::steady_clock::now();
  const WristFoldSpec* wrist_limit = collision != nullptr && collision->enable &&
      !collision->pairs.empty() ? &collision->wrist : nullptr;
  Vec18 endpoint;
  if (!solve_fixed_waist_endpoint(kin, task, policy, &endpoint, wrist_limit)) return result;

  // Each arm joint makes one move from its measured value to the target
  // branch. Shape-preserving interpolation keeps that direction at send rate.
  const auto& goal = task.stages.front();
  const double distance = (goal.position - kin.fk_pos(task.q, task.frame)).norm();
  const int intervals = std::max(8, static_cast<int>(std::ceil(distance / 0.012)));
  JointCurve curve;
  curve.reserve(intervals + 1);
  for (int i = 0; i <= intervals; ++i) {
    curve.push_back(task.q + (static_cast<double>(i) / intervals) * (endpoint - task.q));
  }
  MotionTask fixed = task;
  fixed.waist_locked = true;
  StageBoundary end;
  end.sample_index = curve.size() - 1;
  end.stage_id = goal.stage_id;
  end.stop_required = true;
  end.position_tol_m = goal.position_tol_m;
  end.orientation_tol_rad = goal.orientation_tol_rad;
  end.has_orientation = goal.has_orientation;
  const double elapsed_ms = std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - start).count();
  const double budget = deadline_ms < 0.0 ? -1.0 : std::max(0.0, deadline_ms - elapsed_ms);
  // The certificate checks these control points and the actual send samples.
  result = time_and_certify_joint_path(
      kin, guards, fixed, policy, weights, curve, {end}, collision, budget,
      TimeLawProfile::LinearJointStop);
  if (result.ok) {
    result.candidate_digest = "endpoint_posture=fixed_waist";
    result.package.quality_report = result.candidate_digest;
  }
  return result;
}

FastPlanResult plan_grasp_posture(const Kinematics& kin, const WholeBodyGuards& guards,
                                 const MotionTask& task,
                                 const MotionConstraintPolicy& policy,
                                 const TrajectoryCostWeights& weights, bool vertical,
                                 double deadline_ms, const CollisionSpec* collision) {
  using Clock = std::chrono::steady_clock;
  const auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(
      std::chrono::duration<double, std::milli>(deadline_ms));
  const auto budget_left = [&] {
    return std::chrono::duration<double, std::milli>(deadline - Clock::now()).count();
  };
  const auto& goal = task.stages.front();
  const Vec3 start = kin.fk_pos(task.q, task.frame);
  const Vec3 body_start = kin.fk_pos(task.q, "Body_Link");
  const Vec3 delta = goal.position - start;
  const Vec3 direction = delta.normalized();
  const int intervals = std::max(8, static_cast<int>(std::ceil(delta.norm() / 0.012)));
  StageBoundary end;
  end.sample_index = intervals;
  end.stage_id = goal.stage_id;
  end.stop_required = true;
  end.position_tol_m = goal.position_tol_m;
  end.orientation_tol_rad = goal.orientation_tol_rad;
  end.has_orientation = goal.has_orientation;

  FastPlanResult last;
  last.reason = "grasp_posture_no_pose";
  const double yaw0 = task.q[kIdxYaw];
  const double yaw_inward = std::copysign(std::max(0.0, std::abs(yaw0) - deg_to_rad(5.0)), yaw0);
  for (double yaw : {yaw0, yaw_inward}) {
    const auto poses = search_grasp_postures(kin, task, policy, vertical, yaw, deadline);
    for (const auto& pose : poses) {
      if (budget_left() <= 0.0) return last;
      JointCurve curve;
      curve.reserve(intervals + 1);
      double progress = 0.0;
      for (int i = 0; i <= intervals; ++i) {
        const Vec18 q = task.q + (static_cast<double>(i) / intervals) * (pose - task.q);
        const Vec3 hand = kin.fk_pos(q, task.frame) - start;
        const Vec3 body = kin.fk_pos(q, "Body_Link") - body_start;
        const double forward = direction.dot(hand);
        // Keep moving toward the endpoint. A descent stays inside a 35 mm
        // horizontal working area; the path is not required to be a line.
        if (forward < progress - 0.003 || std::abs(body.x()) > 0.060 ||
            start.z() + hand.z() < goal.position.z() - goal.position_tol_m ||
            (vertical && hand.head<2>().norm() > 0.035)) break;
        progress = std::max(progress, forward);
        curve.push_back(q);
      }
      if (curve.size() != static_cast<std::size_t>(intervals + 1)) continue;
      last = time_and_certify_joint_path_impl(kin, guards, task, policy, weights,
          curve, {end}, collision, budget_left(), TimeLawProfile::Default, true);
      if (last.ok) {
        last.candidate_digest = vertical ? "grasp_posture=descent" : "grasp_posture=approach";
        last.package.quality_report = last.candidate_digest;
        return last;
      }
    }
    if (yaw_inward == yaw0) break;
  }
  return last;
}

FastPlanResult plan_single_squat_approach(
    const Kinematics& kin, const WholeBodyGuards& guards, const MotionTask& task,
    const MotionConstraintPolicy& policy, const TrajectoryCostWeights& weights,
    double deadline_ms, const CollisionSpec* collision, bool full_yaw_span,
    SquatApproachHistory* history) {
  using Clock = std::chrono::steady_clock;
  const auto start = Clock::now();
  const auto deadline = start + std::chrono::duration_cast<Clock::duration>(
                                    std::chrono::duration<double, std::milli>(deadline_ms));
  const auto budget_left = [&] {
    return std::max(0.0, std::chrono::duration<double, std::milli>(
                             deadline - Clock::now()).count());
  };
  FastPlanResult result;
  result.reason = "single_approach_no_pose";
  const auto& goal = task.stages.front();
  const double body_z0 = kin.fk_pos(task.q, "Body_Link").z();
  const auto start_pose = kin.fk(task.q, task.frame);
  const Vec3 hand_delta = goal.position - start_pose.col(3).head<3>();
  const double distance = hand_delta.norm();
  const int intervals = std::max(8, static_cast<int>(std::ceil(distance / 0.012)));
  // Leave room in the 15 s cycle for the two short movements and planning.
  // This is a preference: keep a certified plan as fallback.
  constexpr double kApproachTimeTargetS = 9.5;
  double best_coarse_duration_s = 0.0;
  const Vec18 speed_limits = policy.dq_max.cwiseMax(1e-6);
  const bool rising = hand_delta.z() > 0.08;
  const bool reorienting = rising && goal.has_orientation &&
      ori_error_xyzw(goal.quat, rot_to_quat_xyzw(start_pose.block<3, 3>(0, 0)))
          .norm() > goal.orientation_tol_rad;
  const int arm = task.left ? kSliceLeft.begin : kSliceRight.begin;
  const double pitch0 = task.q.head<3>().sum();
  const double toward_upright = pitch0 >= 0.0 ? -1.0 : 1.0;
  const double descent_offsets[] = {0.0, -4.0, -8.0, -12.0, -16.0, -20.0, -24.0,
                                    4.0, 8.0, 12.0, 16.0, 20.0};
  const double rise_magnitudes[] = {0.0, 4.0, 8.0, 12.0, 16.0, 20.0, 24.0,
                                    -4.0, -8.0, -12.0, -16.0, -20.0};
  double offsets[12];
  for (int i = 0; i < 12; ++i) {
    offsets[i] = rising ? rise_magnitudes[i] * toward_upright : descent_offsets[i];
  }
  int pitch_trials = 0;
  int pose_trials = 0;
  int certify_trials = 0;
  double pose_search_ms = 0.0;
  double time_cert_ms = 0.0;
  double reuse_trial_ms = 0.0;
  double selected_pitch_deg = 0.0;
  double start_delta_rad = -1.0;
  const char* reuse = "disabled";
  std::string reuse_reason = "none";
  uint64_t reference_gen = 0;
  double reference_s = 0.0;
  const auto elapsed_ms = [](Clock::time_point since) {
    return std::chrono::duration<double, std::milli>(Clock::now() - since).count();
  };
  const auto try_pose = [&](const Vec18& end_pose, double* coarse_duration_s,
                            double budget_cap_ms) {
    ++pose_trials;
    const Vec18 delta = end_pose - task.q;
    JointCurve samples;
    samples.reserve(intervals + 1);
    for (int i = 0; i <= intervals; ++i) {
      const double progress = static_cast<double>(i) / intervals;
      samples.push_back(task.q + progress * delta);
    }
    advance_early_squat(kin, body_z0, samples);
    const double chord_time = intervals *
        (samples[1] - samples[0]).cwiseAbs().cwiseQuotient(speed_limits).maxCoeff();
    const double travel_time = delta.cwiseAbs().cwiseQuotient(speed_limits).maxCoeff();
    const bool uneven_progress = chord_time > 1.25 * travel_time;
    FastPlanResult plan;
    if (rising && result.ok && travel_time >= best_coarse_duration_s) {
      plan.reason = "travel_lower_bound";
      return plan;
    }
    StageBoundary end;
    end.sample_index = samples.size() - 1;
    end.stage_id = goal.stage_id;
    end.stop_required = true;
    end.position_tol_m = goal.position_tol_m;
    end.orientation_tol_rad = goal.orientation_tol_rad;
    end.has_orientation = goal.has_orientation;
    TrajectoryPackage shape;
    shape.start_q = task.q;
    shape.samples = samples;
    if (!check_prep_z_squat_shape(task, shape, kin, end.sample_index).ok) {
      plan.reason = "prep_squat_shape";
      return plan;
    }
    if (collision != nullptr &&
        !curve_samples_clear(samples, kin, *collision, nullptr, nullptr, &plan.reason)) {
      return plan;
    }
    const auto certify_start = Clock::now();
    ++certify_trials;
    plan = time_and_certify_joint_path_impl(
        kin, guards, task, policy, weights, samples, {end}, collision,
        std::min(budget_left(), budget_cap_ms), TimeLawProfile::Default, true,
        uneven_progress ? coarse_duration_s : nullptr);
    time_cert_ms += elapsed_ms(certify_start);
    if (!uneven_progress) *coarse_duration_s = plan.duration_s;
    return plan;
  };
  const auto set_selected = [&](FastPlanResult plan, double offset, double coarse_s) {
    best_coarse_duration_s = rising ? plan.duration_s : coarse_s;
    selected_pitch_deg = offset;
    plan.candidate_digest = rising
        ? (offset == 0.0 ? "single_approach=z_unfold" : "single_approach=z_unfold_and_pitch")
        : (offset == 0.0 ? "single_approach=z_fold" : "single_approach=z_fold_and_pitch");
    if (full_yaw_span) plan.candidate_digest += " yaw_to_target=1";
    plan.package.quality_report = plan.candidate_digest;
    result = std::move(plan);
  };
  const auto finish = [&]() {
    std::ostringstream diag;
    const double yaw_peak = result.ok
        ? std::abs(result.package.samples.back()[kIdxYaw] - task.q[kIdxYaw]) : 0.0;
    diag << "left=" << task.left << " reuse=" << reuse << " reuse_why=" << reuse_reason
         << " ref_gen=" << reference_gen << " ref_exec_s=" << reference_s
         << " target_xyz=" << goal.position.x() << ',' << goal.position.y() << ',' << goal.position.z()
         << " start_delta_rad=" << start_delta_rad
         << " pitch_trials=" << pitch_trials << " pose_trials=" << pose_trials
         << " certify_trials=" << certify_trials << " search_ms=" << pose_search_ms
         << " reuse_trial_ms=" << reuse_trial_ms
         << " time_cert_total_ms=" << time_cert_ms << " pitch_deg=" << selected_pitch_deg
         << " rank_s=" << best_coarse_duration_s << " exec_s=" << result.duration_s
         << " yaw_peak_deg=" << yaw_peak * 180.0 / kPi
         << " body_dz_m=" << result.body_dz_m
         << " end=" << (!result.ok ? result.reason :
                         pitch_trials == 0 ? "reused" :
                         best_coarse_duration_s <= kApproachTimeTargetS ? "target" :
                         budget_left() <= 0.0 ? "budget" : "exhausted");
    result.approach_diag = diag.str();
    result.total_ms = elapsed_ms(start);
    return std::move(result);
  };
  SquatApproachHistory::Entry* prior = nullptr;
  uint64_t task_key = 0;
  uint64_t limits_key = 0;
  const bool history_enabled = history != nullptr && !rising && !full_yaw_span &&
      !task.dq_known && !task.model_digest.empty();
  if (history_enabled) {
    MotionTask identity = task;
    identity.generation = 0;
    task_key = motion_task_digest(identity);
    limits_key = limits_digest_of(policy);
    reuse = "miss";
    for (auto& entry : history->entries) {
      if (entry.duration_s <= 0.0 || entry.task_key != task_key ||
          entry.limits_key != limits_key) continue;
      const double delta = (entry.start - task.q).cwiseAbs().maxCoeff();
      if (prior == nullptr || delta < start_delta_rad) {
        prior = &entry;
        start_delta_rad = delta;
      }
    }
    if (prior != nullptr) {
      reference_gen = prior->generation;
      reference_s = prior->duration_s;
      constexpr double kRepeatStartRad = 0.001;
      constexpr double kRepeatBudgetMs = 100.0;
      if (start_delta_rad > kRepeatStartRad) {
        reuse_reason = "start_changed";
      } else if (budget_left() < 2.0 * kRepeatBudgetMs) {
        reuse_reason = "budget";
      } else {
        reuse = "fallback";
        Vec18 endpoint = prior->endpoint;
        const int idle_arm = task.left ? kSliceRight.begin : kSliceLeft.begin;
        endpoint.segment<7>(idle_arm) = task.q.segment<7>(idle_arm);
        const double old_yaw = prior->endpoint[kIdxYaw] - prior->start[kIdxYaw];
        endpoint[kIdxYaw] = task.q[kIdxYaw] + old_yaw;
        double coarse_s = 0.0;
        const auto reuse_start = Clock::now();
        auto plan = try_pose(endpoint, &coarse_s, kRepeatBudgetMs);
        reuse_trial_ms = elapsed_ms(reuse_start);
        const auto send_ticks = [](double duration_s) {
          return std::ceil(duration_s / 0.004);
        };
        if (plan.ok && send_ticks(plan.duration_s) <= send_ticks(prior->duration_s)) {
          reuse = "hit";
          set_selected(std::move(plan), prior->pitch_offset_deg, coarse_s);
          return finish();
        }
        reuse_reason = plan.ok ? "duration_regression" : plan.reason.substr(0, plan.reason.find_first_of(": "));
      }
    }
  }
  const auto sample_poses = [&](double offset) {
    ++pitch_trials;
    const auto search_start = Clock::now();
    auto poses = search_single_approach_poses(
        kin, task, policy, deg_to_rad(offset), deadline, full_yaw_span);
    pose_search_ms += elapsed_ms(search_start);
    return poses;
  };
  JointCurve next_poses;
  bool sampled_next_pitch = false;
  for (int i = 0; i < 12; ++i) {
    if (budget_left() <= 0.0) break;
    auto poses = i == 1 && sampled_next_pitch ? std::move(next_poses)
                                               : sample_poses(offsets[i]);
    if (i == 0 && reorienting && !poses.empty()) {
      const Vec18& first = poses.front();
      const double j1 = std::abs(first[arm] - task.q[arm]);
      const double shoulder_pitch = std::abs(first[arm + 1] - task.q[arm + 1]);
      const double elbow = std::abs(first[arm + 3] - task.q[arm + 3]);
      if (first[arm + 1] * task.q[arm + 1] > 0.0 &&
          j1 > std::max(shoulder_pitch, elbow)) {
        // The unfold reaches the target chiefly by turning the shoulder.
        // At the next pitch, compare against the other shoulder branch
        // before committing to this one. Keep the unfold if neither certifies.
        next_poses = sample_poses(offsets[1]);
        sampled_next_pitch = true;
        const auto shorter_branch = [&](const Vec18& q) {
          return q[arm + 1] * task.q[arm + 1] < 0.0 &&
                 std::abs(q[arm] - task.q[arm]) < j1;
        };
        if (std::any_of(next_poses.begin(), next_poses.end(), shorter_branch)) {
          std::stable_partition(next_poses.begin(), next_poses.end(), shorter_branch);
          poses.swap(next_poses);
          std::swap(offsets[0], offsets[1]);
        }
      }
    }
    const double offset = offsets[i];
    for (const Vec18& end_pose : poses) {
      if (budget_left() <= 0.0) break;
      double coarse_duration_s = 0.0;
      auto plan = try_pose(end_pose, &coarse_duration_s, budget_left());
      if (!plan.ok) {
        if (!result.ok && plan.reason != "prep_squat_shape") result.reason = plan.reason;
        continue;
      }
      const double rank_s = rising ? plan.duration_s : coarse_duration_s;
      if (!result.ok || rank_s < best_coarse_duration_s) {
        set_selected(std::move(plan), offset, coarse_duration_s);
      }
      break;
    }
    if (result.ok && best_coarse_duration_s <= kApproachTimeTargetS) break;
  }
  if (history_enabled && result.ok) {
    if (prior == nullptr || reuse_reason == "start_changed") {
      prior = &history->entries[history->next];
      history->next = (history->next + 1) % history->entries.size();
    }
    *prior = {task_key, limits_key, task.generation, task.q, result.package.samples.back(),
              selected_pitch_deg, result.duration_s};
  }
  return finish();
}

FastPlanResult plan_two_stage_prep_lin(
    const Kinematics& kin, const WholeBodyGuards& guards, const MotionTask& task,
    const RobotState& state, const MotionConstraintPolicy& policy,
    const TrajectoryCostWeights& weights, double deadline_ms,
    const CollisionSpec* collision) {
  FastPlanResult fail;
  if (deadline_ms == 0.0) {
    fail.reason = "deadline";
    fail.deadline_hit = true;
    return fail;
  }
  if (task.waist_locked) {
    fail.reason = "waist_locked_incompatible";
    return fail;
  }
  if (!is_two_stage_prep_lin(task)) {
    fail.reason = "not_two_stage_prep_lin";
    return fail;
  }
  // Path, segment solves, and the joined shape check share one measured start.
  MotionTask planned = task;
  if (state.q.allFinite()) {
    planned.q = state.q;
    if (state.dq_known) {
      planned.dq = state.dq;
      planned.dq_known = true;
    }
  }
  if (yaw_start_outside_task_box(planned.q, policy)) {
    fail.reason = "yaw_start_outside_task_box";
    return fail;
  }
  const MotionConstraintPolicy handoff = yaw_handoff_policy(policy);
  const int inward_sign = yaw_handoff_inward_sign(planned.q[kIdxYaw], handoff);
  if (inward_sign != 0 && planned.j4_action_dir.active &&
      inward_sign != planned.j4_action_dir.waist_yaw_sign) {
    fail.reason = "yaw_handoff_direction_conflict";
    return fail;
  }
  const MotionConstraintPolicy prep_geometry = yaw_prep_geometry_policy(
      policy, handoff, planned.q[kIdxYaw], inward_sign);

  struct PathAttempt {
    bool lock = false;
    bool prebuilt = false;
    bool have_dir = false;
    bool have_seed = false;
    WaistZPath path;
    Vec18 q_prep = Vec18::Zero();
    JointCurve lin_coarse;
    int coarse_cands = 0;
    int coarse_steps = 0;
    int waist_sign = 0;
    int elbow_sign = 1;
    double prep_share = kZSquatPrepShare;
    double tip_share = kZSquatTipShare;
    double pitch_delta = 0.0;
  };
  const auto t0 = std::chrono::steady_clock::now();
  std::chrono::steady_clock::time_point deadline_tp;
  const std::chrono::steady_clock::time_point* deadline = nullptr;
  if (deadline_ms > 0.0) {
    deadline_tp = t0 + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                           std::chrono::duration<double, std::milli>(deadline_ms));
    deadline = &deadline_tp;
  }
  double coarse_ms = 0.0;
  double prep_ms = 0.0;
  double lin_ms = 0.0;
  int coarse_cands = 0;
  int coarse_steps = 0;
  std::string phase = "enter";
  JointCurve coarse_samples;
  auto reversal = [&](const JointCurve& samples, double* waist_deg, double* elbow_deg) {
    *waist_deg = 0.0;
    *elbow_deg = 0.0;
    if (samples.size() < 2) {
      return;
    }
    const int elbow = elbow_joint_index(planned.left);
    auto cum = [&](int joint) {
      double back = 0.0;
      const double net = samples.back()[joint] - samples.front()[joint];
      const double dir = net > 1e-6 ? 1.0 : (net < -1e-6 ? -1.0 : 0.0);
      if (dir == 0.0) {
        double peak = 0.0;
        for (const auto& q : samples) {
          peak = std::max(peak, std::abs(q[joint] - samples.front()[joint]));
        }
        return peak;
      }
      for (std::size_t i = 1; i < samples.size(); ++i) {
        const double step = dir * (samples[i][joint] - samples[i - 1][joint]);
        if (step < 0.0) {
          back += -step;
        }
      }
      return back;
    };
    *waist_deg = cum(kIdxYaw) * 180.0 / kPi;
    *elbow_deg = cum(elbow) * 180.0 / kPi;
  };
  auto emit = [&](const FastPlanResult& r, const char* ph, std::size_t seam_node,
                  std::size_t seam_send, const JointCurve& densified,
                  const JointCurve& joined_samples, const JointCurve& sent) {
    const double wall = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t0)
                            .count();
    double cw = 0, ce = 0, dw = 0, de = 0, jw = 0, je = 0, sw = 0, se = 0;
    reversal(coarse_samples, &cw, &ce);
    reversal(densified, &dw, &de);
    reversal(joined_samples, &jw, &je);
    reversal(sent, &sw, &se);
    std::fprintf(
        stderr,
        "prep_lin phase=%s ok=%d wall_ms=%.1f coarse_ms=%.1f prep_ms=%.1f "
        "lin_ms=%.1f den_ms=%.1f law_ms=%.1f cert_ms=%.1f cands=%d ik=%d qp=%d "
        "n=%zu seam_node=%zu seam_send=%zu reason=%s "
        "j4_back_deg coarse=%.4f/%.4f den=%.4f/%.4f join=%.4f/%.4f "
        "send=%.4f/%.4f\n",
        ph, r.ok ? 1 : 0, wall, coarse_ms, prep_ms, lin_ms, r.densify_ms,
        r.time_law_ms, r.certify_ms, coarse_cands, coarse_steps + r.iterations,
        r.iterations, r.package.samples.size(), seam_node, seam_send,
        r.reason.c_str(), cw, ce, dw, de, jw, je, sw, se);
  };
  auto budget_left = [&]() {
    if (deadline_ms < 0.0) {
      return 1.0e12;
    }
    const double elapsed = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - t0)
                               .count();
    return std::max(0.0, deadline_ms - elapsed);
  };

  if (squat_shape_required(planned, kin)) {
    if (budget_left() <= 0.0) {
      fail.reason = "deadline";
      fail.deadline_hit = true;
      fail.total_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0)
                          .count();
      emit(fail, "coarse", 0, 0, {}, {}, {});
      return fail;
    }
    const auto t_coarse = std::chrono::steady_clock::now();
    phase = "coarse";
    CoupledSeamProposal seam =
        search_coupled_prep_tip_seam(kin, planned, handoff, deadline);
    coarse_ms = std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t_coarse)
                    .count();
    coarse_cands = seam.candidates;
    coarse_steps = seam.ik_steps;
    if (!seam.ok || seam.options.empty()) {
      fail.ok = false;
      fail.reason = seam.why.empty() ? "coupled_seam:hand_unreachable" : seam.why;
      if (fail.reason.find("no_waist_pose") != std::string::npos) {
        fail.reason = "z_waist_path:" + fail.reason;
      }
      fail.deadline_hit = fail.reason.find("deadline") != std::string::npos;
      fail.total_ms = std::chrono::duration<double, std::milli>(
                          std::chrono::steady_clock::now() - t0)
                          .count();
      emit(fail, "coarse", 0, 0, {}, {}, {});
      return fail;
    }
    coarse_samples.push_back(planned.q);
    coarse_samples.insert(coarse_samples.end(), seam.lin_coarse.begin(),
                          seam.lin_coarse.end());
    Vec18 work_lo;
    Vec18 work_hi;
    Vec18 rec_lo;
    Vec18 rec_hi;
    joint_effective_work_limits(planned.q, policy, work_lo, work_hi);
    joint_effective_recovery_limits(planned.q, policy, rec_lo, rec_hi);
    struct GeomCand {
      SeamOption opt;
      FastPlanResult prep;
      FastPlanResult lin;
      double score = 1.0e9;
      double wrist_excess_rad = 0.0;
      double placement_travel_cost_rad = 0.0;
      double yaw_margin_rad = 0.0;
      double work_margin_rad = 0.0;
      PlacementEntrySpeed entry;
    };
    const double action_z0 = kin.fk_pos(planned.q, "Body_Link").z();
    const double action_tcp0 = kin.fk_pos(planned.q, planned.frame).z();
    const double action_need =
        std::max(0.04, std::abs(task_stages_tcp_dz_m(action_tcp0, planned.stages)));
    const double prep_drop_floor = kZSquatPrepShare * action_need;
    const double tip_drop_floor = kZSquatTipShare * action_need;
    const double yaw_lo = std::max(work_lo[kIdxYaw], rec_lo[kIdxYaw]);
    const double yaw_hi = std::min(work_hi[kIdxYaw], rec_hi[kIdxYaw]);
    auto stamp_drop_floor = [](WaistZPath* path, double z0, double floor_m) {
      path->body_z0_m = z0;
      path->min_endpoint_drop_m = floor_m;
    };
    std::vector<GeomCand> geoms;
    std::string nearest = "segmented_no_attempt";
    const int j6 = planned.left ? 16 : 9;
    const int j7 = planned.left ? 17 : 10;
    const bool rank_placement_travel = is_level_prep_lin(planned);
    const bool rank_placement_entry = rank_placement_travel &&
        planned.stages.front().stop == StageStop::Continuous &&
        !planned.stages.front().wait_for_external_ack;
    const auto join_candidate = [&](const GeomCand& g,
                                    double remaining_ms) -> FastPlanResult {
      MotionTask full_task = planned;
      full_task.j4_action_dir = make_j4_action_dir(
          planned.q, planned.left, g.opt.waist_yaw_sign, g.opt.elbow_sign);
      FastPlanResult joined;
      std::string join_why;
      phase = "join";
      if (!join_prep_lin_packages(g.prep.package, g.lin.package, full_task, policy,
                                  handoff, weights, kin, guards, collision,
                                  remaining_ms, &joined,
                                  &join_why)) {
        nearest = join_why.empty() ? "join" : join_why;
        fail.time_law_ms = joined.time_law_ms;
        fail.certify_ms = joined.certify_ms;
        return joined;
      }
      joined.iterations = g.prep.iterations + g.lin.iterations;
      joined.optimize_ms = coarse_ms + prep_ms + lin_ms;
      joined.seed_ik_ms = g.prep.seed_ik_ms + g.lin.seed_ik_ms;
      joined.sqp_ms = g.prep.sqp_ms + g.lin.sqp_ms;
      joined.densify_ms = g.prep.densify_ms + g.lin.densify_ms;
      joined.main_attempt_count = std::max(g.prep.main_attempt_count,
                                           g.lin.main_attempt_count);
      joined.retry_count = std::max(g.prep.retry_count, g.lin.retry_count);
      joined.total_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t0)
                            .count();
      std::ostringstream rep;
      rep << "planner=unified_multistage_v2 segmented=1"
          << " z_lock=1"
          << " j4_waist_sign=" << g.opt.waist_yaw_sign
          << " j4_elbow_sign=" << g.opt.elbow_sign
          << " yaw_handoff_limit_deg=" << handoff.yaw_abs_max_rad * 180.0 / kPi
          << " coarse_ms=" << coarse_ms << " prep_ms=" << prep_ms
          << " lin_ms=" << lin_ms << " law_ms=" << joined.time_law_ms
          << " cert_ms=" << joined.certify_ms
          << " wall_ms=" << joined.total_ms;
      if (rank_placement_travel) {
        rep << " candidate_placement_travel_cost_deg="
            << g.placement_travel_cost_rad * 180.0 / kPi;
        if (rank_placement_entry) {
          rep << " prep_entry_cap_mm_s=" << 1000.0 * g.entry.prep_floor_m_s
              << " lin_entry_target_mm_s=" << 1000.0 * g.entry.lin_target_m_s;
        }
      }
      rep << " | prep=" << g.prep.report << " | lin=" << g.lin.report;
      joined.report = rep.str();
      joined.candidate_digest = g.prep.candidate_digest + " | lin:" +
                                g.lin.candidate_digest +
                                " yaw_handoff_limit_deg=" +
                                std::to_string(handoff.yaw_abs_max_rad * 180.0 / kPi) +
                                joined.candidate_digest;
      if (g.opt.preferred_placement) {
        joined.candidate_digest += " placement_reference=left_like";
      }
      phase = "ok";
      emit(joined, "ok", g.prep.package.samples.size() - 1, 0, {},
           joined.package.samples, {});
      return joined;
    };
    const bool vertical_grasp = is_vertical_prep_lin_grasp(planned);
    if (vertical_grasp) {
      // Keep the shoulder direction of the shortest coarse left-grasp
      // candidate. Rank nearby postures in that direction by joint speed.
      const int arm = planned.left ? kSliceLeft.begin : kSliceRight.begin;
      const double preferred_turn = seam.options.front().q_prep[arm] - planned.q[arm];
      const auto different_turn = [&](const SeamOption& opt) {
        return (opt.q_prep[arm] - planned.q[arm]) * preferred_turn < 0.0;
      };
      const Vec18 speed = policy.dq_max.cwiseMax(1e-6);
      auto approach = [&](const SeamOption& opt) {
        return (opt.q_prep - planned.q).cwiseQuotient(speed).squaredNorm();
      };
      std::stable_sort(seam.options.begin(), seam.options.end(),
                       [&](const SeamOption& a, const SeamOption& b) {
                         if (planned.left && different_turn(a) != different_turn(b)) {
                           return !different_turn(a);
                         }
                         return approach(a) < approach(b);
                       });
    }
    for (const SeamOption& opt : seam.options) {
      const double remaining_ms = budget_left();
      if (remaining_ms <= 0.0) {
        nearest = nearest == "segmented_no_attempt" ? "deadline" : "deadline:" + nearest;
        break;
      }
      // A tight budget cannot pay for both a placement trial and the usual
      // certified alternative. Preserve the usual search in that case.
      constexpr double kMinReferenceTimeMs = 200.0;
      if (opt.preferred_placement && remaining_ms < kMinReferenceTimeMs) {
        continue;
      }
      const auto candidate_start = std::chrono::steady_clock::now();
      const double reference_budget = opt.preferred_placement
          ? 0.45 * remaining_ms : 0.0;
      const auto candidate_budget_left = [&]() {
        if (!opt.preferred_placement) {
          return budget_left();
        }
        const double used = std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - candidate_start).count();
        return std::clamp(reference_budget - used, 0.0, budget_left());
      };
      J4ActionDirection j4_dir =
          make_j4_action_dir(planned.q, planned.left, opt.waist_yaw_sign,
                             opt.elbow_sign);
      if (opt.j5_boxed) {
        const int arm = planned.left ? kSliceLeft.begin : kSliceRight.begin;
        j4_dir.arm_chord = true;
        j4_dir.q_chord_a[arm + 4] = opt.j5_lo;
        j4_dir.q_chord_b[arm + 4] = opt.j5_hi;
      }
      MotionTask prep_task = planned;
      prep_task.j4_action_dir = j4_dir;
      prep_task.stages.resize(1);
      prep_task.waist_locked = false;
      prep_task.torso_drop_frac = -1.0;
      prep_task.waist_z = opt.path;
      prep_task.waist_z.s0 = 0.0;
      prep_task.waist_z.s1 = opt.path.s_prep;
      prep_task.waist_z.gate_here = false;
      stamp_drop_floor(&prep_task.waist_z, action_z0, prep_drop_floor);
      prep_task.seed_knots.push_back(planned.q);
      Vec18 q_prep_seed = opt.q_prep;
      clamp_work_arm_chord(j4_dir, planned.left ? kSliceLeft.begin
                                                : kSliceRight.begin,
                           &q_prep_seed);
      prep_task.seed_knots.push_back(q_prep_seed);
      phase = "prep";
      const auto t_prep = std::chrono::steady_clock::now();
      RobotState prep_state;
      prep_state.q = prep_task.q;
      prep_state.dq = prep_task.dq;
      prep_state.dq_known = prep_task.dq_known;
      FastPlanResult prep =
          FastTrajectoryOptimizer(kin, &guards, collision)
              .plan_joint_samples(prep_task, prep_state, prep_geometry, weights,
                                  candidate_budget_left());
      prep_ms += std::chrono::duration<double, std::milli>(
                     std::chrono::steady_clock::now() - t_prep)
                     .count();
      if (!prep.ok || prep.package.samples.empty()) {
        nearest = prep.reason.empty() ? "prep_joint_path" : prep.reason;
        if (!opt.preferred_placement &&
            (prep.reason == "deadline" || prep.deadline_hit)) {
          nearest = "deadline:" + nearest;
          break;
        }
        continue;
      }
      if (candidate_budget_left() <= 0.0) {
        nearest = "deadline:" + nearest;
        continue;
      }
      advance_early_squat(kin, action_z0, prep.package.samples);
      const Vec18 q_prep = prep.package.samples.back();
      if (joint_violates_yaw_task_box(q_prep, handoff)) {
        nearest = "yaw_handoff_margin";
        continue;
      }
      MotionTask lin_task = planned;
      lin_task.j4_action_dir = j4_dir;
      if (j4_dir.arm_chord) {
        // LIN keeps the wrist PREP already reached. Moving it back here is
        // the small reversal after J5 has been held on the direct-tip chord.
        constexpr double kLinWristHold = 0.08;
        const int arm = planned.left ? kSliceLeft.begin : kSliceRight.begin;
        lin_task.j4_action_dir.chord_j6 = true;
        lin_task.j4_action_dir.chord_j7 = true;
        for (int rel : {5, 6}) {
          const int j = arm + rel;
          lin_task.j4_action_dir.q_chord_a[j] = q_prep[j] - kLinWristHold;
          lin_task.j4_action_dir.q_chord_b[j] = q_prep[j] + kLinWristHold;
        }
      }
      lin_task.q = q_prep;
      lin_task.stages.resize(1);
      lin_task.stages[0] = planned.stages[1];
      lin_task.waist_locked = false;
      lin_task.torso_drop_frac = -1.0;
      lin_task.waist_z = opt.path;
      lin_task.waist_z.s0 = opt.path.s_prep;
      lin_task.waist_z.s1 = 1.0;
      lin_task.waist_z.gate_here = false;
      stamp_drop_floor(&lin_task.waist_z, action_z0, tip_drop_floor);
      if (!opt.lin_coarse.empty()) {
        JointCurve seed = opt.lin_coarse;
        const Vec18 tip_keep = seed.back();
        const int nseed = static_cast<int>(seed.size());
        seed.front() = q_prep;
        for (int i = 1; i + 1 < nseed; ++i) {
          const double u =
              static_cast<double>(i) / static_cast<double>(nseed - 1);
          for (int j = 0; j < 3; ++j) {
            const double lo = std::max(work_lo[j], rec_lo[j]);
            const double hi = std::min(work_hi[j], rec_hi[j]);
            double v = (1.0 - u) * q_prep[j] + u * tip_keep[j];
            if (lo <= hi) {
              v = std::clamp(v, lo, hi);
            }
            seed[static_cast<std::size_t>(i)][j] = v;
          }
        }
        if (nseed > 1) {
          seed.back() = tip_keep;
        }
        auto continue_j4 = [&](int joint, int sign) {
          if (sign == 0 || seed.size() < 2) {
            return;
          }
          double prev = seed.front()[joint];
          for (std::size_t i = 1; i < seed.size(); ++i) {
            double& v = seed[i][joint];
            if (sign > 0) {
              v = std::max(v, prev);
            } else {
              v = std::min(v, prev);
            }
            prev = v;
          }
        };
        continue_j4(kIdxYaw, opt.waist_yaw_sign);
        continue_j4(elbow_joint_index(planned.left), opt.elbow_sign);
        for (int j = 0; j < 3; ++j) {
          lin_task.waist_z.q_prep[j] = q_prep[j];
          lin_task.waist_z.q_tip[j] = seed.back()[j];
        }
        lin_task.seed_knots = std::move(seed);
      }
      phase = "lin";
      const auto t_lin = std::chrono::steady_clock::now();
      RobotState lin_state;
      lin_state.q = lin_task.q;
      lin_state.dq = lin_task.dq;
      lin_state.dq_known = lin_task.dq_known;
      FastPlanResult lin =
          FastTrajectoryOptimizer(kin, &guards, collision)
              .plan_joint_samples(lin_task, lin_state, handoff, weights,
                                  candidate_budget_left());
      lin_ms += std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t_lin)
                    .count();
      if (!lin.ok || lin.package.samples.empty()) {
        nearest = lin.reason.empty() ? "lin_joint_path" : lin.reason;
        if (!opt.preferred_placement &&
            (lin.reason == "deadline" || lin.deadline_hit)) {
          nearest = "deadline:" + nearest;
          break;
        }
        continue;
      }
      const double seam_jump =
          (prep.package.samples.back() - lin.package.samples.front()).norm();
      if (seam_jump > 1e-3) {
        nearest = "seam_jump";
        continue;
      }
      JointCurve samples = prep.package.samples;
      if (lin.package.samples.size() > 1) {
        samples.insert(samples.end(), lin.package.samples.begin() + 1,
                       lin.package.samples.end());
      }
      bool boxed = true;
      for (const Vec18& q : samples) {
        if (joint_violates_effective_work_box(q, planned.q, policy) ||
            joint_violates_yaw_task_box(q, policy)) {
          boxed = false;
          break;
        }
      }
      if (!boxed) {
        nearest = "work_box";
        continue;
      }
      std::vector<StageBoundary> bounds(2);
      bounds[0].sample_index = prep.package.samples.size() - 1;
      bounds[1].sample_index = samples.size() - 1;
      const auto j4_rep = check_j4_action_direction(
          samples, planned.left, 2, &bounds, &j4_dir);
      if (!j4_rep.ok) {
        nearest = "j4_direction";
        continue;
      }
      TrajectoryPackage shape_pkg;
      shape_pkg.samples = samples;
      shape_pkg.start_q = planned.q;
      const ZSquatShapeReport shape = check_z_squat_shape(
          planned, shape_pkg, kin, bounds[0].sample_index);
      if (shape.checked && !shape.ok) {
        nearest = shape.detail.empty() ? "z_squat" : "z_squat:" + shape.detail;
        continue;
      }
      if (collision != nullptr &&
          (collision->enable || collision->wrist.enable)) {
        SelfCollision guard(kin, *collision);
        bool hit = false;
        const std::size_t step = std::max<std::size_t>(1, samples.size() / 8);
        for (std::size_t i = 0; i < samples.size(); i += step) {
          if (guard.measure(samples[i], 0.02).inside_stop) {
            hit = true;
            break;
          }
        }
        if (hit) {
          nearest = "self_collision";
          continue;
        }
      }
      GeomCand g;
      g.opt = opt;
      g.prep = std::move(prep);
      g.lin = std::move(lin);
      g.score = torso_pitch_excursion(planned.q,
                                      samples[bounds[0].sample_index],
                                      samples.back());
      double lo6 = 1e9, hi6 = -1e9, lo7 = 1e9, hi7 = -1e9;
      double yaw_room = 1.0e9;
      double work_room = 1.0e9;
      Eigen::Vector4d prev_arm = samples.front().segment<4>(j6 - 2);
      for (const Vec18& q : samples) {
        for (int j = 0; j < kNWaist; ++j) {
          work_room = std::min(
              work_room, std::min(q[j] - work_lo[j], work_hi[j] - q[j]));
        }
        lo6 = std::min(lo6, q[j6]);
        hi6 = std::max(hi6, q[j6]);
        lo7 = std::min(lo7, q[j7]);
        hi7 = std::max(hi7, q[j7]);
        if (rank_placement_travel) {
          const Eigen::Vector4d arm = q.segment<4>(j6 - 2);
          g.placement_travel_cost_rad += placement_travel_cost(arm - prev_arm);
          prev_arm = arm;
        }
        double room = 0.0;
        if (opt.waist_yaw_sign > 0) {
          room = yaw_hi - q[kIdxYaw];
        } else if (opt.waist_yaw_sign < 0) {
          room = q[kIdxYaw] - yaw_lo;
        } else {
          room = std::min(q[kIdxYaw] - yaw_lo, yaw_hi - q[kIdxYaw]);
        }
        yaw_room = std::min(yaw_room, room);
      }
      g.wrist_excess_rad = wrist_gate_excess_rad(hi6 - lo6, hi7 - lo7);
      g.yaw_margin_rad = yaw_room;
      g.work_margin_rad = work_room;
      if (rank_placement_entry) {
        g.entry = estimate_placement_entry_speed(
            samples, bounds.front().sample_index, kin, planned, policy.dq_max);
      }
      if (vertical_grasp || (opt.preferred_placement && !g.entry.limited())) {
        const double remaining = candidate_budget_left();
        if (remaining <= 0.0) {
          nearest = "deadline";
          continue;
        }
        auto joined = join_candidate(g, remaining);
        if (joined.ok) return joined;
      } else {
        geoms.push_back(std::move(g));
      }
    }
    double best_score = 1.0e9;
    for (const GeomCand& g : geoms) {
      best_score = std::min(best_score, g.score);
    }
    std::sort(geoms.begin(), geoms.end(),
              [&](const GeomCand& a, const GeomCand& b) {
                PostureRankKey ka;
                ka.posture_score = a.score;
                ka.wrist_excess_rad = a.wrist_excess_rad;
                ka.placement_travel_cost_rad = a.placement_travel_cost_rad;
                ka.yaw_margin_rad = a.yaw_margin_rad;
                ka.work_margin_rad = a.work_margin_rad;
                PostureRankKey kb;
                kb.posture_score = b.score;
                kb.wrist_excess_rad = b.wrist_excess_rad;
                kb.placement_travel_cost_rad = b.placement_travel_cost_rad;
                kb.yaw_margin_rad = b.yaw_margin_rad;
                kb.work_margin_rad = b.work_margin_rad;
                const double posture_window = best_score + kPostureQualityWindow;
                if (rank_placement_entry &&
                    a.score <= posture_window + 1e-12 &&
                    b.score <= posture_window + 1e-12 &&
                    a.wrist_excess_rad == b.wrist_excess_rad) {
                  if (a.entry.limited() != b.entry.limited()) {
                    return !a.entry.limited();
                  }
                  if (a.opt.preferred_placement != b.opt.preferred_placement) {
                    return a.opt.preferred_placement;
                  }
                }
                return posture_rank_better(ka, kb, best_score);
              });
    for (const GeomCand& g : geoms) {
      if (budget_left() <= 0.0) {
        if (nearest.find("deadline") == std::string::npos) nearest = "deadline";
        break;
      }
      auto joined = join_candidate(g, budget_left());
      if (joined.ok) return joined;
    }
    fail.ok = false;
    fail.reason = nearest;
    fail.deadline_hit = nearest.find("deadline") != std::string::npos;
    fail.total_ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - t0)
                        .count();
    emit(fail, phase.c_str(), 0, 0, {}, {}, {});
    return fail;
  }

  std::vector<PathAttempt> attempts;
  attempts.push_back(PathAttempt{});

  FastPlanResult last_fail;
  last_fail.reason = "segmented_no_attempt";
  for (const PathAttempt& attempt : attempts) {
    if (budget_left() <= 0.0) {
      last_fail.ok = false;
      last_fail.reason = "deadline";
      last_fail.deadline_hit = true;
      break;
    }
    WaistZPath path;
    std::string path_why;
    if (attempt.prebuilt) {
      path = attempt.path;
    } else if (attempt.lock) {
      if (!build_shared_z_waist_path(kin, planned, policy, attempt.prep_share,
                                     attempt.tip_share, attempt.pitch_delta,
                                     &path, &path_why) ||
          !path.active) {
        last_fail.ok = false;
        last_fail.reason =
            path_why.empty() ? "z_waist_path:height_unreachable" : path_why;
        if (last_fail.reason.find("unreachable") != std::string::npos) {
          break;
        }
        continue;
      }
    }

    bool any_dir = false;
    std::vector<std::pair<int, int>> dir_list;
    if (attempt.have_dir) {
      dir_list = {{attempt.waist_sign, attempt.elbow_sign}};
    } else if (planned.j4_action_dir.active) {
      dir_list = {{planned.j4_action_dir.waist_yaw_sign,
                   planned.j4_action_dir.elbow_sign}};
    } else {
      dir_list = j4_direction_trials();
    }
    if (inward_sign != 0) {
      dir_list.erase(std::remove_if(dir_list.begin(), dir_list.end(),
                                    [&](const auto& dir) {
                                      return dir.first != inward_sign;
                                    }),
                     dir_list.end());
    }
    FastPlanResult best_joined;
    double best_posture_score = 1.0e9;
    auto posture_score = [&](const FastPlanResult& r) -> double {
      if (!r.ok || r.package.samples.size() < 2) {
        return 1.0e9;
      }
      std::size_t prep_i =
          r.package.stage_boundaries.empty()
              ? r.package.samples.size() / 2
              : std::min(r.package.stage_boundaries.front().sample_index,
                         r.package.samples.size() - 1);
      return torso_pitch_excursion(planned.q, r.package.samples[prep_i],
                                   r.package.samples.back());
    };
    for (const auto& dir_try : dir_list) {
      if (budget_left() <= 0.0) {
        last_fail.ok = false;
        last_fail.reason = "deadline";
        last_fail.deadline_hit = true;
        break;
      }
      J4ActionDirection j4_dir =
          make_j4_action_dir(planned.q, planned.left, dir_try.first,
                             dir_try.second);
      if (attempt.have_seed && !attempt.lin_coarse.empty()) {
        stamp_arm_chord(&j4_dir, planned.q, attempt.lin_coarse.back());
      }
      MotionTask prep_task = planned;
      prep_task.j4_action_dir = j4_dir;
      prep_task.stages.resize(1);
      prep_task.waist_locked = false;
      prep_task.torso_drop_frac = -1.0;
      if (path.active) {
        prep_task.waist_z = path;
        prep_task.waist_z.s0 = 0.0;
        prep_task.waist_z.s1 = path.s_prep;
        prep_task.waist_z.gate_here = false;
      }
      if (attempt.have_seed) {
        prep_task.seed_knots.push_back(planned.q);
        Vec18 q_prep_seed = attempt.q_prep;
        clamp_work_arm_chord(j4_dir, planned.left ? kSliceLeft.begin
                                                  : kSliceRight.begin,
                             &q_prep_seed);
        prep_task.seed_knots.push_back(q_prep_seed);
      }
      phase = "prep";
      const auto t_prep = std::chrono::steady_clock::now();
      RobotState prep_state;
      prep_state.q = prep_task.q;
      prep_state.dq = prep_task.dq;
      prep_state.dq_known = prep_task.dq_known;
      const FastPlanResult prep =
          FastTrajectoryOptimizer(kin, &guards, collision)
              .plan_joint_samples(prep_task, prep_state, prep_geometry, weights,
                                  budget_left());
      prep_ms += std::chrono::duration<double, std::milli>(
                     std::chrono::steady_clock::now() - t_prep)
                     .count();
      if (!prep.ok || prep.package.samples.empty()) {
        last_fail = prep;
        last_fail.reason = prep.reason.empty() ? "prep_joint_path" : prep.reason;
        if (prep.reason == "deadline" || prep.deadline_hit) {
          break;
        }
        continue;
      }

      if (budget_left() <= 0.0) {
        last_fail.ok = false;
        last_fail.reason = "deadline";
        last_fail.deadline_hit = true;
        break;
      }
      const Vec18 q_prep = prep.package.samples.back();
      if (joint_violates_yaw_task_box(q_prep, handoff)) {
        last_fail.reason = "yaw_handoff_margin";
        continue;
      }
      MotionTask lin_task = planned;
      lin_task.j4_action_dir = j4_dir;
      lin_task.q = q_prep;
      lin_task.stages.resize(1);
      lin_task.stages[0] = planned.stages[1];
      lin_task.waist_locked = false;
      lin_task.torso_drop_frac = -1.0;
      if (path.active) {
        lin_task.waist_z = path;
        lin_task.waist_z.s0 = path.s_prep;
        lin_task.waist_z.s1 = 1.0;
        lin_task.waist_z.gate_here = false;
      }
      if (attempt.have_seed && !attempt.lin_coarse.empty()) {
        lin_task.seed_knots = attempt.lin_coarse;
        lin_task.seed_knots.front() = q_prep;
      }
      phase = "lin";
      const auto t_lin = std::chrono::steady_clock::now();
      RobotState lin_state;
      lin_state.q = lin_task.q;
      lin_state.dq = lin_task.dq;
      lin_state.dq_known = lin_task.dq_known;
      const FastPlanResult lin =
          FastTrajectoryOptimizer(kin, &guards, collision)
              .plan_joint_samples(lin_task, lin_state, handoff, weights,
                                  budget_left());
      lin_ms += std::chrono::duration<double, std::milli>(
                    std::chrono::steady_clock::now() - t_lin)
                    .count();
      if (!lin.ok || lin.package.samples.empty()) {
        last_fail = lin;
        last_fail.reason = lin.reason.empty() ? "lin_joint_path" : lin.reason;
        if (lin.reason == "deadline" || lin.deadline_hit) {
          break;
        }
        continue;
      }

      MotionTask full_task = planned;
      full_task.j4_action_dir = j4_dir;
      FastPlanResult joined;
      std::string join_why;
      phase = "join";
      if (!join_prep_lin_packages(prep.package, lin.package, full_task, policy,
                                  handoff, weights, kin, guards, collision,
                                  budget_left(), &joined,
                                  &join_why)) {
        last_fail.ok = false;
        last_fail.reason = join_why;
        last_fail.deadline_hit = join_why.find("deadline") != std::string::npos;
        last_fail.time_law_ms = joined.time_law_ms;
        last_fail.certify_ms = joined.certify_ms;
        last_fail.densify_ms = prep.densify_ms + lin.densify_ms;
        last_fail.iterations = prep.iterations + lin.iterations;
        if (join_why.rfind("z_squat:", 0) == 0 ||
            join_why.rfind("z_waist_path:", 0) == 0) {
          break;
        }
        if (budget_left() <= 0.0) {
          break;
        }
        continue;
      }
      any_dir = true;
      joined.iterations = prep.iterations + lin.iterations;
      joined.optimize_ms = coarse_ms + prep_ms + lin_ms;
      joined.seed_ik_ms = prep.seed_ik_ms + lin.seed_ik_ms;
      joined.sqp_ms = prep.sqp_ms + lin.sqp_ms;
      joined.densify_ms = prep.densify_ms + lin.densify_ms;
      joined.total_ms = std::chrono::duration<double, std::milli>(
                            std::chrono::steady_clock::now() - t0)
                            .count();
      std::ostringstream rep;
      rep << "planner=unified_multistage_v2 segmented=1"
          << " z_lock=" << (path.active ? 1 : 0)
          << " pitch_delta=" << attempt.pitch_delta
          << " j4_waist_sign=" << j4_dir.waist_yaw_sign
          << " j4_elbow_sign=" << j4_dir.elbow_sign
          << " yaw_handoff_limit_deg=" << handoff.yaw_abs_max_rad * 180.0 / kPi
          << " coarse_ms=" << coarse_ms << " prep_ms=" << prep_ms
          << " lin_ms=" << lin_ms << " law_ms=" << joined.time_law_ms
          << " cert_ms=" << joined.certify_ms
          << " wall_ms=" << joined.total_ms
          << " | prep=" << prep.report << " | lin=" << lin.report;
      joined.report = rep.str();
      joined.candidate_digest = prep.candidate_digest + " | lin:" +
                                lin.candidate_digest +
                                " yaw_handoff_limit_deg=" +
                                std::to_string(handoff.yaw_abs_max_rad * 180.0 / kPi) +
                                joined.candidate_digest;
      JointCurve densified = prep.package.samples;
      if (lin.package.samples.size() > 1) {
        densified.insert(densified.end(), lin.package.samples.begin() + 1,
                         lin.package.samples.end());
      }
      JointCurve sent;
      std::size_t seam_send = 0;
      if (joined.package.time_law.ok) {
        const double t_seam = time_at_sample_index(
            joined.package, prep.package.samples.size() - 1);
        std::size_t si = 0;
        double best_dt = 1e9;
        for (const auto& probe :
             trajectory_send_probe_grid(joined.package, 0.004)) {
          const double dt = std::abs(probe.curve_s - t_seam);
          if (dt < best_dt) {
            best_dt = dt;
            seam_send = si;
          }
          TrajectoryTimeSample sample;
          if (sample_trajectory_at(joined.package, probe.curve_s, &sample,
                                   false) &&
              sample.ok) {
            sent.push_back(sample.q);
          }
          ++si;
        }
      }
      if (budget_left() <= 0.0) {
        last_fail = joined;
        last_fail.ok = false;
        last_fail.reason = "deadline";
        last_fail.deadline_hit = true;
        last_fail.total_ms = std::chrono::duration<double, std::milli>(
                                 std::chrono::steady_clock::now() - t0)
                                 .count();
        phase = "join";
        emit(last_fail, phase.c_str(), prep.package.samples.size() - 1,
             seam_send, densified, joined.package.samples, sent);
        return last_fail;
      }
      const double ps = posture_score(joined);
      if (ps < best_posture_score) {
        best_posture_score = ps;
        best_joined = std::move(joined);
      }
      if (attempt.have_dir || dir_list.size() == 1) {
        phase = "ok";
        emit(best_joined, phase.c_str(), prep.package.samples.size() - 1,
             seam_send, densified, best_joined.package.samples, sent);
        return best_joined;
      }
      if (budget_left() <= 0.0) {
        break;
      }
      continue;
    }
    if (best_joined.ok) {
      JointCurve sent;
      std::size_t seam_send = 0;
      if (best_joined.package.time_law.ok) {
        const double t_seam = time_at_sample_index(
            best_joined.package,
            best_joined.package.stage_boundaries.empty()
                ? best_joined.package.samples.size() / 2
                : best_joined.package.stage_boundaries.front().sample_index);
        std::size_t si = 0;
        double best_dt = 1e9;
        for (const auto& probe :
             trajectory_send_probe_grid(best_joined.package, 0.004)) {
          const double dt = std::abs(probe.curve_s - t_seam);
          if (dt < best_dt) {
            best_dt = dt;
            seam_send = si;
          }
          TrajectoryTimeSample sample;
          if (sample_trajectory_at(best_joined.package, probe.curve_s, &sample,
                                   false) &&
              sample.ok) {
            sent.push_back(sample.q);
          }
          ++si;
        }
      }
      phase = "ok";
      emit(best_joined, phase.c_str(),
           best_joined.package.stage_boundaries.empty()
               ? 0
               : best_joined.package.stage_boundaries.front().sample_index,
           seam_send, {}, best_joined.package.samples, sent);
      return best_joined;
    }
    if (last_fail.deadline_hit) {
      break;
    }
    if (!any_dir && last_fail.reason.find("unreachable") != std::string::npos) {
      break;
    }
  }
  last_fail.total_ms = std::chrono::duration<double, std::milli>(
                           std::chrono::steady_clock::now() - t0)
                           .count();
  last_fail.densify_ms = last_fail.densify_ms;
  emit(last_fail, phase.c_str(), 0, 0, {}, {}, {});
  return last_fail;
}

}  // namespace kmpc
