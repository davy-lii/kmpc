#include "kmpc/time_parameterizer.hpp"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <exception>
#include <sstream>
#include <string_view>
#include <vector>

#include "kmpc/collision_query.hpp"
#include "kmpc/tracker_math.hpp"

namespace kmpc {
namespace {

// Raw parameter u is the sample index domain [0, N-1]; du per segment is 1.
// Rate v = du/dt. Caps are derived per segment from the joint deltas:
//   v_max = min_j dq_max_j / |dq_j|,  a_max = min_j ddq_max_j / |dq_j|,
//   j_max = min_j dddq_max_j / |dq_j|  (jerk smooths the accel profile).
constexpr double kNominalDt = 0.02;
constexpr double kRateFloor = 1e-6;
constexpr double kSendDt = 0.004;

struct HermiteLimitReport {
  bool ok = true;
  double max_vel_ratio = 0.0;
  double max_acc_ratio = 0.0;
  double max_jerk_ratio = 0.0;
  int worst_joint = -1;
  std::string limit_source = "none";
};

// Measure Hermite@250Hz send-sequence over-limit ratios.
// Accel uses 4× and jerk 16× soft multipliers when not device-calibrated —
// these are software estimates, not strict hardware certification.
HermiteLimitReport hermite_send_limit_report(
    const JointCurve& samples, const TimeLawTable& law,
    const MotionConstraintPolicy& policy,
    const std::vector<StageBoundary>& boundaries,
    double software_jerk_limit_scale) {
  HermiteLimitReport rep;
  if (samples.size() < 2 || law.t_s.size() < 2 || !(law.duration_s > 0.0)) {
    return rep;
  }
  TrajectoryPackage pkg;
  pkg.samples = samples;
  pkg.time_law = law;
  pkg.stage_boundaries = boundaries;
  const int n =
      std::max(1, static_cast<int>(std::ceil(law.duration_s / kSendDt)));
  std::vector<Vec18, Eigen::aligned_allocator<Vec18>> qs;
  std::vector<double> ts;
  qs.reserve(static_cast<std::size_t>(n) + 2);
  ts.reserve(static_cast<std::size_t>(n) + 2);
  auto push = [&](double t, double send_t) -> bool {
    if (!ts.empty() && send_t <= ts.back() + 1e-12) {
      return true;
    }
    TrajectoryTimeSample samp;
    if (!sample_trajectory_at(pkg, t, &samp) || !samp.ok) {
      return false;
    }
    qs.push_back(samp.q);
    ts.push_back(send_t);
    return true;
  };
  for (const auto& probe : trajectory_send_probe_grid(pkg, kSendDt)) {
    if (!push(probe.curve_s, probe.send_s)) {
      rep.ok = false;
      rep.limit_source = "sample_failed";
      return rep;
    }
  }
  for (std::size_t i = 1; i < qs.size(); ++i) {
    const double dt = std::max(ts[i] - ts[i - 1], 1e-4);
    for (int j = 0; j < kNDof; ++j) {
      const double dq_max = std::max(policy.dq_max[j], 1e-6);
      const double r =
          std::abs(qs[i][j] - qs[i - 1][j]) / (dq_max * dt + 1e-12);
      if (r > rep.max_vel_ratio) {
        rep.max_vel_ratio = r;
        rep.worst_joint = j;
        rep.limit_source = "vel";
      }
    }
  }
  for (std::size_t i = 2; i < qs.size(); ++i) {
    const double dt1 = std::max(ts[i] - ts[i - 1], 1e-4);
    const double dt0 = std::max(ts[i - 1] - ts[i - 2], 1e-4);
    for (int j = 0; j < kNDof; ++j) {
      const double dq_max = std::max(policy.dq_max[j], 1e-6);
      const double ddq_pol = std::max(policy.ddq_max[j], 1e-6);
      const double ddq_soft =
          policy.a_max_calibrated ? ddq_pol : std::max(ddq_pol, dq_max / 0.02);
      // 4× soft when uncalibrated: software estimate, not device cert.
      const double acc_cap =
          (policy.a_max_calibrated ? 1.0 : 4.0) * ddq_soft * dt1;
      const double v1 = (qs[i][j] - qs[i - 1][j]) / dt1;
      const double v0 = (qs[i - 1][j] - qs[i - 2][j]) / dt0;
      const double r = std::abs(v1 - v0) / (acc_cap + 1e-12);
      if (r > rep.max_acc_ratio) {
        rep.max_acc_ratio = r;
        rep.worst_joint = j;
        rep.limit_source = policy.a_max_calibrated ? "acc" : "acc_soft_x4";
      }
    }
  }
  for (std::size_t i = 3; i < qs.size(); ++i) {
    const double dt2 = std::max(ts[i] - ts[i - 1], 1e-4);
    const double dt1 = std::max(ts[i - 1] - ts[i - 2], 1e-4);
    const double dt0 = std::max(ts[i - 2] - ts[i - 3], 1e-4);
    for (int j = 0; j < kNDof; ++j) {
      const double dq_max = std::max(policy.dq_max[j], 1e-6);
      const double ddq_pol = std::max(policy.ddq_max[j], 1e-6);
      const double ddq_soft =
          policy.a_max_calibrated ? ddq_pol : std::max(ddq_pol, dq_max / 0.02);
      const double j_pol = std::max(policy.dddq_max[j], 1e-6);
      const double j_soft =
          policy.j_max_calibrated ? j_pol : std::max(j_pol, ddq_soft / 0.02);
      const double jerk_cap =
          (policy.j_max_calibrated ? 1.0 : software_jerk_limit_scale) *
          j_soft * dt2;
      const double v2 = (qs[i][j] - qs[i - 1][j]) / dt2;
      const double v1 = (qs[i - 1][j] - qs[i - 2][j]) / dt1;
      const double v0 = (qs[i - 2][j] - qs[i - 3][j]) / dt0;
      const double a1 = (v2 - v1) / dt2;
      const double a0 = (v1 - v0) / dt1;
      const double r = std::abs(a1 - a0) / (jerk_cap + 1e-12);
      if (r > rep.max_jerk_ratio) {
        rep.max_jerk_ratio = r;
        rep.worst_joint = j;
        rep.limit_source = policy.j_max_calibrated ? "jerk"
            : (software_jerk_limit_scale == 1.0 ? "jerk_soft" : "jerk_soft_x16");
      }
    }
  }
  rep.ok = (rep.max_vel_ratio <= 1.0 + 1e-9) &&
           (rep.max_acc_ratio <= 1.0 + 1e-6) &&
           (rep.max_jerk_ratio <= 1.0 + 1e-3);
  return rep;
}

double median_of_positive(std::vector<double> vals) {
  vals.erase(std::remove_if(vals.begin(), vals.end(),
                            [](double x) { return !(x > 1e-6); }),
             vals.end());
  if (vals.size() < 3) {
    return 0.0;
  }
  const auto mid = vals.begin() + static_cast<std::ptrdiff_t>(vals.size() / 2);
  std::nth_element(vals.begin(), mid, vals.end());
  return *mid;
}

// Joint v_max does not see FK gain, so a knot with large ||dTCP|| at a
// still-high index rate becomes the PREP-end TCP spike. Cap each stage
// against its own median Cartesian speed; LIN does not pull PREP down.
bool cap_segment_rates_by_tcp(const JointCurve& samples, const Kinematics& kin,
                              std::string_view frame,
                              const std::vector<StageBoundary>& boundaries,
                              std::vector<double>* v_max) {
  const std::size_t n = samples.size();
  if (v_max == nullptr || frame.empty() || n < 4 || v_max->size() + 1 != n) {
    return false;
  }
  std::vector<double> dp(n - 1, 0.0);
  Vec3 prev = kin.fk_pos(samples.front(), frame);
  for (std::size_t i = 0; i + 1 < n; ++i) {
    const Vec3 cur = kin.fk_pos(samples[i + 1], frame);
    dp[i] = (cur - prev).norm();
    prev = cur;
  }
  std::vector<double> tcp_at_cap(n - 1, 0.0);
  for (std::size_t i = 0; i + 1 < n; ++i) {
    if (dp[i] > 1e-6 && (*v_max)[i] < 1e8) {
      tcp_at_cap[i] = dp[i] * (*v_max)[i];
    }
  }
  std::size_t seam = n - 1;
  if (!boundaries.empty() && boundaries.front().sample_index > 1 &&
      boundaries.front().sample_index + 1 < n) {
    seam = boundaries.front().sample_index;
  }
  auto cap_range = [&](std::size_t lo, std::size_t hi) {
    if (hi <= lo + 2) {
      return;
    }
    std::vector<double> interior(tcp_at_cap.begin() + static_cast<std::ptrdiff_t>(lo),
                                 tcp_at_cap.begin() + static_cast<std::ptrdiff_t>(hi));
    if (interior.size() > 4) {
      interior.erase(interior.begin(), interior.begin() + 2);
      interior.erase(interior.end() - 2, interior.end());
    }
    const double med = median_of_positive(std::move(interior));
    if (!(med > 1e-4)) {
      return;
    }
    constexpr double kSlack = 1.10;
    const double bound = med * kSlack;
    for (std::size_t i = lo; i < hi; ++i) {
      if (dp[i] > 1e-4) {
        (*v_max)[i] = std::min((*v_max)[i], bound / dp[i]);
      }
    }
  };
  cap_range(0, seam);
  if (seam + 1 < n - 1) {
    cap_range(seam, n - 1);
  }
  return true;
}

// Cruise joined to rest by a cubic smoothstep in velocity. Its integral
// is quartic, so the existing quintic sampler reproduces each ramp exactly.
void set_smooth_stop_law(double length, double speed_cap, double accel_cap,
                         double jerk_cap, TimeLawTable& law) {
  // On a short path, reduce the peak until both ramps fit without cruise.
  const double speed = std::min(
      {speed_cap, std::sqrt(length * accel_cap / 1.5),
       std::cbrt(length * length * jerk_cap / 6.0)});
  const double ramp = std::max(1.5 * speed / accel_cap,
                               std::sqrt(6.0 * speed / jerk_cap));
  const double cruise_end = length / speed;
  const double ramp_fraction = 0.5 * speed * ramp / length;
  const double rate = speed / length;
  if (cruise_end - ramp > 1e-9) {
    law.s = {0.0, ramp_fraction, 1.0 - ramp_fraction, 1.0};
    law.t_s = {0.0, ramp, cruise_end, cruise_end + ramp};
    law.ds_dt = {0.0, rate, rate, 0.0};
  } else {
    law.s = {0.0, 0.5, 1.0};
    law.t_s = {0.0, ramp, 2.0 * ramp};
    law.ds_dt = {0.0, rate, 0.0};
  }
  law.d2s_dt2.assign(law.s.size(), 0.0);
}

// A uniform joint line turns each joint's limits into constant scalar
// limits. Integrate constant-jerk phases and store their shared derivatives
// so the execution interpolator reproduces the S-curve without a step in
// acceleration at a phase boundary.
void set_linear_joint_stop_law(double length, double speed_cap,
                               double accel_cap, double jerk_cap,
                               TimeLawTable& law) {
  const double accel_ramp = accel_cap / jerk_cap;
  const double ramp_speed = accel_cap * accel_ramp;
  const double triangular_speed = std::cbrt(length * length * jerk_cap / 4.0);
  // When acceleration reaches its cap, a zero-cruise move satisfies
  // length = speed * (speed / accel_cap + accel_ramp).
  const double short_move_speed = triangular_speed <= ramp_speed
      ? triangular_speed
      : 2.0 * length * accel_cap /
            (ramp_speed + std::sqrt(ramp_speed * ramp_speed +
                                    4.0 * length * accel_cap));
  const double speed = std::min(speed_cap, short_move_speed);
  const double jerk_time = std::min(accel_ramp, std::sqrt(speed / jerk_cap));
  const double accel_time = std::max(0.0, speed / accel_cap - jerk_time);
  const double cruise_time = std::max(0.0, length / speed - 2.0 * jerk_time - accel_time);
  const std::array phase_times{
      jerk_time, accel_time, jerk_time, cruise_time, jerk_time, accel_time, jerk_time};
  const std::array phase_jerks{jerk_cap, 0.0, -jerk_cap, 0.0, -jerk_cap, 0.0, jerk_cap};

  law.s = {0.0};
  law.t_s = {0.0};
  law.ds_dt = {0.0};
  law.d2s_dt2 = {0.0};
  double position = 0.0;
  double velocity = 0.0;
  double acceleration = 0.0;
  for (std::size_t i = 0; i < phase_times.size(); ++i) {
    const double dt = phase_times[i];
    if (dt <= 1e-10) continue;
    const double jerk = phase_jerks[i];
    position += dt * (velocity + dt * (0.5 * acceleration + dt * jerk / 6.0));
    velocity += dt * (acceleration + 0.5 * dt * jerk);
    acceleration += dt * jerk;
    law.t_s.push_back(law.t_s.back() + dt);
    law.s.push_back(position / length);
    law.ds_dt.push_back(velocity / length);
    law.d2s_dt2.push_back(acceleration / length);
  }
  law.s.back() = 1.0;
  law.ds_dt.back() = 0.0;
  law.d2s_dt2.back() = 0.0;
}


void scale_time_law(TimeLawTable* law, double stretch) {
  if (!(stretch > 1.0) || law == nullptr) {
    return;
  }
  for (double& t : law->t_s) {
    t *= stretch;
  }
  law->duration_s *= stretch;
  for (double& rate : law->ds_dt) {
    rate /= stretch;
  }
  for (double& accel : law->d2s_dt2) {
    accel /= stretch * stretch;
  }
}

// One cruise for the whole rest-to-stop curve. A per-sample cap would
// change the speed shape wherever the Jacobian gain changes.
void scale_cruise_to_tcp_median(const JointCurve& samples, const Kinematics& kin,
                                std::string_view frame, double* v_cruise) {
  if (v_cruise == nullptr || !(*v_cruise > 1e-6) || *v_cruise > 1e8) {
    return;
  }
  const std::size_t n = samples.size();
  std::vector<double> tcp;
  tcp.reserve(n);
  Vec3 prev = kin.fk_pos(samples.front(), frame);
  for (std::size_t i = 0; i + 1 < n; ++i) {
    const Vec3 cur = kin.fk_pos(samples[i + 1], frame);
    const double dp = (cur - prev).norm();
    prev = cur;
    if (dp > 1e-6) {
      tcp.push_back(dp * (*v_cruise));
    }
  }
  if (tcp.size() < 4) {
    return;
  }
  double peak = 0.0;
  for (double v : tcp) {
    peak = std::max(peak, v);
  }
  std::vector<double> interior = tcp;
  if (interior.size() > 4) {
    interior.erase(interior.begin(), interior.begin() + 2);
    interior.erase(interior.end() - 2, interior.end());
  }
  const double med = median_of_positive(std::move(interior));
  constexpr double kSlack = 1.10;
  if (med > 1e-4 && peak > med * kSlack) {
    *v_cruise *= (med * kSlack) / peak;
  }
}

bool single_rest_to_stop(const std::vector<StageBoundary>& boundaries,
                         std::size_t n, TimeLawProfile profile) {
  if (profile == TimeLawProfile::CartesianLinEntry ||
      profile == TimeLawProfile::JointRateEnvelope ||
      profile == TimeLawProfile::ShortDescent || n < 2) {
    return false;
  }
  return boundaries.size() == 1 &&
         boundaries.front().sample_index + 1 == n &&
         (boundaries.front().stop_required ||
          boundaries.front().wait_for_external_ack);
}

TimeLawTable finish_time_law(
    const JointCurve& samples, const MotionConstraintPolicy& policy,
    const std::vector<StageBoundary>& boundaries,
    const std::chrono::steady_clock::time_point* deadline, TimeLawTable out,
    double software_jerk_limit_scale = 16.0) {
  out.duration_s = out.t_s.empty() ? 0.0 : out.t_s.back();
  if (!(out.duration_before_s > 0.0)) {
    out.duration_before_s = out.duration_s;
  }
  constexpr int kMaxScaleIters = 6;
  constexpr double kMargin = 1.02;
  for (int attempt = 0; attempt < kMaxScaleIters; ++attempt) {
    if (deadline != nullptr && std::chrono::steady_clock::now() > *deadline) {
      out.ok = false;
      out.reason = "deadline";
      out.scale_iters = attempt;
      return out;
    }
    const HermiteLimitReport rep =
        hermite_send_limit_report(samples, out, policy, boundaries,
                                  software_jerk_limit_scale);
    out.max_vel_ratio = rep.max_vel_ratio;
    out.max_acc_ratio = rep.max_acc_ratio;
    out.max_jerk_ratio = rep.max_jerk_ratio;
    out.worst_joint = rep.worst_joint;
    out.limit_source = rep.limit_source;
    out.scale_iters = attempt;
    if (rep.ok) {
      out.ok = true;
      out.reason = "ok";
      return out;
    }
    const double stretch = std::max(
        {1.0, rep.max_vel_ratio,
         (rep.max_acc_ratio > 1e-12) ? std::sqrt(rep.max_acc_ratio) : 1.0,
         (rep.max_jerk_ratio > 1e-12) ? std::cbrt(rep.max_jerk_ratio) : 1.0});
    if (!(stretch > 1.0 + 1e-6)) {
      break;
    }
    scale_time_law(&out, stretch * kMargin);
  }
  const HermiteLimitReport final_rep =
      hermite_send_limit_report(samples, out, policy, boundaries,
                                  software_jerk_limit_scale);
  out.max_vel_ratio = final_rep.max_vel_ratio;
  out.max_acc_ratio = final_rep.max_acc_ratio;
  out.max_jerk_ratio = final_rep.max_jerk_ratio;
  out.worst_joint = final_rep.worst_joint;
  out.limit_source = final_rep.limit_source;
  out.scale_iters = kMaxScaleIters;
  if (final_rep.ok) {
    out.ok = true;
    out.reason = "ok";
    return out;
  }
  out.ok = false;
  std::ostringstream os;
  os << "time_law_over_limit:src=" << final_rep.limit_source
     << ":joint=" << final_rep.worst_joint << ":rv=" << final_rep.max_vel_ratio
     << ":ra=" << final_rep.max_acc_ratio << ":rj=" << final_rep.max_jerk_ratio
     << ":dur=" << out.duration_s;
  out.reason = os.str();
  return out;
}

}  // namespace

TimeLawTable TimeParameterizer::compute(
    const JointCurve& samples, const MotionConstraintPolicy& policy,
    const std::vector<StageBoundary>& stage_boundaries, const Kinematics* kin,
    const CollisionSpec* collision,
    const CollisionBrakeParams* brake,
    const std::chrono::steady_clock::time_point* deadline,
    double lin_rate_scale, std::string_view ee_frame,
    TimeLawProfile profile) const {
  TimeLawTable out;
  out.software_limited =
      !(policy.a_max_calibrated && policy.j_max_calibrated);
  out.accel_source = policy.accel_source;
  out.jerk_source = policy.jerk_source;
  const std::size_t n = samples.size();
  if (n == 0) {
    out.ok = false;
    out.reason = "empty_samples";
    return out;
  }
  if (n == 1) {
    out.s.push_back(0.0);
    out.t_s.push_back(0.0);
    out.ds_dt.push_back(0.0);
    out.duration_s = 0.0;
    out.ok = true;
    out.reason = "ok";
    return out;
  }

  // Per-segment rate / accel / jerk caps in index domain.
  std::vector<double> v_max(n - 1, 1e9);
  std::vector<double> a_max(n - 1, 1e9);
  std::vector<double> j_max(n - 1, 1e9);
  bool any_motion = false;
  for (std::size_t i = 0; i + 1 < n; ++i) {
    const Vec18 dq = samples[i + 1] - samples[i];
    for (int j = 0; j < kNDof; ++j) {
      const double d = std::abs(dq[j]);
      if (d < 1e-12) {
        continue;
      }
      any_motion = true;
      if (policy.dq_max[j] > 1e-12) {
        v_max[i] = std::min(v_max[i], policy.dq_max[j] / d);
      }
      if (policy.ddq_max[j] > 1e-12) {
        a_max[i] = std::min(a_max[i], policy.ddq_max[j] / d);
      }
      if (policy.dddq_max[j] > 1e-12) {
        j_max[i] = std::min(j_max[i], policy.dddq_max[j] / d);
      }
    }
  }
  // One coarse velocity for a single rest-to-stop path. The per-sample
  // envelope below is only for a seam that must keep a non-zero speed.
  if (any_motion &&
      single_rest_to_stop(stage_boundaries, n, profile)) {
    double v_cruise = *std::min_element(v_max.begin(), v_max.end());
    const double a_cruise = *std::min_element(a_max.begin(), a_max.end());
    const double j_cruise = *std::min_element(j_max.begin(), j_max.end());
    if (v_cruise > 1e-6 && v_cruise < 1e8) {
      const double a_use = std::min(a_cruise, 1e6);
      const double j_use = std::min(j_cruise, 1e6);
      if (kin != nullptr && !ee_frame.empty()) {
        try {
          scale_cruise_to_tcp_median(samples, *kin, ee_frame, &v_cruise);
        } catch (const std::exception&) {
        }
      }
      const double length = static_cast<double>(n - 1);
      if (profile == TimeLawProfile::LinearJointStop) {
        set_linear_joint_stop_law(length, v_cruise, a_use, j_use, out);
      } else {
        set_smooth_stop_law(length, v_cruise, a_use, j_use, out);
      }
      out.duration_s = out.t_s.back();
      out.duration_before_s = out.duration_s;
      if (kin != nullptr && collision != nullptr && collision->enable) {
        CollisionBrakeParams bp =
            brake != nullptr ? *brake : CollisionBrakeParams{};
        std::vector<double> col_scale(n, 1.0);
        apply_collision_caps_to_node_rates(samples, *kin, *collision, bp,
                                           &col_scale);
        const double slow =
            *std::min_element(col_scale.begin(), col_scale.end());
        if (slow > 1e-6 && slow < 1.0) {
          scale_time_law(&out, 1.0 / slow);
        }
      }
      return finish_time_law(samples, policy, stage_boundaries, deadline,
                             std::move(out));
    }
  }
  bool have_tcp_caps = false;
  if (kin != nullptr && !ee_frame.empty()) {
    try {
      have_tcp_caps = cap_segment_rates_by_tcp(
          samples, *kin, ee_frame, stage_boundaries, &v_max);
    } catch (const std::exception&) {
      // Unknown EE frame: keep joint-only caps.
    }
  }

  // Degenerate curve (no joint motion): uniform nominal timing.
  if (!any_motion) {
    out.s.resize(n);
    out.t_s.resize(n);
    out.ds_dt.assign(n, 0.0);
    for (std::size_t i = 0; i < n; ++i) {
      out.s[i] = static_cast<double>(i) / static_cast<double>(n - 1);
      out.t_s[i] = static_cast<double>(i) * kNominalDt;
    }
    out.duration_s = out.t_s.back();
    out.duration_before_s = out.duration_s;
    out.ok = true;
    out.reason = "ok_zero_motion";
    return out;
  }

  // Node rates; endpoints stop, stop_required stage boundaries stop.
  std::vector<double> v(n, 0.0);
  for (const StageBoundary& b : stage_boundaries) {
    if ((b.stop_required || b.wait_for_external_ack) && b.sample_index < n) {
      v[b.sample_index] = 0.0;
    }
  }
  std::vector<bool> pinned(n, false);
  pinned[0] = true;
  pinned[n - 1] = true;
  for (const StageBoundary& b : stage_boundaries) {
    if ((b.stop_required || b.wait_for_external_ack) && b.sample_index < n) {
      pinned[b.sample_index] = true;
    }
  }
  // Rate cap per node from adjacent segments.
  for (std::size_t i = 0; i < n; ++i) {
    double cap = 1e9;
    if (i > 0) {
      cap = std::min(cap, v_max[i - 1]);
    }
    if (i + 1 < n) {
      cap = std::min(cap, v_max[i]);
    }
    if (!pinned[i]) {
      v[i] = cap;
    }
  }
  if (lin_rate_scale > 0.0 && lin_rate_scale < 1.0 &&
      stage_boundaries.size() == 2) {
    const auto& prep = stage_boundaries.front();
    if (!prep.stop_required && !prep.wait_for_external_ack &&
        prep.sample_index > 0 && prep.sample_index < n - 1) {
      const std::size_t seam = prep.sample_index;
      constexpr double kPrepTailFraction = 0.12;
      const double span = kPrepTailFraction * static_cast<double>(seam);
      const auto tail = static_cast<std::size_t>(std::ceil(span));
      const std::size_t start = std::max<std::size_t>(1, seam - tail);
      const auto tcp_gain = [&](std::size_t i) {
        if (!have_tcp_caps || profile != TimeLawProfile::CartesianLinEntry) {
          return 0.0;
        }
        constexpr double half_step = 0.05;
        const double index = static_cast<double>(i);
        const Vec3 before =
            kin->fk_pos(hermite_joint_at(samples, index - half_step), ee_frame);
        const Vec3 after =
            kin->fk_pos(hermite_joint_at(samples, index + half_step), ee_frame);
        const double gain = (after - before).norm() / (2.0 * half_step);
        return gain > 1e-4 ? gain : 0.0;
      };
      const double prep_tcp = v[start] * tcp_gain(start);
      const double seam_tcp = lin_rate_scale * v[seam] * tcp_gain(seam);
      for (std::size_t i = start; i < n - 1; ++i) {
        const double u = std::clamp(
            1.0 - (static_cast<double>(seam) - i) / span, 0.0, 1.0);
        v[i] *= 1.0 - (1.0 - lin_rate_scale) * u * u * (3.0 - 2.0 * u);
        // Anticipate the LIN ceiling in Cartesian speed while preserving
        // the original joint-rate envelope at every knot.
        const double gain = i < seam ? tcp_gain(i) : 0.0;
        if (gain > 0.0 && seam_tcp > 0.0 && prep_tcp > seam_tcp) {
          const double blend = u * u * u * (10.0 - u * (15.0 - 6.0 * u));
          const double ceiling = prep_tcp + blend * (seam_tcp - prep_tcp);
          v[i] = std::min(v[i], ceiling / gain);
        }
      }
    }
  }
  // Forward accel pass: v[i+1] <= sqrt(v[i]^2 + 2 a du), du = 1.
  for (std::size_t i = 0; i + 1 < n; ++i) {
    const double a = std::min(a_max[i], 1e9);
    const double reach = std::sqrt(v[i] * v[i] + 2.0 * a);
    v[i + 1] = std::min(v[i + 1], reach);
    v[i + 1] = std::min(v[i + 1], v_max[i]);
  }
  // Backward brake pass.
  for (std::size_t i = n - 1; i-- > 0;) {
    const double a = std::min(a_max[i], 1e9);
    const double reach = std::sqrt(v[i + 1] * v[i + 1] + 2.0 * a);
    v[i] = std::min(v[i], reach);
    v[i] = std::min(v[i], v_max[i]);
  }
  // Limit how quickly positive acceleration builds. The speed caps and the
  // backward pass already determine braking. Carrying negative acceleration
  // into a forward recovery pass could lower the next rate even where the
  // envelope permitted acceleration, adding a second dip after a slowdown.
  double a_prev = 0.0;
  for (std::size_t i = 0; i + 1 < n; ++i) {
    const double a = 0.5 * (v[i + 1] * v[i + 1] - v[i] * v[i]);
    if (a <= 0.0 || pinned[i + 1]) {
      a_prev = 0.0;
      continue;
    }
    const double dt_est = 2.0 / std::max(v[i] + v[i + 1], kRateFloor);
    a_prev = std::min(a, a_prev + std::min(j_max[i], 1e9) * dt_est);
    v[i + 1] = std::sqrt(v[i] * v[i] + 2.0 * a_prev);
  }
  // Jerk-limit braking the same way: only lower rates, so deceleration
  // ramps up instead of dropping the PREP tail in one knot. A second
  // a_max pass then pulls any infeasible remainder backward.
  double brake_a = 0.0;
  for (std::size_t i = n - 1; i-- > 0;) {
    if (pinned[i]) {
      brake_a = 0.0;
      continue;
    }
    const double a_cap = std::min(a_max[i], 1e9);
    const double a_need = 0.5 * (v[i] * v[i] - v[i + 1] * v[i + 1]);
    if (a_need <= 0.0) {
      brake_a = 0.0;
      const double reach = std::sqrt(v[i + 1] * v[i + 1] + 2.0 * a_cap);
      v[i] = std::min(v[i], reach);
      v[i] = std::min(v[i], v_max[i]);
      continue;
    }
    const double dt_est = 2.0 / std::max(v[i] + v[i + 1], kRateFloor);
    brake_a = std::min(
        {a_need, a_cap, brake_a + std::min(j_max[i], 1e9) * dt_est});
    v[i] = std::min(v[i], std::sqrt(v[i + 1] * v[i + 1] + 2.0 * brake_a));
    v[i] = std::min(v[i], v_max[i]);
  }
  for (std::size_t i = n - 1; i-- > 0;) {
    const double a = std::min(a_max[i], 1e9);
    const double reach = std::sqrt(v[i + 1] * v[i + 1] + 2.0 * a);
    v[i] = std::min(v[i], reach);
  }

  double collision_cruise_scale = 1.0;
  if (kin != nullptr && collision != nullptr && collision->enable) {
    CollisionBrakeParams bp = brake != nullptr ? *brake : CollisionBrakeParams{};
    std::vector<double> col_scale(n, 1.0);
    apply_collision_caps_to_node_rates(samples, *kin, *collision, bp, &col_scale);
    collision_cruise_scale = *std::min_element(col_scale.begin(), col_scale.end());
    for (std::size_t i = 0; i < n; ++i) {
      v[i] *= col_scale[i];
    }
    for (std::size_t i = n - 1; i-- > 0;) {
      const double a = std::min(a_max[i], 1e9);
      const double reach = std::sqrt(v[i + 1] * v[i + 1] + 2.0 * a);
      v[i] = std::min(v[i], reach);
    }
  }

  // Integrate: du = 1 per segment, dt = 2 du / (v_i + v_{i+1}).
  out.s.resize(n);
  out.t_s.resize(n);
  out.ds_dt.resize(n);
  out.s[0] = 0.0;
  out.t_s[0] = 0.0;
  const double s_scale = 1.0 / static_cast<double>(n - 1);
  out.ds_dt[0] = v[0] * s_scale;
  for (std::size_t i = 0; i + 1 < n; ++i) {
    out.s[i + 1] = static_cast<double>(i + 1) / static_cast<double>(n - 1);
    const double rates = v[i] + v[i + 1];
    double dt = kNominalDt;
    if (rates > kRateFloor) {
      dt = 2.0 / rates;
    } else {
      const double vref = std::max(v_max[i], kRateFloor);
      dt = vref > 1e8 ? kNominalDt : std::max(2.0 / vref, kNominalDt);
    }
    out.t_s[i + 1] = out.t_s[i] + dt;
    out.ds_dt[i + 1] = v[i + 1] * s_scale;
  }
  // Use a single acceleration at each knot, with zero at true stops.
  // Matching the sign and limiting the magnitude to both neighbouring
  // segment accelerations keeps the quintic Bernstein controls ordered.
  out.d2s_dt2.assign(n, 0.0);
  for (std::size_t i = 1; i + 1 < n; ++i) {
    if (pinned[i]) continue;
    const double incoming = (out.ds_dt[i] - out.ds_dt[i - 1]) /
                            (out.t_s[i] - out.t_s[i - 1]);
    const double outgoing = (out.ds_dt[i + 1] - out.ds_dt[i]) /
                            (out.t_s[i + 1] - out.t_s[i]);
    if ((incoming > 0.0 && outgoing > 0.0) ||
        (incoming < 0.0 && outgoing < 0.0)) {
      out.d2s_dt2[i] =
          std::copysign(std::min(std::abs(incoming), std::abs(outgoing)),
                        incoming);
    }
  }
  if (profile == TimeLawProfile::SmoothLinearStops &&
      stage_boundaries.size() == 1 &&
      stage_boundaries.front().sample_index == n - 1 &&
      collision_cruise_scale >= 1.0) {
    set_smooth_stop_law(static_cast<double>(n - 1),
                        *std::min_element(v_max.begin(), v_max.end()),
                        *std::min_element(a_max.begin(), a_max.end()),
                        *std::min_element(j_max.begin(), j_max.end()), out);
  }
  out.duration_s = out.t_s.back();
  out.duration_before_s = out.duration_s;
  const double software_jerk_limit_scale =
      profile == TimeLawProfile::ShortDescent ? 1.0 : 16.0;
  return finish_time_law(samples, policy, stage_boundaries, deadline,
                         std::move(out), software_jerk_limit_scale);
}

}  // namespace kmpc
