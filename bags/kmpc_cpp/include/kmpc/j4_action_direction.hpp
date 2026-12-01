#pragma once
// Waist J4 (yaw) and work-arm elbow J4: one sign per continuous action block.
// PREP→LIN continuous seam shares direction; validation includes the seam sample.

#include <cmath>
#include <cstddef>
#include <cstdio>
#include <string>
#include <vector>

#include "kmpc/line_contract.hpp"
#include "kmpc/motion_task.hpp"
#include "kmpc/trajectory_package.hpp"
#include "kmpc/types.hpp"

namespace kmpc {

inline constexpr double kJ4ActionFoldMaxRad = kDirectionStrictFoldMaxRad;

struct J4AxisCheckDetail {
  int joint_index = -1;
  const char* name = "";
  int sign = 0;
  std::size_t block_i0 = 0;
  std::size_t block_i1 = 0;
  int first_violation = -1;
  double backward_rad = 0.0;
  double fold_rad = 0.0;
  double net_rad = 0.0;
  double q_start_rad = 0.0;
  double q_seam_rad = 0.0;
  double q_end_rad = 0.0;
};

struct J4ActionDirectionReport {
  bool ok = true;
  J4AxisCheckDetail waist{};
  J4AxisCheckDetail elbow{};
};

inline int elbow_joint_index(bool left) {
  return left ? kIdxJ4L : kIdxJ4R;
}

inline std::size_t j4_block_end_inclusive(
    const JointCurve& samples, std::size_t nstage,
    const std::vector<StageBoundary>* boundaries) {
  if (samples.empty()) {
    return 0;
  }
  if (boundaries != nullptr && !boundaries->empty()) {
  }
  (void)nstage;
  return samples.size() - 1;
}

// PREP→LIN continuous: first boundary without stop_required → single block.
inline bool j4_continuous_prep_lin_block(
    std::size_t nstage,
    const std::vector<StageBoundary>* boundaries) {
  return nstage == 2 && boundaries != nullptr && boundaries->size() >= 2 &&
         !(*boundaries)[0].stop_required;
}

inline void j4_action_blocks(
    std::size_t nstage, const std::vector<StageBoundary>* boundaries,
    std::size_t n_samples,
    std::vector<std::pair<std::size_t, std::size_t>>* blocks) {
  blocks->clear();
  if (n_samples < 2) {
    return;
  }
  if (j4_continuous_prep_lin_block(nstage, boundaries)) {
    blocks->push_back({0, n_samples - 1});
    return;
  }
  for (std::size_t s = 0; s < nstage; ++s) {
    std::size_t i1 = n_samples - 1;
    std::size_t i0 = 0;
    if (boundaries != nullptr && s < boundaries->size()) {
      i1 = std::min((*boundaries)[s].sample_index, n_samples - 1);
      i0 = (s == 0) ? 0
                    : std::min((*boundaries)[s - 1].sample_index, n_samples - 1);
    }
    if (i0 <= i1) {
      blocks->push_back({i0, i1});
    }
  }
}

inline DirectionAxisStats j4_series_check(
    const JointCurve& samples, std::size_t i0, std::size_t i1, int joint_index,
    int forced_sign, bool force_sign_active,
    double eps = kDirectionNumericEpsRad) {
  DirectionAxisStats st{};
  if (i1 < i0 || samples.empty()) {
    return st;
  }
  const int n = static_cast<int>(i1 - i0 + 1);
  if (n < 2) {
    return st;
  }
  series_fold_backward(
      n, [&](int i) { return samples[i0 + static_cast<std::size_t>(i)][joint_index]; },
      eps, &st);
  if (force_sign_active) {
    st.sign = forced_sign;
  }
  if (!force_sign_active) {
    if (st.fold_rad > kJ4ActionFoldMaxRad + eps && st.first_violation < 0) {
      st.first_violation = 1;
    }
    st.peak_rad = std::max(st.peak_rad, st.fold_rad);
    st.backward_rad = std::max(st.backward_rad, st.fold_rad);
    return st;
  }
  if (st.sign == 0) {
    const double anchor = samples[i0][joint_index];
    double worst = 0.0;
    for (std::size_t i = i0; i <= i1; ++i) {
      worst = std::max(worst, std::abs(samples[i][joint_index] - anchor));
      if (st.first_violation < 0 &&
          std::abs(samples[i][joint_index] - anchor) > kJ4ActionFoldMaxRad + eps) {
        st.first_violation = static_cast<int>(i - i0);
      }
    }
    st.backward_rad = worst;
    st.fold_rad = std::max(st.fold_rad, worst);
    st.peak_rad = worst;
    return st;
  }
  const double dir = static_cast<double>(st.sign);
  double best = dir * samples[i0][joint_index];
  for (std::size_t i = i0; i <= i1; ++i) {
    const double p = dir * samples[i][joint_index];
    const double back = best - p;
    if (back > kJ4ActionFoldMaxRad + eps && st.first_violation < 0) {
      st.first_violation = static_cast<int>(i - i0);
    }
    best = std::max(best, p);
    if (i > i0) {
      const double step =
          dir * (samples[i][joint_index] - samples[i - 1][joint_index]);
      if (step < -eps) {
        st.backward_rad += -step;
        if (st.first_violation < 0) {
          st.first_violation = static_cast<int>(i - i0);
        }
      }
    }
  }
  st.fold_rad = std::max(st.fold_rad, st.backward_rad);
  st.peak_rad = std::max(st.peak_rad, st.backward_rad);
  return st;
}

inline bool j4_block_passes(const DirectionAxisStats& st) {
  return st.fold_rad <= kJ4ActionFoldMaxRad + kDirectionNumericEpsRad &&
         st.backward_rad <= kJ4ActionFoldMaxRad + kDirectionNumericEpsRad;
}

inline J4ActionDirectionReport check_j4_action_direction(
    const JointCurve& samples, bool left, std::size_t nstage,
    const std::vector<StageBoundary>* boundaries,
    const J4ActionDirection* contract = nullptr) {
  J4ActionDirectionReport rep;
  rep.ok = true;
  const int elbow = elbow_joint_index(left);
  std::vector<std::pair<std::size_t, std::size_t>> blocks;
  j4_action_blocks(nstage, boundaries, samples.size(), &blocks);
  if (blocks.empty()) {
    return rep;
  }
  for (const auto& blk : blocks) {
    const std::size_t i0 = blk.first;
    const std::size_t i1 = blk.second;
    std::size_t seam_i = i0;
    if (boundaries != nullptr && nstage >= 2 && boundaries->size() >= 1) {
      seam_i = std::min((*boundaries)[0].sample_index, i1);
    }
    const bool force = contract != nullptr && contract->active;
    const int waist_sign = force ? contract->waist_yaw_sign : 0;
    const int elbow_sign = force ? contract->elbow_sign : 0;
    const auto wst = j4_series_check(samples, i0, i1, kIdxYaw, waist_sign, force);
  const auto est =
      j4_series_check(samples, i0, i1, elbow, elbow_sign, force);
    const auto fill = [&](J4AxisCheckDetail* d, int j, const char* nm,
                          const DirectionAxisStats& st) {
      d->joint_index = j;
      d->name = nm;
      d->sign = st.sign;
      d->block_i0 = i0;
      d->block_i1 = i1;
      d->first_violation =
          st.first_violation >= 0
              ? static_cast<int>(i0) + st.first_violation
              : -1;
      d->backward_rad = st.backward_rad;
      d->fold_rad = st.fold_rad;
      d->net_rad = st.net_rad;
      d->q_start_rad = samples[i0][j];
      d->q_seam_rad = samples[seam_i][j];
      d->q_end_rad = samples[i1][j];
    };
    fill(&rep.waist, kIdxYaw, "waist_j4", wst);
    fill(&rep.elbow, elbow, left ? "elbow_j4_l" : "elbow_j4_r", est);
    if (!j4_block_passes(wst) || !j4_block_passes(est)) {
      rep.ok = false;
      break;
    }
  }
  return rep;
}

inline std::string j4_action_direction_fault_detail(
    const J4ActionDirectionReport& rep) {
  if (rep.ok) {
    return {};
  }
  const auto one = [](const J4AxisCheckDetail& d) {
    char buf[256];
    std::snprintf(
        buf, sizeof(buf),
        "%s sign=%d fold_deg=%.4f back_deg=%.4f net_deg=%.4f "
        "q_start_deg=%.3f q_seam_deg=%.3f q_end_deg=%.3f first=%d",
        d.name, d.sign, d.fold_rad * 180.0 / kPi, d.backward_rad * 180.0 / kPi,
        d.net_rad * 180.0 / kPi, d.q_start_rad * 180.0 / kPi,
        d.q_seam_rad * 180.0 / kPi, d.q_end_rad * 180.0 / kPi,
        d.first_violation);
    return std::string(buf);
  };
  return one(rep.waist) + " | " + one(rep.elbow);
}

inline int active_index_of(const std::vector<int>& active, int joint) {
  for (std::size_t i = 0; i < active.size(); ++i) {
    if (active[i] == joint) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

}  // namespace kmpc