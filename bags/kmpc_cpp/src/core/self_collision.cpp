#include "kmpc/self_collision.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>

namespace kmpc {
namespace {

Vec3 from_array(const std::array<double, 3>& p) {
  return Vec3(p[0], p[1], p[2]);
}

Vec3 apply_pose(const Eigen::Matrix4d& pose, const Vec3& p_local) {
  return pose.topLeftCorner<3, 3>() * p_local + pose.col(3).head<3>();
}

}  // namespace

struct SelfCollision::Sense {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  struct Hit {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    int ia = 0;
    int ib = 0;
    double gap = 0.0;
    double s = 0.0;
    double t = 0.0;
    Vec18 row = Vec18::Zero();
  };
  double min_gap = 1.0e9;
  int closest_ia = -1;
  int closest_ib = -1;
  int n = 0;
  std::array<Hit, kCollisionRows + kWristRows> hits{};
};

SegmentClosest closest_segments(
    const Vec3& p1, const Vec3& q1, const Vec3& p2, const Vec3& q2) {
  const Vec3 d1 = q1 - p1;
  const Vec3 d2 = q2 - p2;
  const Vec3 r = p1 - p2;
  const double a = d1.squaredNorm();
  const double e = d2.squaredNorm();
  const double f = d2.dot(r);
  constexpr double kEps = 1.0e-12;
  double s = 0.0;
  double t = 0.0;
  if (a <= kEps && e <= kEps) {
    s = 0.0;
    t = 0.0;
  } else if (a <= kEps) {
    s = 0.0;
    t = std::clamp(f / e, 0.0, 1.0);
  } else {
    const double c = d1.dot(r);
    if (e <= kEps) {
      t = 0.0;
      s = std::clamp(-c / a, 0.0, 1.0);
    } else {
      const double b = d1.dot(d2);
      const double denom = a * e - b * b;
      if (denom > kEps) {
        s = std::clamp((b * f - c * e) / denom, 0.0, 1.0);
      } else {
        s = 0.0;
      }
      const double t_nom = b * s + f;
      if (t_nom < 0.0) {
        t = 0.0;
        s = std::clamp(-c / a, 0.0, 1.0);
      } else if (t_nom > e) {
        t = 1.0;
        s = std::clamp((b - c) / a, 0.0, 1.0);
      } else {
        t = t_nom / e;
      }
    }
  }
  SegmentClosest out;
  out.s = s;
  out.t = t;
  out.c1 = p1 + d1 * s;
  out.c2 = p2 + d2 * t;
  out.distance = (out.c1 - out.c2).norm();
  return out;
}

bool damper_rhs(
    double gap, double d_stop, double d_influence, double xi, double dt,
    double max_sep, double* rhs) {
  if (rhs == nullptr || !std::isfinite(gap) || !std::isfinite(dt) || !(dt > 0.0)) {
    return false;
  }
  if (!(d_influence > d_stop) || !(xi > 0.0) || !(max_sep > 0.0)) {
    return false;
  }
  if (!(gap < d_influence)) {
    return false;
  }
  const double span = d_influence - d_stop;
  double bound = -xi * dt * (gap - d_stop) / span;
  if (bound > max_sep) {
    bound = max_sep;
  }
  *rhs = bound;
  return true;
}

SelfCollision::SelfCollision(const Kinematics& kin, const CollisionSpec& spec)
    : kin_(kin), spec_(spec) {
  if (static_cast<int>(spec_.pairs.size()) > kCollisionRows) {
    throw ConfigError(
        "self_collision pairs exceed " + std::to_string(kCollisionRows));
  }
  const Vec18 q = Vec18::Zero();
  for (const CapsuleGeom& cap : spec_.capsules) {
    kin_.fk(q, cap.link);
  }
}

CollisionSpec dual_arm_collision_spec(const CollisionSpec& collision) {
  if (!collision.enable || collision.pairs.empty()) {
    return {};
  }
  const auto capsule_index = [&](const char* name) {
    const auto it = std::find_if(collision.capsules.begin(), collision.capsules.end(),
                                 [&](const CapsuleGeom& cap) { return cap.name == name; });
    return it == collision.capsules.end() ? -1 : static_cast<int>(it - collision.capsules.begin());
  };
  const std::array<int, 3> left{capsule_index("l_forearm"), capsule_index("l_wrist"),
                               capsule_index("l_hand")};
  const std::array<int, 3> right{capsule_index("r_forearm"), capsule_index("r_wrist"),
                                capsule_index("r_hand")};
  CollisionSpec extra = collision;
  extra.pairs.clear();
  extra.wrist.enable = false;  // Checked by the original collision spec.
  for (int l : left) {
    for (int r : right) {
      if (l < 0 || r < 0) {
        return {};
      }
      extra.pairs.push_back({l, r});
    }
  }
  return extra;
}

void SelfCollision::remember(const Sense& sensed) const {
  last_.active = sensed.n;
  last_.min_gap = sensed.min_gap;
  last_.separated = false;
  last_.closest.clear();
  last_.wrist_slack = 1.0e9;
  last_.wrist_name.clear();
  last_.wrist_limit = false;
  last_.inside_stop = sensed.min_gap < spec_.d_stop;
  if (sensed.closest_ia >= 0 && sensed.closest_ib >= 0) {
    last_.closest = spec_.capsules[static_cast<std::size_t>(sensed.closest_ia)].name +
                    "-" +
                    spec_.capsules[static_cast<std::size_t>(sensed.closest_ib)].name;
  }
  for (int i = 0; i < sensed.n; ++i) {
    const Sense::Hit& hit = sensed.hits[static_cast<std::size_t>(i)];
    if (hit.ia >= 0 || !(hit.gap < last_.wrist_slack)) {
      continue;
    }
    last_.wrist_slack = hit.gap;
    last_.wrist_name = hit.ib == 0 ? "R-J6J7" : "L-J6J7";
  }
  last_.wrist_limit = last_.wrist_slack < 0.0;
  has_report_ = true;
}

void SelfCollision::add_wrist(const Vec18& q, double /*dt*/, Sense& sensed) const {
  if (!spec_.wrist.enable) {
    return;
  }
  const int j6_of[2] = {kSliceRight.begin + 5, kSliceLeft.begin + 5};
  const int j7_of[2] = {kSliceRight.begin + 6, kSliceLeft.begin + 6};
  const WristFoldSpec& w = spec_.wrist;
  for (int arm = 0; arm < 2; ++arm) {
    const double q6 = q[j6_of[arm]];
    const double q7 = q[j7_of[arm]];
    const double slack = w.slack_rad(q6, q7);
    // 角度余量只进手腕命中。不得写进米制胶囊净距，否则大余量会盖掉贴身间隙。
    if (!(slack < w.d_influence)) {
      continue;
    }
    if (sensed.n >= kCollisionRows + kWristRows) {
      continue;
    }
    Sense::Hit& hit = sensed.hits[static_cast<std::size_t>(sensed.n)];
    hit.ia = -1;
    hit.ib = arm;
    hit.gap = slack;
    ++sensed.n;
  }
}

SelfCollision::Sense SelfCollision::sense_at(
    const Vec18& q, double dt, bool with_gradients) const {
  Sense sensed;
  if (!spec_.enable || spec_.pairs.empty()) {
    add_wrist(q, dt, sensed);
    return sensed;
  }
  struct Ends {
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    Vec3 a = Vec3::Zero();
    Vec3 b = Vec3::Zero();
  };
  std::vector<Ends> ends(spec_.capsules.size());
  for (std::size_t i = 0; i < spec_.capsules.size(); ++i) {
    const CapsuleGeom& cap = spec_.capsules[i];
    const Eigen::Matrix4d pose = kin_.fk(q, cap.link);
    ends[i].a = apply_pose(pose, from_array(cap.p0));
    ends[i].b = apply_pose(pose, from_array(cap.p1));
  }
  for (const CollisionPair& pair : spec_.pairs) {
    const CapsuleGeom& cap_a = spec_.capsules[static_cast<std::size_t>(pair.ia)];
    const CapsuleGeom& cap_b = spec_.capsules[static_cast<std::size_t>(pair.ib)];
    const Ends& ea = ends[static_cast<std::size_t>(pair.ia)];
    const Ends& eb = ends[static_cast<std::size_t>(pair.ib)];
    const SegmentClosest seg = closest_segments(ea.a, ea.b, eb.a, eb.b);
    Vec3 n = seg.c2 - seg.c1;
    const double center = n.norm();
    const double gap = center - cap_a.radius - cap_b.radius;
    if (gap < sensed.min_gap) {
      sensed.min_gap = gap;
      sensed.closest_ia = pair.ia;
      sensed.closest_ib = pair.ib;
    }
    if (!with_gradients) continue;
    if (center < 1.0e-8) {
      n = 0.5 * (eb.a + eb.b) - 0.5 * (ea.a + ea.b);
      if (n.norm() < 1.0e-8) {
        n = Vec3(1.0, 0.0, 0.0);
      } else {
        n.normalize();
      }
    } else {
      n /= center;
    }
    const Vec3 p_local_a =
        (1.0 - seg.s) * from_array(cap_a.p0) + seg.s * from_array(cap_a.p1);
    const Vec3 p_local_b =
        (1.0 - seg.t) * from_array(cap_b.p0) + seg.t * from_array(cap_b.p1);
    const Mat3x18 ja = kin_.jacobian_spatial(q, cap_a.link, p_local_a).topRows<3>();
    const Mat3x18 jb = kin_.jacobian_spatial(q, cap_b.link, p_local_b).topRows<3>();
    const Vec18 row = (jb - ja).transpose() * n;
    if (row.squaredNorm() < 1.0e-8) {
      continue;
    }
    if (sensed.n >= kCollisionRows) {
      continue;
    }
    Sense::Hit& hit = sensed.hits[static_cast<std::size_t>(sensed.n)];
    hit.ia = pair.ia;
    hit.ib = pair.ib;
    hit.gap = gap;
    hit.s = seg.s;
    hit.t = seg.t;
    hit.row = row;
    ++sensed.n;
  }
  if (with_gradients) {
    std::sort(
        sensed.hits.begin(), sensed.hits.begin() + sensed.n,
        [](const Sense::Hit& a, const Sense::Hit& b) { return a.gap < b.gap; });
  }
  add_wrist(q, dt, sensed);
  return sensed;
}

double SelfCollision::estimate_closing_rate(
    const Vec18& /*q*/, const Vec18& qdot, double /*dt*/,
    const Sense& sensed) const {
  if (!qdot.allFinite() || qdot.cwiseAbs().maxCoeff() < 1e-12) {
    return 0.0;
  }
  if (sensed.closest_ia < 0 || sensed.closest_ib < 0) {
    return 0.0;
  }
  int best = -1;
  for (int i = 0; i < sensed.n; ++i) {
    if (sensed.hits[static_cast<std::size_t>(i)].ia == sensed.closest_ia &&
        sensed.hits[static_cast<std::size_t>(i)].ib == sensed.closest_ib) {
      best = i;
      break;
    }
  }
  if (best < 0) {
    return 0.0;
  }
  const Vec18& row = sensed.hits[static_cast<std::size_t>(best)].row;
  // row is ∂gap/∂q; positive dq·row opens clearance. Closing rate is −dq·row.
  const double opening_mps = row.dot(qdot);
  if (!std::isfinite(opening_mps)) {
    return 0.0;
  }
  return -opening_mps;
}

CollisionReport SelfCollision::measure(const Vec18& q, double dt,
                                         const Vec18* qdot) const {
  if (!enabled()) {
    return CollisionReport{};
  }
  const Sense sensed = sense_at(q, dt, true);
  remember(sensed);
  if (qdot != nullptr && qdot->allFinite()) {
    last_.pair_closing_mps = estimate_closing_rate(q, *qdot, dt, sensed);
  } else {
    last_.pair_closing_mps = 0.0;
  }
  return last_;
}

CollisionReport SelfCollision::measure_clearance(const Vec18& q, double dt) const {
  if (!enabled()) return CollisionReport{};
  remember(sense_at(q, dt, false));
  last_.pair_closing_mps = 0.0;
  return last_;
}

}  // namespace kmpc
