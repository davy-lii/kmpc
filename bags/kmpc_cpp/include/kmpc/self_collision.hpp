#pragma once
// 固定胶囊对自碰查询：闭式线段距离，不改 QP Hessian。

#include "kmpc/config.hpp"
#include "kmpc/kinematics.hpp"
#include "kmpc/types.hpp"

namespace kmpc {

struct SegmentClosest {
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  double distance = 0.0;
  double s = 0.0;
  double t = 0.0;
  Vec3 c1 = Vec3::Zero();
  Vec3 c2 = Vec3::Zero();
};

SegmentClosest closest_segments(
    const Vec3& p1, const Vec3& q1, const Vec3& p2, const Vec3& q2);

bool damper_rhs(
    double gap, double d_stop, double d_influence, double xi, double dt,
    double max_sep, double* rhs);

// Supplemental paired-motion coverage using the configured arm geometry.
// Unavailable unless all six forearm/wrist/hand capsules are present.
CollisionSpec dual_arm_collision_spec(const CollisionSpec& collision);

struct CollisionReport {
  int active = 0;
  double min_gap = 1.0e9;
  bool separated = false;
  std::string closest;
  double wrist_slack = 1.0e9;
  std::string wrist_name;
  // slack < 0：手腕角度越过 |q7| <= q7_max - k*|q6|。单位弧度，不写入 min_gap。
  bool wrist_limit = false;
  double pair_closing_mps = 0.0;
  // 仅胶囊表面净距（米）低于 d_stop。
  bool inside_stop = false;
};

class SelfCollision {
 public:
  SelfCollision(const Kinematics& kin, const CollisionSpec& spec);

  bool enabled() const { return spec_.enable || spec_.wrist.enable; }
  const CollisionSpec& spec() const { return spec_; }
  const CollisionReport& last_report() const { return last_; }

  // 测量表面间隙与最近对名称；qdot 非零时估算最小间隙变化率（正=靠近）。
  CollisionReport measure(const Vec18& q, double dt,
                          const Vec18* qdot = nullptr) const;
  CollisionReport measure_clearance(const Vec18& q, double dt) const;

 private:
  struct Sense;
  Sense sense_at(const Vec18& q, double dt, bool with_gradients) const;
  void add_wrist(const Vec18& q, double dt, Sense& sensed) const;
  void remember(const Sense& sensed) const;
  double estimate_closing_rate(const Vec18& q, const Vec18& qdot, double dt,
                               const Sense& sensed) const;

  const Kinematics& kin_;
  CollisionSpec spec_;
  mutable CollisionReport last_;
  mutable bool has_report_ = false;
};

}  // namespace kmpc
