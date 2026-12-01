#pragma once
// 规划/认证/发送共用的自碰查询与停距估算。

#include <string>

#include "kmpc/config.hpp"
#include "kmpc/kinematics.hpp"
#include "kmpc/trajectory_package.hpp"
#include "kmpc/types.hpp"

namespace kmpc {

enum class CollisionClearance {
  Clear = 0,
  TooClose = 1,
  Unknown = 2,
};

struct CollisionBrakeParams {
  // 从发现余量不足到停稳的保守反应+制动时间（秒）。
  double reaction_plus_stop_s = 0.35;
  // 额外位置/同步误差（米），与 d_stop 相加构成硬净空。
  double position_sync_error_m = 0.01;
  // 局部进度减速滞回：离开影响区后保持 scale 的下限比进入阈值大这么多（米）。
  double limit_hysteresis_m = 0.015;
};

struct CollisionStateQuery {
  CollisionClearance status = CollisionClearance::Unknown;
  double min_gap_m = 1.0e9;
  std::string closest_pair;
  double pair_closing_mps = 0.0;
  double hard_clearance_m = 0.0;
  double stop_margin_m = 0.0;
  bool approaching = false;
  const char* reason = "not_checked";
};

CollisionStateQuery check_state(const Kinematics& kin, const CollisionSpec& spec,
                                const Vec18& q, const Vec18* qdot = nullptr,
                                double dt = 0.02);

bool curve_samples_clear(const JointCurve& samples, const Kinematics& kin,
                         const CollisionSpec& spec, double* min_gap_m,
                         std::string* closest_pair, std::string* fault);

// 按曲线节点速率上限叠加自碰局部减速（不改几何 q(s)）。
void apply_collision_caps_to_node_rates(
    const JointCurve& samples, const Kinematics& kin,
    const CollisionSpec& spec, const CollisionBrakeParams& params,
    std::vector<double>* node_rate_ds_dt);

}  // namespace kmpc