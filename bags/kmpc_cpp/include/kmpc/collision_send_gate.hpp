#pragma once
// V2 发送侧：沿已认证 q(s) 单调前进，仅缩放进度时钟，不反向推关节。

#include "kmpc/collision_query.hpp"
#include "kmpc/config.hpp"
#include "kmpc/kinematics.hpp"
#include "kmpc/trajectory_package.hpp"

namespace kmpc {

enum class CollisionSendMode {
  Normal = 0,
  Limiting = 1,
  Braking = 2,
  Stopped = 3,
  Locked = 4,
};

// 与 V2ExecutionState::fault_ 分离：跨 adopt / 重规划保持，直到显式 clear。
class CollisionSendGate {
 public:
  void reset_session() {
    mode_ = CollisionSendMode::Normal;
    progress_scale_ = 1.0;
    lock_reason_.clear();
    latched_stop_ = false;
  }

  void clear_collision_lock() {
    if (mode_ == CollisionSendMode::Locked) {
      reset_session();
    }
  }

  CollisionSendMode mode() const { return mode_; }
  bool locked() const { return mode_ == CollisionSendMode::Locked; }
  const char* lock_reason() const { return lock_reason_.c_str(); }
  double progress_scale() const { return progress_scale_; }

  // 在 advance 之后、发候选之前调用。qdot 来自轨迹时间采样。
  void update_before_send(const Kinematics& kin, const CollisionSpec& spec,
                          const CollisionBrakeParams& params,
                          const TrajectoryPackage& package, double exec_t_s,
                          const Vec18& q_at_t, const Vec18& qdot_at_t);

 private:
  CollisionSendMode mode_ = CollisionSendMode::Normal;
  double progress_scale_ = 1.0;
  bool latched_stop_ = false;
  std::string lock_reason_;
};

}  // namespace kmpc