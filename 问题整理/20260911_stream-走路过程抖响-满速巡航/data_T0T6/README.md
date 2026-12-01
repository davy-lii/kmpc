# T0–T6 数据包（拉曲线用）

原始包仍在 `logs/jitter/p0_T*`、`bags/p0_T*`、`logs/jitter/listen_arm_sweep`，**没有覆盖**。  
这里是整理副本：`csv/` 是 jitter 拷贝；`bags/` 是指向原 bag 的符号链接。

人耳（2026-09-15）：**L0 > L1 > L5**（满速全身 > 半速全身 > 满速单轴 R2）。听感是快则响得密/快，慢则响得疏/慢。L6 平移 **仍有声音**。

---

## 对照表

| 编号 | 原目录 | 工况 | 人耳 | 拉曲线先看 |
|------|--------|------|------|------------|
| T0 | `p0_T0` | stream 满速全身 HOME↔A，`dq_scale=0.1` | 最响（L0） | R2 / L1 / L7 `_cmd` 步长 0.126051°/20 ms |
| T1 | `p0_T1` | 半速、ā 不变，`dq_scale=0.05 accel_s=0.25` | 比 T0 轻（L1） | 同上，步长 0.063025° |
| T2 | `p0_T2` | 半速、全软，`dq_scale=0.05 accel_s=0.50` | 本轮没听 | 与 T1 几乎同形 |
| T3 | `p0_T3` | **motion**，轨迹未配对 | 作废对照 | `specify_global_speed` 全 0；别当同速度接口对照 |
| T4 | `p0_T4` | 中点目标，仍 `elbow_clip` | 作废对照 | 限位内对照没做成 |
| T5 | `p0_T5` | 满速，只动 R2 | 最静（L5） | 只有 R2 巡航 0.126051° |
| T6 | `listen_arm_sweep` | 满速，只动 R1 −35° 平移（L6） | 仍响 | **R1** `_cmd` 步长 0.126051°/20 ms，去程 5.98 s |

启动日志（T6 与 T0 相同）：

```
dt=0.020s rate=50.0Hz
stream_mode=stream publish=250Hz interp=1 otg=0 catch=0.020 accel_s=0.500 jerk_s=0.080 dq_scale=0.100
```

T6 实测：R1 0→−34.95°，中位步长 **−0.126051°/20 ms**（满 `dq_scale` 台阶），`nbrk` 17–18，`err_inf` 峰 0.62°，`flips=0`。R2 几乎不动（去程峰峰值 0.05°）。

---

## T6 不是点到点全程插补

**不是。** L6 只换了目标（【SWEEP−】），节点还是 kmpc 这一套：

- QP **每 20 ms** 给一个新的 `q_qp`
- 插补器 `begin_qp_segment` 追这 20 ms 小目标
- 250 Hz `step(0.004)` 只是把这条折线加密发给 stream

这和「HOME→目标一次规划完、中间 250 Hz 光滑 S 曲线」不是一回事。T6 巡航 Δq 和 T0 长轴是同一个常数 0.126051°，说明仍在满速 20 ms 台阶上走，所以 L6 有声音 **不能** 用来否定「全程一次插值会静」。要验证那个假说，必须另写一条一次规划的 250 Hz 插值，不能再用现在的 `kmpc_cpp_real.launch.py`。

---

## CSV 列（`csv/T*_jitter.csv`）

50 Hz。`t_s` 是记录器单调时钟。角度在文件里是 **弧度**，`err_inf_deg` 是度。

常用列：

- `t_s`, `enable`, `status`（里面有 `held` / `nbrk` / `sfix`）
- `{关节}_meas` / `{关节}_cmd` / `{关节}_err` / `{关节}_dq`
- `err_inf_deg`, `dq_sign_flips_cum`
- `js_stamp_s`, `cmd_stamp_s`（header，做时间对齐）

关节短名：腰 J1–J4 = `Chassis_*`；右臂 R1–R7 = `RightArm_Z_Joint1..7`；左臂 L1–L7 = `LeftArm_*`。  
T0/T1/T2 看 **R2**；T5 看 **R2**；T6 看 **R1**。

画步长：`np.diff(cmd) * 180/pi`，对 `t_s` 的差约 0.02 s。

250 Hz 命令用 `bags/T*/` 里的 `/xoip/robot/joint_stream_cmd`（每个 tick 3 个 `robot_id`：1 右臂、2 左臂、3 腰）。T6 平移看 rid=1 的 `joints[0]`（R1，单位度）。

---

## 人耳怎么读（还没结案）

L0>L1>L5，且「快则响得快」：更像 **巡航速度在调制噪声的疏密/音调**（齿轮啮合或结构被斜坡拖着），不是半速换了一种机理。  
L5 比 L1 更静：轴数/耦合也有份，单轴满速不如全身半速响。  
L6 仍响：简单平移 + 满速 20 ms 台阶就够出声，问题不必须是 HOME↔A 全身姿态。

下一步若要切开「一次 S 曲线 vs 20 ms 重瞄」，不要再拿 T6 当那个对照。操作手册：[`../测试记录-P2P点到点L6.md`](../测试记录-P2P点到点L6.md)。脚本：`kmpc_cpp/real/p2p_stream_l6.py`。数据目录用 `p2p_l6_sweep`，不要覆盖本目录。
