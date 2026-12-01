# stream：短轴钉住之后，走路过程仍抖仍响（满 QP 巡航）

主文：[`问题总结.md`](问题总结.md)。

包：`logs/jitter/20260910T070606Z`。  
终端：`rows=4400 enable=True cmd=yes |meas-cmd|_∞=0.00deg dq_sign_flips=0` 然后 Ctrl+C。  
`∞=0` / `flips=0` 是**停住之后**的最后一秒，不是走路段。走路段 `err_inf` 最大 **0.63°**，指令本身单调、QP 不翻号。

`stream_mode:=stream`（`interp_enable` 默认 true），`publish=250Hz`，`accel_s=0.500 jerk_s=0.080`，`dq_scale=0.1`。HOME→A→HOME。

**不是前两档复发。** 前两档要过的数这包都过了：

| 档 | 病 | 这包 |
|----|----|------|
| [`../20260911_stream-50hz到250hz-平滑刹车/`](../20260911_stream-50hz到250hz-平滑刹车/) | 每格 `q_qp` 当停车点 → 长轴 50 Hz 休息-再走 | R2 巡航 \(\Delta q\) 钉死 **0.1261°/20 ms**，加速度反号 **0%** |
| [`../20260911_stream-走路短轴猎振/`](../20260911_stream-走路短轴猎振/) | L2 3 Hz jerk 盒极限环，`dq_sign_flips=253` | L2 ~0.22 s 后钉死（末端有一刀切，见主文 §3.6），过零 **0**，flips **0**，`nbrk` 中段 **14** |

也不是 [`../20260910_到点晃-指令已停结构还在摇/`](../20260910_到点晃-指令已停结构还在摇/)：到 A / HOME 后指令峰峰值 **0.000°**、`held=True`、`err_inf` 68.0 s 后 ≤0.004°。人说的抖响发生在**还在走的时候**。

新病（候选、未结案）：按轴 FSM 让插补器第一次真正跟上 QP（巡航 = 满 `dq_scale·dq_max`），走路从 ~6.1 s 收到 **~3.8 s**。`PluseToServo` 只有角、测量表观落后 ~0.5°（**含反馈保持结构，不可折算成伺服滞后**；主文 §3.2）。50 Hz jitter 看不见 4 ms 格。

外部评审（`../robot_jitter_external_review.md`）成立条目与更正见主文 **§8**；P0 取证步骤见 [`测试记录-P0补证.md`](测试记录-P0补证.md)。人耳对照见 [`测试记录-listen人耳对照.md`](测试记录-listen人耳对照.md)。T0–T6 曲线数据见 [`data_T0T6/`](data_T0T6/)。

当前要跑的点到点对照是华成右臂 reset 脚本（只发 `robot_id=1`、250 Hz 直线插值）：[`测试记录-reset右臂stream点到点.md`](测试记录-reset右臂stream点到点.md)。  
作废的全身 S 曲线尝试见 [`测试记录-P2P点到点L6.md`](测试记录-P2P点到点L6.md)，不要再跑 `p2p_stream_l6.py`。

**现在测发流独立线程**（分轴 HOME↔A、launch 参数、够点+锁腰）：[`测试README-发流独立线程.md`](测试README-发流独立线程.md)。
