# motion：到 A 不停

主文：[`问题总结.md`](问题总结.md)。

HOME→A 到了还动、指令折返，**不是姿态 A 发错**。KMPC 指令速度和华成伺服速度各走各的，指令快、伺服慢，就会撞 `cmd_reset`。

**只出在 `stream_mode=motion`（`joint_motion_cmd` → `moveJoints2` + `specify_global_speed`）。** `stream` 走 `PluseToServo`，没有 specify，伺服跟的就是我们发的角；到 A 不停这档对 stream 不成立。`cmd_reset` 两边都有，但 stream 跟踪误差远小于 8.6°。

| 趟 | 包 | 原因 | 当时怎么过 |
|----|----|------|------------|
| 第一次 | 无 jitter 编号（2026-09-10） | yaml 10–20% 配 `dq_scale=0.3` | `dq_scale ≲ global_speed/100`；40% 配 0.4，`specify=0` 继承 |
| 第二次 | `logs/jitter/20260909T235747Z` | P0 把 `specify` 发成 ~0.28（yaml 的 28%） | 分母改成 `dq_scale·dq_max`，巡航 `specify≈1` |

对照能停：`logs/jitter/20260909T232209Z`（同样 `dq_scale=0.4`，当时 `specify=0`）。

晃档（2×、到点还摇）是另一档：[`../20260910_到点晃-指令已停结构还在摇/`](../20260910_到点晃-指令已停结构还在摇/)。OTG 档：[`../20260909_motion终点OTG刹车/`](../20260909_motion终点OTG刹车/)。
