# 20261015 够点超时 → 行为树停 → 机器人回 HOME

数据：`问题整理/20261014_够点晃抖/data/20261015T083303Z/`  
装备日志：`kmpc move timeout/fail timeout_ms=60000`  
这是**老问题复发**：DDS 跨话题乱序把刚发的笛卡尔目标清掉，kmpc 没了球就追 `q_pref`（HOME）；装备侧 60s 等不到 `/kmpc/arrived`，任务失败，行为树断。

**一句话：回的那个姿势是 kmpc 自己的 HOME（`q_pref.yaml` default），不是华成的；行为树停是因为装备在等 arrived 等到超时，不是 BT 解析错误。**

---

## 1. 那个姿势是谁的？

终端 `ros2 topic echo /joint_states` 和 `真机双姿态往返测试.md` 里那条 `/kmpc/q_target` **数字一模一样**：

| 轴 | 弧度 | 角度 | 出处 |
| --- | --- | --- | --- |
| 腰 J1 | 0.139626 | **+8°** | `kmpc_cpp/config/q_pref.yaml` `stations.default` |
| 腰 J2 | −0.209440 | **−12°** | 同上 |
| 双臂 J2 | −0.610865 | **−35°** | 同上 |
| 双肘 J4 | −1.308997 | **−75°** | 同上 |
| 双腕 J5 | 0 | **0°** | 同上 |

这就是手册里写的 **算法 HOME**。华成够点不会停在这组角（华成左手够点 J5≈+56°、俯仰和≈−20°）。

头相机 −20°（`HeadCamera_Y_Joint`）不在 kmpc 的 18 轴里，是华成头控自己的，别跟 HOME 混。

`q_target` 示例里关节名写成了 `Chassis_Z_Joint*`，真机 `/joint_states` 是 `Chassis_Y_Joint*`——**名字写错、数字是对的**。kmpc 按名字填，名字对不上会走 fallback（仍是这份 q_pref）。

**当时（未改前）：enable true 且没有笛卡尔目标 → kmpc 追 HOME。** 这次就是这条语义被触发了。20261015 已按确认改掉：没球改为原地钉住；要回家必须发 HOME 的 `q_target`。

---

## 2. 这一趟时间线（jitter 实锤）

| t (s) | 发生了什么 |
| --- | --- |
| 0–33 | 机器人已经停在够点姿势：左 J2=+29.5°、J4=−122°、J5=+73°、腰 J2=−50°。kmpc 还没发 `/kmpc/status`（节点没起来或没在发） |
| 33.5 | 装备发 `enable=1` + `target_left z=0.863`（预接近）。机器人**纹丝不动 60s**——没人在跟这个球 |
| 93.5 | 装备超时：`enable=0` + `clear_targets`。`kmpc move timeout/fail timeout_ms=60000` |
| 100.1 | **kmpc 第一次出现 status**。`enable=1` + 同一个预接近球。eL 324→14 mm / 6s，笛卡尔在跟，J5 从 +73° 收到 +60° |
| 106.46 | 预接近结束：`enable=0`（顺手 `clear_targets`）→ **3 ms 后** `enable=1` + 抓取球 `z=0.713` |
| 107–112 | eL **瞬间变 0**（笛卡尔目标没了），关节沿 HOME 收：J5 +56°→0°，肘 −75°，腰 −12° |
| 112 以后 | 钉在 HOME，`held=True`，`arrived` 一直不是 True。装备再等 60s 超时，行为树左抓失败 |

mock_eye 只看到左抓一次、67s 后一次右抓（`action_id` 都是 1）——左抓失败后 BT 还去点了右眼，但左臂任务已经 `result:failed`，主流程断了。

`[BTArmAction] INPUT STR ERR` **不是死因**。那是 BT 节点找不到 `param_arm` 字符串、改走 `param_arm_cmd` 的 WARN，后面 `Goal accepted` / `SUCCEEDED` 的是别的短动作（张手等）。真正挂掉的是装备里 `execKmpcMoveToSync` 的 60s arrived 等待。

---

## 3. 根因（修过又复发，必须记在 kmpc 里）

装备 `ArmController::execKmpcMoveToSync` 每次够完（成功或超时）都做：

```text
enable false
clear_targets          # 话题 /kmpc/clear_targets
```

紧接着下一拍（预接近 → 抓取，只隔几毫秒）又做：

```text
enable true            # 此时没有笛卡尔球 → 核开始追 HOME
mode=single_ee
target_left/right      # 新球
```

**ROS 2 / DDS 不保证跨话题先后。** 上一拍的 `clear_targets` 可以晚于这一拍的 `target_left` 到达 kmpc，把刚设的球清掉。之后：

- kmpc 走关节 HOME（eL=0、status 仍 `mode=single_ee tracking_state=TRACKING`，看起来像在够，其实在回家）
- `/kmpc/arrived` 要求 `enabled && use_cart && tracker.arrived`——没球就永不 True
- 装备空等 60s → 任务失败 → 行为树停

这就是「有时过、有时不过」：乱序发生才炸。预接近那一拍（t=100，离上一次 clear 已经 6.5s）能跟到 14 mm；抓取那一拍（clear 和 new target 间隔 3 ms）被清掉。

历史上相关的硬约束已经写过，但没当成回归红线：

- `真机笛卡尔够点.md`：笛卡尔会挡住 `q_target`；`enable true` 不是 HOME 话题，没球才会追 HOME
- `kmpc_cpp/real/README.md` 同款
- 装备侧每次 waypoint 都「关使能 + 清球 + 再开使能 + 发新球」，把跨话题乱序暴露成必现窗口

---

## 4. 已按确认改掉（20261015）

不加「清球晚到就扔掉」的保险丝。按这三条落地：

1. **装备 `execKmpcMoveToSync`**：到位（或超时）只清这一拍的球（`clear_left` / `clear_right`），**不关使能**。清完等到 `arrived` 掉下去再返回，避免下一拍误触发。使能整段抓放一直开着，下一拍直接发新球。
2. **kmpc**：没发过 `q_target`、也没有笛卡尔球 → **原地钉住**，不再默认追 HOME。要回家必须发 HOME 的 `/kmpc/q_target`。
3. **启动顺序**仍要：先 launch kmpc，再给行为树回车。

---

## 5. 回归时盯什么

- `/kmpc/status`：`arrived=`、`eL=`、`eLori=`、`use_cart`（加上之后）。eL 从几十厘米单调下降，中途不得跳到 0 再往 HOME 收关节。  
- 装备日志：每一拍要有 `kmpc move arrived`，不许 `kmpc move timeout`。  
- 预接近 → 抓取两拍之间，`/kmpc/clear_targets` 不得出现。  
- J5 峰值仍按 20261015 三刀方案看（映射 + 屏障），本问题与三刀正交：三刀修的是拧腕，本问题修的是握手。
