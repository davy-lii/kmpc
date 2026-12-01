# 给华成：`joint_motion` 整段停发约 5.3 秒（2026-09-08）

## 先说清楚「整段卡死」是什么意思

不是网线拔了，也不是我们规划算法算不出来。

正常时这三路应一直在刷：

| 话题 | 谁发 | 正常频率 |
|------|------|----------|
| `/joint_states` | **华成** `xoip_robot_service` | 约 50 Hz |
| `/xoip/robot/stream_status` | **华成** 同一进程 | 连续 |
| `/xoip/robot/joint_motion_cmd` | 我们 KMPC | 25 Hz，腰/右臂/左臂各一条（`robot_id` = 3 / 1 / 2） |

这次在真机上，上面 **三路同时安静了约 5.3–5.7 秒**，三次，时长几乎一样。机器人看起来就是停住，过几秒再动。

我们侧的逻辑：`/joint_states` 超过 **0.5 s** 不来，KMPC 打 `no fresh /joint_states; not streaming`，**故意停发** `joint_motion_cmd`，避免在没有反馈时继续推。所以「指令也停了」是结果，不是原因。原因是华成节点这段时间既不发关节、也不发 `stream_status`。

恢复后，华成自己的 `stream_status` 连续几帧是：

- `stale = 1`
- `active = 0`
- `command_age_ms ≈ 5650`（驱动认为上一条命令已经旧了 5.6 秒）
- `command_count` 在空洞前后几乎不涨（中间没有在消化新令）

这是驱动自己承认「这段时间流控断了」，不是我们猜的。

---

## 环境

- 日期：2026-09-08
- 板：Thor，`ROS_DOMAIN_ID=20`
- 驱动容器：`integrate-ros2-humble-latest`
- 启动：`ros2 launch xoip_robot_service xoip_robot_service_bringup.launch.py`
- **没有** 起 `robot_brain.launch.py`（避免行为树抢臂）
- 控制容器：`kmpc`
- 启动：`ros2 launch kmpc_cpp kmpc_cpp_real.launch.py rviz:=false`
- 下发：`stream_mode=motion`，25 Hz，`acc_time=dec_time=0.025`，`dq_scale=0.1`
- 驱动版本（bringup 日志）：Host `1.9.80-main.aarch64.ES2A.e620eefe`，固件 `6.1.75-rk3576-A-1.3`，SDK Lib `V2.3.9`

原始记录（CSV，可直接打开）：

```text
/home/nvidia/workspaces/kmpc/logs/reach/20260908T194440Z/
  motion.csv     每条 /xoip/robot/joint_motion_cmd
  stream.csv     每条 /xoip/robot/stream_status
  reach.csv      50 Hz，含 /joint_states 与规划角
  events.csv     enable / HOME / 够点时刻
  latency.csv    每条 motion 是否被测量追上
```

记录器：`python3 /home/nvidia/workspaces/kmpc/kmpc_cpp/real/record_reach.py`  
摘要：`python3 /home/nvidia/workspaces/kmpc/kmpc_cpp/real/summarize_reach.py /home/nvidia/workspaces/kmpc/logs/reach/20260908T194440Z`

---

## 三次空洞（请厂家对 SDK 日志）

时间有两套：`t_s` 是记录器从启动起的秒；`t_ros` 是消息 `header.stamp`（和 KMPC 终端里的 `[1788896…]` 是同一套）。

| # | 何时（肉眼） | 记录器 `t_s` | ROS 时间 `t_ros` | `joint_motion_cmd` 空洞 | `stream_status` 空洞 |
|---|--------------|--------------|------------------|-------------------------|----------------------|
| 1 | 刚 enable、往 HOME 走，误差已小，容易看成停稳 | 39.27 → 44.51 | 1788896719.576 → 1788896724.817 | **5241 ms** | **5692 ms** |
| 2 | 左手够点中途，停约 5 秒 | 77.39 → 82.67 | 1788896757.696 → 1788896762.937 | **5274 ms** | **5687 ms** |
| 3 | 够点再停约 5 秒 | 86.75 → 92.03 | 1788896767.056 → 1788896772.297 | **5271 ms** | **5673 ms** |

三条 `robot_id`（1 右臂 / 2 左臂 / 3 腰）**同一时刻一起停、一起恢复**，不是某一轴单独卡。

KMPC 终端同一段（`state_timeout_sec=0.5`，超时后每秒一条）：

```text
[kmpc_node] no fresh /joint_states; not streaming   # 约 1788896719–6724
[kmpc_node] no fresh /joint_states; not streaming   # 约 1788896757–6762
[kmpc_node] no fresh /joint_states; not streaming   # 约 1788896767–6772
```

恢复瞬间 `stream.csv` 里 `robot_id=3` 的例子（第 2 次）：

| 字段 | 空洞前最后一帧 | 恢复后第一帧 |
|------|----------------|--------------|
| `t_ros` | 1788896757.230 | 1788896762.918 |
| `mode` | `joint_motion` | `joint_motion` |
| `command_count` | 929 | 929（随后才到 930） |
| `command_age_ms` | 11 | **5662** |
| `stale` | 0 | **1** |
| `active` | 1 | **0** |

第 1、3 次同样：`command_age_ms` 为 5675 / 5651，`stale=1`，`active=0`。

`reach.csv` 在空洞内：规划角、测量角、末端误差都是同一个数（没有新 `/joint_states`，记录器只能重复上一帧）。空洞一结束，关节和误差立刻继续走。所以不是规划在「蹲完再伸手」那种切相，切相不会让测量话题也停 5 秒。

---

## 请华成查什么

请在驱动进程里对上上述 `t_ros`（尤其 **1788896757–6763** 和 **1788896767–6773**）：

1. `xoip_robot_service_node` / `xoip_robot_node` 这两 5.3 秒里是否还在跑，有没有堵在 SDK 调用上（`moveJoints2`、协调运动、使能、报警）。
2. 伺服是否仍在 50 Hz 上报；若伺服有数、ROS 的 `/joint_states` 没有，是发布线程被堵住。
3. 启动日志里的 **ArmController 20Hz worker** 是否和 `joint_motion` 抢同一把锁；卡死时长三次都是 **5.27 s / 5.67 s**，很像一次阻塞超时，而不是随机调度抖动。
4. `stream_status.command_count` 为何在空洞里不增加；恢复后为何先 `stale=1, active=0` 再继续。
5. 是否与「协调运动 / 碰撞检测」有关（bringup 有 `Set coordinated motion config`、`Collision detect enable`）。

我们 **没有** 在卡顿期间改话题、没有切 `stream`/`motion`、没有起 `robot_brain`。KMPC 只订 `/joint_states`，只发 `/xoip/robot/joint_motion_cmd`（外加 enable 前已发过的目标）。

---

## 厂家若要自己复现

驱动已起来、伺服 on 之后，在 `kmpc` 容器：

```bash
# 终端 1
source /home/nvidia/workspaces/kmpc/kmpc_cpp/real/setup_real.sh
python3 /home/nvidia/workspaces/kmpc/kmpc_cpp/real/record_reach.py

# 终端 2 另开，等终端 1 出现 rows= 再 enable，走一段关节或笛卡尔即可
```

看 `motion.csv` 里同一 `robot_id` 相邻两行 `t_s` 差是否再次出现 **>5000 ms**。正常应为约 **40 ms**。

也可以不跑 KMPC，只盯驱动：

```bash
ros2 topic hz /joint_states
ros2 topic echo /xoip/robot/stream_status --field command_age_ms
```

若 `hz` 突然掉到 0、几秒后又回来，就是同一问题，与够点无关。
