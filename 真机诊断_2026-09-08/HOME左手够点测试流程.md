# 测试流程：先 HOME，再左手够远点

2026-09-08 真机用的流程。目的：录完整 CSV，看够远点是否分段、中间停顿从哪一层来。

人让开，急停在手。不要改 `dq_scale`（默认 0.1）。不要起 `robot_brain.launch.py`。

原始记录目录示例：`/home/nvidia/workspaces/kmpc/logs/reach/20260908T194440Z/`  
卡顿结论见同目录 [华成_joint_motion卡顿证据.md](华成_joint_motion卡顿证据.md)。

---

## 窗口

| 窗口 | 容器 | 干什么 |
|------|------|--------|
| **驱动** | `integrate-ros2-humble-latest` | 只跑华成 bringup，不要在这里发 `/kmpc/*` |
| **A** | `kmpc` | 只跑 `kmpc_cpp_real.launch.py` |
| **D** | `kmpc` | 只跑 `record_reach.py`，**enable 之前**开 |
| **C** | `kmpc` | 只发 clear / enable / HOME / `target_left` |

每个 `kmpc` 窗口：

```bash
docker exec -it kmpc bash
source /home/nvidia/workspaces/kmpc/kmpc_cpp/real/setup_real.sh
```

驱动窗口：

```bash
docker exec -it integrate-ros2-humble-latest bash
cd /home/workspaces/integrate/huacheng/equip_service
source /home/workspaces/integrate/huacheng/huacheng_sdk/1.0.4/install/setup.bash
source install/setup.bash
```

（若平时 source 路径不同，以能 `ros2 launch xoip_robot_service` 为准。）

---

## 1. 驱动（先起）

```bash
ros2 launch xoip_robot_service xoip_robot_service_bringup.launch.py
```

等到 `robot_id=1、2、3、4 servo enable success`，以及 `登录成功` / `脱离成功`。  
**不要** 再启 `robot_brain`。

---

## 2. 窗口 A（还不会动）

```bash
cd /home/nvidia/workspaces/kmpc
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py rviz:=false
```

必须看到：`enable=0`、`dq_scale=0.100`、`stream_mode=motion publish=25Hz`。

---

## 3. 窗口 D（还不会动，enable 之前开）

```bash
python3 /home/nvidia/workspaces/kmpc/kmpc_cpp/real/record_reach.py
```

等到 `recording → .../logs/reach/<stamp>/`，每秒有 `rows=`。  
会写出：`reach.csv`、`events.csv`、`motion.csv`、`stream.csv`、`latency.csv`。

---

## 4. 窗口 C（一次贴一条，等提示符回来）

可选，看是否已有 `/joint_states`：

```bash
ros2 topic echo /joint_states --once
```

清笛卡尔（不动）：

```bash
ros2 topic pub --once /kmpc/clear_targets std_msgs/msg/Empty {}
```

开控制（会开始往 `q_pref` / 已粘住的 `q_target` 走）：

```bash
ros2 topic pub --once /kmpc/enable std_msgs/msg/Bool "{data: true}"
```

再发 HOME（enable=true 就会动；已在 HOME 也发）：

```bash
ros2 topic pub --once /kmpc/q_target sensor_msgs/msg/JointState "{
  name: [Chassis_Z_Joint1, Chassis_Z_Joint2, Chassis_Z_Joint3, Chassis_Z_Joint4,
         RightArm_Z_Joint1, RightArm_Z_Joint2, RightArm_Z_Joint3, RightArm_Z_Joint4,
         RightArm_Z_Joint5, RightArm_Z_Joint6, RightArm_Z_Joint7,
         LeftArm_Z_Joint1, LeftArm_Z_Joint2, LeftArm_Z_Joint3, LeftArm_Z_Joint4,
         LeftArm_Z_Joint5, LeftArm_Z_Joint6, LeftArm_Z_Joint7],
  position: [0.13962634016, -0.20943951024, 0.0, 0.0,
             0.0, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0,
             0.0, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0]
}"
```

窗口 D 应出现 `event q_target`。等到腰 J2 ≈ -12°、双肘 ≈ -75°，再停稳 2–3 秒。乱跳立刻：

```bash
ros2 topic pub --once /kmpc/enable std_msgs/msg/Bool "{data: false}"
```

HOME 停稳后发左手远点（**会动**）：

```bash
ros2 topic pub --once /kmpc/target_left geometry_msgs/msg/PoseStamped \
"{
  header: {frame_id: 'base_link'},
  pose: {
    position: {x: 0.367, y: 0.611, z: 0.720},
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
  }
}"
```

窗口 D 应出现 `event target_left`，心跳 `cart=1`，`eL` 先大约 0.6 m。看完动作后：

```bash
ros2 topic pub --once /kmpc/enable std_msgs/msg/Bool "{data: false}"
```

再在窗口 D **Ctrl+C**。不要先杀窗口 A 的 launch。终端会打印 `saved /home/nvidia/workspaces/kmpc/logs/reach/<stamp>`。

---

## 5. 摘要

把上一步的 stamp 换进去（不要留 `<刚才那个目录>`）：

```bash
python3 /home/nvidia/workspaces/kmpc/kmpc_cpp/real/summarize_reach.py \
  /home/nvidia/workspaces/kmpc/logs/reach/20260908T194440Z
```

2026-09-08 这一次 stamp 就是 `20260908T194440Z`。`events.csv` 应对上：`enable` → `q_target`（HOME）→ `target_left`。

---

## 对照：停顿 5 秒时看哪一列

| 现象 | 说明 |
|------|------|
| `motion.csv` 同一 `robot_id` 相邻 `t_s` 差 **>5000 ms**，腰/左/右同时出现 | 下发整段停了 |
| 同时 `stream.csv` 也空 5 秒多，恢复帧 `stale=1`、`command_age_ms≈5600` | 华成驱动自己也断了，把 [华成_joint_motion卡顿证据.md](华成_joint_motion卡顿证据.md) 发给厂家 |
| 窗口 A 同期 `no fresh /joint_states; not streaming` | KMPC 因没有测量而停发，是保护不是规划切相 |
| `eL` 连续下降、`motion` 间隔仍约 40 ms | 规划在走，不是这次 5 秒停顿 |

急停（任何时候）：

```bash
ros2 topic pub --once /kmpc/enable std_msgs/msg/Bool "{data: false}"
```
