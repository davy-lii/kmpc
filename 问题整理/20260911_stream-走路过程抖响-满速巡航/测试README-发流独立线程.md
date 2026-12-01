# 发流独立线程：测试单

对照：[`250hz发流独立线程-开发方案.md`](250hz发流独立线程-开发方案.md)。  
关节数字来自 HOME / 姿态 A，不要手改。乱跳立刻 `enable false`。不要动驱动 yaml。只许一个 kmpc launch。

笛卡尔会挡住 `q_target`：够完点必须先 `clear_targets` 再发 HOME。

---

## 0. 窗口

| | 在哪 | 先做 |
|--|------|------|
| ① 驱动 | `docker exec -it integrate-ros2-humble-latest bash` | 已在跑就别动 |
| ② launch | `docker exec -it kmpc bash` | `source /home/nvidia/workspaces/kmpc/kmpc_cpp/real/setup_real.sh` |
| ③ 发令 | 同上另开 | 同上。**不要在 launch 窗 pub** |
| ④ jitter / bag | 同上 | 同上 |

窗口①若还没起：

```bash
export ROS_DOMAIN_ID=20
cd /home/workspaces/integrate/huacheng/equip_service
source /home/workspaces/integrate/huacheng/huacheng_sdk/20260824/install/setup.bash
source install/setup.bash
ros2 launch xoip_robot_service xoip_robot_service_bringup.launch.py
```

等到 servo enable success。另窗：`ros2 param get /xoip_robot_node stream_control_rate` 必须 `250.0`。

---

## 1. launch 参数（后续怎么调）

真机默认（不写就是这个）：`auto_enable=false`、`rviz=false`、`dq_scale=0.1`、`stream_mode=motion`。

本档主测：

```bash
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py stream_mode:=stream interp_enable:=true
```

核对（对不上整趟作废）：

```
stream_mode=stream publish=250Hz interp=1 otg=0 catch=0.020 accel_s=0.500 jerk_s=0.080 dq_scale=0.100
stream_io dedicated_thread=1 debug_q_hz=50
```

| 参数 | 默认 | 干什么 |
|------|------|--------|
| `stream_mode` | `motion` | `stream` = 发 `/xoip/robot/joint_stream_cmd`（本档）。`motion` = 发 `joint_motion_cmd`，华成自己插补，**不是本档主测** |
| `interp_enable` | `true` | 仅 `stream` 有效。`true`：节点 250 Hz 自插补。`false`：50 Hz 硬台阶直接发角，对照「台阶仍响」 |
| `stream_hz` | `250` | 自插补发令频率，须和驱动 `stream_control_rate` 一致。不要为了 motion 改 yaml |
| `stream_dedicated_thread` | `true` | `true`：独立线程 `sleep_until(4ms)` 发流（本档药）。`false`：回退 wall timer + 单线程 spin |
| `stream_debug_q_hz` | `50` | `/kmpc/debug/q` 频率。`0`=不发。250 Hz 对照看 bag 里的 `joint_stream_cmd` |
| `dq_scale` | `0.1` | 只乘 Safety 之后的下发步，不改 Hessian。`0` 冻住，`1` 满 QP 步。stream 下和 `global_speed` 无关 |
| `interp_accel_s` | `0.50` | 加到巡航的时间；`a_bar = v_bar / accel_s`。加大 → 更软、刹车距更长 |
| `interp_jerk_s` | `0.08` | 0 到 `a_bar` 的 jerk 时间。S 曲线，消起步/刹车喀哒 |
| `interp_catch_s` | `0.02` | 走路用 `max(catch, dt)`；到点刹车看 `s_stop` |
| `waist_locked` | `false` | launch 时就焊死腰 4 轴。够点建议运行时再发话题（见 §4），不要默认开 |
| `auto_enable` | `false` | 真机禁止 `true` |
| `otg_enable` | `false` | 只对 `motion` 有意义。本档不要开 |

常用对照一行：

```bash
# 本档主测（独立线程 250 Hz 插补）
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py stream_mode:=stream interp_enable:=true

# 无插补 50 Hz 台阶（应更台阶、更响）
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py stream_mode:=stream interp_enable:=false

# 半速（dq_scale 减半；accel_s 也减半则 ā 不变）
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py stream_mode:=stream interp_enable:=true dq_scale:=0.05 interp_accel_s:=0.25

# 只降速、ā 变软
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py stream_mode:=stream interp_enable:=true dq_scale:=0.05

# 发流线程失败回退（不必改 stream_mode）
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py stream_mode:=stream interp_enable:=true stream_dedicated_thread:=false

# 华成插补（另一套接口，不作本档失败主退路）
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py stream_mode:=motion
```

`interp_enable:=false` 时启动行应是 `publish=50Hz interp=0`，**没有** `dedicated_thread=1`（插补关了就不跑发流线程）。

---

## 2. 一趟怎么跑（关节姿态）

TAG 自己换：`full` / `left` / `right` / `waist` / `waist_left` / `waist_right`。重跑先确认废包再 `rm -rf`。

**② 启动**（已有旧 kmpc 先 Ctrl+C）后，**④ 录**（enable 之前开）：

```bash
KMPC_JITTER_DIR=/home/nvidia/workspaces/kmpc/logs/jitter/stream_thread_TAG python3 /home/nvidia/workspaces/kmpc/kmpc_cpp/real/record_jitter.py
```

```bash
cd /home/nvidia/workspaces/kmpc && ros2 bag record -o bags/stream_thread_TAG \
  /xoip/robot/joint_stream_cmd /joint_states /kmpc/debug/q /kmpc/debug/dq /kmpc/debug/status
```

人让开，急停在手。**③**：

```bash
ros2 topic pub --once /kmpc/clear_targets std_msgs/msg/Empty {}
ros2 topic pub --once /kmpc/waist_locked std_msgs/msg/Bool "{data: false}"
ros2 topic pub --once /kmpc/enable std_msgs/msg/Bool "{data: true}"
```

④ 看到 `held=True` 且 `|meas-cmd|_∞≈0` → 发本节选的【目标】→ 停稳 3 s → 发【HOME】→ 停稳 3 s →

```bash
ros2 topic pub --once /kmpc/enable std_msgs/msg/Bool "{data: false}"
```

停：bag Ctrl+C → jitter Ctrl+C（要看到 `saved .../jitter.csv`）→ launch Ctrl+C。

人耳只打 **去程巡航**。到点应仍静。

---

## 3. 关节目标（都是 HOME 底 + A 的一部分）

18 轴顺序：腰 J1–J4，右臂 R1–R7，左臂 L1–L7。  
【A-左臂】只左臂去 A，腰和右臂钉 HOME；其余同理。先 HOME 停稳再发目标。

### 【HOME】（每趟都要回）

```bash
ros2 topic pub --once /kmpc/q_target sensor_msgs/msg/JointState "{
  name: [Chassis_Y_Joint1, Chassis_Y_Joint2, Chassis_Y_Joint3, Chassis_Z_Joint4,
         RightArm_Z_Joint1, RightArm_Z_Joint2, RightArm_Z_Joint3, RightArm_Z_Joint4,
         RightArm_Z_Joint5, RightArm_Z_Joint6, RightArm_Z_Joint7,
         LeftArm_Z_Joint1, LeftArm_Z_Joint2, LeftArm_Z_Joint3, LeftArm_Z_Joint4,
         LeftArm_Z_Joint5, LeftArm_Z_Joint6, LeftArm_Z_Joint7],
  position: [0.13962634016, -0.20943951024, 0.0, 0.0,
             0.0, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0,
             0.0, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0]
}"
```

### 【A】全身（原 T20，18 轴一起走）

```bash
ros2 topic pub --once /kmpc/q_target sensor_msgs/msg/JointState "{
  name: [Chassis_Y_Joint1, Chassis_Y_Joint2, Chassis_Y_Joint3, Chassis_Z_Joint4,
         RightArm_Z_Joint1, RightArm_Z_Joint2, RightArm_Z_Joint3, RightArm_Z_Joint4,
         RightArm_Z_Joint5, RightArm_Z_Joint6, RightArm_Z_Joint7,
         LeftArm_Z_Joint1, LeftArm_Z_Joint2, LeftArm_Z_Joint3, LeftArm_Z_Joint4,
         LeftArm_Z_Joint5, LeftArm_Z_Joint6, LeftArm_Z_Joint7],
  position: [0.18198548190439706, -0.2467721018742138, -0.23006930479421167, -5.235987801495996e-05,
             -0.1962971764444284, -0.23821999253418324, -0.1486845999095033, -1.435812542205631,
             -0.052691491049815194, -0.13435544501957516, -0.19270180910428053,
             0.2853613393589756, -0.6142686249130821, 0.10957176830967513, -1.3878683188912069,
             0.06625269847228378, 0.10386454751460808, 0.36779323247381673]
}"
```

### 【A-左臂】只动左臂

```bash
ros2 topic pub --once /kmpc/q_target sensor_msgs/msg/JointState "{
  name: [Chassis_Y_Joint1, Chassis_Y_Joint2, Chassis_Y_Joint3, Chassis_Z_Joint4,
         RightArm_Z_Joint1, RightArm_Z_Joint2, RightArm_Z_Joint3, RightArm_Z_Joint4,
         RightArm_Z_Joint5, RightArm_Z_Joint6, RightArm_Z_Joint7,
         LeftArm_Z_Joint1, LeftArm_Z_Joint2, LeftArm_Z_Joint3, LeftArm_Z_Joint4,
         LeftArm_Z_Joint5, LeftArm_Z_Joint6, LeftArm_Z_Joint7],
  position: [0.13962634016, -0.20943951024, 0.0, 0.0,
             0.0, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0,
             0.2853613393589756, -0.6142686249130821, 0.10957176830967513, -1.3878683188912069,
             0.06625269847228378, 0.10386454751460808, 0.36779323247381673]
}"
```

### 【A-右臂】只动右臂

```bash
ros2 topic pub --once /kmpc/q_target sensor_msgs/msg/JointState "{
  name: [Chassis_Y_Joint1, Chassis_Y_Joint2, Chassis_Y_Joint3, Chassis_Z_Joint4,
         RightArm_Z_Joint1, RightArm_Z_Joint2, RightArm_Z_Joint3, RightArm_Z_Joint4,
         RightArm_Z_Joint5, RightArm_Z_Joint6, RightArm_Z_Joint7,
         LeftArm_Z_Joint1, LeftArm_Z_Joint2, LeftArm_Z_Joint3, LeftArm_Z_Joint4,
         LeftArm_Z_Joint5, LeftArm_Z_Joint6, LeftArm_Z_Joint7],
  position: [0.13962634016, -0.20943951024, 0.0, 0.0,
             -0.1962971764444284, -0.23821999253418324, -0.1486845999095033, -1.435812542205631,
             -0.052691491049815194, -0.13435544501957516, -0.19270180910428053,
             0.0, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0]
}"
```

### 【A-腰】只动腰

```bash
ros2 topic pub --once /kmpc/q_target sensor_msgs/msg/JointState "{
  name: [Chassis_Y_Joint1, Chassis_Y_Joint2, Chassis_Y_Joint3, Chassis_Z_Joint4,
         RightArm_Z_Joint1, RightArm_Z_Joint2, RightArm_Z_Joint3, RightArm_Z_Joint4,
         RightArm_Z_Joint5, RightArm_Z_Joint6, RightArm_Z_Joint7,
         LeftArm_Z_Joint1, LeftArm_Z_Joint2, LeftArm_Z_Joint3, LeftArm_Z_Joint4,
         LeftArm_Z_Joint5, LeftArm_Z_Joint6, LeftArm_Z_Joint7],
  position: [0.18198548190439706, -0.2467721018742138, -0.23006930479421167, -5.235987801495996e-05,
             0.0, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0,
             0.0, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0]
}"
```

### 【A-腰+左臂】腰和左臂，右臂钉 HOME

```bash
ros2 topic pub --once /kmpc/q_target sensor_msgs/msg/JointState "{
  name: [Chassis_Y_Joint1, Chassis_Y_Joint2, Chassis_Y_Joint3, Chassis_Z_Joint4,
         RightArm_Z_Joint1, RightArm_Z_Joint2, RightArm_Z_Joint3, RightArm_Z_Joint4,
         RightArm_Z_Joint5, RightArm_Z_Joint6, RightArm_Z_Joint7,
         LeftArm_Z_Joint1, LeftArm_Z_Joint2, LeftArm_Z_Joint3, LeftArm_Z_Joint4,
         LeftArm_Z_Joint5, LeftArm_Z_Joint6, LeftArm_Z_Joint7],
  position: [0.18198548190439706, -0.2467721018742138, -0.23006930479421167, -5.235987801495996e-05,
             0.0, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0,
             0.2853613393589756, -0.6142686249130821, 0.10957176830967513, -1.3878683188912069,
             0.06625269847228378, 0.10386454751460808, 0.36779323247381673]
}"
```

### 【A-腰+右臂】腰和右臂，左臂钉 HOME

```bash
ros2 topic pub --once /kmpc/q_target sensor_msgs/msg/JointState "{
  name: [Chassis_Y_Joint1, Chassis_Y_Joint2, Chassis_Y_Joint3, Chassis_Z_Joint4,
         RightArm_Z_Joint1, RightArm_Z_Joint2, RightArm_Z_Joint3, RightArm_Z_Joint4,
         RightArm_Z_Joint5, RightArm_Z_Joint6, RightArm_Z_Joint7,
         LeftArm_Z_Joint1, LeftArm_Z_Joint2, LeftArm_Z_Joint3, LeftArm_Z_Joint4,
         LeftArm_Z_Joint5, LeftArm_Z_Joint6, LeftArm_Z_Joint7],
  position: [0.18198548190439706, -0.2467721018742138, -0.23006930479421167, -5.235987801495996e-05,
             -0.1962971764444284, -0.23821999253418324, -0.1486845999095033, -1.435812542205631,
             -0.052691491049815194, -0.13435544501957516, -0.19270180910428053,
             0.0, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0]
}"
```

建议顺序：左臂 → 右臂 → 腰 → 腰+左 → 腰+右 → 全身 A。每趟都回 HOME。不要一次发好几种。

---

## 4. 够目标点（笛卡尔，和上面的 `q_target` 分开跑）

谁动看 **话题名**，不看 `y` 正负。`y` 只是点在车体哪侧（左 `+y`、右 `-y`）。  
不要让右手去够左侧点（会穿躯干）。

| 何时 | 发什么 | 谁动 |
|------|--------|------|
| 要左手够 | `/kmpc/target_left` | **只有左臂**跟球；右臂大致停着。腰默认会蹲/补位，所以够点前要锁腰 |
| 要右手够 | `/kmpc/target_right` | **只有右臂**跟球 |
| 两只都发过、没 clear | 双手各够各的 | 本档不要这么干，一次一侧 |
| 发完还想回 HOME | 先 `clear_targets`（不动），再发【HOME】 | 不清就发 HOME，看起来像「发了不动」 |

单位：米，`frame_id` 必须 `base_link`。四元数 `{0,0,0,1}` = 只跟位置、不跟掌心朝向。`--once` 就粘住，不必一直刷。

**HOME + 锁腰，下面这对远点几何上够得着。** HOME 掌心大约 `(0.61, ±0.37, 1.20)`，目标 `(0.367, ±0.611, 0.720)`，差约 **0.59 m**（主要往下 48 cm、往外、往回）。腰焊死后 7 轴 IK 能收到 `arrived` 的 1 cm 里，关节不顶限位，重心比 HOME 更靠里（工作墙 `p_x≤0.053` 不会挡）。09-08 没锁腰时腰会蹲，是调度爱用腰，**不是锁腰就够不到**。

仍有的风险：

- 手从 1.20 m 降到 0.72 m，前方桌子/工装会撞。人让开，看清落点。
- C++ **没有自碰**。终点肘/掌在躯干盒外，路径是往外下探，比横穿安全，仍要盯着。
- 核不拒远点：万一 QP 跟不满，`eL`/`eR` 会停在几厘米、`arrived=False`，手臂一直使劲。觉得顶住了就 `enable false`。
- 一次只够一侧。右手去够 `y>0` 会穿躯干。
- `dq_scale=0.1` 大约数秒才走完，正常。

第一枪只想听发流、不关心远点：把 xyz 改成当前掌心偏 **5–8 cm**，不要用这个 0.59 m 点。

### 够点流程（③）

enable 已 true，先在 HOME 停稳。然后：

```bash
# 1. 锁腰（status 里 waist_locked=True；焊死腰 4 轴）
ros2 topic pub --once /kmpc/waist_locked std_msgs/msg/Bool "{data: true}"
```

再发下面两条里的 **一条**。

左手够点（2026-09-08 真机用过，右手点的左右对称）：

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

右手够点（同一套）：

```bash
ros2 topic pub --once /kmpc/target_right geometry_msgs/msg/PoseStamped \
"{
  header: {frame_id: 'base_link'},
  pose: {
    position: {x: 0.367, y: -0.611, z: 0.720},
    orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}
  }
}"
```

看 `/kmpc/status`：左手看 `eL` / `arrived`，右手看 `eR`。锁腰成功则 `waist_locked=True`。核不会拒远点，够不到就 `arrived=False`、误差掉不下去。

停稳或看完之后回 HOME：

```bash
ros2 topic pub --once /kmpc/clear_targets std_msgs/msg/Empty {}
ros2 topic pub --once /kmpc/waist_locked std_msgs/msg/Bool "{data: false}"
```

再发 §3 的【HOME】。已经 `enable false` 的：先 `clear_targets`，再 `enable true`，再 HOME。只重新 enable、不清笛卡尔，会继续够原来的球。

急停：

```bash
ros2 topic pub --once /kmpc/enable std_msgs/msg/Bool "{data: false}"
```

锁腰不要留给下一趟关节测试：§2 开头已经写成 `waist_locked false`。

---

## 5. 你填

| 项 | |
|--|--|
| 启动日志 | 过 / 不过 |
| 哪一趟（左/右/腰/腰+臂/全身/够左/够右） | |
| 去程巡航比改前 | 更静 / 差不多 / 更响 |
| 到点 | 静 / 不静 |
| 走路 `dq_sign_flips` | |
| 备注 | |
