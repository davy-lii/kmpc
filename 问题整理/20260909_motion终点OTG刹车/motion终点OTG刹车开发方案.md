# motion 终点刹车（OTG）开发方案

对照现象：[`../motion-到点减速不要全程变慢.md`](../motion-到点减速不要全程变慢.md)、[`../20260910_motion-到A不停-dq_scale与global_speed/`](../20260910_motion-到A不停-dq_scale与global_speed/)。  
对照现成插补（goal 用错，不是接口用错）：[`../stream自插补-真机开发方案.md`](../stream自插补-真机开发方案.md)。  
对照够点：仓库根目录 `真机笛卡尔够点.md`。姿态往返：`真机双姿态往返测试.md`。

**姿态→姿态（`q_target`）和笛卡尔够点（`target_left` / `target_right`）都要同一套终点刹车。**

原则一句话：**Tracker 守安全；OTG 对着整段任务终点做远巡航、近减速，18 轴同一时刻到；华成 Motion 只跟已经刹过车的位置参考。** 不回 stream 主接口。不改 Hessian。不把华成每包 `acc_time`/`dec_time` 当成整段轨迹规划。

---

## 0. 和「三层 Motion 建议」怎么对齐

那份「Upper Planner → KMPC Tracker → Motion」分工 **值得留下**。P0–P2 里的工作墙、同侧保持、Toward 盒、肘下墙 **已经在树里**（`kMaxIneq=16`、`com_work_m=0.06`、`torso_rise_hold`、`stamp_com_both_ends`），**本档不再重做、不重 dump Hessian 金标。**

必须扔掉的句子：

| 建议原文 | 真机 |
|----------|------|
| 驱动 Motion 会按硬件 \(v_{\max}/jerk\) 把任意步长时间重参数化，到点也丝滑 | `acc_time=dec_time=8\,\mathrm{ms}` 加在 **每一小段** `moveJoints2` 上。`dq_scale=0.4` + `global_speed=40\%` 到 A **急停晃腰** |
| 因此可以去掉一切 ROS 层加减速 | 去掉的应是 **对着下一拍 QP 步的 stream 插补线程**，不是「对着 HOME/A/球的终点 OTG」 |
| 接口 100 Hz / 1 kHz | 现已 **双边 50 Hz**。本档不改回去 |
| P3 用 `dq_scale=0.1` 护航即可 | 要快必须 `dq_scale` 与 `global_speed` 匹配；0.3/20% 到 A 不停 |

三层改成这样用：

```
1. Upper Planner  50 Hz    状态机 / 粘住的 q_target 或 target_*
2. KMPC Tracker   50 Hz    QP + WholeBodyGuards（已落地，不动）
3a. OTG（本档）   50 Hz    对整段任务终点：远巡航、s_brake 才减速、轴同步
3b. 华成 Motion   50 Hz    短 acc/dec，只消化光滑 q_ref
```

Stream 自插补（100 Hz `joint_stream_cmd`、goal=稀疏 `dq_scale` 步）**不再当主路径。** 可以继续用 `StreamInterpolator` 当核，但 **公式照抄不等于刹住**；goal、\(\bar v\) 同步、刹车分支都要按下面改。出口仍是 `joint_motion_cmd`。

---

## 0.1 第一档教训（2026-09-10，必须记住）

第一档把 I/O 接上了：`otg_enable`、goal≠`dq_scale` 步、`q0=q_ref`、默认关、单测过、`HOME→A` 能走。**方案要的「到点 \(v_{\mathrm{ref}}\) 先掉、不晃腰」没做成。** `otg=1` 比 `otg=0` 更抖。

对照录包：`logs/jitter/20260909T201047Z`（`otg=0`）vs `20260909T201233Z`（`otg=1`），同一 `dq_scale=0.4`、HOME→A→HOME。

| 事实 | 数 |
|------|----|
| J3 走完 | 1.36 s → **0.84 s**（更快，不是全程变慢） |
| J1 指令峰值 | 4.3 deg/s → **17.4 deg/s** |
| J3 到点 | `otg=0` 剩 1° 已降到 ~6 deg/s；`otg=1` **剩 0.26° 仍 ~18 deg/s**，下一拍钉 0 |
| 轴不同步 | `otg=1` 在 t=19.227 J1 指令已到终点并 `dq=0`；J3 **还剩 9.4° 满速** |
| 待命 | 发 A 前 HOME 上 J1 指令 ±0.3 deg/s 来回；`dq` 反号 4 → **44** |

三条根因，写进本档后代码才许动：

1. **18 轴各跑各的。** `set_goal(q_des_star)` 后每轴按自己的 \(\bar v\) 饱和。短轴（J1 ~3°）先到并 `pin`；长轴（J3 ~12.5°）还在巡航。腰在「J1 已刹死、J3 还在拧」。方案原文「对着任务终点」被理解成 18 个 1 维 OTG，这是错的。
2. **`s_{\mathrm{stop}}\) 公式在，刹车分支几乎不走。** `StreamInterpolator` 要 `s_stop ≥ |e|` **并且** `|v| > e/catch_s` 才刹。`catch_s=0.05`、`v\approx 0.32` 时只在最后 ~0.016 rad 才允许刹。J3 录出来就是最后一拍掉速。**「复用已有 \(s_{\mathrm{stop}}\)」不能当验收。** 孤立单测用 1 rad 大行程也能「看到 v 降」，盖不住 HOME→A 这种短轴+长轴。
3. **`pin_axis` 一拍把 \(v,a\leftarrow 0\)。** 越过 goal 或 `|e|<1e-10` 就钉死。这就是 8 ms 撞停换皮。短轴先 pin、长轴后 pin，晃两次。

不许再犯：接线完成 ≠ 方案完成；单测必须用 HOME→A 真实行程、必须查 **J1 到点时 J3 还剩多少**、必须查 **开始掉速时的剩余角是否约 \(v^2/(2a)\)**。

---

## 1. 改什么、不改什么

| 层 | 本档 |
|----|------|
| Planner / Tracker / Guards / Hessian | **不动** |
| 出口 | **只** `/xoip/robot/joint_motion_cmd` 50 Hz。禁止同时发 stream |
| 华成 `acc_time`/`dec_time` | **保持短**（8 ms）。不是本档刹车旋钮 |
| `global_speed` 与 `dq_scale` | 仍匹配，收成 OTG 的 \(\bar v_{\max}\) |
| \(q_0\) | OTG 的 \(q_{\mathrm{ref}}\) |
| launch | `otg_enable:=true` 才开；默认先直出旧 motion |
| 任务 | 关节 + 够点同一 OTG（同步 + 真刹车） |
| `stream_interpolator.hpp` | **要改**（第一档说可不动，错了） |

---

## 2. 为什么两种任务都要

| 任务 | 粘住的终点 | 现在到点 |
|------|------------|----------|
| 姿态→姿态 | `q_target`（HOME / A） | `otg=0`：`last_cmd` 匀速后 `dq≈0`，8 ms 急停晃腰。`otg=1` 第一档：短轴先 pin、长轴满速撞，更晃 |
| 够点 | `target_*` 球 | 近 `arrived_err=1\,\mathrm{cm}` 步长才收；第一档够点路径写了但 **还没真机验** |

路上要快，离终点剩 \(s_{\mathrm{brake}}\approx v^2/(2a)\) 才 \(v\to 0\)。不能靠加大每一包的 `dec_time`（巡航一起慢）。也不能靠各轴独立饱和 \(\bar v\)（短轴先停）。

---

## 3. 架构（含 Safety seed）

窗口 C 语义不变：`enable` / `q_target` / `target_*` / `clear_targets` 仍粘住。

```
Planner.step
Tracker：关节 project_q_des / 笛卡尔 compute → dq, e0, arrived
        ↓
OTG  goal = §4 任务终点
     v_bar = §5 同步后的每轴上限（不是 18 轴各自 dq_max*dq_scale）
     刹车 = s_stop 主导，禁止用 pin 当刹车
        ↓
q_send = Safety.clamp(q_ref 下一步, …)   最终限幅仍在
Safety.seed(q_send)                     必须 seed 正在发的角
publish_motion(q_send)                  acc/dec 保持短
```

`q0` 下一拍用 `q_ref`，禁止 seed 尚未走到的 goal。

`enable=false`：OTG \(v,a\leftarrow 0\)，**先再发当前 \(q_{\mathrm{ref}}\) 若干拍**，再停发。只停发不是急停。乱跳物理急停。

单线程 `spin`。OTG 与 50 Hz `on_timer` 同拍。

---

## 4. 任务终点（两种都要）

`goal` **禁止**设成下一拍 `q0 + dq_scale*(q_safe-q0)`。

### 4.1 姿态→姿态

`goal = q_{\mathrm{des}}^\star`（现 `q_des_star_`）。整段 \(v_{\mathrm{des}}=0\)（停在星上），**不是**每轴各自尽快到。换 HOME/A 即换 goal，下一拍按 §5 重算同步时间。COM 拒绝时用上一拍合法星。

`|q_{\mathrm{des}}^\star - q_{\mathrm{ref}}|_\infty` 小于到位死区时：**冻结**（保持 `q_ref`，\(v=0\)），禁止在星附近来回 `set_goal` 造成 HOME 待命抖动。

### 4.2 够点

1. \(e_0\) 未 ARRIVED：\(\mathrm{clamp}(q_0+\Delta q)\) 当移动目标，

   \[
   \bar v_{\mathrm{eff}} = \bar v \cdot \mathrm{clip}(e_0 / e_{\mathrm{cruise}},\,0,\,1)
   \]

   一直跟到 Tracker `arrived_err=1\,\mathrm{cm}`。**禁止**在 5 cm `e_{\mathrm{brake}}\) 放弃 `q_qp`（那会停在 1 cm 外面）。

2. 仅 `arrived`：进入刹车。**禁止** `goal \leftarrow q_{\mathrm{ref}}\) 且一拍清零 \(v\)。对当前 \((q,v)\) 做有限减速停住。

`clear_targets`：goal 改回关节 `q_des`，同一套同步刹车。双手仍一个 18 维 OTG。

Tracker 的工作墙 / 同侧保持 / Toward **继续约束 QP**。OTG 不得把 \(q_{\mathrm{ref}}\) 送出 Safety 盒。

---

## 5. 第二档实现（在第一档接线之上补洞）

第一档已有：`otg_enable`、motion 出口、`otg_goal` 分关节/够点、`q0=q_ref`、disable 滑行。第二档只补物理。

### 5.1 轴同步（姿态任务的硬条件）

\(\bar v_i^{\max} = (\texttt{effective\_dq\_max}\cdot\texttt{dq\_scale})_i\)。  
\(\Delta q_i = q_{\mathrm{goal},i} - q_{\mathrm{ref},i}\)。

先估每轴梯形时间（含 \(T_{\mathrm{accel}}\)），取

\[
T = \max_i T_i(\Delta q_i,\, \bar v_i^{\max},\, \bar a_i)
\]

再

\[
\bar v_i = \min\bigl(\bar v_i^{\max},\; |\Delta q_i| / T\bigr)
\]

（\(T\) 过小按 \(\bar v^{\max}\)；已到位的轴 \(\bar v_i=0\)，保持，不许先 pin 再让别的轴跑。）

短轴必须 **降速陪跑**，不许先到。J1 到点时 J3 剩余必须已经进入 \(s_{\mathrm{brake}}\)，不能还剩 ~9°。

同步只用于粘住的 `q_des_star`。够点远场移动 `q_qp` **禁止**同步。够点 `brake` 也不走 rest-to-rest 同步（停点 \(\Delta q\) 很小，\(v_{\mathrm{bar}}\) 会被压成 0，再 clip 就是一拍撞停）。

**禁止用降低 \(v_{\mathrm{bar}}\) 当刹车。** `set_limits` 之后若新上限低于当前 \(v\)，必须按 \(\bar a\) 往下收，不许 `clip(v, v_{\mathrm{bar}})` 一拍清零。`reset()` 会把 \(v,a\leftarrow 0\)，冻住和 Safety clamp 都禁止 reset，只改 \(q_{\mathrm{ref}}\)。

### 5.2 \(s_{\mathrm{stop}}\) 必须真刹

改 `StreamInterpolator`（第一档说不动，错了）：

- \(s_{\mathrm{stop}} \ge |e|\) 且同号 → **立刻走刹车加速度**，**删掉** `|v| > e/catch_s` 这道门。`catch_s` 只用于远场追上 \(\bar v\)，不许推迟刹车。
- **禁止**用 `pin_axis` 当刹车：只有 `|e|` 与 `|v|` 都已经很小才允许钉住。越过 goal 时应收 \(v\) 回来，不许一拍清零。
- \(\bar a = \bar v / T_{\mathrm{accel}}\)，\(T_{\mathrm{accel}}\approx 0.30\,\mathrm{s}\) 仍只改参考曲线。

### 5.3 其它保持

- 拆 `interp_active()`：「OTG 开？」≠「发 stream」（已有）。
- 过了再换 Ruckig。本档仍不引 Ruckig、不做 input shaping、不改 QP。

---

## 6. 参数

| 键 | 第一档 | 说明 |
|----|--------|------|
| `otg_enable` | 测试 `true` | 默认 false |
| `otg_accel_s` | `0.30` | 只改参考曲线 |
| `otg_jerk_s` | `0.08` | |
| `otg_e_cruise_m` | `0.12` | 够点满速区 |
| `otg_e_brake_m` | `0.05` | 保留；到位只看 `arrived` / `arrived_err=1cm` |
| `otg_catch_s` | `0.05` | **只**远场饱和；不得挡住 \(s_{\mathrm{stop}}\) |
| `motion_acc_time` | `0.008` | **不要加大** |
| `motion_publish_hz` | `50` | 不改回 100 |

---

## 7. 改哪些文件

只动 I/O + 插补核。不改 Hessian。

| 文件 | 做什么 |
|------|--------|
| `kmpc_cpp/ros2/kmpc_node.cpp` | 同步 \(\bar v\)；到位死区冻结；goal 仍分关节/够点 |
| `kmpc_cpp/include/kmpc/stream_interpolator.hpp` | \(s_{\mathrm{stop}}\) 主导刹车；收紧 pin |
| `kmpc_cpp/include/kmpc/otg_goal.hpp` | 够点近场不要 `goal=q_ref` 式 pin |
| 单测 | 见下，必须能拦住 0.1 的三条根因 |
| launch / yaml | 已有键，不另开一套 |

**单测最低集（用真机量级，禁止只用 1 rad 单轴）：**

- 双轴：\(\Delta q=(0.05,\,0.22)\)（约 J1/J3 的 HOME→A），50 Hz，\(\bar v^{\max}\) 相同。J1 到点（剩余 < 0.02 rad）时 J3 剩余 **< \(s_{\mathrm{stop}}+\)余量**，禁止还剩 0.15 rad。
- 单轴 0.22 rad：开始掉速时剩余 \(\approx v^2/(2a)\)（允许 jerk 加项），禁止最后一拍从巡航钉 0。
- `catch_s=0.05` 不得把刹车推迟到 \(<0.02\,\mathrm{rad}\)。
- 够点：\(e_0=0.30\,\mathrm{m}\) 仍满尺；\(e_0=0.06\,\mathrm{m}\) 收尺、不冻结。

**不改：** `horizon_qp`、`cartesian_tracker` 的 P/g、`whole_body_guards`、`kMaxIneq`、金标 Hessian。

---

## 8. 真机怎么验

人让开。`stream_mode:=motion otg_enable:=true`。`dq_scale` 与 `global_speed` 匹配。对照必须再录 `record_jitter.py`（enable 前开）。

| 趟 | 过 |
|----|----|
| J1 HOME→A→HOME | 巡航仍快于爬行；**J1 不得先于 J3 停住**；J3 掉速起点剩余约 \(s_{\mathrm{brake}}\)；待命 HOME 指令不再来回；晃不明显重于 `otg=0` |
| C1 左手够远点 | \(e_0>12\,\mathrm{cm}\) 仍快；最后 5–12 cm 减速；`arrived` 后不拱 |
| C2 够点中 `clear_targets` 再 HOME | 接回关节不甩腰 |

失败（第一档已经踩过）：全程变慢（误加大华成 acc/dec）；到点仍撞（goal 仍是稀疏步，或 \(s_{\mathrm{stop}}\) 被 `catch_s` 挡住）；短轴先 pin；1 cm 才刹；单测绿、真机抖就当完工。

---

## 9. 明确不做

- 不重做 P0–P2 Guards / 金标。
- 不把「驱动时间重参数化」写成到点刹车。
- 不把 `motion_acc_time` 改成 0.3 s。
- 不回 stream 主接口、不把 OTG goal 设成 `dq_scale` 步。
- 不改 `arrived_err` 来冒充 \(e_{\mathrm{brake}}\)。
- 不引 Ruckig、不做 input shaping、不改 QP。
- **不再**把「复用 `StreamInterpolator` 且单测过」当成 \(s_{\mathrm{brake}}\) 已落地。
