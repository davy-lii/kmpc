# stream 自插补：真机开发方案

对照架构：同目录 `q0线性化点-指令态与测量误差.md`。  
对照测法：同目录 `q0线性化点-真机延迟与稳态偏测试.md`。  
对照现场：`thor_kmpc/kmpc/q0_delay_settle_20260909_{motion,stream}`。停稳 `err_inf\approx 0.002^\circ$ → **不开 $\hat d$**。无插补 stream 滞后约 **60 ms、很响**；motion 约 **220–280 ms、更静**。  
对照代码：只动 `thor_kmpc/kmpc/kmpc_cpp/`。**不改 Hessian / Tracker / QP / `dq_scale` 含义。** Python 仿真后补。

原则一句话：**QP 仍 50 Hz 出稀疏目标；节点里自己做加减速，100 Hz 发 `joint_stream_cmd`；$q_0$ 跟插补器正在发给伺服的角。**

华成 `PluseToServo` 不含规划。加速、减速、密点都是我们的。禁止同时发 `joint_motion_cmd`。

真机第一档 **不要改 launch 默认**（现在仍是 `stream_mode:=motion`）。插补用显式参数开；过了再把默认改回 stream。

---

## 0. 第一档改什么、不改什么

| 层 | 第一档 |
|----|--------|
| QP / `dt` / `N` / 盒 | 不动。`control_rate` 仍 50，**不要**改成 100 |
| `dq_scale` | **仍 0.1**（速度和 9 月 9 日 stream 那趟一样，只把台阶拆密） |
| $q_0$ | 从稀疏 `last_cmd`（= 未走到的 $q_{\mathrm{goal}}$）改成插补器 $q_{\mathrm{ref}}$ |
| 出口 | **只** `/xoip/robot/joint_stream_cmd`，**100 Hz** |
| launch 默认 | **先不动**，仍 `stream_mode:=motion`。测试时显式 `stream_mode:=stream` |
| $\hat d$ | 不做 |

---

## 1. 两套时钟

```
t ms     0    10    20    30    40
QP       算          算          算     ← 50 Hz，q0 = q_ref
q_goal   ●           ●           ●     ← Safety + dq_scale 之后的稀疏目标
插补发   ●     ●     ●     ●     ●     ← 100 Hz PulseToServo
```

- **QP 定时器：** 现有 `on_timer`，50 Hz。算完只 `interpolator.set_goal(q_goal)`，**不再** `publish_stream`。
- **插补定时器：** 新建 100 Hz。每拍：限速限加速 → 发 $q_{\mathrm{ref}}$。腰 / 右 / 左 **同一 `header.stamp`**（现 `publish_stream` 已经这样）。

驱动 `stream_control_rate` 默认 100 Hz，和发令对齐。超时 `stream_command_timeout_ms=100`：enable 期间必须持续发；停稳也发当前 $q_{\mathrm{ref}}$（$v=0$），避免 stale。

`enable=false`：停发、插补器冻住（不清 $q_{\mathrm{ref}}$，速度清 0）。再 enable 从当前 $q_{\mathrm{ref}}$ 接着走；若已和测量差过 `cmd_reset_rad` 才 `reset(q_meas)`。

执行器保持默认 **单线程** `spin`。两个 wall timer 不会并行，不必上锁。不要改成 `MultiThreadedExecutor`。

---

## 2. 插补器（加减速在这里做）

核内弧度。新建无 ROS 的 header-only：`thor_kmpc/kmpc/kmpc_cpp/include/kmpc/stream_interpolator.hpp`。

状态：$q_{\mathrm{ref}},\,v_{\mathrm{ref}}\in\mathbb{R}^{18}$，稀疏目标 $q_{\mathrm{goal}}$，以及每轴 $\bar v_i,\,\bar a_i$。

QP 拍（现有 Safety + `dq_scale`，公式不动）：

$$
q_{\mathrm{goal}}\leftarrow q_0 + \texttt{dq\_scale}\cdot\bigl(\mathrm{clamp}(q_0+\Delta q)-q_0\bigr)
$$

$q_0=q_{\mathrm{ref}}$。插补去追 $q_{\mathrm{goal}}$，**不要**把 Safety 的 `last_cmd` 留在尚未走到的 $q_{\mathrm{goal}}$（那会回到 motion：「指令在终点、人在斜坡上」）。

插补拍 $\Delta t_{\mathrm{s}}=0.01\,\mathrm{s}$，**逐轴独立**。第一档用「限速 + 限加速 + 刹车距离」，不要 jerk：

$$
\begin{aligned}
e_i &= q_{\mathrm{goal},i}-q_{\mathrm{ref},i}\\
s_{\mathrm{stop},i} &= v_{\mathrm{ref},i}^{2}/(2\bar a_i)\\
v_{\mathrm{des},i} &= \mathrm{clip}(e_i/T_{\mathrm{catch}},\;\pm\bar v_i)\\
a_{\mathrm{cmd},i} &=
\begin{cases}
-\mathrm{sign}(v_{\mathrm{ref},i})\,\bar a_i, & e_i v_{\mathrm{ref},i}>0 \ \text{且}\ s_{\mathrm{stop},i}\ge\lvert e_i\rvert\\
\mathrm{clip}\bigl((v_{\mathrm{des},i}-v_{\mathrm{ref},i})/\Delta t_{\mathrm{s}},\;\pm\bar a_i\bigr), & \text{否则}
\end{cases}\\
v_{\mathrm{ref},i} &\leftarrow \mathrm{clip}(v_{\mathrm{ref},i}+a_{\mathrm{cmd},i}\Delta t_{\mathrm{s}},\;\pm\bar v_i)\\
q_{\mathrm{ref},i} &\leftarrow q_{\mathrm{ref},i}+v_{\mathrm{ref},i}\Delta t_{\mathrm{s}}
\end{aligned}
$$

穿过 $q_{\mathrm{goal},i}$ 则钉在目标且 $v_i=0$。$q_{\mathrm{goal}}$ 未更新的插补拍继续用上一拍目标。QP 偶发超时：插补仍发，机器人不会空 20 ms。恢复后的新 $q_{\mathrm{goal}}$ 已经过 Safety + `dq_scale`，相对 $q_0=q_{\mathrm{ref}}$ 只有一拍 QP 步长；$T_{\mathrm{catch}}$ 给出的 $v_{\mathrm{des}}$ 再被 $\bar v,\bar a$ 卡住。**不必再给 $q_{\mathrm{goal}}$ 加一层「单拍位移盒」。** 不要把 $T_{\mathrm{catch}}$ 再缩短。

| 参数 | 第一档 | 依据 |
|------|--------|------|
| `stream_hz` | 100 | 手册示例与驱动 `stream_control_rate` |
| $T_{\mathrm{catch}}$ | 0.02 s | 一拍 QP 内追上，避免欠追叠误差 |
| $\bar v$ | `effective_dq_max * dq_scale` | 和现 QP 步长同量级；巡航臂约 $0.126^\circ/20\,\mathrm{ms}$ |
| $\bar a$ | $\bar v / 0.05$ | 约 50 ms 加到巡航速度，起步比硬台阶软 |

`set_limits` 每拍 QP 调一次（腰锁会改 `effective_dq_max`）。

第一档加速度在起步和切入刹车时是跳的（jerk 理论上无穷大）。这是梯形规划的代价，不是漏写。腰 / 大腿可能轻「喀哒」一声；整段仍应明显轻于 50 Hz 硬台阶。不要在第一档给 $a_{\mathrm{cmd}}$ 加低通——会拖 $T_{\mathrm{catch}}$、过冲更难收。第二档再上 **jerk 限制的 S 曲线**（加速度连续）。

第二档（第一档声音过关再做，按这个次序，不要一次全上）：

1. jerk 盒（S 曲线），专门消起步 / 刹车的喀哒。
2. 只有驱动把 `stream_control_rate` **一起**拉高，才把 `stream_hz` 提到 200。只把我们的 timer 拉到 200、驱动仍 100 Hz 抽缓存，多发的包会被盖掉，台阶还是 10 ms 一格。
3. 再考虑把 `dq_scale` 收到插补 $\bar v$ 里、QP 用满 `dq_max`。

本档不做。`JointStreamCommand` 只有角度，没有 $v_{\mathrm{ref}}$ 字段；不要改走 `speed_to_servo`。速度前馈等华成给 stream 加字段再说。

### 接口（照这个写，节点只调这五个）

```cpp
class StreamInterpolator {
 public:
  void reset(const Vec18& q);          // q_ref=q, v_ref=0, q_goal=q
  void set_goal(const Vec18& q_goal);
  void set_limits(const Vec18& v_bar, const Vec18& a_bar);
  void set_catch_s(double t);          // T_catch
  const Vec18& step(double dt);      // 推进并返回 q_ref
  const Vec18& q_ref() const;
  const Vec18& v_ref() const;
  const Vec18& q_goal() const;
};
```

`reset` / `set_goal` / `step` 对非有限数保持上一拍，不要把 NaN 发出去。

---

## 3. `$q_0$ 和 Safety（现码有坑）

`SafetyFilter::clamp_impl` **每次 clamp 都写 `last_cmd_ = q`**（`safety.cpp` 第 55 行）。现在 `dq_scale<1` 时还会 `seed(q_out)`。所以 `qp_q0()` 拿到的是 **20 ms 才跳一格的稀疏目标**，不是伺服正在跟的角。

插补打开时改成：

```
// on_timer 50 Hz
q0 = interpolator.q_ref();            // 不要 return last_cmd
… QP …
q_safe = safety.clamp(q0 + dq, q0, dq_max);   // clamp 会脏写 last_cmd
q_goal = apply_dq_scale(q0, q_safe, dq_scale);
interpolator.set_goal(q_goal);
v_bar = effective_dq_max * dq_scale;
interpolator.set_limits(v_bar, v_bar / accel_s);
safety.seed(interpolator.q_ref());    // 立刻改回「正在发的角」
// 不要 safety.seed(q_goal)
// 不要 publish_stream

// interp timer 100 Hz（仅 enable 时）
q_ref = interpolator.step(0.01);
safety.seed(q_ref);
publish_stream(q_ref);
publish /kmpc/debug/q = q_ref         // record_reach 用这个算 err_inf
```

`qp_q0` 在插补打开时：

1. 无 `has_last` → `interpolator.reset(q_meas)`，`safety.seed(q_meas)`，返回测量。
2. `diverged(q_meas, 0.15)`（相对 **$q_{\mathrm{ref}}$**，不是 $q_{\mathrm{goal}}$）→ 同上 reset。
3. 否则返回 `interpolator.q_ref()`。

`held` / QP 失败走 failsafe：`set_goal(safety.failsafe())`（应等于当前 $q_{\mathrm{ref}}$），插补续发，不要停 100 Hz。

`record_reach.py` 的 `err_inf` 是 `/joint_states` vs `/kmpc/debug/q`。若 debug 发 $q_{\mathrm{goal}}$，运动会假涨到 motion 那种 $\sim 2^\circ$。**debug/q 必须是 $q_{\mathrm{ref}}$。** 另加 `/kmpc/debug/q_goal` 可选，第一档可以不做。

`diverged` 仍只做跟丢。9 月 9 日运动中 stream 只落后约 $0.6^\circ$，远小于 $8.6^\circ$。

---

## 4. 改哪些文件

| 文件 | 做什么 |
|------|--------|
| `include/kmpc/stream_interpolator.hpp` | 新建，header-only，无 ROS |
| `tests/unit/test_stream_interpolator.cpp` | 阶跃 / 限速 / 刹车 / 无回跳 |
| `CMakeLists.txt` | `kmpc_add_test(test_stream_interpolator …)` |
| `ros2/kmpc_node.cpp` | 参数、100 Hz timer、上面的 $q_0$ / 发令拆分 |
| `ros2/launch_common.py` | 声明 `stream_hz`、`interp_enable`、`interp_catch_s`、`interp_accel_s`；**真机默认暂不改 `stream_mode`** |
| `real/launch/kmpc_cpp_real.launch.py` | 注释补一句：消音改插补，`stream_mode:=stream` |

**不改：** `horizon_qp`、`cartesian_tracker`、`joint_space_tracker`、`safety.hpp` 的限幅公式、Python `whole_body_kmpc`。

`stream_mode==motion`：不建插补 timer，逻辑与现在相同（含 clamp 写 `last_cmd`）。

`stream_mode==stream && interp_enable==false`：50 Hz 直发 $q_{\mathrm{goal}}$，等于 9 月 9 日那趟 stream，用来对照「还响」。

### `kmpc_node.cpp` 改动清单（对着现函数改）

1. `declare_params`：加 `stream_hz`（100）、`interp_enable`（true）、`interp_catch_s`（0.02）、`interp_accel_s`（0.05）。
2. `configure_command_io`：stream 模式且 `interp_enable` 时 `stream_hz` 必须有限且 $>0$；记下 `interp_dt_=1/stream_hz`。
3. 构造末尾：`stream && interp_enable` 再 `create_wall_timer` → `on_stream_timer`。motion 不要建。
4. 启动日志改成一行能核对的：  
   `stream_mode=stream publish=100Hz interp=1 catch=0.020 accel_s=0.050 dq_scale=0.100`
5. `qp_q0`：插补开则用 §3；motion / 无插补保持现在的 `last_cmd`。
6. `on_timer`：enable 时 **不要** `return` 掉插补（插补 timer 自己看 enable）。QP 失败或无 `joint_states`：不更新 goal，插补继续发上一拍 $q_{\mathrm{ref}}$。
7. `publish_cmd`：插补开时 **不再** `publish_stream`；debug 的 `q` 留给插补 timer。`dq` / `ee` / `status` 仍 50 Hz。
8. `on_stream_timer`：`!enabled` 则 `interpolator` 速度清 0、不发。否则 `step` + seed + `publish_stream` + `dbg_q`。

enable 从 false→true：下一拍 QP 的 `qp_q0` 处理 seed。插补 timer 在第一次 `set_goal` 之前不要乱走：`reset` 过才 `step`。

---

## 5. 离线单测（上机前必须过）

`tests/unit/test_stream_interpolator.cpp`，和现有 `test_safety` 一样挂 `kmpc_core`。

1. **阶跃：** $q_{\mathrm{ref}}=0$，$q_{\mathrm{goal}}=0.1$，$\bar v=0.1$，$\bar a=2$，$\Delta t=0.01$。100 步后钉在 0.1，$v=0$，过程单调。
2. **限速：** $\lvert v_{\mathrm{ref}}\rvert\le\bar v$ 每步成立。
3. **刹车：** 高速接近目标时 $v$ 先减再到 0，允许一次小于 $\bar v\Delta t$ 的过冲，随后钉住。
4. **换目标不回跳：** 正在 $+v$ 时把 $q_{\mathrm{goal}}$ 再往前推，位置不往回。
5. **NaN goal：** 忽略，保持上一拍。

不过单测不要上真机。

---

## 6. 真机怎么上

Thor `kmpc` 容器编过再 launch。驱动已经在跑则不要重启华成。不要 `auto_enable:=true`。不要改 `dq_scale`。急停在手。

```bash
驱动已经在跑则不要重启华成。不要 `auto_enable:=true`。不要改 `dq_scale`。急停在手。
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py rviz:=false

# 对照：无插补 50 Hz 台阶（应仍响）
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py rviz:=false \
  stream_mode:=stream interp_enable:=false

# 本档：自己插补的 stream
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py rviz:=false \
  stream_mode:=stream interp_enable:=true
```

日志必须出现 `stream_mode=stream publish=100Hz interp=1`。若仍是 `publish=50Hz` 或 `interp=0`，不要 enable。

动作仍用 A ⇄ HOME（`thor_kmpc/kmpc/真机双姿态往返测试.md` 的 `q_target`）。enable **之前**开 `record_reach.py` + bag（含 `/xoip/robot/joint_stream_cmd`、`/kmpc/debug/q`、`/joint_states`）。窗口仍是 驱动 / A / D / C。

失败：立刻 `/kmpc/enable false`，下一趟 `stream_mode:=motion`。

---

## 7. 怎样算过

相对 9 月 9 日 **无插补 stream**：

| 项 | 预期 |
|----|--------|
| `stream_cmd.csv` 每 `robot_id` | `dt_ms` 中位 **10**（100 Hz），不是 20 |
| 相邻端点 `step_deg` | 巡航约 **原来一半**（臂 $\sim 0.06^\circ$ 而不是 0.13°） |
| `/kmpc/debug/q` | 和 stream 包同一条 $q_{\mathrm{ref}}$，不是超前的 $q_{\mathrm{goal}}$ |
| 停稳 `err_inf` | 仍 $\ll 0.2^\circ$ |
| 运动中 `err_inf` | 应接近无插补 stream（约 $0.5^\circ$），**不要**涨到 motion 的 $2^\circ$ |
| 声音 | 明显轻于无插补 stream；不必第一次就静过 motion。起步 / 换向允许轻喀哒（梯形 $a$ 跳变）；整段仍像 50 Hz 台阶才算失败 |
| `stale` | enable 期间为 0（停节点前） |

失败对照：

- 运动 `err_inf\sim 2^\circ` → $q_0$ 或 debug 误用了 $q_{\mathrm{goal}}$，改回 $q_{\mathrm{ref}}$。
- `dt_ms` 仍是 20 → 插补 timer 没建或没发。
- 更响或顿挫 → $\bar a$ 太大（台阶还在）或太小（追不上又猛刹）；先动 `interp_accel_s`，不动 QP。
- 只有起步 / 刹车喀哒、巡航已经轻 → 第一档算过，喀哒留给第二档 S 曲线。
- 顶 $8.6^\circ$ 或三路空洞 → 停，查流控，不是改线性化点。

---

## 8. 落地顺序

1. 写插补器 + 单测，容器里 `ctest -R stream_interpolator`。
2. 改节点；真机 `interp_enable:=false` 冒烟：应仍响，证明口还是 stream。
3. `interp_enable:=true` 走 A ⇄ HOME，听声音、对 `stream_cmd.csv` / `err_inf`。
4. 过了再把 `kmpc_cpp_real.launch.py` 默认改成 `stream_mode:=stream`，motion 当回退。
5. 再按 §2 第二档：先 S 曲线消喀哒；频率和速度前馈看华成接口，不要自己猜。$\hat d$ 这次数据说先不做。

---

## 9. 外部建议：采纳 / 不采纳

分层分频（QP 50 Hz + 插补 100 Hz）和 $q_0=q_{\mathrm{ref}}$ 就是本方案，不再改方向。下面几条是评审里多出来的，按华成口约束取舍：

| 建议 | 第一档 | 原因 |
|------|--------|------|
| 梯形 $a$ 跳变会喀哒，第二档上 S 曲线 | **采纳**，已写入 §2 / §7 | 第一档先把 50 Hz 台阶拆掉；喀哒单独记，不当失败 |
| 插补提到 200–500 Hz | **不单独做** | 驱动按 `stream_control_rate`（现 100）抽缓存。只加快我们的 timer，伺服仍 10 ms 一格。要加频必须两边一起改，先问华成 |
| 把 $v_{\mathrm{ref}}$ 当前馈发给伺服 | **做不了** | stream 消息只有 `joints`（度）。`speed_to_servo` 是另一类口，禁止当 KMPC 出口 |
| QP 恢复时给 $q_{\mathrm{goal}}$ 再加单拍位移盒 | **不必** | $q_0=q_{\mathrm{ref}}$ 时 Safety + `dq_scale` 已经限制稀疏步；插补还有 $\bar v,\bar a$。再加一层会欠追 |
| $q_0$ 绑 $q_{\mathrm{meas}}$、QP 里做 time-scaling、1 kHz 力矩 WBC | **不做** | 现口是位置透传，延迟约 60 ms；$q_0=q_{\mathrm{meas}}$ 已否。不改 Hessian |

第一档仍按 §8 走：单测 → `interp_enable:=false` 冒烟 → 开插补 A ⇄ HOME。

---

## 10. 真机包 `20260910T010303Z`（250 Hz stream + 自插补）

目录：`logs/jitter/20260910T010303Z/`。

```bash
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py stream_mode:=stream interp_enable:=true
```

启动日志：`stream_mode=stream publish=250Hz interp=1 otg=0 catch=0.020 accel_s=0.050 jerk_s=0.010 dq_scale=0.100`。  
驱动：`stream_control_rate=250`、`stream_command_timeout_ms=20`。出口 `joint_stream_cmd`。`dq_scale` 默认 0.1。操作：enable → A → HOME。

| | 数 |
|--|----|
| `err_inf` 最大 | **0.37°**（无 8.6° `cmd_reset`） |
| 反号累计 | **7** |
| 巡航 R2 \|meas−cmd\| | 中位 0.22°、最大 0.32° |
| 走路 v_meas / v_cmd（0.2 s 窗，R2） | **≈1.07**（4.2 / 3.9 deg/s） |
| A 停稳 2 s 腰 J1 峰峰值 | 0.23°；臂 R2 0.07° |
| HOME→A 时间 | ~6 s（0.1 档，不要和 motion `dq_scale=0.4` 比快慢） |

测量跟着指令走，到 A 能停。**2× 超调是 motion 包速度那档的病，这包 stream 对不上。** 对照 motion+OTG：`20260909T232209Z`（能停但 ~2.5×）、`20260909T235747Z`（P0 specify 过小，到 A 不停）。

人仍觉得**响、到点腰还在动**：插补把每一拍 50 Hz `q_qp` 当静止终点刹，巡航 R2 每 20 ms 加减速一次（\(\Delta q_{\mathrm{ref}}\) 只有 QP 步的 60%），到 A 后指令自己还爬 0.38°。不是再加频率能好的。分析与改法：[`20260911_stream-50hz到250hz-平滑刹车/问题总结.md`](20260911_stream-50hz到250hz-平滑刹车/问题总结.md)。

