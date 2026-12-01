# listen 人耳对照（T0 / T1 / T5 + 右臂平移）

主文：[`问题总结.md`](问题总结.md)。P0 包已算完：[`测试记录-P0补证.md`](测试记录-P0补证.md)。  
**不要覆盖** `logs/jitter/p0_T*`、`bags/p0_T*`。驱动 yaml **不要改**（`global_speed` 仍 10，stream 也不吃它）。

这轮要回答的只有三句（巡航段，不要和起步/收尾混在一起）：

1. T1 半速巡航比 T0 **明显更静 / 差不多 / 说不准**
2. T5 只动 R2 巡航比 T0 **明显更静 / 差不多一样响 / 说不准**
3. L6 右臂平移（kmpc 满速）比「以前那个平滑插值平移」**明显更响 / 差不多静 / 说不准**

全程约 10 分钟（3 趟必做 + 1 趟平移）。p0 的数字不用重录；**必记的是手机视频（带声）**。

T0–T6 已整理到 [`data_T0T6/`](data_T0T6/)（CSV 拷贝 + bag 链接）。**L6 不是点到点全程插补**。下一步对照用 [`测试记录-reset右臂stream点到点.md`](测试记录-reset右臂stream点到点.md)（`reset_right_arm_stream.py`，只发右臂）。不要再跑 `p2p_stream_l6.py`。

---

## 0. 准备

窗口和 P0 相同。驱动已在跑就别重启。每个 kmpc 窗口先：

```bash
source /home/nvidia/workspaces/kmpc/kmpc_cpp/real/setup_real.sh
```

| 窗口 | 干什么 |
|------|--------|
| ① 驱动 | 全程不动 |
| ② 控制 | 起 kmpc、发 enable/目标 |
| ③ 可选 | 只在 **L6 平移** 才开 `record_jitter`（见 §4） |
| ④ 可选 | 只在 L6 才开 ros2 bag |
| 手机 | 固定机位、音量锁定，enable 前拍手 |

**任何时候只许一个 kmpc launch。** 乱跳立刻：

```bash
ros2 topic pub --once /kmpc/enable std_msgs/msg/Bool "{data: false}"
```

---

## 1. 每一趟怎么听

只给 **去程巡航** 打 1–5（5=最响）。起步、收到点若另外刺耳，写在备注，**不要加进巡航分**。

1. 窗口②启动本趟 kmpc（§2），核对行对不上就 Ctrl+C 重来。
2. 手机开拍，拍手。人让开。
3. ```bash
   ros2 topic pub --once /kmpc/clear_targets std_msgs/msg/Empty {}
   ros2 topic pub --once /kmpc/enable std_msgs/msg/Bool "{data: true}"
   ```
4. 等 3 秒停稳 → 发本趟目标 → **盯巡航听** → 停稳 3 秒 → 发【HOME】→ 再停稳 3 秒。
5. `enable false` → 停 kmpc → 填 §5。

L0/L1/L5 **不必** 开 jitter/bag。视频文件名：

- `listen_T0_full.mp4`
- `listen_T1_half.mp4`
- `listen_T5_r2.mp4`
- `listen_arm_sweep.mp4`

---

## 2. 四趟参数卡

### L0 — 满速全身（对照 T0）

```bash
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py stream_mode:=stream interp_enable:=true
```

核对行：`stream_mode=stream publish=250Hz interp=1 otg=0 catch=0.020 accel_s=0.500 jerk_s=0.080 dq_scale=0.100`  
目标：【A】→【HOME】。去程约 3.8 s，巡航 6.3°/s。

### L1 — 半速全身（对照 T1）

```bash
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py stream_mode:=stream interp_enable:=true dq_scale:=0.05 interp_accel_s:=0.25
```

核对行：`... accel_s=0.250 jerk_s=0.080 dq_scale=0.050`  
目标：【A】→【HOME】。去程约 7 s，巡航 3.15°/s。

### L5 — 满速单轴 R2（对照 T5）

```bash
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py stream_mode:=stream interp_enable:=true
```

核对行：同 L0。  
目标：【R2-only】→【HOME】。去程约 3.8 s，只有右肩俯仰在走。

### L6 — 右臂平移（逐步照着敲）

只动右臂 `RightArm_Z_Joint1`：0 → −35°，其余保持 HOME。去程大约 5.5 s。  
窗口②③④都要先 `source .../setup_real.sh`。发目标用**另一个已经 source 的窗口②**，不要在 launch 那个前景里敲。

1. **窗口②** 起 kmpc：
```bash
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py stream_mode:=stream interp_enable:=true
```
核对行：`stream_mode=stream publish=250Hz interp=1 otg=0 catch=0.020 accel_s=0.500 jerk_s=0.080 dq_scale=0.100`  
出现 `pitch_clip` / `elbow_clip`：**整趟作废**。

2. **窗口③** 录 jitter：
```bash
KMPC_JITTER_DIR=/home/nvidia/workspaces/kmpc/logs/jitter/listen_arm_sweep python3 /home/nvidia/workspaces/kmpc/kmpc_cpp/real/record_jitter.py
```

3. **窗口④** 录 bag（目录已存在就先换名，**不要** `p0_T*`）：
```bash
cd /home/nvidia/workspaces/kmpc && ros2 bag record -o bags/listen_arm_sweep /xoip/robot/joint_stream_cmd /xoip/robot/joint_motion_cmd /joint_states /kmpc/debug/q /kmpc/debug/dq /kmpc/debug/status
```

4. 手机开拍，拍手。人让开。

5. **窗口②（另开的已 source 终端）**：
```bash
ros2 topic pub --once /kmpc/clear_targets std_msgs/msg/Empty {}
ros2 topic pub --once /kmpc/enable std_msgs/msg/Bool "{data: true}"
```

6. 等 3 秒，窗口③看到 `held=True` 且 `|meas-cmd|_∞≈0` → 发 **【SWEEP−】**（§3）。  
手臂往外侧扬或要碰身子：立刻 `enable false`，停掉这趟，改走下面「备用 SWEEP+」。

7. 盯巡航听（约 5.5 s）→ 停稳 3 秒 → 发 **【HOME】** → 再停稳 3 秒。

8. ```bash
   ros2 topic pub --once /kmpc/enable std_msgs/msg/Bool "{data: false}"
   ```

9. 窗口④ Ctrl+C → 窗口③ Ctrl+C（应打印 `saved .../listen_arm_sweep/jitter.csv`）→ 窗口② Ctrl+C。

10. 填 §5。视频：`listen_arm_sweep.mp4`。

**备用（SWEEP− 方向不对时）：** 上面第 1–5 步相同，第 6 步改发 **【SWEEP+】**，其余不变。备注写用了哪边。

---

## 3. 目标命令块

【HOME】：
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

【A】（L0 / L1）：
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

【R2-only】（L5）：
```bash
ros2 topic pub --once /kmpc/q_target sensor_msgs/msg/JointState "{
  name: [Chassis_Y_Joint1, Chassis_Y_Joint2, Chassis_Y_Joint3, Chassis_Z_Joint4,
         RightArm_Z_Joint1, RightArm_Z_Joint2, RightArm_Z_Joint3, RightArm_Z_Joint4,
         RightArm_Z_Joint5, RightArm_Z_Joint6, RightArm_Z_Joint7,
         LeftArm_Z_Joint1, LeftArm_Z_Joint2, LeftArm_Z_Joint3, LeftArm_Z_Joint4,
         LeftArm_Z_Joint5, LeftArm_Z_Joint6, LeftArm_Z_Joint7],
  position: [0.13962634016, -0.20943951024, 0.0, 0.0,
             0.0, -0.23821999253418324, 0.0, -1.30899693899, 0.0, 0.0, 0.0,
             0.0, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0]
}"
```

【SWEEP−】（L6 默认：R1 = −35°，其余 HOME）：
```bash
ros2 topic pub --once /kmpc/q_target sensor_msgs/msg/JointState "{
  name: [Chassis_Y_Joint1, Chassis_Y_Joint2, Chassis_Y_Joint3, Chassis_Z_Joint4,
         RightArm_Z_Joint1, RightArm_Z_Joint2, RightArm_Z_Joint3, RightArm_Z_Joint4,
         RightArm_Z_Joint5, RightArm_Z_Joint6, RightArm_Z_Joint7,
         LeftArm_Z_Joint1, LeftArm_Z_Joint2, LeftArm_Z_Joint3, LeftArm_Z_Joint4,
         LeftArm_Z_Joint5, LeftArm_Z_Joint6, LeftArm_Z_Joint7],
  position: [0.13962634016, -0.20943951024, 0.0, 0.0,
             -0.61086523820, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0,
             0.0, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0]
}"
```

【SWEEP+】（L6 备用：R1 = +35°）：
```bash
ros2 topic pub --once /kmpc/q_target sensor_msgs/msg/JointState "{
  name: [Chassis_Y_Joint1, Chassis_Y_Joint2, Chassis_Y_Joint3, Chassis_Z_Joint4,
         RightArm_Z_Joint1, RightArm_Z_Joint2, RightArm_Z_Joint3, RightArm_Z_Joint4,
         RightArm_Z_Joint5, RightArm_Z_Joint6, RightArm_Z_Joint7,
         LeftArm_Z_Joint1, LeftArm_Z_Joint2, LeftArm_Z_Joint3, LeftArm_Z_Joint4,
         LeftArm_Z_Joint5, LeftArm_Z_Joint6, LeftArm_Z_Joint7],
  position: [0.13962634016, -0.20943951024, 0.0, 0.0,
             0.61086523820, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0,
             0.0, -0.61086523820, 0.0, -1.30899693899, 0.0, 0.0, 0.0]
}"
```

---

## 4. 记不记 ros 数据

| 趟 | 视频 | jitter / bag |
|----|------|----------------|
| L0 / L1 / L5 | 要 | **不要**。p0 已有同工况 |
| L6 平移 | 要 | **建议要**，新名字 `listen_arm_sweep` |

不要用 `p0_T0` 这类目录。`ros2 bag record -o` 遇到已有目录会直接失败，不会覆盖。

---

## 5. 打分表

巡航 1–5，5 最响。三趟连着做，机位不要动。

| 趟 | 巡航 | 起步/收尾（可选） | 视频文件 | 备注 |
|----|------|-------------------|----------|------|
| L0 满速全身 | /5 | /5 | listen_T0_full.mp4 | |
| L1 半速全身 | /5 | /5 | listen_T1_half.mp4 | |
| L5 满速 R2 | /5 | /5 | listen_T5_r2.mp4 | |
| L6 右臂平移 | /5 | /5 | listen_arm_sweep.mp4 | SWEEP− 或 SWEEP+： |

最后三句：

- T1 比 T0 巡航：明显更静 / 差不多 / 说不准
- T5 比 T0 巡航：明显更静 / 差不多一样响 / 说不准
- L6 比以前的平滑插值平移：明显更响 / 差不多静 / 说不准
