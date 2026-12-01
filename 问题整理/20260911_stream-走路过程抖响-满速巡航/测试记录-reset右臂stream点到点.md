# reset 右臂 stream 点到点（操作手册）

对照人耳 L6（kmpc 20 ms QP）：[`测试记录-listen人耳对照.md`](测试记录-listen人耳对照.md)。  
脚本：`/home/nvidia/workspaces/kmpc/reset_right_arm_stream.py`（就是「以前那个平滑插值」，**不要**再跑 `p2p_stream_l6.py`）。

**不要覆盖** `logs/jitter/p0_T*`、`bags/p0_T*`、`logs/jitter/listen_arm_sweep`、`bags/listen_arm_sweep`。  
驱动 yaml **不要改**。**不要** `ros2 launch kmpc_cpp kmpc_cpp_real.launch.py`。

这趟要回答的只有一句（运动段，不要和到点后停发混在一起）：

> 这条 **只发右臂、250 Hz 直线插值** 比 L6（kmpc 20 ms 重瞄）明显更静 / 差不多一样响 / 说不准。

---

## 0. 这趟和失败的 P2P、和 L6 差在哪

| | L6 / T6 | 作废的 `p2p_stream_l6.py` | **本脚本** |
|--|---------|---------------------------|----------|
| 发谁 | 腰+左+右 三路 stream | 三路，还曾把闲置轴抽 ~0.5° | **只 `robot_id=1` 右臂 7 轴** |
| 形状 | QP 20 ms + 250 Hz 加密 | 七段 S 曲线（短行程算错过） | **一次规划，相邻点 ≤0.1°** |
| 速度 | 6.3°/s | 6.3°/s | **0.1° × 250 Hz = 25°/s**（最长轴） |
| 目标 | HOME 只改 R1±35° | 同上 | 文件里写死的 7 轴目标（度） |

当前目标（改文件顶部 `RIGHT_TARGET_JOINTS_DEG`，单位度，J1→J7）：

```
[-30.0, -39.38, 5.0, -52.30, 5.0, 0.0, 0.0]
```

典型时长：最长轴差约 30° → `ceil(30/0.1)/250 ≈ 1.2 s`，再保持 0.2 s 后 **脚本自己退出、停发**。

`record_jitter.py` **不要开**：它听 `/kmpc/debug/q`，本脚本不发。测速看窗口②打印的「插值点数 / 预计时间」+ bag 里的 `/xoip/robot/joint_stream_cmd`。

---

## 红灯

窗口①出现 `伺服电机报警` / `start enable all robot`：**整趟作废**。运动中途 Ctrl+C 会立刻停发（驱动约 20 ms 无包），只在要碰身子时按。

脚本跑完停发是正常的，到点后窗口①若闪一下超时类报警，记在备注，**不要**和运动段噪音混在一起。

---

## 1. 现在怎么开（P2P 已停 / 驱动已 Ctrl+C）

窗口②若提示 `[1]+ Stopped python3 ...`：

```bash
kill %1
```

③④ 还在录就 Ctrl+C。归档旧 `p2p_l6_sweep`（别动 `p0_T*` / `listen_arm_sweep`）：

```bash
STAMP=$(date -u +%Y%m%dT%H%M%SZ)
mkdir -p /home/nvidia/workspaces/kmpc/logs/jitter /home/nvidia/workspaces/kmpc/bags
[ -e /home/nvidia/workspaces/kmpc/logs/jitter/p2p_l6_sweep ] && \
  mv /home/nvidia/workspaces/kmpc/logs/jitter/p2p_l6_sweep \
     /home/nvidia/workspaces/kmpc/logs/jitter/p2p_l6_sweep_alarm_${STAMP}
[ -e /home/nvidia/workspaces/kmpc/bags/p2p_l6_sweep ] && \
  mv /home/nvidia/workspaces/kmpc/bags/p2p_l6_sweep \
     /home/nvidia/workspaces/kmpc/bags/p2p_l6_sweep_alarm_${STAMP}
[ -e /home/nvidia/workspaces/kmpc/bags/reset_right_arm ] && \
  mv /home/nvidia/workspaces/kmpc/bags/reset_right_arm \
     /home/nvidia/workspaces/kmpc/bags/reset_right_arm_${STAMP}
echo "archived $STAMP"
```

开 4 个终端 + 手机：

| 窗口 | 主机 | 干什么 |
|------|------|--------|
| ① | `cd ~/ljw && ./start_integrate.sh` | 驱动，盯报警 |
| ② | `cd ~/ljw && ./start_kmpc.sh` | **只**跑 reset 脚本 |
| ③ | 同上再开一个 | 可选：`ros2 topic hz` |
| ④ | 同上再开一个 | bag |
| 手机 | — | 带声，倒计时前拍手 |

---

## 2. 窗口①：驱动安静

```bash
cd ~/ljw && ./start_integrate.sh
```

等到 `robot_id=1、2、3、4 servo enable all finished`（或四次 `servo enable success`），再 **10 秒无报警**。还在刷报警不要进 §4。起来之后窗口①不要 Ctrl+C。

---

## 3. 窗口②③④：进容器，不 launch kmpc

各跑：

```bash
cd ~/ljw && ./start_kmpc.sh
```

应有 `[setup_real] OK`、`ROS_DOMAIN_ID=20`。**不要**敲提示里的 `kmpc_cpp_real.launch.py`。

窗口②预检：

```bash
ros2 node list | grep -E 'kmpc_node|p2p_stream' || true
timeout 3 ros2 topic hz /joint_states
```

有 `/kmpc_node` 先停掉。没有 `/joint_states` 的 Hz → 回去 §2。

---

## 4. 先预览（不给真机发）

窗口②，**不要**加 `--execute`：

```bash
python3 /home/nvidia/workspaces/kmpc/reset_right_arm_stream.py
```

必须看到类似：

```
右臂关节名: RightArm_Z_Joint1 .. RightArm_Z_Joint7
当前位置 (deg): [...]
目标位置 (deg): [-30.0, -39.38, 5.0, -52.3, 5.0, 0.0, 0.0]
插值点数: N，最大相邻角差: 0.1xxxxx°
发布频率: 250 Hz，预计运动下发时间: x.xxx 秒
预览模式：未发布。确认环境安全后，加 --execute 执行。
```

核对：

- 相邻角差约 **0.1°**（最后一段可以更小）
- 频率 **250 Hz**
- 没有 `缺少右臂关节`
- `ros2 node list` 里这几秒可以有 `right_arm_smooth_reset_stream_publisher`，预览结束会自己退出

把这几行复制进备注（这就是测速记录的一半）。`缺少右臂关节` → 停，不要 `--execute`。

---

## 5. 先录、再执行

人让开。手机开拍，拍手。

**5.1 窗口④**

```bash
cd /home/nvidia/workspaces/kmpc && ros2 bag record -o bags/reset_right_arm \
  /xoip/robot/joint_stream_cmd /joint_states /xoip/system/alarm
```

目录已存在就先按 §1 改名。

**5.2 窗口③（可选，看发流是不是 250 Hz）**

```bash
ros2 topic hz /xoip/robot/joint_stream_cmd
```

执行前这里可能是 0。开始发之后应接近 250。

**5.3 窗口②**（窗口①已安静 ≥10 s）

```bash
python3 /home/nvidia/workspaces/kmpc/reset_right_arm_stream.py --execute
```

顺序：

1. 再打一遍当前位置 / 目标 / 点数 / 时间。  
2. 若写 `没有订阅者，已取消复位` → 驱动没在听 stream，停，查窗口①。  
3. `3 秒后开始复位` 倒数。这 3 秒可以取消（Ctrl+C）。  
4. 倒数结束会 **再读一帧** `/joint_states` 重算轨迹，再打一遍 plan。  
5. 只动 **右臂**，约 1 秒多。左臂、腰不应跟着重规划（本脚本根本不给它们发）。  
6. `平滑复位指令发送完成：...` 后进程自己退出。

**只给第 5 步运动段打 1–5。** 倒数和到点后停发不要加进去。

全程盯窗口①。要碰身子：窗口② Ctrl+C。

---

## 6. 正常停

脚本已自己退出后：

1. 窗口③ Ctrl+C（若开了 hz）  
2. 窗口④ Ctrl+C  
3. 窗口①不要关  

视频：`reset_right_arm.mp4`。填 §9。

---

## 7. 报警 / 作废

- 开了 kmpc launch  
- 预览没过就 `--execute`  
- 先执行后开 bag  
- 驱动还没使能成功  
- 窗口①伺服报警  
- 方向错、要碰身子  
- 写到 `p0_T*` / `listen_arm_sweep`  
- 用了 `p2p_stream_l6.py`

作废后：停脚本 → 等窗口①安静或重启 `./start_integrate.sh` → §1 把 `bags/reset_right_arm` 改名 → 从 §2 再来。

---

## 8. 录完核对（测速）

窗口②预览/`--execute` 打印已经给出点数和秒数。再：

```bash
python3 - <<'PY'
# 离线复核：0.1° 步长、250 Hz
import math
MAX_STEP=0.1
RATE=250.0
# 用执行时打印的「当前位置」替换下面这一行
current=None  # 例如 [-7.23, -35.0, 0, -75, 0, 0, 0]
target=[-30.0, -39.38, 5.0, -52.30, 5.0, 0.0, 0.0]
if current is None:
    print('把 current= 改成窗口②打印的当前位置后再跑')
else:
    d=max(abs(a-b) for a,b in zip(current,target))
    n=max(1, math.ceil(d/MAX_STEP))
    print('max_delta_deg', round(d,4), 'N', n, 'T_s', round(n/RATE,3), 'v_longest_deg_s', round(d/(n/RATE),3))
PY
```

bag：

```bash
ros2 bag info /home/nvidia/workspaces/kmpc/bags/reset_right_arm
```

应有 `/xoip/robot/joint_stream_cmd`。运动段大约 1–2 s 的包；`robot_id` 应只有 **1**（没有 2、3）。相邻 `joints` 最大分量约 **0.1°**。

---

## 9. 打分表

巡航/运动段 1–5，5 最响。对照：`listen_arm_sweep.mp4`。

| 趟 | 运动段 | 视频 | 备注 |
|----|--------|------|------|
| L6 kmpc 20 ms QP | （已听） | listen_arm_sweep.mp4 | 只动 R1，6.3°/s |
| reset 右臂 250 Hz 直线 | /5 | reset_right_arm.mp4 | 7 轴一起插，约 25°/s |

- reset 运动段比 L6：**明显更静 / 差不多一样响 / 说不准**

怎么读：更静 → 问题更像「20 ms 重瞄 / 乱发闲置轴」，不是 stream 接口天生响。一样响 → 这条线性插值也够出声（本趟还更快）。速度不同，不能当成「同速只换插值」。

---

## 10. 数据

| 文件 | 内容 |
|------|------|
| 窗口②终端打印 | 当前位置、目标、点数、时长（测速主记录） |
| `bags/reset_right_arm/` | stream + joint_states + alarm |
| `reset_right_arm.mp4` | 带声 |

拉曲线：bag 里 `robot_id=1` 的 `joints[0]` 是右臂 J1，**单位度**。`/joint_states` 是弧度，名字 `RightArm_Z_Joint1` 或 `joint_22`。
