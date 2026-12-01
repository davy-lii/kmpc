# P2P 点到点 L6（已作废，不要再跑）

**当前请改用** [`测试记录-reset右臂stream点到点.md`](测试记录-reset右臂stream点到点.md)（`reset_right_arm_stream.py`）。

下面留作 2026-09-15 两次失败记录：脚本给腰/左/右三路发 stream，短行程 S 曲线把闲置轴抽 ~0.5°，左腕 0xFF45/0xFF46，驱动清故障再上使能。

---

主文：[`问题总结.md`](问题总结.md)。人耳 L6 见 [`测试记录-listen人耳对照.md`](测试记录-listen人耳对照.md)。  
脚本：`/home/nvidia/workspaces/kmpc/kmpc_cpp/real/p2p_stream_l6.py`。

**不要覆盖** `logs/jitter/p0_T*`、`bags/p0_T*`、`logs/jitter/listen_arm_sweep`、`bags/listen_arm_sweep`。  
驱动 yaml **不要改**。

这趟要回答的只有一句（去程巡航）：

> 同一条 L6 右臂平移，**一次规划 250 Hz S 曲线** 比 **kmpc 每 20 ms 重瞄** 明显更静 / 差不多一样响 / 说不准。image.png

---

## 红灯（比步骤更先看）

驱动收到伺服报警会 **自己清故障，2 秒后再给 1/2/3/4 全体上使能**。脚本如果还在插补，上使能瞬间命令已经跑飞 → 再报警 → 看起来像「一直下使能/上使能」。

窗口①只要出现下面任意一句，**整趟作废**，按 §6 停，不要等它自己好：

```
伺服电机报警
Alarm delay timeout, start enable all robot
冻结 alarm:
follow_err=
```

窗口② **第一次 Ctrl+C = 冻结姿态、继续 250 Hz 发**（驱动不会 20 ms 超时）。  
**第二次 Ctrl+C = 停发退出**。半空、报警未停稳，不要按第二次。

**不要** `ros2 launch kmpc_cpp kmpc_cpp_real.launch.py`。本趟只跑 Python 脚本。

已经 `冻结 alarm:` 时，再按一次 Ctrl+C 就会退出（不要连按、不要 Ctrl+Z）。提示符变成 `Stopped` 时：

```bash
kill %1
```

---

## 刚才为什么又抖、又报警（2026-09-15 第二趟，作废）

不是驱动启动抽风。catch 正常，R1 从 −7.23° 回到 0 也在走；**停在 HOME 保持时**左臂 `R2 J6 ... 0xFF46`。

命令 CSV：`to_home` 里除了 R1 该走的 7.2°，**腰、左臂、右臂其余轴都被短行程 S 曲线拽了约 0.50° 再拽回去**（短行程 duration 和 eval 不一致）。人看到的「一抖」就是这个。上一趟 `to_home T=0.32s` 也是同一 bug（当时 R1 只偏 0.04°）。左腕被抽一下 → 伺服报警 → 驱动清故障再上使能。

脚本已改：**只插补 RightArm_Z_Joint1**，其余轴钉住 catch 的第一帧测量；短行程 S 曲线已修。核对行必须出现 `只动 R1`。旧脚本不要再跑。

---

## 0. 你现在：驱动已 Ctrl+C，P2P 可能是 Stopped

先看窗口②提示符。若有 `[1]+ Stopped python3 ...p2p_stream_l6.py`：

```bash
kill %1
```

③④ 若还在录，Ctrl+C 停掉。然后 **§1 归档**（这次也是报警包）→ **§2 重新起驱动**。不要在旧 bringup 上接着跑。

主机开 **4 个终端** + 手机。窗口① `~/ljw/start_integrate.sh`，②③④ `~/ljw/start_kmpc.sh`（不要 launch kmpc）。

| 窗口 | 主机命令 | 进去之后干什么 |
|------|----------|----------------|
| ① 驱动 | `cd ~/ljw && ./start_integrate.sh` | 等到使能成功，然后 **盯着不要关** |
| ② 控制 | `cd ~/ljw && ./start_kmpc.sh` | 只跑 P2P 脚本 |
| ③ 录 jitter | 同上，再开一个 | `record_jitter.py` |
| ④ 录 bag | 同上，再开一个 | `ros2 bag record` |
| 手机 | — | 带声，开拍后拍手 |

---

## 1. 归档上次失败数据

窗口②或任意已 source 的 kmpc 终端。上次 `p2p_l6_sweep` 是报警作废包，先搬走，避免这次覆盖、也避免 bag 目录已存在启动失败：

```bash
STAMP=$(date -u +%Y%m%dT%H%M%SZ)
mkdir -p /home/nvidia/workspaces/kmpc/logs/jitter /home/nvidia/workspaces/kmpc/bags
if [ -e /home/nvidia/workspaces/kmpc/logs/jitter/p2p_l6_sweep ]; then
  mv /home/nvidia/workspaces/kmpc/logs/jitter/p2p_l6_sweep \
     /home/nvidia/workspaces/kmpc/logs/jitter/p2p_l6_sweep_alarm_${STAMP}
fi
if [ -e /home/nvidia/workspaces/kmpc/bags/p2p_l6_sweep ]; then
  mv /home/nvidia/workspaces/kmpc/bags/p2p_l6_sweep \
     /home/nvidia/workspaces/kmpc/bags/p2p_l6_sweep_alarm_${STAMP}
fi
echo "archived $STAMP"
```

`p0_T*`、`listen_arm_sweep` 不要动。

---

## 2. 窗口①：起驱动，等到安静

人站开、急停可及。主机：

```bash
cd ~/ljw && ./start_integrate.sh
```

**必须等到这一行，并且之后连续 10 秒不再刷报警：**

```
robot_id=1、2、3、4 servo enable all finished
```

（有的日志写成 `robot_id=1 servo enable success` 连打四次，也算。）

这 10 秒内如果出现 `伺服电机报警` / `Clear all alarm` / `start enable all robot`：**不要进 §4。** 等刷完；还不停就 Ctrl+C 掉 bringup，再跑一次 `./start_integrate.sh`。第二次仍报警：先别做 P2P，示教器/华成侧查左臂腕部 0xFF45 / 0xFF46。

驱动起来后窗口① **不要再 Ctrl+C**，也不要改 yaml。

---

## 3. 窗口②③④：进 kmpc 容器（不 launch）

三个窗口各自：

```bash
cd ~/ljw && ./start_kmpc.sh
```

应看到 `[setup_real] OK` 和 `ROS_DOMAIN_ID=20`。提示里的 `ros2 launch kmpc_cpp kmpc_cpp_real.launch.py` **不要敲**。

窗口②预检（三行都应干净）：

```bash
ros2 node list | grep -E 'kmpc_node|p2p_stream' || true
ros2 topic echo /xoip/system/alarm --once
timeout 3 ros2 topic hz /joint_states
```

- `kmpc_node` 有输出 → 先找到那个 launch 窗口 Ctrl+C，再查一次。
- `/joint_states` 没有 Hz → 驱动没起来或 DOMAIN 不对，回去 §2。
- `alarm` 若打印出带 `伺服电机报警` 的字符串 → 回去 §2，不要开脚本。

---

## 4. 先录、再动（这个顺序不要反）

人让开。手机开拍，拍手。

**4.1 窗口③**

```bash
KMPC_JITTER_DIR=/home/nvidia/workspaces/kmpc/logs/jitter/p2p_l6_sweep python3 /home/nvidia/workspaces/kmpc/kmpc_cpp/real/record_jitter.py
```

**4.2 窗口④**

```bash
cd /home/nvidia/workspaces/kmpc && ros2 bag record -o bags/p2p_l6_sweep /xoip/robot/joint_stream_cmd /xoip/robot/joint_motion_cmd /joint_states /xoip/system/alarm /kmpc/debug/q /kmpc/debug/dq /kmpc/debug/status
```

若报 `directory already exists` → 回去 §1 改名，不要 `-o p0_T*`。

**4.3 窗口②（此时窗口①必须已经安静 ≥10 s）**

```bash
python3 /home/nvidia/workspaces/kmpc/kmpc_cpp/real/p2p_stream_l6.py
```

核对必须有 `只动 R1`（旧脚本没有这一句，不要用）：

```
P2P S-curve 250Hz — 不是 kmpc，没有 20ms QP。 v=0.1100rad/s=6.30deg/s accel_s=0.5 jerk_s=0.08 R1→-35.0° 只动 R1，其余轴钉住 catch 测量（不去整机 HOME）
先 catch 2.0s 钉住测量再 to_home。
catch 2.0s 钉住测量再动  R1=...deg
```

catch 2 s **全身不应明显动**。随后只动右臂 R1：到 0° → 停 3 s → 扫到 −35°（约 6.13 s）→ 停 3 s → 回 0°。左臂、腰、右臂其它轴应钉住。

| 窗口②日志 | 你做什么 |
|------------|----------|
| `catch 2.0s` | 看窗口①，应仍无报警；身体不要抖 |
| `to_home T=...  R1 xx→0.00` | **只有右臂根关节在走**。其它轴跟着抖 = 旧脚本，作废 |
| `at HOME, hold 3.0s` | 停稳 |
| `to_sweep T≈6.13s  R1 0.00→-35.00 deg` | **只给去程巡航打 1–5** |
| `at SWEEP, hold 3.0s` | 停稳 |
| `to_home_2` | 回程可记备注 |
| `back HOME. 继续 250Hz 保持` | 停稳 3 s → §5 正常停 |

心跳每秒一行：`phase=... R1=...deg rows=...`。`rows` 大约每秒 +250。

**全程眼睛不要离开窗口①。** 一报警立刻 §6，不要等 sweep 走完。

方向反了、要碰身子：§6 停稳后改：

```bash
python3 /home/nvidia/workspaces/kmpc/kmpc_cpp/real/p2p_stream_l6.py --sign 1
```

核对行变成 `R1→35.0°`。备注写用了哪边。录制目录先按 §1 再换名（例如 `p2p_l6_sweep_plus`）。

不要发 `/kmpc/q_target`、不要 `/kmpc/enable`。

---

## 5. 正常停（必须回到 HOME 之后）

确认窗口②已是 `back HOME` / `phase=hold_done`，窗口①无报警：

1. 窗口④ Ctrl+C  
2. 窗口③ Ctrl+C（应有 `saved .../p2p_l6_sweep/jitter.csv`）  
3. 窗口② **第一次** Ctrl+C → `SIGINT：冻结最后一拍继续发`  
4. 人看手臂停在 HOME、窗口①仍无报警  
5. 窗口② **第二次** Ctrl+C → `saved .../p2p_l6_sweep/p2p_cmd_250hz.csv`  
6. 窗口① **不要关**（后面若还要重做再用）

然后做 §8 核对，填 §9。视频：`p2p_l6_sweep.mp4`。

---

## 6. 报警 / 乱跳：这样停才不会再循环

目标：脚本钉住测量继续发 stream，让驱动 **不要**在命令已经跑飞时自动再上使能硬接。

1. 窗口② **只按一次** Ctrl+C（或等脚本自己打出 `冻结 alarm:` / `follow_err=`，效果相同）。  
2. **不要**再等 `start enable all robot` 之后继续听这趟。整趟作废。  
3. 窗口④ Ctrl+C → 窗口③ Ctrl+C。  
4. 窗口①若还在刷报警：等它刷完；仍不停，再 Ctrl+C 掉 bringup。  
5. 窗口②确认手臂不再走，再 **第二次** Ctrl+C 退出脚本。  
6. 按 §1 把这次目录改成 `p2p_l6_sweep_alarm_<时间>`。  
7. 从 §2 重新起驱动（必须再等到使能成功 + 10 秒安静），再 §3–§4。不要在旧 bringup 还在自动上使能时重新开脚本。

---

## 7. 作废条件（重做）

- 开了 `kmpc_cpp_real.launch.py`，或 `ros2 node list` 里有 `/kmpc_node`
- 核对行不是 `P2P S-curve 250Hz` / 没有 `catch 2.0s` / `v` 不是 6.30°/s
- 先开了 P2P、后开录制
- 驱动尚未 `servo enable ... finished` 就开了脚本
- 窗口①有伺服报警，或脚本 `冻结 alarm` / `follow_err`
- 方向错、要碰身子
- 半空第二次 Ctrl+C 停发
- 写到了 `p0_T*` 或 `listen_arm_sweep`

---

## 8. 录完立刻核对

```bash
python3 - <<'PY'
import csv, math
from collections import Counter
p='/home/nvidia/workspaces/kmpc/logs/jitter/p2p_l6_sweep/p2p_cmd_250hz.csv'
rows=list(csv.DictReader(open(p)))
print('rows', len(rows), 'dt_med_ms',
      1000*sorted(float(rows[i]['t_s'])-float(rows[i-1]['t_s']) for i in range(1,len(rows)))[len(rows)//2])
print('phases', Counter(r['phase'].split(':')[0] for r in rows))
if any('alarm' in r['phase'] or r['phase']=='alarm_hold' for r in rows):
    print('INVALID: alarm_hold in cmd csv')
cruise=[r for r in rows if r['phase'].startswith('to_sweep') and ':cruise' in r['phase']]
d=[(float(cruise[i]['RightArm_Z_Joint1_cmd'])-float(cruise[i-1]['RightArm_Z_Joint1_cmd']))*180/math.pi
   for i in range(1,len(cruise))]
if d:
    d.sort()
    print('to_sweep cruise n', len(d), '4ms_step_deg med', d[len(d)//2], 'min', d[0], 'max', d[-1])
    print('expect ~ -0.025210 (sign -1) or +0.025210 (sign +1)')
else:
    print('NO cruise rows — 这趟命令形状不对')
PY
```

status 里应有 `p2p=1 qp=0`。`rows` 大约 5000+（含 catch 2 s）。打印 `INVALID: alarm_hold` → 这趟不能打分。

巡航 4 ms Δq 仍会接近 0.126°/20 ms，**不能**用来证明是 P2P。看 `phase` 里有 `catch` / `j+` / `cruise`，且没有每 20 ms 重规划。

---

## 9. 打分表

巡航 1–5，5 最响。对照：`listen_arm_sweep.mp4`。

| 趟 | 巡航 | 起步/收尾（可选） | 视频 | 备注 |
|----|------|-------------------|------|------|
| L6 kmpc 20 ms QP | （已听） | | listen_arm_sweep.mp4 | |
| P2P 一次 S 曲线 | /5 | /5 | p2p_l6_sweep.mp4 | `--sign` −1 或 +1： |

- P2P 去程巡航比 L6：**明显更静 / 差不多一样响 / 说不准**

---

## 10. 这趟和 L6 差在哪（备查）

L6 / T6 仍是 QP 20 ms + 250 Hz 加密。本趟不跑 kmpc：rest-to-rest S 曲线，250 Hz 发 `/xoip/robot/joint_stream_cmd`。限速与 T0/L6 相同：`dq_scale=0.1` → 6.30°/s，`accel_s=0.50`，`jerk_s=0.08`。先 catch 2 s 钉测量，再 HOME → SWEEP（R1 ±35°）→ HOME。

`/kmpc/debug/q`、`/kmpc/enable`、`/kmpc/status` 是脚本转发给 `record_jitter.py` 的，不是 kmpc 在跑。

数据：

| 文件 | 内容 |
|------|------|
| `logs/jitter/p2p_l6_sweep/p2p_cmd_250hz.csv` | 250 Hz 命令 |
| `logs/jitter/p2p_l6_sweep/jitter.csv` | 50 Hz meas vs cmd |
| `bags/p2p_l6_sweep/` | 含 `/xoip/system/alarm` |
| `p2p_l6_sweep.mp4` | 带声 |

拉曲线看 R1。CSV 角度是弧度。`/joint_states` 50 Hz、内容常 40–60 ms 才变，`err_inf` 不要折成伺服滞后。
