# motion：只要到点减速，不要全程变慢

日期：2026-09-10。接口仍是 `joint_motion_cmd`，**没有**节点自插补。

## 1. 问题

`dq_scale` 与 `global_speed` 对齐之后，去 A 能停，但 **速度快时到点像急停，腰惯量大，会晃**。

现在每条 `joint_motion_cmd` 都带同一对 `acc_time` / `dec_time`（默认 **8 ms**）。华成建议 0.1–1.0 s。把这两项全程加大：

- 巡航每一小步也按长斜坡走（或 50 Hz 下一条把斜坡打断）
- **起停和巡航被绑在同一个旋钮上**，不能「路上快、到了再刹」

节点侧 `last_cmd` 几乎以 `dq_scale * dq_max` 匀速走到 A，QP 到点 `dq≈0`，下一条就是「停在这里」+ 8 ms 减速。伺服按点到点去追，**刹车距离不是按到 A 的剩余行程算的**。

现成 `StreamInterpolator` 里其实有 \(s_{\mathrm{stop}}=v^2/(2a)\)，但 motion 没用它；就算用，`set_goal` 也是下一拍 QP 稀疏点（约 20 ms 外），不是粘住的姿态 A，所以不会提前为终点刹车。

## 2. 不要用的

| 做法 | 为什么不行 |
|------|------------|
| 全程加大 `motion_acc_time` / `motion_dec_time` | 巡航一起变慢 / 斜坡被 50 Hz 打断 |
| 全程减小 `dq_scale` 或 `global_speed` | 单程变慢，只是不敢快 |
| 回 stream 自插补当主接口 | 台阶抖（已否决） |
| `enable false` 当刹车 | 只停发，在途 `moveJoints2` 还在跑 |

## 3. 行业解法：在线 jerk 受限轨迹发生器（OTG）对着终点

工业臂 / CNC 不把加减速写死在每一小段点到点上，而是维护参考状态 \((q,v,a)\)，每周期对 **粘住的目标** \(q_{\mathrm{des}}\)（姿态 A，\(v_{\mathrm{des}}=0,a_{\mathrm{des}}=0\)）重规划：

\[
s_{\mathrm{brake}} \approx \frac{v^2}{2a_{\max}} \quad(+ \text{jerk 修正})
\]

剩余行程 \(\gg s_{\mathrm{brake}}\)：加速或巡航 \(v_{\max}\)。  
剩余行程 \(\le s_{\mathrm{brake}}\)：**这才减速**。到点 \(v\to 0\)。

这一档的代表是 **Ruckig**（Reflexxes 后继）：毫秒内、可每拍重规划、时间近似最优、jerk 连续。KUKA / 很多实时位控都是这类 Type II/IV OTG，不是改 `moveJoints2` 的 `acc_time`。

接到本栈：

```text
QP 50 Hz 仍出安全盒 / 稀疏意图
        ↓
OTG：goal = 粘住的 q_target（A），state = 插补器 (q,v,a)
        ↓  50 Hz 位置参考（已含巡航+终点刹车）
joint_motion_cmd（acc/dec 保持短，只负责跟上光滑参考）
```

`dq_scale` / `global_speed` 收成 OTG 的 \(v_{\max}\)（仍建议匹配，避免指令比伺服快）。到点晃若还在，再叠 **input shaping**（按机身摇摆周期整形刹车），那是柔性/大惯量的第二档，不是第一档。

未改代码。开发方案（姿态 + 够点同一套）：[`20260909_motion终点OTG刹车/motion终点OTG刹车开发方案.md`](20260909_motion终点OTG刹车/motion终点OTG刹车开发方案.md)。

