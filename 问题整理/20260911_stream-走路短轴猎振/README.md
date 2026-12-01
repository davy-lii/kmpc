# stream：走路全程响抖（短轴 3 Hz 猎振）

主文：[`问题总结.md`](问题总结.md)。

包：`logs/jitter/20260910T042639Z`。  
`stream_mode:=stream`（`interp_enable` 默认 true），`publish=250Hz`，`accel_s=0.500 jerk_s=0.080`，`dq_scale=0.1`。HOME→A→HOME。

上一档修的是「每个 20 ms `q_qp` 当停车点 → 长轴 50 Hz 休息-再走、到点还爬」：[`../20260911_stream-50hz到250hz-平滑刹车/`](../20260911_stream-50hz到250hz-平滑刹车/)。那档已经落地。本档是落地后的新病：**到点 Hold 住了，走路全程仍响**——Tracking 对静止目标没有收敛，短轴在 jerk 盒上打极限环。

修法：插补器内 **按轴 track / brake / pin**，入口是 \(|e^\star_i|\le e_{near}\) **或** \(s_{stop,i}\ge|e^\star_i|\)（纯 \(s_{stop}\) 在 QP 几何尾里进不去）。

落地后第三包 `20260910T070606Z`：猎振/flips/`nbrk` 都过了，**走路过程仍抖仍响**（机理换成满 QP 巡航 + 伺服滞后，不是本档复发）→ [`../20260911_stream-走路过程抖响-满速巡航/`](../20260911_stream-走路过程抖响-满速巡航/)。
