# 到点晃：指令已停，结构还在摇

主文：[`问题总结.md`](问题总结.md)。圆桌：[`专家讨论.md`](专家讨论.md)。

指令层 OTG 已经能钉住、关节不响。现在晃的是：**华成仍用 40% 顶速去啃每包小步（测量 ≈ 2× 指令）**，再把能量送进腰模态。

上一版「刹车包加长 `dec_time`」已撤回（50 Hz 会打断斜坡）。本档 P0 改为 **包速度对齐 OTG**。

对照：[`../20260909_motion终点OTG刹车/motion终点OTG刹车开发方案.md`](../20260909_motion终点OTG刹车/motion终点OTG刹车开发方案.md)、ChatGPT / Gemini 建议同目录。

P0 第一包 `logs/jitter/20260909T235747Z` 失败：`specify≈0.28` 把有效伺服打到 yaml 的 28%，HOME→A 又 `cmd_reset`。见主文 §6.1、[`../20260910_motion-到A不停-dq_scale与global_speed/`](../20260910_motion-到A不停-dq_scale与global_speed/)。分母应是 `dq_scale·dq_max`，巡航 specify≈1。

对照（不是 motion）：`logs/jitter/20260910T010303Z` 是 **250 Hz `joint_stream_cmd` + `interp_enable:=true`**，`dq_scale=0.1`。测量跟着走，v_meas/v_cmd≈1.07，到 A 能停。见 [`../stream自插补-真机开发方案.md`](../stream自插补-真机开发方案.md) §10。2× 不要拿到 stream 包上拧。
