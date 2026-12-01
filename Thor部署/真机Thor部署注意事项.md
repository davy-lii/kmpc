# 真机 Thor 部署注意事项

跨机从零搭环境和建容器：[Thor跨机部署手册.md](Thor跨机部署手册.md)、[docker创建说明.md](docker创建说明.md)。驱动 250 Hz yaml：[华成驱动yaml配套.md](华成驱动yaml配套.md)。真机怎么 launch：[`../kmpc_cpp/real/README.md`](../kmpc_cpp/real/README.md)。

本文是**禁令 + 编译 + 上电顺序**，给人和给 AI 都按这个执行。

---

## 环境钉死（不要换）

| 层 | 是什么 |
|---|---|
| 主机 | Ubuntu 24.04 + L4T R38.x + Docker，**不**装 ROS |
| 容器镜像 | `ros2_all_in_one_image:latest`，ID `d1a3da57f6920a232879854a40c810313db6d4966c60a836caec0f2c95961d34` |
| 容器内 | Ubuntu 22.04.5、ROS 2 Humble、g++ 11.4、Python 3.10 |
| Domain | `ROS_DOMAIN_ID=20`，`unset ROS_LOCALHOST_ONLY` |
| 路径 | `/home/nvidia/workspaces/kmpc` |
| 金标库 | Pinocchio **4.0.0**、ProxSuite **0.7.3**、coal 3.0.3、Eigen 3.4.0 |

禁止用 `ros2_humble_desktop_jp7_u2404_*`（Ubuntu 24.04 容器）。镜像出厂 Pinocchio 是 3.9.x，必须在容器里升到 4.0.0。

---

## 禁令

**会动机器人的只有：** `/kmpc/enable true`，以及 enable 之后的 `/kmpc/q_target`。除此之外默认都当「不会动」。急停：

```bash
ros2 topic pub --once /kmpc/enable std_msgs/msg/Bool "{data: false}"
```

人手放在物理急停上。

禁止：

1. `auto_enable:=true`。真机默认必须 `false`。
2. 在 kmpc 容器里起华成驱动或 `robot_brain`。驱动只在 `integrate-ros2-humble-latest`。
3. kmpc 终端 `source` 华成 `equip_service/install`。消息只用 `.deps/xoip_overlay`。
4. 拷笔记本 **x86** 的 `install/xoip_ros2` / `huacheng_sdk` 上 Thor。
5. 把 `.deps/proxsuite_shim` 加进 `CMAKE_PREFIX_PATH`。
6. 复用另一台机器的 `build/`、`install/`（`--symlink-install` 写死绝对路径）。
7. `docker rm` 之后删主机 `workspaces/kmpc`。
8. 已经在容器里再 `docker exec` 套一层。
9. Thor 上 `rviz:=true`（容器没显示器）。笔记本另开 `kmpc_cpp_viz.launch.py`，同一 domain。
10. 同时发 stream 和 motion，或同时跑两个 `kmpc_node`。
11. 改 `Q` / `R` / `W` / `beta` / horizon / HOME 数字来「适应新板」。
12. 发 `/kmpc/target_left`、`/kmpc/target_right`，点 pose_gui「抓目标点」，当第一轮验收。
13. 没人看着就 `enable true`。
14. 把驱动 `stream_control_rate` 改回 50/100，或用 `.deps/xoip_overlay` / 旧 SDK 的 100 Hz yaml 覆盖 `20260824` 那份。

`q_target` **会粘住**：发过姿态 A 之后再 enable **不会**回 HOME，必须再发 HOME 的 `q_target`。笛卡尔目标会挡住关节目标，先 `/kmpc/clear_targets`。

motion 下 `dq_scale` 必须和华成 `global_speed` 匹配（经验 `dq_scale ≲ global_speed/100`）。stream 走 `PluseToServo`，没有这个问题。驱动 yaml **本趟钉死 250 Hz**（`stream_control_rate` / `state_publish_rate`），改完必须重启 bringup。不要为了 motion 改回 50/100。详见 [华成驱动yaml配套.md](华成驱动yaml配套.md)。

---

## 编译（容器内）

```bash
docker exec -it kmpc bash
source /opt/ros/humble/setup.bash
unset COLCON_CURRENT_PREFIX
source /home/nvidia/workspaces/kmpc/.deps/xoip_overlay/setup.bash
cd /home/nvidia/workspaces/kmpc
colcon build --symlink-install \
  --packages-select whole_body_kmpc kmpc_cpp \
  --cmake-args -DKMPC_PIN_VERSIONS=ON -DBUILD_TESTING=ON
source /home/nvidia/workspaces/kmpc/kmpc_cpp/real/setup_real.sh
```

`setup_real.sh` 必须两行 OK（`JointStreamCommand` + `kmpc_cpp` + `ROS_DOMAIN_ID=20`）。Pinocchio 不是 4.0.0 时 ON 会 FATAL——先 apt 再编，不要改成 OFF 混过。

改代码后先停旧进程（不动机器人）：

```bash
docker exec kmpc pkill -f kmpc_cpp_real.launch.py || true
docker exec kmpc pkill -f kmpc_cpp_viz.launch.py || true
docker exec kmpc pkill -f kmpc_node || true
```

再 build、再 source、再 launch。

---

## C10 上电顺序

1. 人让开腰和双臂，线别绞，手按急停。
2. `docker start kmpc integrate-ros2-humble-latest`
3. **先**华成 bringup，`ROS_DOMAIN_ID=20`，等到四台 servo enable + 登录成功。不要在这一窗口发 `/kmpc/*`。
4. **再** kmpc：`source …/setup_real.sh`，先 `ros2 topic echo /joint_states_collection --once`。驱动侧另窗核对 `ros2 param get /xoip_robot_node stream_control_rate` 必须是 `250.0`。
5. `ros2 launch kmpc_cpp kmpc_cpp_real.launch.py`（默认 motion、`dq_scale=0.1`、`auto_enable=false`）。看日志 `enable=0`。
6. 操作员确认后再 enable。数字用 `kmpc_cpp/real/README.md` 里那两段，不要手改。

核对驱动（不会动）：

```bash
ros2 param get /xoip_robot_node stream_control_rate   # 必须 250.0
ros2 param get /xoip_robot_node stream_command_timeout_ms  # 必须 20
echo $ROS_DOMAIN_ID                                   # 必须 20
```

---

## 给 AI 的硬约束（可整段当 system）

```text
部署/排查 kmpc 时：
- 不发 /kmpc/enable true，不加 auto_enable:=true，除非用户当句明确要求并且人在急停旁。
- 不在 kmpc 容器启动 xoip_robot_service / robot_brain。
- 不拷 x86 overlay，不加 proxsuite_shim 到 CMAKE_PREFIX_PATH。
- 不复用他机 build/install；在 /home/nvidia/workspaces/kmpc 容器内 colcon。
- docker rm 只删容器名 kmpc。
- 已在容器内禁止再 docker exec。
- 镜像必须 ros2_all_in_one_image:latest（d1a3da57f692…），容器内 Humble/22.04，Pinocchio 4.0.0。
- ROS_DOMAIN_ID=20。驱动 yaml 钉死 250 Hz；改 stream_control_rate 必须重启 bringup，param get 确认 250.0。不要改回 50/100。
- 不改算法权重和 HOME 数字。
- 做完只回报检查结果，不要「顺便试一下运动」。
```
