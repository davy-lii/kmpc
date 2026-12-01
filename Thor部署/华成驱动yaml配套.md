# 华成驱动 yaml 配套（本趟钉死 250 Hz）

kmpc 不读这份文件。生效的是华成容器里 `xoip_robot_node` 启动时加载的那一份。参数**只在 bringup 启动时读**，改完必须 Ctrl+C 再 `ros2 launch`。

## 生效路径（改这里，不要改错文件）

主机：

```text
/home/nvidia/workspaces/integrate/huacheng/huacheng_sdk/20260824/install/xoip_ros2/share/xoip_ros2/config/xoip_robot_node_multi_robot.yaml
```

华成容器 `integrate-ros2-humble-latest` 里同一文件（bind 后前缀不同）：

```text
/home/workspaces/integrate/huacheng/huacheng_sdk/20260824/install/xoip_ros2/share/xoip_ros2/config/xoip_robot_node_multi_robot.yaml
```

加载链：

```text
ros2 launch xoip_robot_service xoip_robot_service_bringup.launch.py
  → xoip_ros2/launch/xoip_multi_robot_example.launch.py
  → parameters := 上面这份 yaml
```

前提：驱动窗口已经

```bash
source /home/workspaces/integrate/huacheng/huacheng_sdk/20260824/install/setup.bash
```

`get_package_share_directory("xoip_ros2")` 才会指到 `20260824`。source 错成 `1.0.4` / `20260819` 会加载 **100 Hz 出厂默认**，和 kmpc 对不上。

本目录 [xoip_robot_node_multi_robot.yaml](xoip_robot_node_multi_robot.yaml) 是本机金标**快照**，给新板对照。改真机请改 `20260824` install 里那份，不要只改快照，也不要用 kmpc `.deps/xoip_overlay` 里那份去覆盖驱动（overlay 仍是 100 Hz，而且没有 `xoip_robot_node`）。

---

## 本趟配套（2026-09，必须 250）

kmpc 自插补 stream 默认 `stream_hz=250`。驱动必须同一频率抽缓存，否则节点 250 Hz 发令、驱动仍按 100 Hz 取最新一包，多发的全被盖掉，伺服听到的还是稀台阶。

| 字段 | 本趟金标 | 出厂/旧 SDK | 作用 |
|---|---|---|---|
| `state_publish_rate` | **250.0** | 50 或 100 | 驱动状态发布频率。kmpc 读 `/joint_states_collection`（度，robot_id 1/2/3），不再订 `/joint_states` |
| `stream_control_rate` | **250.0** | **100.0** | 驱动从 stream 命令缓存取最新值下发 SDK 的频率。必须 = kmpc `stream_hz` |
| `stream_command_timeout_ms` | **20** | **100** | 超时后 `stale`、停发。rate 升到 250 必须一起缩短，否则最后一条命令会按高频率继续灌 SDK |
| `global_speed` | **10.0** | 常 10 | 华成全局速度 %。**只影响 motion**（`moveJoints2`）。经验：`dq_scale ≲ global_speed/100`（10% → `dq_scale=0.1`） |
| `robot_ids` | `[1, 2, 3, 4]` | 同 | 腰 + 头 + 双臂 |
| `local_ip` / `remote_ip` / `port` | 本机 `192.168.4.2` / `192.168.4.4` / `12345` | 视机器人 | **新板先 `ip -br addr`，不要盲拷本机 IP** |

金标全文（与快照一致）：

```yaml
/xoip_robot_node:
  ros__parameters:
    auto_connect: true
    local_ip: "192.168.4.2"
    remote_ip: "192.168.4.4"
    port: 12345
    robot_ids: [1, 2, 3, 4]
    frame_id: "base_link"
    state_publish_rate: 250.0
    stream_control_rate: 250.0
    stream_command_timeout_ms: 20
    global_speed: 10.0
```

**不要**为了跑 `stream_mode:=motion` 就把 `stream_control_rate` 改回 50 或 100。motion 走 `joint_motion_cmd`，不走这条抽缓存频率。本趟板端驱动保持 250，kmpc 无论 motion 还是 stream 都对着这套 yaml。

禁止同时发 stream 和 motion。

---

## 新板要做什么

1. 确认驱动 source 的是 `huacheng_sdk/20260824`，不是更老的 SDK。
2. 打开生效路径那份 yaml，把 `state_publish_rate` / `stream_control_rate` / `stream_command_timeout_ms` 改成上表金标。IP 按新板有线口改，频率不要改。
3. **重启** `xoip_robot_service_bringup.launch.py`（正在跑的进程仍是旧参数）。
4. 另开已 source 的驱动窗口核对（不会动机器人）：

```bash
echo $ROS_DOMAIN_ID          # 必须 20
ros2 param get /xoip_robot_node stream_control_rate
ros2 param get /xoip_robot_node state_publish_rate
ros2 param get /xoip_robot_node stream_command_timeout_ms
ros2 param get /xoip_robot_node global_speed
```

必须看到 `250.0`、`250.0`、`20`、`10.0`。yaml 是 250、param 仍是 100 → 没重启 bringup，或 source 错了包。

kmpc 窗口启动日志应对上：`stream_mode=stream publish=250Hz`（自插补）或 `stream_mode=motion publish=50Hz`（motion 发令 50 Hz，驱动 yaml 仍是 250）。

---

## 给 AI 的硬约束

```text
- 配套频率钉死 250：state_publish_rate=250、stream_control_rate=250、stream_command_timeout_ms=20。
- 只改 huacheng_sdk/20260824/install/.../xoip_robot_node_multi_robot.yaml。禁止用 kmpc/.deps/xoip_overlay 或 1.0.4/20260819 那份 100 Hz yaml 覆盖它。
- 改完必须重启 bringup，再用 ros2 param get 确认 250.0。不要只改文件就当生效。
- 不要为了 motion 把 stream_control_rate 改回 50/100。
- 新板 IP 先 ip -br addr，不要照抄 192.168.4.2 / 192.168.4.4。
- 不要在 kmpc 容器里 launch xoip_robot_service。
```
