# kmpc Thor 跨机部署手册

给**另一台同样的 NVIDIA Thor**从零部署本仓库。金标来自本机（2026-09）：Jetson AGX Thor、L4T R38.2、容器名 `kmpc`。

配套短文（都在本目录）：

| 文 | 用途 |
|---|---|
| [docker创建说明.md](docker创建说明.md) | 只讲怎么建 `kmpc` 容器 |
| [真机Thor部署注意事项.md](真机Thor部署注意事项.md) | 禁令、编译、上电顺序、给 AI 的硬约束 |
| [华成驱动yaml配套.md](华成驱动yaml配套.md) | 驱动 yaml：**本趟钉死 250 Hz** |
| [../kmpc_cpp/real/README.md](../kmpc_cpp/real/README.md) | 真机 launch / HOME / 姿态 A |

本目录是 Thor 上传包，落点必须是 `/home/nvidia/workspaces/kmpc/`。不要在这里跑仿真（没有 `kmpc_cpp/sim/`）。

---

## 0. 给另一台板上 AI 的执行提示词（整段复制）

把下面这一块连同本手册一起丢给目标板上的 AI。**先读完再动手。**

```text
你在 NVIDIA Jetson AGX Thor（aarch64）上部署 kmpc，不是开发新功能，也不是改算法。

目标：按 /home/nvidia/workspaces/kmpc/Thor部署/Thor跨机部署手册.md 从零搭环境，创建 docker 容器 kmpc，装金标库，核对华成 yaml 为 250 Hz，colcon 编译，做不动机器人的冒烟。停在「能 ros2 topic list 看到 /joint_states」且 ros2 param get /xoip_robot_node stream_control_rate 为 250.0 为止。未经操作员口头确认，禁止发 /kmpc/enable true，禁止任何会让腰/臂动的命令。

钉死：
- 主机 Ubuntu 24.04 + L4T R38.x，不要在主机装 ROS。
- 容器镜像必须是 ros2_all_in_one_image:latest（arm64），Image ID 应对 sha256:d1a3da57f6920a232879854a40c810313db6d4966c60a836caec0f2c95961d34。禁止用 ros2_humble_desktop_jp7_u2404_*（那是 Ubuntu 24.04 容器）。
- 容器内是 Ubuntu 22.04.5 + ROS 2 Humble + g++ 11.4 + Python 3.10。
- 工作区路径必须是 /home/nvidia/workspaces/kmpc（bind mount 同源路径）。
- ROS_DOMAIN_ID=20，unset ROS_LOCALHOST_ONLY。必须和华成驱动同一 domain。
- 金标库：ros-humble-pinocchio 4.0.0、ros-humble-proxsuite 0.7.3、ros-humble-coal 3.0.3、Eigen 3.4.0。镜像自带 pinocchio 3.9.x，创建容器后必须升级，不要用 3.9 凑合。
- 消息 overlay 只用本仓库 .deps/xoip_overlay（aarch64）。禁止拷笔记本 x86 的 install/xoip_ros2。禁止把 .deps/proxsuite_shim 加进 CMAKE_PREFIX_PATH。
- 在容器里编译：cd /home/nvidia/workspaces/kmpc && source /opt/ros/humble/setup.bash && source .deps/xoip_overlay/setup.bash && colcon build --symlink-install --packages-select whole_body_kmpc kmpc_cpp --cmake-args -DKMPC_PIN_VERSIONS=ON -DBUILD_TESTING=ON。禁止复用别的机器的 build/、install/（symlink-install 是绝对路径）。
- kmpc 容器只跑控制器。华成驱动在另一个容器 integrate-ros2-humble-latest。禁止在 kmpc 里起 xoip_robot_service / robot_brain。禁止同时发 stream 和 motion。
- 已经在容器里（提示符 root@nvidia）就不要再 docker exec 一层。
- docker rm -f 只删容器，禁止删主机 /home/nvidia/workspaces/kmpc。
- 改 yaml 参数只在启动时生效；改过 stream_control_rate 必须重启 bringup。本趟驱动 yaml 钉死 250：state_publish_rate=250、stream_control_rate=250、stream_command_timeout_ms=20。只改 huacheng_sdk/20260824/install/.../xoip_robot_node_multi_robot.yaml，禁止用 kmpc/.deps 里那份 100 Hz 覆盖。不要为了 motion 改回 50/100。新板 IP 先 ip -br addr，不要盲拷 192.168.4.2。
- 不改 Q/R/W/beta/horizon，不改 HOME 数字，不启用 auto_enable:=true。

做完后回报：镜像 ID、容器 docker inspect 的 Binds/Net/Ipc/Privileged/ROS_DOMAIN_ID、dpkg 三个金标库版本、setup_real.sh 是否 OK、colcon 是否成功、ros2 param get stream_control_rate 是否 250.0、ros2 topic list 是否看得到 /joint_states。不要发 enable。
```

---

## 1. 用的是什么环境

两层，不要混。

### 1.1 主机（Thor 板）

| 项 | 本机金标 |
|---|---|
| 板 | Jetson AGX Thor Devkit（`TNSPEC …jetson-agx-thor-devkit`） |
| SoC / 架构 | Tegra、`aarch64` |
| L4T | R38.2.0（`/etc/nv_tegra_release`：`# R38 (release), REVISION: 2.0`） |
| 主机 OS | Ubuntu **24.04.2** LTS，内核 `6.8.12-tegra` |
| Docker | 29.x（本机 29.7.2） |
| 主机有没有 ROS | **没有。** ROS 只在容器里 |

主机只做：Docker、把目录 bind 进容器、必要时 `docker save/load`。

### 1.2 容器（真正编译和跑 kmpc 的地方）

| 项 | 钉死 |
|---|---|
| 镜像 | `ros2_all_in_one_image:latest` |
| Image ID | `sha256:d1a3da57f6920a232879854a40c810313db6d4966c60a836caec0f2c95961d34` |
| 架构 | `linux/arm64` |
| 容器内 OS | Ubuntu **22.04.5** LTS（Jammy），**不是**主机的 24.04 |
| ROS | Humble desktop-full，`/opt/ros/humble` |
| 编译器 | g++ 11.4.0，C++17 |
| Python | 3.10.12 |
| CMake | 3.22.1 |
| 容器名 | `kmpc` |
| `ROS_DOMAIN_ID` | **20**（板上所有相关容器约定） |
| 工作目录 | `/home/nvidia/workspaces/kmpc` |

金标库（镜像出厂是 Pinocchio **3.9.x**，本仓库已经在容器里升到 4.0；**新板必须再装一次**）：

| 库 | 版本 |
|---|---|
| `ros-humble-pinocchio` | 4.0.0-2jammy |
| `ros-humble-proxsuite` | 0.7.3-1jammy |
| `ros-humble-coal` | 3.0.3-5jammy（Pinocchio 4 碰撞依赖） |
| Eigen | 3.4.0 |
| yaml-cpp | 0.7.0 |
| GTest | 1.11.0 |

### 1.3 和 kmpc 配套、但不是本仓库的东西

| 容器 | 镜像 | 干什么 |
|---|---|---|
| `kmpc` | 同上 | 只跑 `kmpc_node` |
| `integrate-ros2-humble-latest` | 同一镜像 | 华成驱动 `xoip_robot_service` |
| `hand` | 同一镜像 | 三指手，与 kmpc 无关 |

kmpc **不**替代驱动。新板如果已经能举手/走路，通常已经有 `integrate-ros2-humble-latest`。本手册只新建 `kmpc`，不要去重建驱动容器，除非操作员明确要求。

驱动 yaml **本趟钉死 250 Hz**，说明和金标全文见 [华成驱动yaml配套.md](华成驱动yaml配套.md)。生效文件：

```text
.../huacheng_sdk/20260824/install/xoip_ros2/share/xoip_ros2/config/xoip_robot_node_multi_robot.yaml
```

| 字段 | 金标 |
|---|---|
| `state_publish_rate` | 250.0 |
| `stream_control_rate` | 250.0（= kmpc `stream_hz`） |
| `stream_command_timeout_ms` | 20 |
| `global_speed` | 10.0（motion 下 `dq_scale ≲ global_speed/100`） |

SDK 出厂是 100 Hz / timeout 100。`.deps/xoip_overlay` 里那份也是 100，**不要拿去覆盖驱动**。新板 IP 可能不同，先 `ip -br addr`，频率不要改。改完必须重启 bringup，`ros2 param get /xoip_robot_node stream_control_rate` 看到 `250.0` 才算生效。不要把 yaml 的 `stream_control_rate` 改回 50/100。

---

## 2. 目标板开机检查（还没建容器）

在**主机**执行，全过再往下：

```bash
uname -m          # 必须 aarch64
uname -r          # 应含 tegra
cat /etc/nv_tegra_release   # 应是 R38
cat /etc/os-release | head -3
docker --version
id                # 用户 nvidia，且在 docker 组（否则 sudo docker）
```

镜像在不在：

```bash
docker images --digests ros2_all_in_one_image
# 应对：d1a3da57f692  且 digest/ID 含 d1a3da57f6920a232879854a40c810313db6d4966c60a836caec0f2c95961d34
```

没有这张镜像 → [§4](#4-镜像从哪来) 先 load。不要用板上其它 Humble 镜像凑。

驱动容器在不在（只看，别删）：

```bash
docker ps -a --format 'table {{.Names}}\t{{.Image}}\t{{.Status}}' | grep -E 'NAMES|integrate|kmpc|hand'
```

---

## 3. 把代码拷到新板

落点：**新板** `/home/nvidia/workspaces/kmpc/`。

**要拷：**

- `Thor部署/`（本手册、Docker、250 Hz yaml 说明和金标快照）
- `kmpc_cpp/`（源码 + `real/`，没有 `sim/`）
- `whole_body_kmpc/`（yaml / URDF / pose_gui）
- `.deps/`（aarch64 的 `xoip_overlay`；已去掉 `xoip_robot_node`，避免在 kmpc 里误起驱动）
- 本手册和 `kmpc_cpp/real/README.md`

**不要拷：**

| 路径 | 原因 |
|---|---|
| `build/` `install/` `log/` | `--symlink-install` 是**绝对路径**，换机必断。必须在新容器里重编 |
| `logs/` | 录包，大，与新板无关 |
| 笔记本 x86 的 `install/xoip_ros2`、`huacheng_sdk` | 架构不对，`setup_real.sh` 会失败 |
| `kmpc_cpp/sim/` | 真机包本来就没有；不要从笔记本补进来再在板上跑仿真 |

从本机推到新板示例（在**本机**执行，把 `NEW_THOR` 换成新板 IP/主机名）：

```bash
rsync -aH --info=progress2 \
  --exclude 'build/' --exclude 'install/' --exclude 'log/' --exclude 'logs/' \
  --exclude 'kmpc_viz.log' --exclude '__pycache__/' \
  /home/nvidia/workspaces/kmpc/ \
  nvidia@NEW_THOR:/home/nvidia/workspaces/kmpc/
```

源码加 overlay 大约 **140 MB** 量级。拷完在新板看：

```bash
ls /home/nvidia/workspaces/kmpc/bags/kmpc_cpp/real/setup_real.sh
ls /home/nvidia/workspaces/kmpc/.deps/xoip_overlay/setup.bash
file /home/nvidia/workspaces/kmpc/.deps/xoip_overlay/xoip_ros2/lib/libxoip_ros2__rosidl_typesupport_cpp.so
# 必须：ARM aarch64
```

`libxoip_ros2*.so` 若是 `x86-64`，停下来，那是笔记本包。

---

## 4. 镜像从哪来

优先：新板已经有 `hand` / `integrate-ros2-humble-latest`，镜像就在本地，对一下 ID 即可。

没有则从本机导出（约 2 GB 压缩层；`docker images` 显示 8.23 GB 是虚大小）：

```bash
# 本机
docker save ros2_all_in_one_image:latest | gzip > /tmp/ros2_all_in_one_image.tar.gz

# 拷到新板后
gunzip -c ros2_all_in_one_image.tar.gz | docker load
docker tag d1a3da57f692 ros2_all_in_one_image:latest   # 若 load 后没有 latest 标签再打
```

禁止用 `ros2_humble_desktop_jp7_u2404_l4t-r38.2.1` 或 Isaac 镜像跑 kmpc：里面是 Ubuntu 24.04 / 另一套 ROS，金标对不上。

---

## 5. 创建 `kmpc` 容器

参数与本机 `docker inspect kmpc` 对齐，也和 `hand` 同一套路：`--privileged`、`--net=host`、`--ipc=host`、挂 `/dev`。DDS 必须 host 网络，否则和驱动容器发现不了彼此。

### 5.1 目录

```bash
mkdir -p /home/nvidia/workspaces/kmpc
```

### 5.2 旧容器重名就删容器，不删代码

```bash
docker rm -f kmpc 2>/dev/null || true
```

**只删容器。** 禁止 `rm -rf /home/nvidia/workspaces/kmpc`。

### 5.3 `docker run`

在**主机**执行（不要漏 `-d`；本机实际是 detached + `bash` 挂着）：

```bash
docker run -dit \
  --name kmpc \
  --privileged \
  --net=host \
  --ipc=host \
  --security-opt label=disable \
  -e DISPLAY="$DISPLAY" \
  -e ROS_DOMAIN_ID=20 \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -v /dev:/dev \
  -v /dev/shm:/dev/shm \
  -v /home/nvidia/workspaces/kmpc:/home/nvidia/workspaces/kmpc \
  -w /home/nvidia/workspaces/kmpc \
  ros2_all_in_one_image:latest \
  bash
```

核对：

```bash
docker inspect kmpc --format \
  'Image={{.Config.Image}} Net={{.HostConfig.NetworkMode}} Ipc={{.HostConfig.IpcMode}} Priv={{.HostConfig.Privileged}} WD={{.Config.WorkingDir}}
Binds={{json .HostConfig.Binds}}
Env ROS_DOMAIN_ID: {{range .Config.Env}}{{println .}}{{end}}'
```

必须同时满足：`NetworkMode=host`、`IpcMode=host`、`Privileged=true`、bind 里有 `/home/nvidia/workspaces/kmpc:/home/nvidia/workspaces/kmpc`、环境变量 `ROS_DOMAIN_ID=20`。

日常：

```bash
docker start kmpc                 # 机器重启后
docker exec -it kmpc bash         # 进去；提示符变成 root@nvidia
```

已经在容器里就**不要**再 `docker exec`。

---

## 6. 容器内一次性补环境

进容器后做一次即可。容器层可写，`apt` 装的库在容器里，不在 bind 的工作区；容器若 `docker rm` 重建，金标库要重装。

### 6.1 Domain 与 bashrc

```bash
docker exec -it kmpc bash -lc '
set -e
printf "%s\n" "export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-20}" > /etc/profile.d/ros_domain_id.sh
'

docker exec -it kmpc bash -lc 'grep -q "kmpc container overlays" /root/.bashrc || cat >> /root/.bashrc <<'"'"'EOF'"'"'

# kmpc container overlays
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-20}
unset ROS_LOCALHOST_ONLY
if [ -f /home/nvidia/workspaces/kmpc/install/setup.bash ]; then
  source /home/nvidia/workspaces/kmpc/install/setup.bash
fi
unset ROS_LOCALHOST_ONLY
EOF'
```

镜像自己的 `/root/.bashrc` 已经 `source /opt/ros/humble/setup.bash`。上面只补 domain 和工作区 overlay。

交互进 bash 才会读 `.bashrc`。脚本请用 `docker exec -it kmpc bash`（交互），或显式 `source`。

### 6.2 升级金标库（需要容器能访问 packages.ros.org）

```bash
docker exec -it kmpc bash
# 以下在容器内
apt-get update
apt-get install -y \
  ros-humble-pinocchio \
  ros-humble-proxsuite \
  ros-humble-coal \
  libeigen3-dev \
  libyaml-cpp-dev \
  libgtest-dev
dpkg -s ros-humble-pinocchio ros-humble-proxsuite ros-humble-coal libeigen3-dev | grep -E '^Package:|^Version:'
```

版本必须对上 [§1.2](#12-容器真正编译和跑-kmpc-的地方)。对不上先不要编。

断网时：不要把 `.deps/proxsuite_shim` 加进 `CMAKE_PREFIX_PATH`。那是旧的临时接口。把本机容器里对应 `.deb` 拷过去装，或暂时不要部署。

### 6.3 自检（还没编译也会有一部分失败，属正常）

```bash
docker exec -it kmpc bash -ic '
echo ROS_DOMAIN_ID=$ROS_DOMAIN_ID
echo pwd=$(pwd)
python3 --version
g++ --version | head -1
ls -ld /home/nvidia/workspaces/kmpc
file /home/nvidia/workspaces/kmpc/.deps/xoip_overlay/xoip_ros2/lib/libxoip_ros2__rosidl_typesupport_cpp.so
'
```

期望：`ROS_DOMAIN_ID=20`、`pwd` 为工作区、so 文件是 aarch64。

---

## 7. 编译

每个新终端（在容器里）：

```bash
source /opt/ros/humble/setup.bash
unset COLCON_CURRENT_PREFIX
source /home/nvidia/workspaces/kmpc/.deps/xoip_overlay/setup.bash
cd /home/nvidia/workspaces/kmpc
```

第一次全量：

```bash
colcon build --symlink-install \
  --packages-select whole_body_kmpc kmpc_cpp \
  --cmake-args -DKMPC_PIN_VERSIONS=ON -DBUILD_TESTING=ON
```

`-DKMPC_PIN_VERSIONS=ON`：Eigen / Pinocchio / ProxSuite 次版本不对就 **FATAL**。这是金标开关。本机 cache 里曾经是 `OFF`（升库之前），**新板升完 4.0.0 之后用 ON**。

编完：

```bash
source /home/nvidia/workspaces/kmpc/bags/kmpc_cpp/real/setup_real.sh
```

必须看到两行 OK：

```text
[setup_real] OK — JointStreamCommand JointMotionCommand
[setup_real] OK — kmpc_cpp at ...  ROS_DOMAIN_ID=20
```

失败对照：

| 现象 | 原因 |
|---|---|
| 找不到 `xoip_ros2` / type support | 没 source overlay，或 overlay 是 x86 |
| `还没有 kmpc_cpp` | colcon 没成功或没 source `install/setup.bash` |
| Pinocchio version FATAL | 还停在镜像 3.9，没 apt 升级 |
| CMake 找不到 ProxQP | 没装 `ros-humble-proxsuite`，或误加了 `proxsuite_shim` |

单测（可选，不动机器人）：

```bash
cd /home/nvidia/workspaces/kmpc
colcon test --packages-select kmpc_cpp --event-handlers console_direct+
```

以后只改了 C++：

```bash
colcon build --symlink-install --packages-select kmpc_cpp
```

改完必须重新 `source setup_real.sh` 再 launch。旧 `kmpc_node` 进程不会自动换成新二进制，先：

```bash
# 主机上，不动机器人
docker exec kmpc pkill -f kmpc_cpp_real.launch.py || true
docker exec kmpc pkill -f kmpc_cpp_viz.launch.py || true
docker exec kmpc pkill -f kmpc_node || true
```

---

## 8. 冒烟（到这里都不许动机器人）

驱动先在**另一个**容器里起来，且 `ROS_DOMAIN_ID=20`。kmpc 窗口不要发 `/kmpc/*`。

华成窗口（已在容器里就不要再 `docker exec`）：

```bash
docker exec -it integrate-ros2-humble-latest bash
export ROS_DOMAIN_ID=20
cd /home/workspaces/integrate/huacheng/equip_service
source /home/workspaces/integrate/huacheng/huacheng_sdk/20260824/install/setup.bash
source install/setup.bash
echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID"    # 必须 20
ros2 launch xoip_robot_service xoip_robot_service_bringup.launch.py
```

等到 `robot_id=1、2、3、4 servo enable success`，以及登录/脱离成功。kmpc **不要**再启 `robot_brain`。

kmpc 窗口：

```bash
docker exec -it kmpc bash
source /home/nvidia/workspaces/kmpc/bags/kmpc_cpp/real/setup_real.sh
echo $ROS_DOMAIN_ID                    # 20
ros2 topic list | grep -E 'joint_states|kmpc|xoip'
ros2 topic echo /joint_states --once
```

能 echo 到 18 轴 URDF 名（`Chassis_Y_Joint1..3` / `Chassis_Z_Joint4` / `RightArm_Z_Joint*` / `LeftArm_Z_Joint*`）就说明 DDS 通了。

Thor 容器里一般没显示器，**不要** `rviz:=true`。看姿态：笔记本同一 `ROS_DOMAIN_ID=20` 另开 `kmpc_cpp_viz.launch.py`，或在板上只 `topic echo`。

---

## 9. 第一次带控制（操作员在场）

默认 launch：**不会**自动使能。

```bash
source /home/nvidia/workspaces/kmpc/bags/kmpc_cpp/real/setup_real.sh
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py
```

启动日志应对：`servo topic=/xoip/robot/multi_joint_servo_cmd publish=250Hz`，且 `enable=0`、`dq_scale=0.1`。

**会让机器人动的命令只有：**

1. `/kmpc/enable {data: true}` — 开控制，原地钉住（回 HOME 必须发 `q_target`）  
2. 已经 enable 时发 `/kmpc/q_target`

乱跳立刻：

```bash
ros2 topic pub --once /kmpc/enable std_msgs/msg/Bool "{data: false}"
```

人手放在物理急停上。数字、往返流程见 `kmpc_cpp/real/README.md` 和仓库根目录 `真机双姿态往返测试.md`。**不要手改 HOME / 姿态 A 的数。**

kmpc `stream_hz=250`，驱动 yaml 必须已经是 250（本趟默认就是）。不要把 `stream_control_rate` 改回 50/100。下发只有透传 `multi_joint_servo_cmd`。详见 [华成驱动yaml配套.md](华成驱动yaml配套.md)。

---

## 10. 给 AI 的注意事项（执行时当硬约束）

### 10.1 绝对不要做

- 发 `/kmpc/enable true`、改 `auto_enable:=true`、点 pose_gui「抓目标点」、发 `/kmpc/target_left` `/kmpc/target_right`（除非操作员当场要测运动）。
- 在 kmpc 容器里 `ros2 launch xoip_robot_service` 或 `robot_brain`。
- `source` 华成驱动的 `equip_service/install` 来跑 kmpc（消息用 `.deps/xoip_overlay` 就够）。
- 把笔记本 x86 overlay 拷进 Thor。
- 把 `.deps/proxsuite_shim` 加进 `CMAKE_PREFIX_PATH`。
- 拷 `build/` `install/` 当「编好了」。
- `docker rm -f kmpc` 之后再删主机工作区。
- 已经 `root@nvidia:...#` 还 nested `docker exec`。
- 用 Ubuntu 24.04 那套 jp7 Humble 镜像。
- 改 `Q` / `R` / `W` / `beta` / horizon / Hessian 块顺序来「让新板好编」。
- 同时 launch 两个 `kmpc_node`。

### 10.2 可以做、但要说清楚

- `docker rm -f kmpc` 再按本文重建容器（代码在主机，还在）。
- `apt-get install` 金标库。
- `colcon build`、`colcon test`。
- `ros2 topic echo` / `ros2 param get` / `setup_real.sh`。
- `pkill` launch / `kmpc_node`（停控制，不瞬移）。

### 10.3 停下来问人的情况

- 镜像 ID 对不上。
- 新板没有 `integrate-ros2-humble-latest`，或驱动 yaml 的 IP 和 `ip -br addr` 不一致。
- `setup_real.sh` 不是两行 OK。
- Pinocchio 不是 4.0.0。
- 操作员不在场，却被要求「试一下 enable」。

---

## 11. 日常最短路径（部署完成后）

```bash
# 主机
docker start kmpc integrate-ros2-humble-latest

# 窗口：驱动（先）
docker exec -it integrate-ros2-humble-latest bash
export ROS_DOMAIN_ID=20
cd /home/workspaces/integrate/huacheng/equip_service
source /home/workspaces/integrate/huacheng/huacheng_sdk/20260824/install/setup.bash
source install/setup.bash
ros2 launch xoip_robot_service xoip_robot_service_bringup.launch.py

# 窗口：kmpc（后）
docker exec -it kmpc bash
source /home/nvidia/workspaces/kmpc/bags/kmpc_cpp/real/setup_real.sh
ros2 launch kmpc_cpp kmpc_cpp_real.launch.py
```

---

## 12. 本机对照（写手册时的事实）

| 项 | 值 |
|---|---|
| 主机 | Ubuntu 24.04.2、L4T R38.2.0、`6.8.12-tegra` |
| 镜像 | `ros2_all_in_one_image:latest` = `d1a3da57f692…95961d34` |
| 容器 `kmpc` | `--privileged --net=host --ipc=host`，bind 工作区，`ROS_DOMAIN_ID=20` |
| 容器 OS | Ubuntu 22.04.5、Humble、g++ 11.4.0、Python 3.10.12 |
| 金标库 | pinocchio 4.0.0 / proxsuite 0.7.3 / coal 3.0.3 / Eigen 3.4.0 |
| overlay | `.deps/xoip_overlay`，so 为 aarch64 |
| 编译 | `colcon build --symlink-install`，`CMAKE_BUILD_TYPE=RelWithDebInfo` |
| 真机默认 | `dq_scale=0.1`、`auto_enable=false`、透传 `multi_joint_servo_cmd` 250 Hz、`rviz=false` |
