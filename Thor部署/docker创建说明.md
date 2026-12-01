# kmpc 容器创建说明

从本机已有镜像创建（与 `hand`、`integrate-ros2-humble-latest` **同一镜像、同一 ID**）：

```text
ros2_all_in_one_image:latest
sha256:d1a3da57f6920a232879854a40c810313db6d4966c60a836caec0f2c95961d34
```

跨机从零部署（拷代码、装金标库、编译、给 AI 的禁令）见 [Thor跨机部署手册.md](Thor跨机部署手册.md)。驱动 250 Hz yaml 见 [华成驱动yaml配套.md](华成驱动yaml配套.md)。本文只覆盖「怎么把容器建出来」。

| 项 | 值 |
|---|---|
| 镜像 | `ros2_all_in_one_image:latest`（arm64）。禁止用 `ros2_humble_desktop_jp7_u2404_*` |
| 容器名 | `kmpc` |
| 默认 `ROS_DOMAIN_ID` | `20`（必须和华成驱动一致） |
| 代码 | `/home/nvidia/workspaces/kmpc`（原路径原样挂进去） |
| 进容器默认路径 | `/home/nvidia/workspaces/kmpc` |

---

## 0. 主机目录（没有就建）

```bash
mkdir -p /home/nvidia/workspaces/kmpc
```

代码从已有 Thor 拷进来之后，至少要有：

```text
/home/nvidia/workspaces/kmpc/kmpc_cpp/real/setup_real.sh
/home/nvidia/workspaces/kmpc/.deps/xoip_overlay/setup.bash
/home/nvidia/workspaces/kmpc/whole_body_kmpc/
```

不要拷 `build/`、`install/`（symlink-install 换机必断）。不要拷笔记本 x86 的 `xoip_ros2`。

---

## 1. 创建

旧容器如果还在（名字冲突），先删掉再创建。**只删容器，不要删主机上的 `workspaces/kmpc`。**

```bash
docker rm -f kmpc 2>/dev/null || true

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

参数和 `hand` / `integrate-ros2-humble-latest` 对齐：`--privileged`、`--net=host`、`--ipc=host`、挂 `/dev` 与 `/dev/shm`。`--net=host` 是为了和驱动容器用同一 ROS_DOMAIN 发现话题，不是可选项。

镜像不在本机时，从已有 Thor `docker save` 再 `docker load`，见手册 §4。对一下 Image ID，对不上就停。

---

## 2. 创建后把环境补上（只需做一次）

```bash
docker exec -it kmpc bash -lc '
set -e
printf "%s\n" "export ROS_DOMAIN_ID=\${ROS_DOMAIN_ID:-20}" > /etc/profile.d/ros_domain_id.sh
'
```

`/root/.bashrc` 里加上（交互进 bash 时自动 source）。镜像已有 `source /opt/ros/humble/setup.bash`，不要删：

```bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-20}
unset ROS_LOCALHOST_ONLY
if [ -f /home/nvidia/workspaces/kmpc/install/setup.bash ]; then
  source /home/nvidia/workspaces/kmpc/install/setup.bash
fi
unset ROS_LOCALHOST_ONLY
```

容器内 OS 是 **Ubuntu 22.04 + Humble**。镜像自带 Pinocchio 3.9.x，本仓库金标是 **4.0.0**，必须再装：

```bash
docker exec -it kmpc bash
apt-get update
apt-get install -y ros-humble-pinocchio ros-humble-proxsuite ros-humble-coal \
  libeigen3-dev libyaml-cpp-dev libgtest-dev
```

版本应对：`pinocchio 4.0.0`、`proxsuite 0.7.3`、`coal 3.0.3`、Eigen 3.4.0。然后编译：

```bash
source /opt/ros/humble/setup.bash
unset COLCON_CURRENT_PREFIX
source /home/nvidia/workspaces/kmpc/.deps/xoip_overlay/setup.bash
cd /home/nvidia/workspaces/kmpc
colcon build --symlink-install \
  --packages-select whole_body_kmpc kmpc_cpp \
  --cmake-args -DKMPC_PIN_VERSIONS=ON -DBUILD_TESTING=ON
source /home/nvidia/workspaces/kmpc/kmpc_cpp/real/setup_real.sh
```

`proxsuite_shim/` 不要加进 `CMAKE_PREFIX_PATH`。

---

## 3. 日常使用

```bash
docker start kmpc
docker exec -it kmpc bash
source /home/nvidia/workspaces/kmpc/kmpc_cpp/real/setup_real.sh
```

进去后应看到：

```text
pwd            = /home/nvidia/workspaces/kmpc
ROS_DOMAIN_ID  = 20
[setup_real] OK — JointStreamCommand JointMotionCommand
```

已经在容器里、提示符是 `root@nvidia:...#` 的，不要再 `docker exec` 一层。

华成驱动在 `integrate-ros2-humble-latest`，不要在本容器里 launch `xoip_robot_service`。上电顺序和禁令见 [真机Thor部署注意事项.md](真机Thor部署注意事项.md)。驱动 yaml 必须 250 Hz，见 [华成驱动yaml配套.md](华成驱动yaml配套.md)。

---

## 4. 本板创建后自检（2026-09，第一台 Thor）

```bash
docker inspect kmpc --format '{{.Config.Image}} {{.HostConfig.NetworkMode}} {{.HostConfig.IpcMode}} {{.HostConfig.Privileged}}'
docker exec -it kmpc bash -ic 'echo $ROS_DOMAIN_ID; pwd; python3 --version; ls -ld /home/nvidia/workspaces/kmpc'
```

当时结果：

- 容器 `kmpc`，镜像 `ros2_all_in_one_image:latest`（`d1a3da57f692…`）
- `--privileged --net=host --ipc=host`，bind 仅 `workspaces/kmpc`（外加 `/dev` `/dev/shm` X11）
- `ROS_DOMAIN_ID=20`，工作目录 `/home/nvidia/workspaces/kmpc`
- 容器内 Ubuntu 22.04.5、g++ 11.4.0、Python 3.10.12、Humble
- 金标库后装：pinocchio 4.0.0 / proxsuite 0.7.3 / coal 3.0.3
