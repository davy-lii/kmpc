# Thor 部署说明（给另一台同样的板）

本目录是 kmpc 跨机部署的全部说明。从零搭环境、建 Docker、华成 yaml、给 AI 的禁令都在这里。

落点仍是 `/home/nvidia/workspaces/kmpc/`。本文件夹只放文档和驱动 yaml 金标快照，不放源码。

| 文件 | 用途 |
|---|---|
| [Thor跨机部署手册.md](Thor跨机部署手册.md) | **从零部署主文**：环境、拷代码、镜像、建容器、金标库、编译、冒烟、AI 提示词 |
| [docker创建说明.md](docker创建说明.md) | 只讲怎么建 `kmpc` 容器 |
| [真机Thor部署注意事项.md](真机Thor部署注意事项.md) | 禁令、编译、上电顺序、给 AI 的硬约束 |
| [华成驱动yaml配套.md](华成驱动yaml配套.md) | 驱动 `xoip_robot_node_multi_robot.yaml`：**本趟配套 250 Hz** |
| [xoip_robot_node_multi_robot.yaml](xoip_robot_node_multi_robot.yaml) | 本机 2026-09-14 金标快照。真机生效的是华成 `20260824` install 里那份 |

真机 launch / HOME / 姿态 A：[`../kmpc_cpp/real/README.md`](../kmpc_cpp/real/README.md)。

给另一台板上的 AI：把 [Thor跨机部署手册.md](Thor跨机部署手册.md) 的 **§0** 和 [华成驱动yaml配套.md](华成驱动yaml配套.md) 一起丢过去。
