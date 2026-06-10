# Ubuntu 24.04 Container Deployment Feedback

验证时间：2026-06-10

验证角色：subagent Beauvoir

远端目标：`pnx-m600`

## 目标

按当前报告在远端拉取 `ubuntu:24.04` 镜像，并在干净 Ubuntu 24.04 容器中验证 RM26 上位机工程部署流程。

## 已执行到的步骤

- 已读取本地 `report/02_deploy_build_run.md` 与 `report/03_ecat2can_and_sland_can.md`。
- 已 SSH 到 `pnx-m600`。
- 已确认远端宿主机为 Ubuntu 24.04.3 LTS，且宿主机已有 `/opt/ros/jazzy`、`colcon`、`rosdep`。
- 已创建远端临时目录：`/tmp/rm26_ubuntu24_deploy_verify_20260610_182139`。
- 已将当前仓库快照通过 `tar` + `scp` 传到远端临时目录，未使用 zip。

## 阻断点

远端当前用户无法使用 Docker：

```text
docker --version
Docker version 29.5.3

docker info
permission denied while trying to connect to the docker API at unix:///var/run/docker.sock

sudo -n docker info
sudo: a password is required
```

补充检查：

- `/var/run/docker.sock` 属于 `root:docker`。
- 当前用户 `pnx` 不在 `docker` 组。
- `root@pnx-m600` SSH 失败：`Permission denied`。
- 未发现可用的 rootless `podman`、`nerdctl` 或 `apptainer` 替代命令。

因此本次没有完成 `docker pull ubuntu:24.04`，也没有创建 Ubuntu 24.04 容器。

## 尚未执行

- 容器内 ROS 2 Jazzy 安装。
- 容器内两工作区组织与 rosdep 安装。
- 容器内 ecat workspace 与 RM workspace 构建。
- 容器内单 DJI 3508 PID demo launch/xacro 检查。
- 容器内整车 launch smoke test。

## 文档反馈

已根据本次反馈修改 `report/02_deploy_build_run.md`：

- 增加 Docker 权限检查：
  - `docker info`
  - `docker pull ubuntu:24.04`
  - `/var/run/docker.sock` 权限错误处理方式。
- 增加干净 Ubuntu 24.04 安装 ROS 2 Jazzy 的官方 deb 流程入口和可执行命令。
- 增加容器 smoke test 中 Docker 权限、容器能力、真实硬件缺失、源码/package metadata 问题的区分方式。

## 结论

本次验证被远端 Docker 权限阻断，不能视作项目部署失败。下一次需要使用已加入 `docker` 组且重新登录的远端账号，或提供具备免密 sudo 的部署账号，再继续执行干净 Ubuntu 24.04 容器部署验证。
