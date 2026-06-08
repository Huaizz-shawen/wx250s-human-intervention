# 使用主动和被动控制模式操控 Widow WX250S 机械臂

本仓库提供了一个完整的设置，用于使用主动和被动控制模式来操控 Widow WX250S 机械臂。它包括基于 Docker 的开发环境、ROS2 集成，以及用于控制机械臂的用户友好界面。

## 前提条件

**请确保您的工作站在 SII 网络环境中，以便访问 Docker 注册表和必要的 VPN 服务**

### 安装 Docker 并设置 VPN
如果您还没有安装 Docker，在 SII 网络环境中，请运行 `sudo bash ./sii_setup_docker_for_host.sh` 并重启您的主机。

### 重要使用说明

- 在使用被动机械臂控制**之前**，请确保主动机械臂的 USB 已连接。
- **必须存在 `~/projects` 目录，该目录会被挂载到镜像中的相同目录下；请将您的代码放在此目录中。**
- 下面提到的所有命令都应该在主机上的 `docker` 目录中执行。

## 快速开始

```bash
cd ~/projects
git clone git@github.com:fnlp-robotiQ/wx250s-active-passive-arm-teleop.git
cd ~/projects/wx250s-active-passive-arm-teleop/docker
make
```

此命令将自动设置您的私有开发环境并将您放入容器 shell 中。

在容器中，您可以运行以下命令来启动用于控制 Widow WX250S 机械臂的 ROS2 节点：
```bash
cd ~/projects/wx250s-active-passive-arm-teleop
./run_project.sh
```
这将启动 interbotix ROS2 节点，并在 tmux `tmp` 会话中构建激活机械臂控制节点。

然后您可以通过运行以下命令切换到 tmux 会话：
```bash
tmux attach -t tmp
```

> [!NOTE] 
> 为了让此仓库顺利工作，请确保您在 **SII 网络环境中**
>
> 您可能需要检查的相关设备文件（这些设备应连接到您的主机，并映射到容器中）：
> - `/dev/ttyUSB0`（主动机械臂）
> - `/dev/ttyDXL->/dev/ttyUSB1`（被动机械臂）

---

您可以参考 https://github.com/fnlp-robotiQ/template-docker 了解 `docker` 目录中 `Makefile` 中各个目标的详细用法。
