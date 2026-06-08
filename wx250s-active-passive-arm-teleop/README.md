# Teleoperate Widow WX250S Arm with Active and Passive Arm Control

This repository provides a comprehensive setup for teleoperating the Widow WX250S robotic arm using both active and passive control modes. It includes a Docker-based development environment, ROS2 integration, and a user-friendly interface for controlling the arm.

## Prerequisites

**Be sure that your workstation is in SII network environment for docker registry access and necessay vpn service**

### Install Docker and setup vpn
If you don't have the docker installed. In SII network environment, please run `git clone git@github.com:fnlp-robotiQ/wx250s-active-passive-arm-teleop.git && cd wx250s-active-passive-arm-teleop && sudo bash ./sii_setup_docker_for_host.sh` and reboot your host machine.

### Important Usage Notes

- **Make sure that the active arm USB is connected before using passive arm control.**
- **A mount to the `~/projects` directory is mandatory; put your code in this directory.**
- All commands mentioned below should be executed on the host machine in the `docker` directory.



## Quick Start

```bash
cd ~/projects
git clone git@github.com:fnlp-robotiQ/wx250s-active-passive-arm-teleop.git
```

Run `cd ~/projects/wx250s-active-passive-arm-teleop && sudo bash setup_udev_rules_for_host.sh` to setup udev rules for the devices. This script will create the necessary udev rules for the active and passive arms, and only needs to be run once.

```bash
cd ~/projects/wx250s-active-passive-arm-teleop/docker
make
```

This command will automatically set up your private development environment and drop you into a container shell.

In the container, you can run the following commands to start the ROS2 nodes for controlling the Widow WX250S arm:
```bash
cd ~/projects/wx250s-active-passive-arm-teleop
./run_project.sh
```
This will launch the interbotix ROS2 node, and build activate arm control nodes in tmux `tmp` session. 


You can then switch to the tmux session by running:
```bash
tmux attach -t tmp
```

> [!NOTE] 
> For this repo to work smoothly, make sure you are in **in SII network environment**
>
> Related device files that you might need to check (these devices should be connected to your host machine, and mapped to the container):
> - `/dev/ttyUSB0` (Active Arm)
> - `/dev/ttyDXL->/dev/ttyUSB1` (Passive Arm)

---

You can refer to https://github.com/fnlp-robotiQ/template-docker for a detailed utilization of the `Makefile` commands in `docker` directory.