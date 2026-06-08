#!/bin/bash
# Copyright (c) 2025 SII (Shanghai Innovation Institute)
# Licensed under the MIT License - see LICENSE file for details
# Author: Jingjing Gong <jjgongjj@gmail.com>
#
# Docker installation and setup script for SII environment

set -e

if [ "$EUID" -ne 0 ]
  then echo "Please run as root or sudo"
  exit
fi

export http_proxy="http://sii.jjgong.com:7890"
export https_proxy="http://sii.jjgong.com:7890"
export no_proxy="*.sii.jjgong.com,sii.jjgong.com,m.daocloud.io,10.0.0.0/8"

apt update \
&& apt install -y curl gnupg2 lsb-release vim

if ! [ -x "$(command -v docker)" ]; then
  echo 'docker is not installed. installing docker now...'
  curl -fsSL https://get.docker.com -o ~/get-docker.sh; bash ~/get-docker.sh
fi

mkdir -p /etc/systemd/system/docker.service.d
cat >/etc/systemd/system/docker.service.d/http-proxy.conf <<EOL
[Service]
Environment="HTTP_PROXY=http://sii.jjgong.com:7890"
Environment="HTTPS_PROXY=http://sii.jjgong.com:7890"
Environment="NO_PROXY=*.sii.jjgong.com,sii.jjgong.com,m.daocloud.io,10.0.0.0/8"
EOL

systemctl daemon-reload
systemctl restart docker



if ! [ -x "$(command -v nvidia-container-toolkit)" ] && lspci | grep -i nvidia > /dev/null; then
    echo "NVIDIA GPU detected and nvidia-container-toolkit not installed. Installing nvidia-container-toolkit..."
    curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey | gpg --dearmor -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg \
    && curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list | \
        sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' | \
        tee /etc/apt/sources.list.d/nvidia-container-toolkit.list \
    && apt-get update \
    && apt-get install -y nvidia-container-toolkit \
    && nvidia-ctk runtime configure --runtime=docker \
    && systemctl restart docker
fi

if [ -z "$SUDO_USER" ]; then
    #read user from input
    read -p "Please enter the username of the user you want to add to the docker group: " SUDO_USER
fi

if groups "$SUDO_USER" | grep -q "\bdocker\b"; then
    echo ""
else
    usermod -aG docker $SUDO_USER
    newgrp docker
fi




