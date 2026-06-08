# Copyright (c) 2025 SII (Shanghai Innovation Institute)
# Licensed under the MIT License - see LICENSE file for details
# Author: Jingjing Gong <jjgongjj@gmail.com>

ARG BASE_IMAGE=docker.sii.jjgong.com/embodied-forge/interbotix-ros2-base
ARG PUBLIC_IMAGE=${PUBLIC_IMAGE:-null}
FROM ${BASE_IMAGE} AS public
ARG PYTHON_VERSION=3.10

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt update && \
    apt install -y \
    openssl \
    ssh \
    sudo \
    vim \
    htop \
    git \
    curl \
    tmux && \
    apt clean && \
    rm -rf /var/lib/apt/lists/* 

RUN pip install pyserial && pip cache purge

RUN mkdir -p /app 

# Clean up unnecessary files and caches
RUN rm -rf /root/.cache \
    && rm -rf /tmp/* 


##############################################
FROM ${PUBLIC_IMAGE} AS private
ARG TORCH_HOME
ARG _USER
ARG _UID
ARG _GID
ARG PW
ARG _HOME
ARG _PROJECTS=${_HOME}

COPY ./asset /tmp/build
# RUN pip install -r /tmp/build/requirements.txt

# Option1: Using unencrypted password/ specifying password
RUN usermod --password $(echo ${PW} | openssl passwd -1 -stdin) root
RUN useradd -m ${_USER} -d ${_HOME} --uid=${_UID} -s /bin/bash && echo "${_USER}:${PW}" | chpasswd

RUN usermod -aG sudo ${_USER} \
    && usermod -aG root ${_USER} \
    && echo "${_USER} ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers 
RUN chown ${_USER}:${_USER} -R /tmp/build
RUN chown ${_USER}:${_USER} -R /app


USER ${_UID}:${_GID}
WORKDIR ${_HOME}

COPY --chown=${_USER}:${_USER} ./asset/ssh .ssh
RUN chmod 0700 .ssh && chmod 600 ${_HOME}/.ssh/id_rsa && chmod 644 .ssh/id_rsa.pub \
    &&ssh-keyscan ssh.github.com >> .ssh/known_hosts \
    && cp /tmp/build/gitconfig ${_HOME}/.gitconfig \
    && cp /tmp/build/download-vs-code-server.sh ${_HOME}/ 

RUN echo source /opt/ros/humble/setup.bash >> ${_HOME}/.bashrc \
    && echo source /app/interbotix_ws/install/setup.bash >>${_HOME}/.bashrc \
    && rm -rf /tmp/build

CMD "/bin/bash"


