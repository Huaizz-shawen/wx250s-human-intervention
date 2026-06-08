#!/bin/bash
# Copyright (c) 2025 SII (Shanghai Innovation Institute)
# Licensed under the MIT License - see LICENSE file for details
# Author: Jingjing Gong <jjgongjj@gmail.com>
#
# Setup script for udev rules on the host system

# Get the directory of the current script
SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"

sudo cp "${SCRIPT_DIR}/99-interbotix-udev.rules" /etc/udev/rules.d/
sudo cp "${SCRIPT_DIR}/99-realsense-libusb.rules" /etc/udev/rules.d/

sudo udevadm control --reload-rules && udevadm trigger
