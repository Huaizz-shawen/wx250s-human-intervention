#!/bin/bash

# Start a new detached tmux session named 'mysession'
tmux new-session -d -s tmp
# split the window horizontally
tmux split-window -t tmp:0.0
tmux split-window -t tmp:0.1 
tmux split-window -t tmp:0.2

echo "Script directory: $script_dir"

tmux send-keys -t tmp:0.1 'ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=wx250s' C-m
# get the directory of this script

script_dir=$(dirname "$(readlink -f "$0")")
tmux send-keys -t tmp:0.2 "cd $script_dir && rm -rf build install log && colcon build && \
                            source ./install/setup.bash && \
                            ros2 run wx250s_leading_arm_teleop joint_group_publisher" C-m
sleep 5s
# send enter key to tmp:0.2
tmux send-keys -t tmp:0.2 C-m
