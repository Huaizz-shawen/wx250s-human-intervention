#!/usr/bin/env bash

set -euo pipefail

ROOT_DIR="$(dirname "$(readlink -f "$0")")"
TELEOP_DIR="$ROOT_DIR/wx250s-active-passive-arm-teleop"
OPENPI_CLIENT_SRC="$ROOT_DIR/wx250s-openpi-client/openpi-client/src"

SESSION_NAME="${TMUX_SESSION:-wx250s_handoff}"
SYSTEM_PYTHON="${SYSTEM_PYTHON:-python3}"
ROS_SETUP="${ROS_SETUP:-/opt/ros/humble/setup.bash}"
ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-131}"

POLICY_HOST="${POLICY_HOST:-10.11.19.54}"
POLICY_PORT="${POLICY_PORT:-8000}"
MCP_TRANSPORT="${MCP_TRANSPORT:-http}"
MCP_HOST="${MCP_HOST:-0.0.0.0}"
MCP_PORT="${MCP_PORT:-8010}"

CONTROL_HZ="${CONTROL_HZ:-25.0}"
MAX_STEPS="${MAX_STEPS:-5}"
BUFFER_SECONDS="${BUFFER_SECONDS:-900}"
INSTRUCTION="${INSTRUCTION:-}"

LEADER_SYNC_TIMEOUT="${LEADER_SYNC_TIMEOUT:-5.0}"
LEADER_SYNC_TOLERANCE="${LEADER_SYNC_TOLERANCE:-0.08}"
POLICY_PAUSE_GRACE="${POLICY_PAUSE_GRACE:-0.2}"
LEADER_OFFSETS="${LEADER_OFFSETS:-}"

ROBOT_MODEL="${ROBOT_MODEL:-wx250s}"
CAMERA_LAUNCH_CMD="${CAMERA_LAUNCH_CMD:-}"

source_ros() {
    if [ -f "$ROS_SETUP" ]; then
        # shellcheck disable=SC1090
        source "$ROS_SETUP"
    else
        echo "ROS setup file not found: $ROS_SETUP" >&2
        exit 1
    fi
}

tmux_send() {
    local target="$1"
    local command="$2"
    tmux send-keys -t "$target" "$command" C-m
}

if [ ! -d "$TELEOP_DIR" ]; then
    echo "Teleop directory not found: $TELEOP_DIR" >&2
    exit 1
fi

if [ ! -f "$OPENPI_CLIENT_SRC/main_mcp.py" ]; then
    echo "OpenPI MCP runtime not found: $OPENPI_CLIENT_SRC/main_mcp.py" >&2
    exit 1
fi

if tmux has-session -t "$SESSION_NAME" 2>/dev/null; then
    echo "tmux session '$SESSION_NAME' already exists. Kill it first or set TMUX_SESSION." >&2
    echo "Example: tmux kill-session -t $SESSION_NAME" >&2
    exit 1
fi

echo "Building teleop ROS package..."
cd "$TELEOP_DIR"
source_ros
export ROS_DOMAIN_ID
colcon build --symlink-install

echo "Starting tmux session: $SESSION_NAME"
tmux new-session -d -s "$SESSION_NAME" -n wx250s
tmux split-window -h -t "$SESSION_NAME":0.0
tmux split-window -v -t "$SESSION_NAME":0.0
tmux split-window -v -t "$SESSION_NAME":0.2

if [ -n "$CAMERA_LAUNCH_CMD" ]; then
    tmux split-window -v -t "$SESSION_NAME":0.3
fi

BASE_ENV="export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; source '$ROS_SETUP'; cd '$TELEOP_DIR'; source './install/setup.bash'"

echo "Launching Interbotix $ROBOT_MODEL control..."
tmux_send "$SESSION_NAME":0.0 \
    "$BASE_ENV; ros2 launch interbotix_xsarm_control xsarm_control.launch.py robot_model:=$ROBOT_MODEL"

echo "Launching handoff teleop services..."
TELEOP_CMD="ros2 run wx250s_leading_arm_teleop joint_group_publisher --sync_timeout '$LEADER_SYNC_TIMEOUT' --sync_tolerance '$LEADER_SYNC_TOLERANCE' --policy_pause_grace '$POLICY_PAUSE_GRACE'"
if [ -n "$LEADER_OFFSETS" ]; then
    TELEOP_CMD="$TELEOP_CMD --leader_offsets '$LEADER_OFFSETS'"
fi
tmux_send "$SESSION_NAME":0.1 "$BASE_ENV; $TELEOP_CMD"

echo "Launching OpenPI MCP runtime..."
MCP_CMD="cd '$OPENPI_CLIENT_SRC'; export PYTHONPATH='$OPENPI_CLIENT_SRC':\${PYTHONPATH:-}; export POLICY_HOST='$POLICY_HOST'; export POLICY_PORT='$POLICY_PORT'; export INSTRUCTION='$INSTRUCTION'; '$SYSTEM_PYTHON' main_mcp.py --policy_host '$POLICY_HOST' --policy_port '$POLICY_PORT' --transport '$MCP_TRANSPORT' --host '$MCP_HOST' --port '$MCP_PORT' --control_hz '$CONTROL_HZ' --max_steps '$MAX_STEPS' --buffer_seconds '$BUFFER_SECONDS'"
if [ -n "$INSTRUCTION" ]; then
    MCP_CMD="$MCP_CMD --instruction '$INSTRUCTION'"
fi
tmux_send "$SESSION_NAME":0.2 "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; source '$ROS_SETUP'; $MCP_CMD"

echo "Opening operator console..."
tmux_send "$SESSION_NAME":0.3 \
    "$BASE_ENV; printf '%s\n' 'Handoff commands:' '  ros2 service call /wx250s/handoff/takeover std_srvs/srv/Trigger {}' '  ros2 service call /wx250s/handoff/resume_policy std_srvs/srv/Trigger {}' '  ros2 service call /wx250s/handoff/stop_policy std_srvs/srv/Trigger {}' '  ros2 topic echo /wx250s/handoff/state'; bash"

if [ -n "$CAMERA_LAUNCH_CMD" ]; then
    echo "Launching camera command..."
    tmux_send "$SESSION_NAME":0.4 "export ROS_DOMAIN_ID=$ROS_DOMAIN_ID; source '$ROS_SETUP'; $CAMERA_LAUNCH_CMD"
fi

echo
echo "Started."
echo "  tmux attach -t $SESSION_NAME"
echo "  Policy server: $POLICY_HOST:$POLICY_PORT"
echo "  MCP server: $MCP_TRANSPORT://$MCP_HOST:$MCP_PORT"
if [ -n "$INSTRUCTION" ]; then
    echo "  Auto instruction: $INSTRUCTION"
else
    echo "  No INSTRUCTION set; MCP runtime is started but policy inference is idle."
fi
