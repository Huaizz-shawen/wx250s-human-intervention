#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import argparse
import json
import time
import math
from typing import List, Tuple

import numpy as np

from wx250s_ros2_client import WX250sRos2Client
from utils import quat_to_euler_xyz, axis_angle_to_euler_xyz

# =========================
#  轨迹加载
# =========================

def load_trajectory_from_file(
    path: str,
    mode: str,
    arm_name: str = "wx250s",
    orientation_representation: str = "axis",
) -> Tuple[List[np.ndarray], float]:
    """从 JSON 文件加载轨迹，并根据 orientation_representation 做姿态转换.

    参数:
        mode:
            - "absolute_eef"   : 使用末端位姿
            - "joint_positions": 使用关节空间

        orientation_representation (仅在 mode == 'absolute_eef' 时生效):
            - "axis"       : quat -> axis-angle 向量 (rx, ry, rz)
            - "euler"      : quat -> euler (roll, pitch, yaw)
            - "axis2euler" : quat -> axis-angle (rx, ry, rz) -> euler (roll, pitch, yaw)

    返回:
        trajectory: List[np.ndarray]，每个元素是 7 维 [*6, gripper]
        frequency_hz: float，从 metadata 中读，若不存在则默认 25Hz
    """
    with open(path, "r", encoding="utf-8") as f:
        log = json.load(f)

    metadata = log.get("metadata", {})
    frequency_hz = metadata.get("frequency_hz", 25.0)
    entries = log.get("data", [])

    if not entries:
        raise ValueError(f"No data entries found in log file: {path}")

    trajectory: List[np.ndarray] = []

    for entry in entries:
        ee_all = entry.get("ee", {})
        joints_all = entry.get("joints", {})

        ee_robot = ee_all.get(arm_name, None)
        joints_robot = joints_all.get(arm_name, None)

        # ---------- absolute_eef 模式 ----------
        if mode == "absolute_eef":
            if ee_robot is None:
                continue

            pos = ee_robot.get("position", {})
            ori = ee_robot.get("orientation", {})

            x = float(pos.get("x", 0.0))
            y = float(pos.get("y", 0.0))
            z = float(pos.get("z", 0.0))

            qx = float(ori.get("x", 0.0))
            qy = float(ori.get("y", 0.0))
            qz = float(ori.get("z", 0.0))
            qw = float(ori.get("w", 1.0))

            # 统一先从 quat 得到 axis-angle
            rx, ry, rz = quat_to_axis_angle(qx, qy, qz, qw)

            if orientation_representation == "axis":
                # 直接使用 axis-angle 向量
                o1, o2, o3 = rx, ry, rz

            elif orientation_representation == "euler":
                # 直接 quat -> euler
                roll, pitch, yaw = quat_to_euler_xyz(qx, qy, qz, qw)
                o1, o2, o3 = roll, pitch, yaw

            elif orientation_representation == "axis2euler":
                # 先 quat -> axis-angle，再 axis-angle -> euler
                roll, pitch, yaw = axis_angle_to_euler_xyz(rx, ry, rz)
                o1, o2, o3 = roll, pitch, yaw

            else:
                raise ValueError(
                    f"Unsupported orientation_representation for absolute_eef: "
                    f"{orientation_representation}"
                )

            # 尝试从 joints 中获取 gripper
            gripper = 0.0
            if joints_robot is not None:
                joint_names = joints_robot.get("joint_names", [])
                joint_positions = joints_robot.get("joint_positions", [])
                if "gripper" in joint_names:
                    idx_g = joint_names.index("gripper")
                    if idx_g < len(joint_positions):
                        gripper = float(joint_positions[idx_g])
                elif "left_finger" in joint_names:
                    idx_l = joint_names.index("left_finger")
                    if idx_l < len(joint_positions):
                        gripper = float(joint_positions[idx_l])

            action = np.array([x, y, z, o1, o2, o3, gripper], dtype=np.float32)
            trajectory.append(action)

        # ---------- joint_positions 模式 ----------
        elif mode == "joint_positions":
            if joints_robot is None:
                continue

            joint_positions = joints_robot.get("joint_positions", [])
            if len(joint_positions) < 6:
                continue

            j0_to_j5 = [float(j) for j in joint_positions[:6]]

            gripper = 0.0
            joint_names = joints_robot.get("joint_names", [])
            if "gripper" in joint_names:
                idx_g = joint_names.index("gripper")
                if idx_g < len(joint_positions):
                    gripper = float(joint_positions[idx_g])
            elif "left_finger" in joint_names:
                idx_l = joint_names.index("left_finger")
                if idx_l < len(joint_positions):
                    gripper = float(joint_positions[idx_l])

            action = np.array(j0_to_j5 + [gripper], dtype=np.float32)
            trajectory.append(action)

        else:
            raise ValueError(f"Unsupported mode: {mode}")

    if not trajectory:
        raise ValueError(
            f"No valid trajectory extracted from {path} "
            f"with mode={mode}, orientation_representation={orientation_representation}"
        )

    return trajectory, float(frequency_hz)


# =========================
#  主函数：回放
# =========================

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--log_file",
        required=True,
        help="Path to the JSON log file containing recorded eef/joint data.",
    )
    parser.add_argument(
        "--policy_action_mode",
        default="absolute_eef",
        choices=["absolute_eef", "joint_positions"],
        help="Replay mode: use recorded absolute eef poses or joint positions.",
    )
    parser.add_argument(
        "--orientation_representation",
        default="axis",
        choices=["axis", "euler", "axis2euler"],
        help=(
            "How to represent orientation when using absolute_eef:\n"
            "  - axis       : quat -> axis-angle vector (rx, ry, rz)\n"
            "  - euler      : quat -> euler (roll, pitch, yaw)\n"
            "  - axis2euler : quat -> axis-angle -> euler (roll, pitch, yaw)\n"
        ),
    )
    parser.add_argument(
        "--control_hz",
        type=float,
        default=None,
        help="Control frequency (Hz). If not set, will use metadata.frequency_hz in the log.",
    )
    parser.add_argument(
        "--max_steps",
        type=int,
        default=None,
        help="Maximum steps to replay (default: all).",
    )
    parser.add_argument(
        "--arm_name",
        default="wx250s",
        help="Arm name key used inside the log file (default: wx250s).",
    )
    parser.add_argument(
        "--go_to_sleep_on_exit",
        action="store_true",
        help="If set, move robot to sleep pose on exit. Default: keep last replay pose.",
    )

    args = parser.parse_args()

    # 加载轨迹
    trajectory, log_freq = load_trajectory_from_file(
        path=args.log_file,
        mode=args.policy_action_mode,
        arm_name=args.arm_name,
        orientation_representation=args.orientation_representation,
    )

    control_hz = args.control_hz if args.control_hz is not None else log_freq
    dt = 1.0 / control_hz

    print(f"Loaded {len(trajectory)} steps from log.")
    print(
        f"Replay mode: {args.policy_action_mode}, "
        f"orientation_representation={args.orientation_representation}, "
        f"control_hz={control_hz:.3f} Hz"
    )

    if args.max_steps is not None:
        trajectory = trajectory[: args.max_steps]
        print(f"Truncated to max_steps={args.max_steps}, final steps={len(trajectory)}")

    # 连接机械臂
    robot = WX250sRos2Client()
    assert robot.connect(), "Failed to connect to WidowX 250s"
    robot.reset_to_home()

    try:
        for i, action in enumerate(trajectory):
            step_start = time.perf_counter()
            is_last = (i == len(trajectory) - 1)
            blocking_flag = is_last  # 最后一帧等到位

            if args.policy_action_mode == "absolute_eef":
                # action: [x, y, z, o1, o2, o3, gripper]
                target_pose = action[:6]
                gripper_cmd = float(action[6])

                # 注意：
                #   - orientation_representation == "axis"       -> [x, y, z, rx, ry, rz]
                #   - orientation_representation == "euler"     -> [x, y, z, roll, pitch, yaw]
                #   - orientation_representation == "axis2euler"同 "euler"
                robot.move_to_pose(target_pose, blocking=blocking_flag)
                robot.set_gripper(gripper_cmd, blocking=blocking_flag)

            elif args.policy_action_mode == "joint_positions":
                target_joints = action[:6]
                gripper_cmd = float(action[6])

                robot.move_to_joint_positions(target_joints, blocking=blocking_flag)
                robot.set_gripper(gripper_cmd, blocking=blocking_flag)

            else:
                raise ValueError(f"Unknown policy_action_mode: {args.policy_action_mode}")

            print(f"[Step {i}] action={action}")

            elapsed = time.perf_counter() - step_start
            sleep_t = dt - elapsed
            if sleep_t > 0 and not is_last:
                time.sleep(sleep_t)

        print("Replay finished.")

    finally:
        print("Stopping robot...")
        if args.go_to_sleep_on_exit:
            try:
                robot.go_to_sleep()
            except Exception:
                pass
        robot.disconnect()


if __name__ == "__main__":
    main()
