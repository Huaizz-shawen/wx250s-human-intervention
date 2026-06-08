#!/usr/bin/env python3


"""
异步推理 + 固定频率控制的 WidowX 250s 执行脚本（实验版）

整体思路
- 控制环：以固定 control_hz（默认 25Hz）从 action_buffer 取出一个动作并下发给机器人（非阻塞）。
- 推理环：以 inference_interval（默认 0.1s）采集当前机器人状态与相机图像，调用 pi0.5 policy server，
          得到一段动作序列（chunk），再与 action_buffer 中尚未执行的动作做融合更新。

数据流与格式
- policy 输入 state：使用 eef_axis_angle(6) + gripper_state(2) 组成 (8,) 浮点向量；
  同时输入 head/wrist RGB（resize+pad 到 224x224，uint8），以及自然语言 prompt。
- policy 输出 actions：形状 (H,7)，每步为 [dx, dy, dz, drx, dry, drz, g]。
- 本脚本将每步动作解释为“相对当前端执行器姿态 eef_state 的 delta”，并构造“绝对目标”：
    pose_abs = base_pose + delta[:6]
    g_val    = delta[6]
  然后缓冲区中保存的是 [x, y, z, rx, ry, rz, gripper]（绝对 axis-angle pose + gripper）。

动作融合（实验性）
- 当新的 chunk 到来时，与缓冲区前 H 步逐步对齐融合：
    blended = w_old * old_action + w_new * new_action
  位置、rotvec、gripper 全部按分量线性插值。
- 注意：若 (rx,ry,rz) 表示 rotvec（轴角），更严格的融合/复合应在 SO(3) 上做（quat/Exp-Log）。
  当前实现仅用于快速验证异步推理管线，不保证旋转几何一致性。

线程与同步
- action_buffer / history_buffer 由 buffer_lock 保护。
- stop_event 统一通知推理线程与控制环退出。
- history_buffer 记录 (timestamp, state, observation)，用于调试与错误恢复（当前仅记录，未实现 rollback）。

潜在风险
- 本脚本对旋转的融合插值采用线性近似.
"""


import argparse
import os
import time
import threading
import numpy as np

from openpi_client import image_tools, websocket_client_policy
from wx250s_ros2_client import WX250sRos2Client
from camera_client import RealSenseRos2Client
from utils import euler_angle_to_axis_angle


def eef_euler_to_axis(eef_pose: np.ndarray) -> np.ndarray:
    """Convert [x, y, z, roll, pitch, yaw] to [x, y, z, rx, ry, rz]."""
    eef_pose = np.asarray(eef_pose).reshape(-1)
    rx, ry, rz = euler_angle_to_axis_angle(float(eef_pose[3]), float(eef_pose[4]), float(eef_pose[5]))
    return np.concatenate([eef_pose[:3], np.array([rx, ry, rz], dtype=eef_pose.dtype)])




def blend_actions(old_action, new_action, w_old=0.5, w_new=0.5):
    """
    线性插值:
      action = [x, y, z, rx, ry, rz, gripper]
    其中 (rx, ry, rz) 是 rotvec（旋转向量），这里也按分量直接线性混合。

    注意：rotvec 的混合用四元数可能更好)
    """
    old_action = np.asarray(old_action, dtype=np.float32).reshape(-1)
    new_action = np.asarray(new_action, dtype=np.float32).reshape(-1)
    # 直接分量线性混合：pos(0:3), rotvec(3:6), gripper(6)
    blended = w_old * old_action + w_new * new_action
    return blended.astype(np.float32)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--policy_host", default=os.environ.get("POLICY_HOST", "10.11.19.54"), help="pi0.5 server IP")
    parser.add_argument("--policy_port", type=int, default=int(os.environ.get("POLICY_PORT", "8000")))
    parser.add_argument(
        "--task_prompt",
        default="pick up a write flower and put it into the white vase",
    )
    parser.add_argument("--control_hz", type=float, default=25.0)
    parser.add_argument("--max_steps", type=int, default=5, help="max steps per chunk")
    parser.add_argument("--head_camera", default="/head_camera/camera/color/image_raw")
    parser.add_argument("--head_camera_info", default="/head_camera/camera/color/camera_info")
    parser.add_argument("--wrist_camera", default="/wrist_camera/camera/color/image_raw")
    parser.add_argument("--wrist_camera_info", default="/wrist_camera/camera/color/camera_info")
    parser.add_argument("--top_camera", default="/top_camera/camera/color/image_raw")
    parser.add_argument("--top_camera_info", default="/top_camera/camera/color/camera_info")
    parser.add_argument("--gripper_threshold", type=float, default=0.5)
    parser.add_argument(
        "--inference_interval",
        type=float,
        default=0.1,
        help="seconds between policy inference calls (e.g. 0.1 or 0.2)",
    )

    args = parser.parse_args()

    dt = 1.0 / args.control_hz

    # 1. 连接机械臂
    robot = WX250sRos2Client()
    assert robot.connect(), "Failed to connect to WidowX 250s"
    robot.reset_to_home()

    # 2. 连接相机
    head_camera = RealSenseRos2Client(
        camera_id="head",
        rgb_topic=args.head_camera,
        camera_info_topic=args.head_camera_info,
    )
    assert head_camera.connect(), "Failed to connect to head RealSense camera"
    if not head_camera.wait_for_image(timeout=2.0):
        print("No image received from head_camera within timeout.")
        return

    wrist_camera = RealSenseRos2Client(
        camera_id="wrist",
        rgb_topic=args.wrist_camera,
        camera_info_topic=args.wrist_camera_info,
    )
    assert wrist_camera.connect(), "Failed to connect to wrist RealSense camera"
    if not wrist_camera.wait_for_image(timeout=2.0):
        print("No image received from wrist_camera within timeout.")
        return

    # 3. 连接 policy server
    policy_client = websocket_client_policy.WebsocketClientPolicy(
        host=args.policy_host,
        port=args.policy_port,
    )
    print(f"Connected to policy server at {args.policy_host}:{args.policy_port}")
    print(f"Task prompt: {args.task_prompt}")

    # ========= 共享缓冲区 & 线程控制 =========
    action_buffer = []   # 每个元素: np.array([x,y,z,rx,ry,rz,gripper])
    history_buffer = []  # 记录 (state, observation) 用于错误恢复
    history_max_len = 1000

    buffer_lock = threading.Lock()
    stop_event = threading.Event()

    # ========= 推理线程：异步产生 action chunk 并写入缓冲 =========
    def inference_loop():
        try:
            while not stop_event.is_set():
                loop_start = time.perf_counter()

                # ---- 构造 observation，注意：这里拿的是当前 t 的 state ----
                all_state = robot.get_state()
                eef_state = all_state["end_effector_pose"]  # (6,) [x,y,z,roll,pitch,yaw]
                eef_state_axis = eef_euler_to_axis(eef_state)
                gripper_state = all_state["gripper_state"]

                input_state = np.concatenate(
                    [eef_state_axis, gripper_state[1:]], dtype=np.float32
                )  # (8,)



                wrist_img = wrist_camera.capture_image()
                if wrist_img is None:
                    print("No RGB image available from wrist_camera.")
                    break
                wrist_img = image_tools.convert_to_uint8(
                    image_tools.resize_with_pad(wrist_img, 224, 224)
                )

                head_img = head_camera.capture_image()
                if head_img is None:
                    print("No RGB image available from head_camera.")
                    break
                head_img = image_tools.convert_to_uint8(
                    image_tools.resize_with_pad(head_img, 224, 224)
                )
                
                observation = {
                    "observation/state": input_state,
                    "observation/image": head_img,
                    "observation/wrist_image": wrist_img,
                    "prompt": args.task_prompt,
                }

                # 记录历史 (state + observation)，用于之后错误恢复
                with buffer_lock:
                    history_buffer.append(
                        {
                            "timestamp": time.time(),
                            "state": all_state,
                            "observation": observation,
                        }
                    )
                    if len(history_buffer) > history_max_len:
                        history_buffer.pop(0)

                # ---- 调用 policy，得到一个 chunk ----
                result = policy_client.infer(observation)
                actions = np.asarray(result["actions"], dtype=np.float32)  # (H,7)

                if actions.ndim != 2 or actions.shape[1] != 7:
                    raise ValueError(
                        f"Unexpected action shape: {actions.shape}, expected (H, 7)"
                    )

                # 只取前 max_steps 个，防止太长
                actions = actions[: args.max_steps]
                H = actions.shape[0]

                # 把「相对 eef_state 的 delta」转换为「绝对 EEF pose + gripper」形式
                base_pose = np.asarray(eef_state_axis, dtype=np.float32)  # (6,)

                new_chunk_abs = []
                for i in range(H):
                    delta = actions[i]  # [dx,dy,dz,drx,dry,drz, g]
                    # 绝对位置 / 姿态
                    pose_abs = base_pose + delta[:6]
                    g_val = float(delta[6])
                    new_action_abs = np.concatenate([pose_abs, [g_val]], dtype=np.float32)
                    new_chunk_abs.append(new_action_abs)

                merge_time = time.perf_counter()
                # ---- 和已有缓冲区合并：new 0.5, old 0.5 ----
                with buffer_lock:
                    old_len = len(action_buffer)
                    merged_buffer = []

                    for i in range(H):
                        new_a = new_chunk_abs[i]
                        if i < old_len:
                            old_a = action_buffer[i]
                            blended = blend_actions(old_a, new_a, w_old=0.5, w_new=0.5)
                        else:
                            blended = new_a
                        merged_buffer.append(blended)

                    # 如果原来的缓冲比新 chunk 更长，后面的旧动作保留
                    for j in range(H, old_len):
                        merged_buffer.append(action_buffer[j])

                    # 限制缓冲区长度不超过 max_steps
                    if len(merged_buffer) > args.max_steps:
                        merged_buffer = merged_buffer[: args.max_steps]

                    action_buffer[:] = merged_buffer  # 原地更新

                print(time.perf_counter() - merge_time)
            
                # 控制推理频率
                elapsed = time.perf_counter() - loop_start
                sleep_t = args.inference_interval - elapsed
                if sleep_t > 0:
                    # 用 wait 可以在 sleep 期间响应 stop_event
                    if stop_event.wait(timeout=sleep_t):
                        break

        except Exception as e:
            print(f"[Inference thread] Error: {e}")
            # 出错时也停掉
            stop_event.set()

    # 启动推理线程
    infer_thread = threading.Thread(target=inference_loop, daemon=True)
    infer_thread.start()

    # ========= 控制循环：25Hz，按缓冲区执行动作 =========
    try:
        print("Starting control loop (25 Hz)...")
        while not stop_event.is_set():
            step_start = time.perf_counter()

            with buffer_lock:
                if len(action_buffer) > 0:
                    action = action_buffer.pop(0)
                else:
                    print("no action in buffer")
                    action = None

            if action is not None:
                # action: [x,y,z, rx,ry,rz, g]
                pose = action[:6]
                g = float(action[6])

                # 发送给机器人（非阻塞，靠频率维持）
                robot.move_to_pose(pose, blocking=False)
                robot.set_gripper(g, blocking=False, gripper_threshold=args.gripper_threshold)
            else:
                # 没有动作时可以选择维持原地（这里什么也不做）
                pass

            elapsed = time.perf_counter() - step_start
            sleep_t = dt - elapsed
            if sleep_t > 0:
                if stop_event.wait(timeout=sleep_t):
                    break

    except KeyboardInterrupt:
        print("KeyboardInterrupt received, stopping...")
        stop_event.set()
    finally:
        print("Stopping robot & closing resources...")
        stop_event.set()
        try:
            infer_thread.join(timeout=2.0)
        except Exception:
            pass
        try:
            robot.go_to_sleep()
        except Exception:
            pass
        robot.disconnect()
        wrist_camera.disconnect()
        head_camera.disconnect()


if __name__ == "__main__":
    main()
