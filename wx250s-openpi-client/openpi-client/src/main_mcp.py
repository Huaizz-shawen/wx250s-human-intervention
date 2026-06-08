#!/usr/bin/env python3

"""
WidowX 250s 的 FastMCP 控制服务（实验版）。

功能概览：
- 连接机械臂（WX250sRos2Client）、相机（RealSenseRos2Client）和 pi0.5 policy server（WebSocket）。
- 后台两条线程：
  1) recorder：按 1Hz 把 state7(eef6+gripper1) 与相机图像（JPEG）写入按秒索引的环形缓冲区；
  2) inference：按 control_hz 从当前观测调用 policy.infer，依次执行返回的动作 chunk。
- 通过 FastMCP 暴露工具：
  reset / run_instruction / get_observation / rollback / restore_position，
  支持回放指定秒的缓存状态、拉取缓存帧（base64 JPEG）等。
"""


from __future__ import annotations

import argparse
import base64
import io
import threading
import time
from collections import OrderedDict
from dataclasses import dataclass
from typing import Any, Dict, List, Optional, Tuple

import anyio
import numpy as np
from PIL import Image as PILImage

from fastmcp import FastMCP

# 你的项目依赖（按你原代码）
from openpi_client import image_tools, websocket_client_policy
from wx250s_ros2_client import WX250sRos2Client
from camera_client import RealSenseRos2Client
from utils import euler_angle_to_axis_angle


def eef_euler_to_axis(eef_pose: np.ndarray) -> np.ndarray:
    """Convert [x, y, z, roll, pitch, yaw] to [x, y, z, rx, ry, rz]."""
    eef_pose = np.asarray(eef_pose).reshape(-1)
    rx, ry, rz = euler_angle_to_axis_angle(float(eef_pose[3]), float(eef_pose[4]), float(eef_pose[5]))
    return np.concatenate([eef_pose[:3], np.array([rx, ry, rz], dtype=eef_pose.dtype)])


def _encode_jpeg_bytes(img_uint8: np.ndarray, quality: int = 90) -> bytes:
    """img_uint8: HxWx3 uint8 (RGB). return: JPEG bytes."""
    if img_uint8 is None:
        raise ValueError("img is None")
    if img_uint8.dtype != np.uint8:
        img_uint8 = img_uint8.astype(np.uint8, copy=False)
    pil = PILImage.fromarray(img_uint8)
    buf = io.BytesIO()
    pil.save(buf, format="JPEG", quality=quality, optimize=True)
    return buf.getvalue()


class TimedRingBuffer:
    """key=int(timestamp_seconds) -> value, keep maxlen newest entries."""
    def __init__(self, maxlen: int = 600):
        self._d: "OrderedDict[int, Any]" = OrderedDict()
        self._maxlen = maxlen

    def put(self, k: int, v: Any) -> None:
        if k in self._d:
            self._d.pop(k, None)
        self._d[k] = v
        while len(self._d) > self._maxlen:
            self._d.popitem(last=False)

    def get(self, k: int) -> Optional[Any]:
        # print("debug: get key=", k, " available keys=", list(self._d.keys())[-10:])
        return self._d.get(k, None)

    def keys(self) -> List[int]:
        return list(self._d.keys())

    def clear(self) -> None:
        self._d.clear()

    def prune_after(self, k: int) -> int:
        """Remove entries with key > k. Return removed count."""
        removed = 0
        for kk in list(self._d.keys()):
            if kk > k:
                self._d.pop(kk, None)
                removed += 1
        return removed


@dataclass
class ServerConfig:
    policy_host: str
    policy_port: int
    control_hz: float = 25.0
    max_steps_per_chunk: int = 15
    record_hz: float = 1.0
    buffer_max_seconds: int = 900  # keep last N seconds

    head_rgb_topic: str = "/head_camera/camera/color/image_raw"
    head_info_topic: str = "/head_camera/camera/color/camera_info"
    wrist_rgb_topic: str = "/wrist_camera/camera/color/image_raw"
    wrist_info_topic: str = "/wrist_camera/camera/color/camera_info"
    # top_rgb_topic: str = "/top_camera/camera/color/image_raw"
    # top_info_topic: str = "/top_camera/camera/color/camera_info"


class RobotRuntime:
    """
    - recorder thread: 1Hz 记录 state7(eef_axis6+gripper1) + obs(3 cams jpeg)
    - inference thread: obs+state -> policy.infer -> execute actions
    """
    def __init__(self, cfg: ServerConfig):
        self.cfg = cfg

        self.robot: Optional[WX250sRos2Client] = None
        self.cams: Dict[str, RealSenseRos2Client] = {}
        self.policy: Optional[websocket_client_policy.WebsocketClientPolicy] = None

        self._robot_lock = threading.Lock()
        self._buf_lock = threading.Lock()

        self.state_buf = TimedRingBuffer(maxlen=cfg.buffer_max_seconds)
        self.obs_buf = TimedRingBuffer(maxlen=cfg.buffer_max_seconds)

        self._stop_all = threading.Event()
        self._record_enabled = threading.Event()
        self._infer_enabled = threading.Event()
        self._infer_paused = threading.Event()

        self._prompt_lock = threading.Lock()
        self._current_prompt: str = ""

        self._rec_thread = threading.Thread(target=self._record_loop, daemon=True)
        self._inf_thread = threading.Thread(target=self._infer_loop, daemon=True)

    # ---------- lifecycle ----------
    def start(self) -> None:
        self._connect_all()
        self._rec_thread.start()
        self._inf_thread.start()

    def shutdown(self) -> None:
        self._stop_all.set()
        self._record_enabled.clear()
        self._infer_enabled.clear()
        self._infer_paused.set()

        # best-effort cleanup
        try:
            if self.robot:
                with self._robot_lock:
                    try:
                        self.robot.go_to_sleep()
                    except Exception:
                        pass
                    self.robot.disconnect()
        except Exception:
            pass

        for cam in list(self.cams.values()):
            try:
                cam.disconnect()
            except Exception:
                pass
        self.cams.clear()

    def _connect_all(self) -> None:
        # Robot
        self.robot = WX250sRos2Client()
        assert self.robot.connect(), "Failed to connect to WidowX 250s"
        with self._robot_lock:
            self.robot.reset_to_home()

        # Cameras
        head = RealSenseRos2Client("head", self.cfg.head_rgb_topic, self.cfg.head_info_topic)
        wrist = RealSenseRos2Client("wrist", self.cfg.wrist_rgb_topic, self.cfg.wrist_info_topic)
        # top = RealSenseRos2Client("top", self.cfg.top_rgb_topic, self.cfg.top_info_topic)

        for cam in (head, wrist):
            assert cam.connect(), f"Failed to connect camera {cam.camera_id}"
            cam.wait_for_image(timeout=2.0)

        self.cams = {"head": head, "wrist": wrist}

        # Policy
        self.policy = websocket_client_policy.WebsocketClientPolicy(
            host=self.cfg.policy_host,
            port=self.cfg.policy_port,
        )

    # ---------- helpers ----------
    def _now_key(self) -> int:
        return int(time.time())

    def _get_state7(self) -> np.ndarray:
        """Return 7D: axis-angle eef_pose(6) + gripper(1)."""
        assert self.robot is not None
        all_state = self.robot.get_state()
        eef = eef_euler_to_axis(np.asarray(all_state["end_effector_pose"]).reshape(-1)[:6])
        g = all_state["gripper_state"][0]
        return np.concatenate([eef, [g]])

    def _capture_cam_jpeg(self, cam_name: str):
        cam = self.cams[cam_name]
        img = cam.capture_image()
        if img is None:
            raise RuntimeError(f"No image from camera={cam_name}")
        img = image_tools.convert_to_uint8(img)
        return img

    def _capture_all_cams_jpeg(self) -> Dict[str, bytes]:
        out: Dict[str, bytes] = {}
        for name in list(self.cams.keys()):
            out[name] = _encode_jpeg_bytes(self._capture_cam_jpeg(name))
        return out

    # ---------- background threads ----------
    def _record_loop(self) -> None:
        last_k = None
        while not self._stop_all.is_set():
            if not self._record_enabled.is_set():
                time.sleep(0.05)
                continue

            k = self._now_key()
            if last_k != k:
                try:
                    with self._robot_lock:
                        s7 = self._get_state7()
                    obs = self._capture_all_cams_jpeg()
                    with self._buf_lock:
                        self.state_buf.put(k, s7)
                        self.obs_buf.put(k, obs)
                except Exception:
                    # recorder 不要因为一次失败就挂
                    pass
                last_k = k

            time.sleep(0.02)

    def _infer_loop(self) -> None:
        dt = 1.0 / float(self.cfg.control_hz)
        assert self.robot is not None
        assert self.policy is not None

        while not self._stop_all.is_set():
            if not self._infer_enabled.is_set():
                time.sleep(0.05)
                continue
            if self._infer_paused.is_set():
                time.sleep(0.01)
                continue

            with self._prompt_lock:
                prompt = self._current_prompt

            try:
                # ---- t0: build observation ----
                
                

                with self._robot_lock:
                    all_state = self.robot.get_state()
                eef_state = np.asarray(all_state["end_effector_pose"])[:6]
                eef_state_axis = eef_euler_to_axis(eef_state)
                gr = np.asarray(all_state["gripper_state"])
                input_state = np.concatenate([eef_state_axis, gr[1:]], axis=0)

                head_jpeg = image_tools.resize_with_pad(self._capture_cam_jpeg("head"), 224, 224)
                wrist_jpeg = image_tools.resize_with_pad(self._capture_cam_jpeg("wrist"), 224, 224)

                
                observation = {
                    "observation/state": input_state,
                    "observation/image": head_jpeg,
                    "observation/wrist_image": wrist_jpeg,
                    "prompt": prompt,
                }

                # ---- infer ----
                result = self.policy.infer(observation)
                actions = np.asarray(result["actions"])  # (H, 7) expected

                # ---- execute chunk ----
                executed = 0
                base_eef = eef_state_axis.copy()

                for a in actions:
                    if executed >= self.cfg.max_steps_per_chunk:
                        break
                    if (not self._infer_enabled.is_set()) or self._infer_paused.is_set() or self._stop_all.is_set():
                        break

                    step_start = time.perf_counter()
                    delta_eef = a[:6]
                    target_pose = base_eef + delta_eef

                    with self._robot_lock:
                        self.robot.move_to_pose(target_pose, blocking=False)
                        self.robot.set_gripper(float(a[6]), blocking=False)

                    executed += 1

                    elapsed = time.perf_counter() - step_start
                    sleep_t = dt - elapsed
                    if sleep_t > 0:
                        time.sleep(sleep_t)

            except Exception as e:
                # 推理循环也不要因为一次失败直接退出
                print(e)
                time.sleep(0.05)


    # ---------- public ops (called by tools) ----------
    def stop_inference_and_recording(self) -> None:
        self._infer_enabled.clear()
        self._infer_paused.set()
        self._record_enabled.clear()

    def start_recording(self) -> None:
        self._record_enabled.set()

    def clear_buffers(self) -> None:
        with self._buf_lock:
            self.state_buf.clear()
            self.obs_buf.clear()

    def restore_home(self) -> None:
        assert self.robot is not None
        self.stop_inference_and_recording()
        with self._robot_lock:
            self.robot.reset_to_home()

    def reset(self) -> float:
        # reset = restore_position + 清空缓冲区 + return timestamp + 开始记录
        self.restore_home()
        self.clear_buffers()
        t = time.time()
        self.start_recording()
        self._infer_paused.clear()
        return t

    def run_instruction(self, instruction: str) -> float:
        with self._prompt_lock:
            self._current_prompt = instruction

        # 开始推理；同时建议也开 recording（你需求里 reset 才强制开，run_instruction 我也帮你开）
        # self._record_enabled.set()
        self._infer_paused.clear()
        self._infer_enabled.set()
        return time.time()

    def rollback(self, ts: float) -> Tuple[int, bool, str, int]:
        """
        ts: float time.time()
        return: (mapped_key, ok, msg, removed_entries)
        """
        k = int(ts)
        with self._buf_lock:
            s7 = self.state_buf.get(k)
        if s7 is None:
            return k, False, f"state not found for key={k}. available_keys={self.state_buf.keys()[-10:]}", 0

        was_running = self._infer_enabled.is_set()
        self._infer_paused.set()

        try:
            pose6 = np.asarray(s7).reshape(-1)[:6]
            grip = float(np.asarray(s7).reshape(-1)[6])

            assert self.robot is not None
            with self._robot_lock:
                self.robot.move_to_pose(pose6, blocking=True)
                self.robot.set_gripper(grip, blocking=True)

            with self._buf_lock:
                removed = self.state_buf.prune_after(k) + self.obs_buf.prune_after(k)

        finally:
            self._infer_paused.clear()
            if was_running:
                self._infer_enabled.set()

        return k, True, "ok", removed

    def get_observation(self, camera_name: str, timestamps: List[float]) -> Dict[str, Any]:
        """
        camera_name: "head" | "wrist" | "top" | "all"
        timestamps: list[float] time.time()
        """
        keys = [int(t) for t in timestamps]
        frames: List[Dict[str, Any]] = []
        missing: List[int] = []

        with self._buf_lock:
            for k in keys:
                obs = self.obs_buf.get(k)
                if obs is None:
                    missing.append(k)
                    continue

                if camera_name == "all":
                    payload = {
                        name: base64.b64encode(jpg).decode("ascii")
                        for name, jpg in obs.items()
                    }
                else:
                    if camera_name not in obs:
                        missing.append(k)
                        continue
                    payload = base64.b64encode(obs[camera_name]).decode("ascii")

                frames.append({
                    "key": k,
                    "mime": "image/jpeg",
                    "data": payload,
                })

        return {
            "mapped_keys": keys,
            "frames": frames,
            "missing_keys": missing,
        }


# ------------------ FastMCP server ------------------

mcp = FastMCP(
    name="WidowX-Robot-MCP",
    instructions="""
Tools:
- reset(): stop inference+recording, go home, clear buffers, return timestamp, then start recording(1Hz)
- get_observation(camera_name, timestamps): return base64 JPEG(s) from buffer
- rollback(ts): pause inference, restore robot to buffered state7 at int(ts), then resume inference
- restore_position(): stop inference+recording and go home
- run_instruction(instruction): start inference loop using given instruction
""".strip(),
)

_runtime: Optional[RobotRuntime] = None


def _require_runtime() -> RobotRuntime:
    global _runtime
    if _runtime is None:
        raise RuntimeError("Runtime not initialized. Start server with main().")
    return _runtime


@mcp.tool
async def reset() -> Dict[str, Any]:
    """Stop inference+recording, home, clear buffers, return time.time(), then start recording."""
    rt = _require_runtime()
    try:
        t = await anyio.to_thread.run_sync(rt.reset)
        return {"state": True, "timestamp": t}
    except Exception as e:
        return {"state": False, "error": str(e)}


@mcp.tool
async def get_observation(camera_name: str, timestamps: List[float]) -> Dict[str, Any]:
    """
    camera_name: head|wrist|top|all
    timestamps: list of time.time() floats
    """
    rt = _require_runtime()
    try:
        data = await anyio.to_thread.run_sync(rt.get_observation, camera_name, timestamps)
        return {"state": True, **data}
    except Exception as e:
        return {"state": False, "error": str(e)}


@mcp.tool
async def rollback(timestamp: float) -> Dict[str, Any]:
    """Pause inference, rollback robot to buffered state at int(timestamp), then resume inference."""
    rt = _require_runtime()
    try:
        k, ok, msg, removed = await anyio.to_thread.run_sync(rt.rollback, timestamp)
        return {"state": ok, "mapped_key": k, "message": msg, "removed_entries": removed}
    except Exception as e:
        return {"state": False, "error": str(e)}


@mcp.tool
async def restore_position() -> Dict[str, Any]:
    """Stop inference and recording, move robot to home."""
    rt = _require_runtime()
    try:
        await anyio.to_thread.run_sync(rt.restore_home)
        return {"state": True}
    except Exception as e:
        return {"state": False, "error": str(e)}


@mcp.tool
async def run_instruction(instruction: str) -> Dict[str, Any]:
    """Start/continue inference loop with the given language instruction."""
    rt = _require_runtime()
    try:
        t = await anyio.to_thread.run_sync(rt.run_instruction, instruction)
        return {"state": True, "timestamp": t}
    except Exception as e:
        return {"state": False, "error": str(e)}


def main():
    global _runtime

    p = argparse.ArgumentParser()
    p.add_argument("--policy_host", default="192.168.1.103")
    p.add_argument("--policy_port", type=int, default=8000)
    p.add_argument("--transport", default="http", choices=["stdio", "http", "sse"])
    p.add_argument("--host", default="0.0.0.0")
    p.add_argument("--port", type=int, default=8000)

    # optional tuning
    p.add_argument("--control_hz", type=float, default=25.0)
    p.add_argument("--max_steps", type=int, default=5)
    p.add_argument("--buffer_seconds", type=int, default=900)

    args = p.parse_args()

    cfg = ServerConfig(
        policy_host=args.policy_host,
        policy_port=args.policy_port,
        control_hz=args.control_hz,
        max_steps_per_chunk=args.max_steps,
        buffer_max_seconds=args.buffer_seconds,
    )

    _runtime = RobotRuntime(cfg)
    _runtime.start()

    try:
        if args.transport == "stdio":
            mcp.run()
        else:
            # http/sse transport
            mcp.run(transport=args.transport, host=args.host, port=args.port)
    finally:
        if _runtime is not None:
            _runtime.shutdown()


if __name__ == "__main__":
    main()
