"""
WX250sRos2Client：基于 ROS2 + Interbotix 的 WidowX 250s 控制封装。

提供统一的机器人接口：
- 连接/断开 ROS2 机器人与执行器（arm/gripper），并在后台 spin executor；
- 读取 joint states、末端位姿（T_sb -> position + rpy）与夹爪状态；
- 支持按“绝对位姿”或“相对增量(平移+rotvec)”控制末端，并下发夹爪开合（执行时二值化）；
- 提供常用动作：move_to_pose / move_to_joint_positions / reset_to_home / go_to_sleep / emergency_stop。
"""


import numpy as np
import math
import time
from typing import Dict, Any

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from interbotix_xs_modules.xs_robot.arm import InterbotixManipulatorXS
    from interbotix_xs_msgs.msg import JointSingleCommand
    from sensor_msgs.msg import JointState
    from geometry_msgs.msg import Pose
    from rclpy.executors import SingleThreadedExecutor
    import threading

    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False
    print(
        "ROS2 packages not available. Install interbotix_xs_modules and rclpy to use WX250sRos2Client."
    )

from interfaces import RobotInterface
from utils import rotation_matrix_to_euler_angles, rotation_vector_to_matrix, axis_angle_to_euler_xyz





# # 任何时候读取 joint_states 前可以这样：
# with arm.core.js_mutex:
#     print("stamp:", arm.core.joint_states.header.stamp,
#           "pos:",   arm.core.joint_states.position)

class WX250sRos2Client(RobotInterface):
    """ROS2-based WidowX 250s robot control client.

    Provides a clean interface for controlling WidowX 250s robots through ROS2,
    building on top of the Interbotix ROS2 API.
    """

    def __init__(
        self,
        robot_id: str = "wx250s",
        robot_name: str = "wx250s",
        group_name: str = "arm",
        gripper_name: str = "gripper",
        blocking_control: bool = True,
        move_tolerance: float = 0.01,
        gripper_tolerance: float = 0.05,
        moving_time: float = 2.0,
        **kwargs,
    ):
        """Initialize the WX250s ROS2 client.

        Args:
            robot_id: Unique identifier for this robot instance
            robot_name: Name of the robot in ROS2 namespace
            group_name: Name of the arm group
            gripper_name: Name of the gripper group
            blocking_control: Whether movements should block until completion
            move_tolerance: Position tolerance for movement completion
            gripper_tolerance: Tolerance for gripper position
            moving_time: Time in seconds for robot movements
            **kwargs: Additional configuration parameters
        """
        if not ROS2_AVAILABLE:
            raise RuntimeError(
                "ROS2 packages not available. Cannot initialize WX250sRos2Client."
            )

        super().__init__(robot_id, **kwargs)

        self.robot_name = robot_name
        self.group_name = group_name
        self.gripper_name = gripper_name
        self.blocking_control = blocking_control
        self.move_tolerance = move_tolerance
        self.gripper_tolerance = gripper_tolerance
        self.moving_time = moving_time

        self._bot = None
        self._arm = None
        self._gripper = None
        self._joint_states = None

        # Default home position
        self.home_pose = np.array([0.258325, 0.0, 0.19065, 0.0, math.pi / 2, 0.0])

    def connect(self) -> bool:
        """Connect to the robot via ROS2."""
        try:
            # Initialize ROS2 if not already done
            if not rclpy.ok():
                rclpy.init()

            # Create the robot interface

            self._bot = InterbotixManipulatorXS(
                robot_model="wx250s",
                group_name="arm",
                gripper_name="gripper",
            )

            node = self._bot.core.robot_node      # ROS2 版本里 core 里通常有 robot_node 这个 rclpy.Node
            executor = SingleThreadedExecutor()
            executor.add_node(node)
            def spin_executor():
                executor.spin()
            spin_thread = threading.Thread(target=spin_executor, daemon=True)
            spin_thread.start()
            
            
            self._arm = self._bot.arm
            self._gripper = self._bot.gripper

            # Wait for robot to be ready
            time.sleep(2.0)

            self._is_connected = True
            print(f"Successfully connected to robot {self.robot_id}")
            return True

        except Exception as e:
            print(f"Failed to connect to robot {self.robot_id}: {e}")
            self._is_connected = False
            return False

    def disconnect(self) -> bool:
        """Disconnect from the robot."""
        try:
            if self._bot is not None:
                self._bot.shutdown()
                self._bot = None
                self._arm = None
                self._gripper = None

            self._is_connected = False
            print(f"Disconnected from robot {self.robot_id}")
            return True

        except Exception as e:
            print(f"Error disconnecting from robot {self.robot_id}: {e}")
            return False


    def get_joint_states(self) -> np.ndarray:
        """Get current joint positions."""
        if not self._is_connected or self._arm is None:
            raise RuntimeError(f"Robot {self.robot_id} not connected")

        try:
            with self._arm.core.js_mutex:
                # arm.core.joint_states:
                # [:6] 是 6 个关节的位置
                # [6:] 是夹爪的状态 [open size, left finger pos, right finger pos]
                js = self._arm.core.joint_states
                stamp = js.header.stamp
                positions = js.position
            return np.array(positions[:6])
        except Exception as e:
            print(f"Error getting joint states: {e}")
            return np.zeros(6)


    def get_end_effector_pose(self) -> np.ndarray:
        """Get current end effector pose."""
        if not self._is_connected or self._arm is None:
            raise RuntimeError(f"Robot {self.robot_id} not connected")

        try:
            # Get transformation matrix
            T_sb = self._arm.T_sb
            
            # Extract position
            position = T_sb[:3, 3]

            # Extract rotation and convert to euler angles
            rotation_matrix = T_sb[:3, :3]
            euler_angles = rotation_matrix_to_euler_angles(rotation_matrix)

            return np.concatenate([position, euler_angles])

        except Exception as e:
            print(f"Error getting end effector pose: {e}")
            return np.zeros(6)

    def get_gripper_state(self) -> np.ndarray:
        """Get current gripper state."""
        if not self._is_connected or self._gripper is None:
            raise RuntimeError(f"Robot {self.robot_id} not connected")

        try:
            # Get gripper position (normalized to 0-1)
            with self._gripper.core.js_mutex:
                js = self._gripper.core.joint_states
                stamp = js.header.stamp
                positions = js.position  # TODO: what is this?
            return np.array(positions[-3:])

        except Exception as e:
            print(f"Error getting gripper state: {e}")
            return np.zeros(3)

    def get_state(self) -> Dict[str, Any]:
        """Get current robot state including joint positions, end effector pose, and gripper state.

        Returns:
            Dictionary containing:
            - 'joint_states': Current joint positions as numpy array
            - 'end_effector_pose': Current EE pose [x, y, z, rx, ry, rz]
            - 'gripper_state': Current gripper opening (0.0 = closed, 1.0 = open)
            - 'timestamp': State timestamp
        """
        return {
            "joint_states": self.get_joint_states(),
            "end_effector_pose": self.get_end_effector_pose(),
            "gripper_state": self.get_gripper_state(),
            "timestamp": time.time(),
        }

    def execute_action(
        self,
        action: np.ndarray,
        moving_time: float = None,
        absolute_position: bool = False,
        custom_guess=None,
    ) -> bool:
        """Execute a control action.

        Args:
            action: Action array [dx, dy, dz, drx, dry, drz, gripper]
                   First 6 elements are relative pose changes,
                   Last element is gripper command (>0.5 = open, <=0.5 = close)
            moving_time: Time in seconds for the movement (defaults to self.moving_time)
        """
        if not self._is_connected:
            raise RuntimeError(f"Robot {self.robot_id} not connected")

        if len(action) != 7:
            raise ValueError(
                "Action must be 7-dimensional [dx, dy, dz, drx, dry, drz, gripper]"
            )

        # Use provided moving_time or fall back to instance default
        if moving_time is None:
            moving_time = self.moving_time

        try:
            # Clip pose changes to safe limits
            pose_delta = np.clip(action[:6], -0.01, 0.01)
            if absolute_position:
                # Execute absolute pose change
                self._move_eef_absolute(
                    dx=pose_delta[0],
                    dy=pose_delta[1],
                    dz=pose_delta[2],
                    drx=pose_delta[3],
                    dry=pose_delta[4],
                    drz=pose_delta[5],
                    moving_time=2.0,
                )
            else:
                # Execute relative pose change
                custom_guess = self._move_eef_relative(
                    dx=pose_delta[0],
                    dy=pose_delta[1],
                    dz=pose_delta[2],
                    drx=pose_delta[3],
                    dry=pose_delta[4],
                    drz=pose_delta[5],
                    moving_time=moving_time,
                    custom_guess=custom_guess,
                )

            # Execute gripper command
            gripper_command = 1.0 if action[6] > 0.5 else 0.0
            self.set_gripper(gripper_command, blocking=False)
            return custom_guess, True

        except Exception as e:
            print(f"Error executing action: {e}")
            return custom_guess, False

    def move_to_pose(self, eef_pose: np.ndarray, blocking: bool = True) -> bool:
        """Move end effector to target pose."""
        if not self._is_connected or self._arm is None:
            raise RuntimeError(f"Robot {self.robot_id} not connected")

        if len(eef_pose) != 6:
            raise ValueError("Pose must be 6-dimensional [x, y, z, rx, ry, rz]")

        try:
            roll, pitch, yaw = axis_angle_to_euler_xyz(eef_pose[3], eef_pose[4], eef_pose[5])

            self._arm.set_ee_pose_components(
                x=eef_pose[0],
                y=eef_pose[1],
                z=eef_pose[2],
                roll=float(roll),
                pitch=float(pitch),
                yaw=float(yaw),
                blocking=blocking,
                moving_time=2.0,
            )
            return True

        except Exception as e:
            print(f"Error moving to pose: {e}")
            return False

    def move_to_joint_positions(
        self, joint_positions: np.ndarray, blocking: bool = True
    ) -> bool:
        """Move to target joint positions."""
        if not self._is_connected or self._arm is None:
            raise RuntimeError(f"Robot {self.robot_id} not connected")

        if len(joint_positions) != 6:
            raise ValueError("Joint positions must be 6-dimensional")

        try:
            self._arm.set_joint_positions(joint_positions, blocking=blocking, moving_time=2.0)
            return True

        except Exception as e:
            print(f"Error moving to joint positions: {e}")
            return False

    def set_gripper(self, goal_pos: float, blocking: bool = True, gripper_threshold: float = 0.5) -> bool:
        """Set gripper state."""
        if not self._is_connected or self._gripper is None:
            raise RuntimeError(f"Robot {self.robot_id} not connected")

        try:
            if goal_pos > gripper_threshold:
                self._gripper.release(delay=0.5 if blocking else 0.0)
            else:
                self._gripper.grasp(delay=0.5 if blocking else 0.0)
            return True

        except Exception as e:
            print(f"Error setting gripper: {e}")
            return False

    def reset_to_home(self) -> bool:
        """Reset robot to home position."""
        if not self._is_connected:
            raise RuntimeError(f"Robot {self.robot_id} not connected")

        try:
            # Move to home pose
            success = self.move_to_pose(self.home_pose, blocking=True)
            if success:
                # Open gripper
                self.set_gripper(1.0, blocking=True)
            return success

        except Exception as e:
            print(f"Error resetting to home: {e}")
            return False

    def go_to_sleep(self) -> bool:
        """Reset robot to sleep position."""
        if not self._is_connected:
            raise RuntimeError(f"Robot {self.robot_id} not connected")

        try:
            success = True
            self._arm.go_to_sleep_pose(moving_time=2.0)
            self.set_gripper(0.0, blocking=True)
            return success

        except Exception as e:
            print(f"Error resetting to sleep: {e}")
            return False

    def emergency_stop(self) -> bool:
        """Emergency stop the robot."""
        if not self._is_connected or self._arm is None:
            raise RuntimeError(f"Robot {self.robot_id} not connected")

        try:
            # Stop all motion
            self._arm.core.robot_reboot(False)  # This stops motion
            print(f"Emergency stop executed for robot {self.robot_id}")
            return True

        except Exception as e:
            print(f"Error during emergency stop: {e}")
            return False

    def _move_eef_relative(
        self, dx=0, dy=0, dz=0, drx=0, dry=0, drz=0, moving_time=None, custom_guess=None
    ):
        """Move end effector by relative amounts."""
        if not self._is_connected or self._arm is None:
            return

        # Use provided moving_time or fall back to instance default
        if moving_time is None:
            moving_time = self.moving_time

        try:
            # Get current transformation matrix
            T_sb = self._arm.T_sb
            current_rotation = T_sb[:3, :3]

            # Create incremental rotation matrix from rotation vector
            rotation_increment = np.array([drx, dry, drz])
            incremental_rotation = rotation_vector_to_matrix(rotation_increment)

            # Compose rotations: new_rotation = current_rotation * incremental_rotation
            new_rotation = np.dot(current_rotation, incremental_rotation)
            # Check determinant and add regularization if needed
            det = np.linalg.det(new_rotation)
            if abs(det) < 5e-4:  # If determinant is approximately 0
                new_rotation += np.eye(3) * 1e-2

            # Convert back to Euler angles for the robot API
            new_rpy = rotation_matrix_to_euler_angles(new_rotation)
            print(new_rpy, "==" * 20)
            # Apply relative changes
            custom_guess, _ = self._arm.set_ee_pose_components(
                x=T_sb[0, 3] + dx,
                y=T_sb[1, 3] + dy,
                z=T_sb[2, 3] + dz,
                roll=new_rpy[0],
                pitch=new_rpy[1],
                yaw=new_rpy[2],
                blocking=self.blocking_control,
                moving_time=moving_time,
                custom_guess=custom_guess,
            )

            return custom_guess

        except Exception as e:
            print(f"Error in relative movement: {e}")
        return None

    def _move_eef_absolute(
        self, dx=0, dy=0, dz=0, drx=0, dry=0, drz=0, moving_time=None
    ):
        """Move end effector by absolute amounts."""
        if not self._is_connected or self._arm is None:
            return

        # Use provided moving_time or fall back to instance default
        if moving_time is None:
            moving_time = self.moving_time

        try:
            # Apply absolute pose changes
            self._arm.set_ee_pose_components(
                x=dx,
                y=dy,
                z=dz,
                roll=drx,
                pitch=dry,
                yaw=drz,
                blocking=self.blocking_control,
                moving_time=moving_time,
            )

        except Exception as e:
            print(f"Error in relative movement: {e}")

    def set_home_pose(self, pose: np.ndarray):
        """Set the home pose for this robot.

        Args:
            pose: Home pose [x, y, z, rx, ry, rz]
        """
        if len(pose) != 6:
            raise ValueError("Home pose must be 6-dimensional [x, y, z, rx, ry, rz]")
        self.home_pose = pose.copy()

    def get_robot_info(self) -> Dict[str, Any]:
        """Get robot information and capabilities."""
        return {
            "robot_id": self.robot_id,
            "robot_name": self.robot_name,
            "robot_type": "WidowX 250s",
            "dof": 6,
            "has_gripper": True,
            "workspace": {"reach": 0.65, "max_payload": 0.1},  # meters  # kg
            "joint_limits": {
                "position": [
                    [-3.14159, 3.14159],  # Joint 1
                    [-1.88496, 1.97222],  # Joint 2
                    [-1.20428, 1.61443],  # Joint 3
                    [-1.79769, 2.14675],  # Joint 4
                    [-2.14675, 2.14675],  # Joint 5
                    [-3.14159, 3.14159],  # Joint 6
                ]
            },
        }
