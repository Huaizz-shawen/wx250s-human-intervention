from abc import ABC, abstractmethod
from typing import Optional, Dict, Any, Tuple
import numpy as np


class CameraInterface(ABC):
    """Abstract base class for camera interfaces.
    
    Provides a consistent interface for different camera types (RealSense, USB, etc.)
    that can be used across different evaluation scenarios.
    """
    
    def __init__(self, camera_id: str, **kwargs):
        """Initialize camera interface.
        
        Args:
            camera_id: Unique identifier for this camera
            **kwargs: Camera-specific configuration parameters
        """
        self.camera_id = camera_id
        self._is_connected = False
        
    @abstractmethod
    def connect(self) -> bool:
        """Connect to the camera.
        
        Returns:
            True if connection successful, False otherwise
        """
        pass
        
    @abstractmethod
    def disconnect(self) -> bool:
        """Disconnect from the camera.
        
        Returns:
            True if disconnection successful, False otherwise
        """
        pass
        
    @abstractmethod
    def capture_image(self) -> Optional[np.ndarray]:
        """Capture a single image from the camera.
        
        Returns:
            RGB image as numpy array (H, W, 3) or None if capture failed
        """
        pass
        
    @abstractmethod
    def get_camera_info(self) -> Dict[str, Any]:
        """Get camera intrinsic parameters and metadata.
        
        Returns:
            Dictionary with camera information (intrinsics, resolution, etc.)
        """
        pass
        
    @property
    def is_connected(self) -> bool:
        """Check if camera is connected."""
        return self._is_connected
        
    def __enter__(self):
        """Context manager entry."""
        if not self.connect():
            raise RuntimeError(f"Failed to connect to camera {self.camera_id}")
        return self
        
    def __exit__(self, exc_type, exc_val, exc_tb):
        """Context manager exit."""
        self.disconnect()


class RobotInterface(ABC):
    """Abstract base class for robot interfaces.
    
    Provides a standardized interface for controlling robotic manipulators
    with additional methods needed for evaluation scenarios.
    """
    
    def __init__(self, robot_id: str, **kwargs):
        """Initialize robot interface.
        
        Args:
            robot_id: Unique identifier for this robot
            **kwargs: Robot-specific configuration parameters
        """
        self.robot_id = robot_id
        self._is_connected = False
        
    @abstractmethod
    def connect(self) -> bool:
        """Connect to the robot.
        
        Returns:
            True if connection successful, False otherwise
        """
        pass
        
    @abstractmethod
    def disconnect(self) -> bool:
        """Disconnect from the robot.
        
        Returns:
            True if disconnection successful, False otherwise
        """
        pass
        
    @abstractmethod
    def get_joint_states(self) -> np.ndarray:
        """Get current joint positions.
        
        Returns:
            Joint positions as numpy array
        """
        pass
        
    @abstractmethod
    def get_end_effector_pose(self) -> np.ndarray:
        """Get current end effector pose.
        
        Returns:
            Pose as numpy array [x, y, z, rx, ry, rz]
        """
        pass
        
    @abstractmethod
    def get_gripper_state(self) -> float:
        """Get current gripper state.
        
        Returns:
            Gripper state (0.0 = closed, 1.0 = open)
        """
        pass
        
    @abstractmethod
    def execute_action(self, action: np.ndarray) -> bool:
        """Execute a control action.
        
        Args:
            action: Action array (format depends on implementation)
            
        Returns:
            True if action executed successfully, False otherwise
        """
        pass
        
    @abstractmethod
    def move_to_pose(self, pose: np.ndarray, blocking: bool = True) -> bool:
        """Move end effector to target pose.
        
        Args:
            pose: Target pose [x, y, z, rx, ry, rz]
            blocking: Whether to wait for completion
            
        Returns:
            True if movement successful, False otherwise
        """
        pass
        
    @abstractmethod
    def move_to_joint_positions(self, positions: np.ndarray, blocking: bool = True) -> bool:
        """Move to target joint positions.
        
        Args:
            positions: Target joint positions
            blocking: Whether to wait for completion
            
        Returns:
            True if movement successful, False otherwise
        """
        pass
        
    @abstractmethod
    def set_gripper(self, state: float, blocking: bool = True) -> bool:
        """Set gripper state.
        
        Args:
            state: Target gripper state (0.0 = closed, 1.0 = open)
            blocking: Whether to wait for completion
            
        Returns:
            True if gripper action successful, False otherwise
        """
        pass
        
    @abstractmethod
    def reset_to_home(self) -> bool:
        """Reset robot to home position.
        
        Returns:
            True if reset successful, False otherwise
        """
        pass
        
    @abstractmethod
    def emergency_stop(self) -> bool:
        """Emergency stop the robot.
        
        Returns:
            True if stop successful, False otherwise
        """
        pass
        
    @property
    def is_connected(self) -> bool:
        """Check if robot is connected."""
        return self._is_connected
        
    def get_robot_state(self) -> Dict[str, Any]:
        """Get comprehensive robot state.
        
        Returns:
            Dictionary with joint states, pose, gripper state, etc.
        """
        return {
            'robot_id': self.robot_id,
            'joint_states': self.get_joint_states(),
            'end_effector_pose': self.get_end_effector_pose(),
            'gripper_state': self.get_gripper_state(),
            'is_connected': self.is_connected
        }
        
    def __enter__(self):
        """Context manager entry."""
        if not self.connect():
            raise RuntimeError(f"Failed to connect to robot {self.robot_id}")
        return self
        
    def __exit__(self, exc_type, exc_val, exc_tb):
        """Context manager exit."""
        self.disconnect()