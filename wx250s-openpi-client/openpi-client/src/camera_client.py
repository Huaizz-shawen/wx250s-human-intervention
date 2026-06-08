"""ROS2-based RealSense camera client implementation.

This module provides a ROS2 interface for RealSense cameras,
supporting both RGB and depth streams with configurable parameters.
"""

import numpy as np
import time
import base64
import io
from typing import Optional, Dict, Any, Tuple
import threading
from PIL import Image as PILImage

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
    from sensor_msgs.msg import Image, CameraInfo
    from cv_bridge import CvBridge
    import cv2

    ROS2_AVAILABLE = True
except ImportError:
    ROS2_AVAILABLE = False
    print(
        "ROS2 packages not available. Install rclpy, sensor_msgs, and cv_bridge to use RealSenseRos2Client."
    )

    # Define dummy classes for type hints when ROS2 is not available
    class Image:
        pass

    class CameraInfo:
        pass


from interfaces import CameraInterface


class RealSenseRos2Client(CameraInterface):
    """ROS2-based RealSense camera client.

    Connects to RealSense cameras through ROS2 topics, providing
    access to RGB and depth streams with camera intrinsics.
    """

    def __init__(
        self,
        camera_id: str,
        rgb_topic: str = "/camera/color/image_raw",
        depth_topic: str = "/camera/depth/image_rect_raw",
        camera_info_topic: str = "/camera/color/camera_info",
        timeout: float = 5.0,
        queue_size: int = 1,
        **kwargs,
    ):
        """Initialize the RealSense ROS2 client.

        Args:
            camera_id: Unique identifier for this camera
            rgb_topic: ROS2 topic for RGB images
            depth_topic: ROS2 topic for depth images
            camera_info_topic: ROS2 topic for camera intrinsics
            timeout: Timeout for image capture in seconds
            queue_size: ROS2 subscriber queue size
            **kwargs: Additional configuration parameters
        """
        if not ROS2_AVAILABLE:
            raise RuntimeError(
                "ROS2 packages not available. Cannot initialize RealSenseRos2Client."
            )

        super().__init__(camera_id, **kwargs)

        self.rgb_topic = rgb_topic
        self.depth_topic = depth_topic
        self.camera_info_topic = camera_info_topic
        self.timeout = timeout
        self.queue_size = queue_size

        # ROS2 components
        self._node = None
        self._bridge = CvBridge()

        # Subscribers
        self._rgb_subscriber = None
        self._depth_subscriber = None
        self._camera_info_subscriber = None

        # Data storage
        self._latest_rgb = None
        self._latest_depth = None
        self._camera_info = None
        self._rgb_timestamp = None
        self._depth_timestamp = None

        # Threading
        self._data_lock = threading.Lock()
        self._executor = None
        self._executor_thread = None

    def connect(self) -> bool:
        """Connect to the camera via ROS2 topics."""
        try:
            print(
                f"DEBUG: Camera {self.camera_id} connecting to RGB topic: {self.rgb_topic}"
            )
            print(
                f"DEBUG: Camera {self.camera_id} connecting to camera info topic: {self.camera_info_topic}"
            )

            # Initialize ROS2 if not already done
            if not rclpy.ok():
                rclpy.init()

            # Create ROS2 node
            self._node = rclpy.create_node(f"realsense_client_{self.camera_id}")

            # Create QoS profile for reliable image transport
            qos_profile = QoSProfile(
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.VOLATILE,
                depth=self.queue_size,
            )

            # Create subscribers
            self._rgb_subscriber = self._node.create_subscription(
                Image, self.rgb_topic, self._rgb_callback, qos_profile
            )

            self._depth_subscriber = self._node.create_subscription(
                Image, self.depth_topic, self._depth_callback, qos_profile
            )

            self._camera_info_subscriber = self._node.create_subscription(
                CameraInfo,
                self.camera_info_topic,
                self._camera_info_callback,
                qos_profile,
            )

            # Start executor in separate thread
            self._executor = rclpy.executors.SingleThreadedExecutor()
            self._executor.add_node(self._node)
            self._executor_thread = threading.Thread(target=self._executor.spin)
            self._executor_thread.daemon = True
            self._executor_thread.start()

            # Wait for first image and camera info
            start_time = time.time()
            while (self._latest_rgb is None or self._camera_info is None) and (
                time.time() - start_time
            ) < self.timeout:
                time.sleep(0.1)

            if self._latest_rgb is None:
                print(f"Warning: No RGB image received on topic {self.rgb_topic}")

            if self._camera_info is None:
                print(
                    f"Warning: No camera info received on topic {self.camera_info_topic}"
                )

            self._is_connected = True
            print(f"Successfully connected to camera {self.camera_id}")
            return True

        except Exception as e:
            print(f"Failed to connect to camera {self.camera_id}: {e}")
            self._cleanup()
            return False

    def disconnect(self) -> bool:
        """Disconnect from the camera."""
        try:
            self._cleanup()
            self._is_connected = False
            print(f"Disconnected from camera {self.camera_id}")
            return True

        except Exception as e:
            print(f"Error disconnecting from camera {self.camera_id}: {e}")
            return False

    def capture_image(self) -> Optional[np.ndarray]:
        """Capture the latest RGB image.

        Returns:
            RGB image as numpy array (H, W, 3) or None if no image available
        """
        if not self._is_connected:
            raise RuntimeError(f"Camera {self.camera_id} not connected")

        with self._data_lock:
            if self._latest_rgb is not None:
                return self._latest_rgb.copy()
            return None

    def capture_depth_image(self) -> Optional[np.ndarray]:
        """Capture the latest depth image.

        Returns:
            Depth image as numpy array (H, W) or None if no image available
        """
        if not self._is_connected:
            raise RuntimeError(f"Camera {self.camera_id} not connected")

        with self._data_lock:
            if self._latest_depth is not None:
                return self._latest_depth.copy()
            return None

    def capture_rgbd(self) -> Tuple[Optional[np.ndarray], Optional[np.ndarray]]:
        """Capture synchronized RGB and depth images.

        Returns:
            Tuple of (rgb_image, depth_image) or (None, None) if not available
        """
        if not self._is_connected:
            raise RuntimeError(f"Camera {self.camera_id} not connected")

        with self._data_lock:
            rgb = self._latest_rgb.copy() if self._latest_rgb is not None else None
            depth = (
                self._latest_depth.copy() if self._latest_depth is not None else None
            )
            return rgb, depth

    def get_camera_info(self) -> Dict[str, Any]:
        """Get camera intrinsic parameters and metadata."""
        if not self._is_connected:
            raise RuntimeError(f"Camera {self.camera_id} not connected")

        info = {
            "camera_id": self.camera_id,
            "topics": {
                "rgb": self.rgb_topic,
                "depth": self.depth_topic,
                "camera_info": self.camera_info_topic,
            },
            "intrinsics": None,
            "distortion": None,
            "resolution": None,
        }

        if self._camera_info is not None:
            info.update(
                {
                    "intrinsics": {
                        "fx": self._camera_info.k[0],
                        "fy": self._camera_info.k[4],
                        "cx": self._camera_info.k[2],
                        "cy": self._camera_info.k[5],
                        "matrix": np.array(self._camera_info.k).reshape(3, 3),
                    },
                    "distortion": {
                        "model": self._camera_info.distortion_model,
                        "coefficients": np.array(self._camera_info.d),
                    },
                    "resolution": {
                        "width": self._camera_info.width,
                        "height": self._camera_info.height,
                    },
                }
            )

        return info

    def _encode_image_to_base64(
        self, image_array: Optional[np.ndarray]
    ) -> Optional[str]:
        """Encode numpy image array to base64 string with JPEG compression.

        Args:
            image_array: Numpy image array or None

        Returns:
            Base64 encoded string or None if input is None
        """
        if image_array is None:
            return None

        try:
            # Convert numpy array to PIL Image
            if image_array.dtype == np.uint8:
                if len(image_array.shape) == 3:  # RGB image
                    pil_image = PILImage.fromarray(image_array, "RGB")
                else:  # Grayscale/depth image
                    pil_image = PILImage.fromarray(image_array, "L")
            else:
                # Normalize non-uint8 arrays (like depth) to 0-255 range
                normalized = (
                    (image_array - image_array.min())
                    / (image_array.max() - image_array.min())
                    * 255
                ).astype(np.uint8)
                if len(image_array.shape) == 3:
                    pil_image = PILImage.fromarray(normalized, "RGB")
                else:
                    pil_image = PILImage.fromarray(normalized, "L")

            # Compress to JPEG and encode to base64
            buffer = io.BytesIO()
            pil_image.save(buffer, format="JPEG", quality=85, optimize=True)
            return base64.b64encode(buffer.getvalue()).decode("utf-8")

        except Exception as e:
            print(f"Error encoding image to base64: {e}")
            return None

    def get_images(self) -> Dict[str, Any]:
        """Get current camera images and metadata.

        Returns:
            Dictionary containing:
            - 'rgb': RGB image as base64 string or None
            - 'depth': Depth image as base64 string or None
            - 'camera_info': Camera intrinsics and metadata
            - 'timestamp': Image timestamp
        """
        rgb_image = self.capture_image()
        depth_image = self.capture_depth_image()
        camera_info = self.get_camera_info()

        # Convert numpy arrays in camera_info to lists for JSON serialization
        if (
            camera_info
            and camera_info.get("intrinsics")
            and camera_info["intrinsics"].get("matrix") is not None
        ):
            camera_info["intrinsics"]["matrix"] = camera_info["intrinsics"][
                "matrix"
            ].tolist()

        if (
            camera_info
            and camera_info.get("distortion")
            and camera_info["distortion"].get("coefficients") is not None
        ):
            camera_info["distortion"]["coefficients"] = camera_info["distortion"][
                "coefficients"
            ].tolist()
        return {
            "rgb": self._encode_image_to_base64(rgb_image),
            "depth": self._encode_image_to_base64(depth_image),
            "camera_info": camera_info,
            "timestamp": time.time(),
        }

    def wait_for_image(self, timeout: Optional[float] = None) -> bool:
        """Wait for a new image to be received.

        Args:
            timeout: Maximum time to wait in seconds (uses self.timeout if None)

        Returns:
            True if new image received, False if timeout
        """
        timeout = timeout or self.timeout
        start_time = time.time()

        while (time.time() - start_time) < timeout:
            if self._latest_rgb is not None:
                return True
            time.sleep(0.01)

        return False

    def _rgb_callback(self, msg: Image):
        """Callback for RGB image messages."""
        try:
            # Convert ROS image to OpenCV format
            cv_image = self._bridge.imgmsg_to_cv2(msg, desired_encoding="rgb8")

            with self._data_lock:
                self._latest_rgb = cv_image
                self._rgb_timestamp = time.time()

        except Exception as e:
            print(f"Error processing RGB image: {e}")

    def _depth_callback(self, msg: Image):
        """Callback for depth image messages."""
        try:
            # Convert ROS depth image to OpenCV format
            if msg.encoding == "16UC1":
                cv_image = self._bridge.imgmsg_to_cv2(msg, desired_encoding="16UC1")
            else:
                cv_image = self._bridge.imgmsg_to_cv2(
                    msg, desired_encoding="passthrough"
                )

            with self._data_lock:
                self._latest_depth = cv_image
                self._depth_timestamp = time.time()

        except Exception as e:
            print(f"Error processing depth image: {e}")

    def _camera_info_callback(self, msg: CameraInfo):
        """Callback for camera info messages."""
        with self._data_lock:
            self._camera_info = msg

    def _cleanup(self):
        """Clean up ROS2 resources."""
        try:
            if self._executor is not None:
                self._executor.shutdown()
                self._executor = None

            if self._executor_thread is not None and self._executor_thread.is_alive():
                self._executor_thread.join(timeout=1.0)
                self._executor_thread = None

            if self._node is not None:
                self._node.destroy_node()
                self._node = None

        except Exception as e:
            print(f"Error during cleanup: {e}")


class MockCameraClient(CameraInterface):
    """Mock camera client for testing without hardware.

    Generates synthetic images for development and testing purposes.
    """

    def __init__(
        self,
        camera_id: str,
        width: int = 640,
        height: int = 480,
        fps: float = 30.0,
        **kwargs,
    ):
        """Initialize mock camera client.

        Args:
            camera_id: Unique identifier for this camera
            width: Image width in pixels
            height: Image height in pixels
            fps: Frames per second for timing
            **kwargs: Additional configuration parameters
        """
        super().__init__(camera_id, **kwargs)

        self.width = width
        self.height = height
        self.fps = fps
        self.frame_interval = 1.0 / fps

        self._frame_count = 0
        self._last_frame_time = 0

    def connect(self) -> bool:
        """Connect to mock camera (always succeeds)."""
        self._is_connected = True
        print(f"Connected to mock camera {self.camera_id}")
        return True

    def disconnect(self) -> bool:
        """Disconnect from mock camera."""
        self._is_connected = False
        print(f"Disconnected from mock camera {self.camera_id}")
        return True

    def capture_image(self) -> Optional[np.ndarray]:
        """Generate a synthetic RGB image."""
        if not self._is_connected:
            raise RuntimeError(f"Camera {self.camera_id} not connected")

        # Respect frame rate timing
        current_time = time.time()
        if current_time - self._last_frame_time < self.frame_interval:
            time.sleep(self.frame_interval - (current_time - self._last_frame_time))

        # Generate colorful pattern based on frame count
        image = np.zeros((self.height, self.width, 3), dtype=np.uint8)

        # Create a moving pattern
        offset = int(self._frame_count * 2) % 100
        for i in range(self.height):
            for j in range(self.width):
                image[i, j, 0] = (i + offset) % 255  # Red channel
                image[i, j, 1] = (j + offset) % 255  # Green channel
                image[i, j, 2] = ((i + j + offset) // 2) % 255  # Blue channel

        self._frame_count += 1
        self._last_frame_time = time.time()

        return image

    def get_camera_info(self) -> Dict[str, Any]:
        """Get mock camera information."""
        return {
            "camera_id": self.camera_id,
            "camera_type": "Mock Camera",
            "resolution": {"width": self.width, "height": self.height},
            "fps": self.fps,
            "intrinsics": {
                "fx": self.width * 0.8,
                "fy": self.height * 0.8,
                "cx": self.width / 2,
                "cy": self.height / 2,
                "matrix": [
                    [self.width * 0.8, 0, self.width / 2],
                    [0, self.height * 0.8, self.height / 2],
                    [0, 0, 1],
                ],
            },
        }

    def get_images(self) -> Dict[str, Any]:
        """Get current camera images and metadata.

        Returns:
            Dictionary containing:
            - 'rgb': RGB image as base64 string or None
            - 'depth': Depth image as base64 string or None
            - 'camera_info': Camera intrinsics and metadata
            - 'timestamp': Image timestamp
        """
        rgb_image = self.capture_image()
        # Mock camera doesn't generate depth images
        depth_image = None
        camera_info = self.get_camera_info()

        return {
            "rgb": rgb_image,
            "depth": depth_image,
            "camera_info": camera_info,
            "timestamp": time.time(),
        }
