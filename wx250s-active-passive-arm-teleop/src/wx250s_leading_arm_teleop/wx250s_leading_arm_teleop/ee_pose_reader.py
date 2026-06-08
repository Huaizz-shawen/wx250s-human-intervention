#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from tf2_ros import TransformListener, Buffer
from tf2_ros import TransformException
from geometry_msgs.msg import TransformStamped, PoseStamped
import time
from tf_transformations import euler_from_quaternion
import math


class EEPoseReader(Node):
    """Node to read end-effector pose from TF."""
    
    def __init__(self):
        super().__init__('ee_pose_reader')
        
        # TF setup
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Frame names (adjust these to match your robot)
        self.base_frame = 'wx250s/base_link'
        self.ee_frame = 'wx250s/ee_gripper_link'
        
        # Publisher for end-effector pose
        self.ee_pose_pub = self.create_publisher(
            PoseStamped,
            '/wx250s/ee_pose',
            10
        )
        
        # Timer to periodically read and publish EE pose
        self.timer = self.create_timer(0.1, self.read_ee_pose)  # 10 Hz
        
        self.get_logger().info(f'EE Pose Reader started - reading {self.ee_frame} relative to {self.base_frame}')
    
    def read_ee_pose(self):
        """Read end-effector pose from TF and publish it."""
        try:
            # Look up the transform from base to end-effector
            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.ee_frame,
                rclpy.time.Time()  # Get the latest available transform
            )
            
            # Convert transform to pose
            pose_msg = PoseStamped()
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            pose_msg.header.frame_id = self.base_frame
            
            # Extract position
            pose_msg.pose.position.x = transform.transform.translation.x
            pose_msg.pose.position.y = transform.transform.translation.y
            pose_msg.pose.position.z = transform.transform.translation.z
            
            # Extract orientation
            pose_msg.pose.orientation.x = transform.transform.rotation.x
            pose_msg.pose.orientation.y = transform.transform.rotation.y
            pose_msg.pose.orientation.z = transform.transform.rotation.z
            pose_msg.pose.orientation.w = transform.transform.rotation.w
            
            # Publish the pose
            self.ee_pose_pub.publish(pose_msg)
            
            # Log complete pose info (translation and rotation)
            pos = pose_msg.pose.position
            ori = pose_msg.pose.orientation
            self.get_logger().info(
                f'EE Pose - Translation: x={pos.x:.3f}, y={pos.y:.3f}, z={pos.z:.3f} | '
                f'Rotation (quat): x={ori.x:.3f}, y={ori.y:.3f}, z={ori.z:.3f}, w={ori.w:.3f}',
                throttle_duration_sec=1.0  # Log once per second
            )
            
        except TransformException as ex:
            self.get_logger().warn(
                f'Could not transform {self.base_frame} to {self.ee_frame}: {ex}',
                throttle_duration_sec=5.0  # Warn every 5 seconds
            )
    
    def get_ee_pose_once(self):
        """Get end-effector pose once (useful for single queries)."""
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.ee_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0)
            )
            
            return transform
            
        except TransformException as ex:
            self.get_logger().error(f'Failed to get EE pose: {ex}')
            return None
    
    def print_available_frames(self):
        """Print all available TF frames (useful for debugging)."""
        # Wait a bit for TF to populate
        time.sleep(2.0)
        
        frames = self.tf_buffer.all_frames_as_yaml()
        self.get_logger().info(f'Available TF frames:\n{frames}')


class EEPoseService(Node):
    """Alternative: Service-based EE pose reader."""
    
    def __init__(self):
        super().__init__('ee_pose_service')
        
        # TF setup
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # Frame names
        self.base_frame = 'wx250s/base_link'
        self.ee_frame = 'wx250s/ee_gripper_link'
        
        self.get_logger().info('EE Pose Service ready')
    
    def get_current_ee_pose(self):
        """Get current end-effector pose."""
        try:
            transform = self.tf_buffer.lookup_transform(
                self.base_frame,
                self.ee_frame,
                rclpy.time.Time(),
                timeout=rclpy.duration.Duration(seconds=1.0)
            )
            
            # Create PoseStamped message
            pose_msg = PoseStamped()
            pose_msg.header.stamp = self.get_clock().now().to_msg()
            pose_msg.header.frame_id = self.base_frame
            
            pose_msg.pose.position.x = transform.transform.translation.x
            pose_msg.pose.position.y = transform.transform.translation.y
            pose_msg.pose.position.z = transform.transform.translation.z
            
            pose_msg.pose.orientation.x = transform.transform.rotation.x
            pose_msg.pose.orientation.y = transform.transform.rotation.y
            pose_msg.pose.orientation.z = transform.transform.rotation.z
            pose_msg.pose.orientation.w = transform.transform.rotation.w
            
            return pose_msg
            
        except TransformException as ex:
            self.get_logger().error(f'Failed to get EE pose: {ex}')
            return None


def main(args=None):
    rclpy.init(args=args)
    
    # Choose which node to run
    import sys
    if len(sys.argv) > 1 and sys.argv[1] == 'service':
        node = EEPoseService()
        
        # Example usage of service node
        rclpy.spin_once(node, timeout_sec=2.0)  # Let TF populate
        
        pose = node.get_current_ee_pose()
        if pose:
            pos = pose.pose.position
            node.get_logger().info(f'Current EE pose: x={pos.x:.3f}, y={pos.y:.3f}, z={pos.z:.3f}')
        
        node.destroy_node()
    else:
        # Run the continuous publisher node
        node = EEPoseReader()
        
        try:
            rclpy.spin(node)
        except KeyboardInterrupt:
            node.get_logger().info('EE Pose Reader stopped')
        
        node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()