#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from interbotix_xs_msgs.msg import JointGroupCommand, JointSingleCommand
from interbotix_xs_msgs.srv import RobotInfo
from sensor_msgs.msg import JointState
import dynamixel_sdk as dxl
import math
import os
import json
import time
import numpy as np


class JointCalibration(Node):
    """Node for calibrating joint signs and offsets for the leader arm."""
    
    def __init__(self):
        super().__init__('joint_calibration')
        
        # Dynamixel configuration for XL330-M288
        self.DEVICENAME = '/dev/ttyUSB0'
        self.PROTOCOL_VERSION = 2.0
        self.BAUDRATE = 2000000
        
        # XL330-M288 servo IDs
        self.EXPECTED_IDS = [1, 2, 3, 4, 5, 6]
        self.JOINT_NAMES = ['waist', 'shoulder', 'elbow', 'forearm_roll', 'wrist_angle', 'wrist_rotate']
        
        # Control table addresses for XL330-M288
        self.ADDR_PRESENT_POSITION = 132
        self.ADDR_TORQUE_ENABLE = 64
        
        # XL330-M288 specifications
        self.POSITION_RESOLUTION = 4096
        
        # Calibration data
        self.signs = [1] * len(self.EXPECTED_IDS)
        self.offsets = [0.0] * len(self.EXPECTED_IDS)
        
        # Robot joint states storage
        self.robot_joint_states = None
        self.robot_joint_positions = [0.0] * len(self.JOINT_NAMES)
        
        # Initialize Dynamixel communication
        self.portHandler = dxl.PortHandler(self.DEVICENAME)
        self.packetHandler = dxl.PacketHandler(self.PROTOCOL_VERSION)
        
        # Setup publishers and subscribers
        self.joint_group_pub = self.create_publisher(
            JointGroupCommand,
            '/wx250s/commands/joint_group',
            10
        )
        
        self.joint_single_pub = self.create_publisher(
            JointSingleCommand,
            '/wx250s/commands/joint_single',
            10
        )
        
        # Subscribe to robot joint states
        self.joint_state_sub = self.create_subscription(
            JointState,
            '/wx250s/joint_states',
            self.joint_state_callback,
            10
        )
        
        # Setup Dynamixel communication
        if self.setup_dynamixel():
            self.setup_sync_read()
            self.get_logger().info('Joint Calibration Node initialized')
        else:
            self.get_logger().error("Failed to setup Dynamixel communication")
    
    def joint_state_callback(self, msg):
        """Callback to store robot joint states."""
        self.robot_joint_states = msg
        
        # Extract positions for arm joints only
        for i, joint_name in enumerate(self.JOINT_NAMES):
            if joint_name in msg.name:
                joint_idx = msg.name.index(joint_name)
                self.robot_joint_positions[i] = msg.position[joint_idx]
    
    def get_robot_joint_position(self, joint_idx):
        """Get current robot joint position."""
        while self.robot_joint_states is None:
            self.get_logger().warn("No robot joint states received yet")
            return 0.0
        
        return self.robot_joint_positions[joint_idx]
    
    def setup_dynamixel(self):
        """Initialize Dynamixel communication."""
        if not os.path.exists(self.DEVICENAME):
            self.get_logger().error(f"Device {self.DEVICENAME} does not exist")
            return False
        
        if not self.portHandler.openPort():
            self.get_logger().error(f"Failed to open port {self.DEVICENAME}")
            return False
        
        if not self.portHandler.setBaudRate(self.BAUDRATE):
            self.get_logger().error(f"Failed to set baudrate to {self.BAUDRATE}")
            return False
        
        self.get_logger().info(f"Successfully opened {self.DEVICENAME} at {self.BAUDRATE} bps")
        
        # Verify all servos are connected
        for scan_id in self.EXPECTED_IDS:
            dxl_model_number, dxl_comm_result, dxl_error = self.packetHandler.ping(self.portHandler, scan_id)
            if dxl_comm_result != dxl.COMM_SUCCESS or dxl_error != 0:
                self.get_logger().error(f"Servo ID {scan_id} not found")
                return False
            self.get_logger().info(f"Found Dynamixel ID {scan_id}")
        
        return True
    
    def setup_sync_read(self):
        """Setup sync read for servos."""
        self.groupSyncRead = dxl.GroupSyncRead(
            self.portHandler, 
            self.packetHandler, 
            self.ADDR_PRESENT_POSITION, 
            4
        )
        
        for dxl_id in self.EXPECTED_IDS:
            self.groupSyncRead.addParam(dxl_id)
    
    def read_servo_positions(self):
        """Read current positions from all servos."""
        dxl_comm_result = self.groupSyncRead.txRxPacket()
        if dxl_comm_result != dxl.COMM_SUCCESS:
            return None
        
        positions = []
        for dxl_id in self.EXPECTED_IDS:
            present_position = self.groupSyncRead.getData(dxl_id, self.ADDR_PRESENT_POSITION, 4)
            position_rad = self.xl330_to_radians(present_position)
            positions.append(position_rad)
        
        return positions
    
    def xl330_to_radians(self, dxl_position):
        """Convert XL330-M288 position units to radians."""
        
        return np.int32(dxl_position * 2.0 * math.pi) / self.POSITION_RESOLUTION
    
    def move_robot_joint(self, joint_idx, angle):
        """Move a specific robot joint to the given angle."""
        msg = JointSingleCommand()
        msg.name = self.JOINT_NAMES[joint_idx]
        msg.cmd = float(angle)
        
        self.joint_single_pub.publish(msg)
        time.sleep(0.1)  # Allow message to be sent
    
    def calibrate_signs(self):
        """Calibrate the sign for each joint."""
        self.get_logger().info("Starting sign calibration...")
        self.get_logger().info("For each joint, move the leader arm and observe if the robot joint moves in the same direction.")
        self.get_logger().info("If it moves in the opposite direction, I'll set the sign to -1.")
        
        for i, joint_name in enumerate(self.JOINT_NAMES):
            self.get_logger().info(f"\nCalibrating {joint_name} (joint {i+1})...")
            
            # Read initial leader position
            initial_pos = self.read_servo_positions()
            if initial_pos is None:
                self.get_logger().error("Failed to read initial position")
                continue
            
            input(f"Move the leader arm {joint_name} joint in POSITIVE direction and press Enter...")
            
            # Read new leader position
            final_pos = self.read_servo_positions()
            if final_pos is None:
                self.get_logger().error("Failed to read final position")
                continue
            
            leader_change = final_pos[i] - initial_pos[i]
            
            if abs(leader_change) < 0.1:
                self.get_logger().warn(f"Small movement detected for {joint_name}. Please move more.")
                continue
            
            # Apply the delta to robot (instead of moving to absolute position)
            test_delta = 0.3 if leader_change > 0 else -0.3
            
            # Get current robot position and add delta
            current_pos = self.get_robot_joint_position(i)
            target_pos = current_pos + test_delta
            
            # Create command for the specific joint
            msg = JointSingleCommand()
            msg.name = self.JOINT_NAMES[i]
            msg.cmd = float(target_pos)
            
            self.get_logger().info(f"Moving {joint_name} from {current_pos:.3f} to {target_pos:.3f}")
            self.joint_single_pub.publish(msg)
            time.sleep(1.0)
            
            response = input(f"Did the robot {joint_name} move in the SAME direction as the leader? (y/n): ")
            
            if response.lower() != 'n':
                self.signs[i] = 1
                self.get_logger().info(f"{joint_name} sign: +1")
            else:
                self.signs[i] = -1
                self.get_logger().info(f"{joint_name} sign: -1")

        self.get_logger().info(f"Sign calibration complete: {self.signs}")
    
    def calibrate_offsets(self):
        """Calibrate the offset for each joint."""
        self.get_logger().info("\nStarting offset calibration...")
        self.get_logger().info("Position the leader arm to match the robot's current position as closely as possible.")
        
        # Wait for robot joint states
        self.get_logger().info("Waiting for robot joint states...")
        timeout = 5.0
        start_time = time.time()
        while self.robot_joint_states is None and (time.time() - start_time) < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        
        if self.robot_joint_states is None:
            self.get_logger().error("Failed to receive robot joint states")
            return
        
        # Display current robot joint positions
        self.get_logger().info("Current robot joint positions:")
        for i, joint_name in enumerate(self.JOINT_NAMES):
            robot_pos = self.get_robot_joint_position(i)
            self.get_logger().info(f"  {joint_name}: {robot_pos:.3f} rad")
        
        input("Position all joints to match the robot and press Enter...")
        
        # Read leader positions
        leader_positions = self.read_servo_positions()
        if leader_positions is None:
            self.get_logger().error("Failed to read leader positions")
            return
        
        for i, joint_name in enumerate(self.JOINT_NAMES):
            self.get_logger().info(f"\nCalibrating offset for {joint_name}...")
            
            # Get current robot position for this joint
            robot_pos = self.get_robot_joint_position(i)
            
            # Apply current sign to leader position
            signed_leader_pos = leader_positions[i] * self.signs[i]
            
            # Calculate offset: signed_leader_pos + offset = robot_pos
            # offset = robot_pos - signed_leader_pos
            raw_offset = robot_pos - signed_leader_pos
            
            # Round to nearest pi/2
            offset_multiple = round(raw_offset / (math.pi/2))
            self.offsets[i] = offset_multiple * (math.pi/2)
            
            self.get_logger().info(f"{joint_name} robot: {robot_pos:.3f}, leader: {signed_leader_pos:.3f}")
            self.get_logger().info(f"{joint_name} raw offset: {raw_offset:.3f}, rounded offset: {self.offsets[i]:.3f}")
        
        self.get_logger().info(f"Offset calibration complete: {[f'{o:.3f}' for o in self.offsets]}")
    
    def test_calibration(self):
        """Test the calibration by reading leader positions and publishing commands."""
        self.get_logger().info("\nTesting calibration...")
        self.get_logger().info("Move the leader arm around. The robot should follow.")
        
        input("Press Enter to start testing (Ctrl+C to stop)...")
        
        try:
            while True:
                positions = self.read_servo_positions()
                if positions is not None:
                    # Apply calibration
                    calibrated_positions = []
                    for i, pos in enumerate(positions):
                        calibrated_pos = pos * self.signs[i] + self.offsets[i]
                        calibrated_positions.append(calibrated_pos)
                    
                    # Publish joint group command
                    msg = JointGroupCommand()
                    msg.name = "arm"
                    msg.cmd = calibrated_positions
                    self.joint_group_pub.publish(msg)
                    
                    pos_str = [f"{pos:.3f}" for pos in calibrated_positions]
                    self.get_logger().info(f'Published: {pos_str}')
                
                time.sleep(0.1)
        
        except KeyboardInterrupt:
            self.get_logger().info("Testing stopped")
    
    def save_calibration(self, filename='calibration.json'):
        """Save calibration data to file."""
        calibration_data = {
            'signs': self.signs,
            'offsets': self.offsets,
            'joint_names': self.JOINT_NAMES
        }
        
        # Save to package directory
        package_dir = os.path.dirname(os.path.abspath(__file__))
        filepath = os.path.join(package_dir, filename)
        
        with open(filepath, 'w') as f:
            json.dump(calibration_data, f, indent=2)
        
        self.get_logger().info(f"Calibration saved to {filepath}")
    
    def load_calibration(self, filename='calibration.json'):
        """Load calibration data from file."""
        package_dir = os.path.dirname(os.path.abspath(__file__))
        filepath = os.path.join(package_dir, filename)
        
        if os.path.exists(filepath):
            with open(filepath, 'r') as f:
                calibration_data = json.load(f)
            
            self.signs = calibration_data['signs']
            self.offsets = calibration_data['offsets']
            self.get_logger().info(f"Calibration loaded from {filepath}")
            return True
        
        return False
    
    def run_calibration(self):
        """Run the complete calibration process."""
        self.get_logger().info("Starting joint calibration process...")
        
        # Check if previous calibration exists
        if self.load_calibration():
            response = input("Previous calibration found. Do you want to recalibrate? (y/n): ")
            if response.lower() != 'y':
                self.test_calibration()
                return
        
        # Calibrate signs
        self.calibrate_signs()
        
        # Calibrate offsets
        self.calibrate_offsets()
        
        # Save calibration
        self.save_calibration()
        
        # Test calibration
        test_response = input("Do you want to test the calibration? (y/n): ")
        if test_response.lower() == 'y':
            self.test_calibration()
    
    def destroy_node(self):
        """Clean up resources."""
        if hasattr(self, 'portHandler'):
            self.portHandler.closePort()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    
    calibration_node = JointCalibration()
    
    try:
        calibration_node.run_calibration()
    except KeyboardInterrupt:
        calibration_node.get_logger().info("Calibration interrupted")
    
    calibration_node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()