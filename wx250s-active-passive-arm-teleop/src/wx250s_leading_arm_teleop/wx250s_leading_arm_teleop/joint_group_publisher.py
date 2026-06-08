#!/usr/bin/env python3
import argparse
import json
import rclpy
from rclpy.node import Node
from interbotix_xs_msgs.msg import JointGroupCommand, JointSingleCommand
from interbotix_xs_msgs.srv import RegisterValues, RobotInfo
from sensor_msgs.msg import JointState
from std_msgs.msg import String
from std_srvs.srv import Trigger
import dynamixel_sdk as dxl
import math
import os
import time
import numpy as np


class JointGroupPublisher(Node):
    """Node that reads XL330-M288 servo positions and publishes joint single commands."""
    
    def __init__(
        self,
        leader_offsets=None,
        sync_timeout=5.0,
        sync_tolerance=0.08,
        policy_pause_grace=0.2,
        enable_handoff_services=True,
    ):
        super().__init__('joint_group_publisher')
        
        # Dynamixel configuration for XL330-M288
        self.DEVICENAME = '/dev/ttyUSB0'
        self.PROTOCOL_VERSION = 2.0
        self.BAUDRATE = 2000000
        
        # XL330-M288 servo IDs and joint names
        self.EXPECTED_IDS = [1, 2, 3, 4, 5, 6]
        self.JOINT_NAMES = ['waist', 'shoulder', 'elbow', 'forearm_roll', 'wrist_angle', 'wrist_rotate']
        self.SIGN = [1, -1, -1, 1, -1, 1]  # Sign for each servo
        # self.SIGN = [-1, -1, -1, -1, -1, -1]  # mirror Sign for each servo
        self.GRIPPER_ID = 7  # ID for the gripper servo
        self.GRIPPER_NAME = 'gripper'

        # Gripper control ranges
        self.SERVO_GRIPPER_OPEN = 3.16
        self.SERVO_GRIPPER_CLOSE = 2.215
        self.ROBOT_GRIPPER_OPEN = 1.3422
        self.ROBOT_GRIPPER_CLOSE = -0.454
        
        # Gripper control variables
        self.robot_gripper_position = None
        self.last_gripper_cmd = None  # Track last command to avoid repeated sending
        self.gripper_tolerance = 0.09  # Tolerance for "approximately matched"
        
        # Calibration data
        self.offsets = None
        # Robot joint states storage
        self.robot_joint_states = None
        self.robot_joint_positions = [0.0] * len(self.JOINT_NAMES)
        
        # Add position tracking for change detection
        self.last_positions = None
        self.position_threshold = 0.0005  # Small threshold for responsive control
        
        # Control table addresses for XL330-M288
        self.ADDR_PRESENT_POSITION = 132
        self.ADDR_GOAL_POSITION = 116
        self.ADDR_TORQUE_ENABLE = 64
        
        # XL330-M288 specifications
        self.POSITION_RESOLUTION = 4096
        self.sync_timeout = float(sync_timeout)
        self.sync_tolerance = float(sync_tolerance)
        self.policy_pause_grace = float(policy_pause_grace)
        self.enable_handoff_services = bool(enable_handoff_services)
        self.teleop_enabled = False
        self.mode = "POLICY"
        self.last_error = ""
        self.leader_sync_state = "idle"
        self.policy_enabled = True
        
        # Initialize PortHandler and PacketHandler
        self.portHandler = dxl.PortHandler(self.DEVICENAME)
        self.packetHandler = dxl.PacketHandler(self.PROTOCOL_VERSION)
        
        # Setup Dynamixel communication and scan for servos
        if self.setup_dynamixel():
            self.setup_sync_read()
            self.setup_publisher()
            self.setup_joint_state_subscriber()
            self.setup_handoff_interfaces()
            if leader_offsets is not None:
                self.offsets = [float(v) for v in leader_offsets]
            
            self.get_logger().info(f'Joint Group Publisher started with {len(self.EXPECTED_IDS)} servos')
        else:
            self.get_logger().error("Failed to setup Dynamixel communication")
    

    def set_trajectory_time(
        self,
        moving_time: float = None,
        accel_time: float = None,
    ) -> None:
        """
        Set the Profile_Velocity and Profile_Acceleration registers for all motors.

        :param moving_time: (optional) duration in seconds that the robot should move
        :param accel_time: (optional) duration in seconds that the robot should spend accelerating/decelerating
        """
        # These conversion factors may need tuning for your robot
        # Example: Profile_Velocity = ticks/sec, Profile_Acceleration = ticks/(sec^2)
        if not hasattr(self, 'set_motor_registers_client'):
            self.set_motor_registers_client = self.create_client(
                RegisterValues, '/wx250s/set_motor_registers'
            )
            while not self.set_motor_registers_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().info('Waiting for /wx250s/set_motor_registers service...')
        
        if moving_time is not None:
            # Example: convert moving_time to a velocity value (user must adjust as needed)
            velocity_value = int(moving_time * 1000) if moving_time > 0 else 1000
            req = RegisterValues.Request()
            req.cmd_type = 'group'
            req.reg = 'Profile_Velocity'
            req.value = velocity_value
            req.name = 'all'
            future = self.set_motor_registers_client.call_async(req)
            rclpy.spin_until_future_complete(self, future)
            self.get_logger().info(f'Set Profile_Velocity to {velocity_value} for all joints')

        if accel_time is not None:
            # Example: convert accel_time to an acceleration value (user must adjust as needed)
            accel_value = int(accel_time * 1000) if accel_time > 0 else 1000
            req = RegisterValues.Request()
            req.cmd_type = 'group'
            req.reg = 'Profile_Acceleration'
            req.value = accel_value
            req.name = 'all'
            future = self.set_motor_registers_client.call_async(req)
            rclpy.spin_until_future_complete(self, future)
            self.get_logger().info(f'Set Profile_Acceleration to {accel_value} for all joints')

    def setup_dynamixel(self):
        """Initialize Dynamixel communication and scan for available servos."""
        # Check if device exists
        if not os.path.exists(self.DEVICENAME):
            self.get_logger().error(f"Device {self.DEVICENAME} does not exist")
            return False
        
        # Open port
        if not self.portHandler.openPort():
            self.get_logger().error(f"Failed to open port {self.DEVICENAME}")
            return False
        
        # Set port baudrate
        if not self.portHandler.setBaudRate(self.BAUDRATE):
            self.get_logger().error(f"Failed to set baudrate to {self.BAUDRATE}")
            return False
        
        self.get_logger().info(f"Successfully opened {self.DEVICENAME} at {self.BAUDRATE} bps")
        
        # Scan for servos with a broader range
        self.get_logger().info("Scanning for Dynamixel servos...")
        found_servos = []
        
        for scan_id in self.EXPECTED_IDS + [self.GRIPPER_ID]:
            dxl_model_number, dxl_comm_result, dxl_error = self.packetHandler.ping(self.portHandler, scan_id)
            
            if dxl_comm_result == dxl.COMM_SUCCESS and dxl_error == 0:
                found_servos.append(scan_id)
                self.get_logger().info(f"Found Dynamixel ID {scan_id}, Model: {dxl_model_number}")
            else:
                self.get_logger().warn(f"Expected servo ID {scan_id} not found")
                return False
        return True

    def setup_sync_read(self):
        """Setup sync read for found servos."""
        self.groupSyncRead = dxl.GroupSyncRead(
            self.portHandler, 
            self.packetHandler, 
            self.ADDR_PRESENT_POSITION, 
            4
        )
        
        for dxl_id in self.EXPECTED_IDS + [self.GRIPPER_ID]:
            if not self.groupSyncRead.addParam(dxl_id):
                self.get_logger().error(f"Failed to add parameter for Dynamixel ID: {dxl_id}")
                return False
        
        self.get_logger().info("Sync read setup completed")
        return True
    
    def setup_publisher(self):
        """Setup ROS2 publisher and timer."""
        # Use joint group command publisher for arm
        self.joint_group_pub = self.create_publisher(
            JointGroupCommand,
            '/wx250s/commands/joint_group',
            10
        )
        
        # Use joint single command publisher for gripper
        self.joint_single_pub = self.create_publisher(
            JointSingleCommand,
            '/wx250s/commands/joint_single',
            10
        )
        
        # Reduce timer period for faster response
        timer_period = 0.05  # 20 Hz
        self.timer = self.create_timer(timer_period, self.timer_callback)

    def setup_handoff_interfaces(self):
        """Create handoff services and state publisher."""
        self.handoff_state_pub = self.create_publisher(
            String,
            '/wx250s/handoff/state',
            10,
        )
        self.state_timer = self.create_timer(0.2, self.publish_handoff_state)

        if not self.enable_handoff_services:
            return

        self.takeover_srv = self.create_service(
            Trigger,
            '/wx250s/handoff/takeover',
            self.handle_takeover,
        )
        self.resume_policy_srv = self.create_service(
            Trigger,
            '/wx250s/handoff/resume_policy',
            self.handle_resume_policy,
        )
        self.stop_policy_srv = self.create_service(
            Trigger,
            '/wx250s/handoff/stop_policy',
            self.handle_stop_policy,
        )
        self.get_logger().info('Handoff services ready under /wx250s/handoff/*')

    def setup_joint_state_subscriber(self):
        """Setup subscriber for robot joint states."""
        self.joint_state_sub = self.create_subscription(
            JointState,
            '/wx250s/joint_states',
            self.joint_state_callback,
            10
        )

    def joint_state_callback(self, msg):
        """Callback to store robot joint states."""
        self.robot_joint_states = msg
        
        # Extract positions for arm joints
        for i, joint_name in enumerate(self.JOINT_NAMES):
            if joint_name in msg.name:
                joint_idx = msg.name.index(joint_name)
                self.robot_joint_positions[i] = msg.position[joint_idx]
        
        # Extract gripper position
        if 'gripper' in msg.name:
            gripper_idx = msg.name.index('gripper')
            self.robot_gripper_position = msg.position[gripper_idx]

    def get_robot_joint_position(self, joint_idx):
        """Get current robot joint position."""
        while self.robot_joint_states is None:
            self.get_logger().warn("No robot joint states received yet")
            return 0.0
        
        return self.robot_joint_positions[joint_idx]

    def publish_handoff_state(self):
        """Publish the current policy/teleop arbitration state."""
        msg = String()
        msg.data = json.dumps(
            {
                "mode": self.mode,
                "last_error": self.last_error,
                "policy_enabled": self.policy_enabled,
                "teleop_enabled": self.teleop_enabled,
                "leader_sync_state": self.leader_sync_state,
            },
            sort_keys=True,
        )
        self.handoff_state_pub.publish(msg)

    def set_mode(self, mode, *, error=""):
        self.mode = mode
        self.last_error = error
        self.policy_enabled = mode == "POLICY"
        self.teleop_enabled = mode == "TELEOP"
        self.publish_handoff_state()

    def read_servo_positions(self):
        """Read current positions from all available XL330-M288 servos."""
        if not self.EXPECTED_IDS:
            return None
        if self.offsets is None:
            return None
            
        # Sync read present positions
        dxl_comm_result = self.groupSyncRead.txRxPacket()
        if dxl_comm_result != dxl.COMM_SUCCESS:
            self.get_logger().error(f"Communication error: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
            return None
        
        # Initialize positions list
        positions = []
        
        # Get data from each servo
        for idx, dxl_id in enumerate(self.EXPECTED_IDS):
            try:
                # Get present position using correct API
                present_position = self.groupSyncRead.getData(dxl_id, self.ADDR_PRESENT_POSITION, 4)
                
                # Convert from XL330 units to radians
                position_rad = self.xl330_to_radians(present_position)
                # Apply sign correction and offset
                position_rad = position_rad * self.SIGN[idx] + self.offsets[idx]
                positions.append(position_rad)
                
            except Exception as e:
                self.get_logger().warn(f"Failed to get data from Dynamixel ID {dxl_id}: {e}")
                positions.append(0.0)  # Default to 0 if read fails
        gripper_position = self.xl330_to_radians(self.groupSyncRead.getData(self.GRIPPER_ID, self.ADDR_PRESENT_POSITION, 4))
        return positions, gripper_position
    
    def xl330_to_radians(self, dxl_position):
        """Convert XL330-M288 position units to radians."""
        # XL330-M288: 4096 units = 360 degrees = 2π radians
        # Center position (2048) = 0 radians
        # Position range: 0-4095 corresponds to -π to +π radians
        return (np.int32(dxl_position) * 2.0 * math.pi) / self.POSITION_RESOLUTION

    def radians_to_xl330(self, radians):
        """Convert radians to XL330-M288 position units."""
        wrapped = float(radians) % (2.0 * math.pi)
        return int(round(wrapped * self.POSITION_RESOLUTION / (2.0 * math.pi))) % self.POSITION_RESOLUTION

    def read_raw_servo_positions_with_gripper(self):
        """Read raw leader positions without sign/offset conversion."""
        dxl_comm_result = self.groupSyncRead.txRxPacket()
        if dxl_comm_result != dxl.COMM_SUCCESS:
            self.get_logger().error(f"Communication error: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
            return None

        positions = []
        for dxl_id in self.EXPECTED_IDS:
            present_position = self.groupSyncRead.getData(dxl_id, self.ADDR_PRESENT_POSITION, 4)
            positions.append(self.xl330_to_radians(present_position))

        gripper_position = self.xl330_to_radians(
            self.groupSyncRead.getData(self.GRIPPER_ID, self.ADDR_PRESENT_POSITION, 4)
        )
        return positions, gripper_position

    def set_leader_torque(self, enabled, ids=None):
        """Enable or disable leader arm torque."""
        if ids is None:
            ids = self.EXPECTED_IDS + [self.GRIPPER_ID]

        value = 1 if enabled else 0
        ok = True
        for dxl_id in ids:
            dxl_comm_result, dxl_error = self.packetHandler.write1ByteTxRx(
                self.portHandler,
                dxl_id,
                self.ADDR_TORQUE_ENABLE,
                value,
            )
            if dxl_comm_result != dxl.COMM_SUCCESS or dxl_error != 0:
                ok = False
                self.get_logger().error(
                    f"Failed to set torque={value} for leader ID {dxl_id}: "
                    f"{self.packetHandler.getTxRxResult(dxl_comm_result)}, error={dxl_error}"
                )
        return ok

    def write_leader_goal_positions(self, raw_positions):
        """Command leader arm joints to raw XL330-space radians."""
        ok = True
        for dxl_id, raw_pos in zip(self.EXPECTED_IDS, raw_positions):
            goal = self.radians_to_xl330(raw_pos)
            dxl_comm_result, dxl_error = self.packetHandler.write4ByteTxRx(
                self.portHandler,
                dxl_id,
                self.ADDR_GOAL_POSITION,
                goal,
            )
            if dxl_comm_result != dxl.COMM_SUCCESS or dxl_error != 0:
                ok = False
                self.get_logger().error(
                    f"Failed to write goal for leader ID {dxl_id}: "
                    f"{self.packetHandler.getTxRxResult(dxl_comm_result)}, error={dxl_error}"
                )
        return ok

    def angular_error(self, a, b):
        """Smallest absolute angular difference between two raw servo angles."""
        return abs((float(a) - float(b) + math.pi) % (2.0 * math.pi) - math.pi)

    def current_robot_joint_positions(self):
        """Return current follower arm joint positions or None if unavailable."""
        if self.robot_joint_states is None:
            return None
        return [self.get_robot_joint_position(i) for i in range(len(self.JOINT_NAMES))]

    def compute_leader_raw_targets(self, robot_positions):
        """Convert follower joint positions into leader raw servo targets."""
        offsets = self.offsets or [0.0] * len(self.EXPECTED_IDS)
        targets = []
        for idx, robot_pos in enumerate(robot_positions):
            targets.append((float(robot_pos) - offsets[idx]) / float(self.SIGN[idx]))
        return targets

    def recompute_offsets_from_current_pose(self, robot_positions):
        """Compute offsets so current leader pose maps exactly to follower pose."""
        raw = self.read_raw_servo_positions()
        if raw is None:
            return False

        self.offsets = []
        for idx, robot_pos in enumerate(robot_positions):
            self.offsets.append(float(robot_pos) - float(raw[idx]) * float(self.SIGN[idx]))

        self.last_positions = None
        self.get_logger().info(f"Runtime offsets: {[f'{o:.3f}' for o in self.offsets]}")
        return True

    def sync_leader_to_follower(self):
        """Move the active leader arm to the follower's current joint pose."""
        self.leader_sync_state = "waiting_for_follower"
        self.publish_handoff_state()

        robot_positions = self.current_robot_joint_positions()
        if robot_positions is None:
            self.leader_sync_state = "failed"
            return False, "No follower joint state available"

        targets = self.compute_leader_raw_targets(robot_positions)
        self.leader_sync_state = "moving_leader"
        self.publish_handoff_state()

        if not self.set_leader_torque(True, ids=self.EXPECTED_IDS):
            self.leader_sync_state = "failed"
            return False, "Failed to enable leader torque"
        if not self.write_leader_goal_positions(targets):
            self.set_leader_torque(False, ids=self.EXPECTED_IDS)
            self.leader_sync_state = "failed"
            return False, "Failed to command leader target positions"

        deadline = time.time() + self.sync_timeout
        while time.time() < deadline:
            raw = self.read_raw_servo_positions()
            if raw is None:
                time.sleep(0.05)
                continue

            max_err = max(self.angular_error(cur, target) for cur, target in zip(raw, targets))
            if max_err <= self.sync_tolerance:
                break
            time.sleep(0.05)
        else:
            self.set_leader_torque(False, ids=self.EXPECTED_IDS)
            self.leader_sync_state = "failed"
            return False, "Leader sync timed out"

        self.set_leader_torque(False, ids=self.EXPECTED_IDS)

        robot_positions = self.current_robot_joint_positions()
        if robot_positions is None or not self.recompute_offsets_from_current_pose(robot_positions):
            self.leader_sync_state = "failed"
            return False, "Failed to recompute leader offsets"

        self.leader_sync_state = "ready"
        self.publish_handoff_state()
        return True, "Leader synced to follower pose"
    
    def should_publish_positions(self, new_positions):
        """Check if new positions are different enough to warrant publishing."""
        if self.last_positions is None:
            return True
        
        # Check if any joint moved more than threshold
        for i, (new_pos, old_pos) in enumerate(zip(new_positions, self.last_positions)):
            if abs(new_pos - old_pos) > self.position_threshold:
                return True
        
        return False

    def handle_takeover(self, request, response):
        """Pause policy, align leader to follower, then enable teleop."""
        del request
        self.set_mode("TAKEOVER_SYNCING")
        self.teleop_enabled = False
        self.policy_enabled = False
        if self.policy_pause_grace > 0:
            time.sleep(self.policy_pause_grace)

        ok, message = self.sync_leader_to_follower()
        if ok:
            self.set_mode("TELEOP")
            response.success = True
            response.message = message
            self.get_logger().info("Handoff takeover complete; teleop enabled")
        else:
            self.set_mode("ERROR", error=message)
            response.success = False
            response.message = message
            self.get_logger().error(f"Handoff takeover failed: {message}")
        return response

    def handle_resume_policy(self, request, response):
        """Disable teleop and ask the policy runtime to infer from current observation."""
        del request
        self.teleop_enabled = False
        self.leader_sync_state = "idle"
        self.set_mode("POLICY")
        response.success = True
        response.message = "Teleop disabled; policy resume requested"
        self.get_logger().info(response.message)
        return response

    def handle_stop_policy(self, request, response):
        """Stop both policy and teleop command sources."""
        del request
        self.teleop_enabled = False
        self.leader_sync_state = "idle"
        self.set_mode("STOPPED")
        response.success = True
        response.message = "Policy and teleop stopped"
        self.get_logger().info(response.message)
        return response

    def timer_callback(self):
        """Timer callback to read servo positions and publish joint group commands."""
        if not self.EXPECTED_IDS:
            self.get_logger().warn("No servos available")
            return
        if not self.teleop_enabled:
            return
        if not self.offsets:
            self.get_logger().warn("wait for offset to be calibrated, cannot read positions")
            return 
        
        result = self.read_servo_positions()
        if result is None:
            self.get_logger().warn("Failed to read servo positions")
            return
            
        positions, gripper_position = result
        
        # Control gripper based on servo position
        if gripper_position is not None:
            self.control_gripper(gripper_position)
        
        # Publish arm joint commands if positions changed
        if positions is not None and self.should_publish_positions(positions):
            # Publish joint group command
            msg = JointGroupCommand()
            msg.name = "arm"
            msg.cmd = [float(pos) for pos in positions]
            
            self.joint_group_pub.publish(msg)
            
            # Update last positions
            self.last_positions = positions.copy()
            
            pos_str = [f"{pos:.3f}" for pos in positions]
            self.get_logger().debug(f'Published joint positions (rad): {pos_str}')

    def destroy_node(self):
        """Clean up Dynamixel resources when node is destroyed."""
        if hasattr(self, 'portHandler'):
            self.portHandler.closePort()
            self.get_logger().info("Closed Dynamixel port")
        super().destroy_node()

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
        
        # Read leader positions (without applying current offsets)
        leader_positions = self.read_raw_servo_positions()
        if leader_positions is None:
            self.get_logger().error("Failed to read leader positions")
            return
        self.offsets = [0.0] * len(self.EXPECTED_IDS)
        for i, joint_name in enumerate(self.JOINT_NAMES):
            self.get_logger().info(f"\nCalibrating offset for {joint_name}...")
            
            # Get current robot position for this joint
            robot_pos = self.get_robot_joint_position(i)
            
            # Apply current sign to leader position
            signed_leader_pos = leader_positions[i] * self.SIGN[i]
            
            # Calculate offset: signed_leader_pos + offset = robot_pos
            # offset = robot_pos - signed_leader_pos
            raw_offset = robot_pos - signed_leader_pos
            
            # Round to nearest pi/2
            offset_multiple = round(raw_offset / (math.pi/2))
            self.offsets[i] = offset_multiple * (math.pi/2)
            
            self.get_logger().info(f"{joint_name} robot: {robot_pos:.3f}, leader: {signed_leader_pos:.3f}")
            self.get_logger().info(f"{joint_name} raw offset: {raw_offset:.3f}, rounded offset: {self.offsets[i]:.3f}")
        
        self.get_logger().info(f"Offset calibration complete: {[f'{o:.3f}' for o in self.offsets]}")


    def read_raw_servo_positions(self):
        """Read raw servo positions without applying offsets (for calibration)."""
        if not self.EXPECTED_IDS:
            return None
            
        # Sync read present positions
        dxl_comm_result = self.groupSyncRead.txRxPacket()
        if dxl_comm_result != dxl.COMM_SUCCESS:
            self.get_logger().error(f"Communication error: {self.packetHandler.getTxRxResult(dxl_comm_result)}")
            return None
        
        # Initialize positions list
        positions = []
        
        # Get data from each servo
        for idx, dxl_id in enumerate(self.EXPECTED_IDS):
            try:
                # Get present position using correct API
                present_position = self.groupSyncRead.getData(dxl_id, self.ADDR_PRESENT_POSITION, 4)
                
                # Convert from XL330 units to radians (without offset)
                position_rad = self.xl330_to_radians(present_position)
                positions.append(position_rad)
                
            except Exception as e:
                self.get_logger().warn(f"Failed to get data from Dynamixel ID {dxl_id}: {e}")
                positions.append(0.0)
        
        return positions

    def map_servo_to_robot_gripper(self, servo_position):
        """Map servo gripper position to expected robot gripper position."""
        # Clamp servo position to valid range
        servo_clamped = max(self.SERVO_GRIPPER_CLOSE, min(self.SERVO_GRIPPER_OPEN, servo_position))
        
        # Calculate normalized position (0 = closed, 1 = open)
        servo_range = self.SERVO_GRIPPER_OPEN - self.SERVO_GRIPPER_CLOSE
        if servo_range <= 0:
            return self.ROBOT_GRIPPER_CLOSE
        
        normalized = (servo_clamped - self.SERVO_GRIPPER_CLOSE) / servo_range
        
        # Map to robot gripper range
        robot_target = self.ROBOT_GRIPPER_CLOSE + normalized * (self.ROBOT_GRIPPER_OPEN - self.ROBOT_GRIPPER_CLOSE)
        
        return robot_target

    def determine_gripper_command(self, servo_position):
        """Determine gripper command based on servo position and robot position."""
        if self.robot_gripper_position is None:
            return None  # No robot gripper state available
        
        # Map servo position to expected robot position
        target_robot_position = self.map_servo_to_robot_gripper(servo_position)
        
        # Calculate difference
        position_error = target_robot_position - self.robot_gripper_position
        
        # Determine command based on error
        if abs(position_error) <= self.gripper_tolerance:
            # Positions approximately match - send stop command
            cmd = 0
        elif position_error > 0:
            # Need to open gripper
            cmd = 350
        else:
            # Need to close gripper
            cmd = -350
        
        return cmd

    def control_gripper(self, servo_position):
        """Control robot gripper based on servo position."""
        cmd = self.determine_gripper_command(servo_position)
        
        if cmd is None:
            return  # No robot state available
        
        # Only send command if it's different from last command
        if cmd != self.last_gripper_cmd:
            msg = JointSingleCommand()
            msg.name = 'gripper'
            msg.cmd = float(cmd)
            
            self.joint_single_pub.publish(msg)
            self.last_gripper_cmd = cmd
            
            self.get_logger().info(f'Gripper command: {cmd} (servo: {servo_position:.3f}, robot: {self.robot_gripper_position:.3f}, target: {self.map_servo_to_robot_gripper(servo_position):.3f})')

    def test_gripper_mapping(self):
        """Test gripper mapping function."""
        self.get_logger().info("\n=== Testing Gripper Mapping ===")
        
        test_servo_positions = [
            self.SERVO_GRIPPER_CLOSE,    # Closed
            (self.SERVO_GRIPPER_CLOSE + self.SERVO_GRIPPER_OPEN) / 2,  # Half
            self.SERVO_GRIPPER_OPEN      # Open
        ]
        
        for servo_pos in test_servo_positions:
            robot_target = self.map_servo_to_robot_gripper(servo_pos)
            self.get_logger().info(f"Servo {servo_pos:.3f} -> Robot target {robot_target:.3f}")

    def run_calibration(self):
        """Run the calibration process."""
        self.get_logger().info("Starting calibration process...")

        self.set_trajectory_time(
            moving_time=0.05,  # Set desired moving time
            accel_time=0.05    # Set desired acceleration time
        )
        
        # Test gripper mapping
        self.test_gripper_mapping()
        
        # Calibrate offsets
        self.calibrate_offsets()
        
        self.get_logger().info("Calibration complete!")


def parse_offsets(offsets_text):
    if not offsets_text:
        return None
    values = json.loads(offsets_text)
    if len(values) != 6:
        raise ValueError("--leader_offsets must contain exactly 6 values")
    return [float(v) for v in values]


def main(args=None):
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--leader_offsets",
        default=None,
        help="JSON list of 6 leader offsets used before the first takeover sync.",
    )
    parser.add_argument("--sync_timeout", type=float, default=5.0)
    parser.add_argument("--sync_tolerance", type=float, default=0.08)
    parser.add_argument("--policy_pause_grace", type=float, default=0.2)
    parser.add_argument(
        "--legacy_calibration",
        action="store_true",
        help="Run the original interactive calibration before spinning.",
    )
    parsed, ros_args = parser.parse_known_args(args)

    rclpy.init(args=ros_args)

    joint_group_publisher = JointGroupPublisher(
        leader_offsets=parse_offsets(parsed.leader_offsets),
        sync_timeout=parsed.sync_timeout,
        sync_tolerance=parsed.sync_tolerance,
        policy_pause_grace=parsed.policy_pause_grace,
        enable_handoff_services=True,
    )

    if parsed.legacy_calibration:
        try:
            joint_group_publisher.run_calibration()
        except KeyboardInterrupt:
            joint_group_publisher.get_logger().info("Calibration interrupted")
            joint_group_publisher.destroy_node()
            rclpy.shutdown()
            return

    try:
        rclpy.spin(joint_group_publisher)
    except KeyboardInterrupt:
        joint_group_publisher.get_logger().info("Shutting down...")
    
    joint_group_publisher.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
