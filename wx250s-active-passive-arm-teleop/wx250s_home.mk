SHELL := /bin/bash


home: _slow_speed _home _fast_speed
sleep: _slow_speed _sleep _fast_speed

_home: 
	ros2 topic pub -1 /wx250s/commands/joint_group interbotix_xs_msgs/msg/JointGroupCommand '{"name":"arm", "cmd":[0,0,0,0,0,0]}'

_sleep:
	ros2 topic pub -1 /wx250s/commands/joint_group interbotix_xs_msgs/msg/JointGroupCommand '{"name":"arm", "cmd":[0,-1.85,1.6,0,0.7,0]}'

_slow_speed:
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"group", "name":"all", "reg":"Profile_Velocity", "value": 2000}'
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"group", "name":"all", "reg":"Profile_Acceleration", "value": 500}'
_fast_speed:
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"group", "name":"all", "reg":"Profile_Velocity", "value": 10}'
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"group", "name":"all", "reg":"Profile_Acceleration", "value": 10}'
joint_states:
	ros2 topic echo /wx250s/joint_states

_set_spring_mode:
	@echo "Configuring all WX250S motors for stable spring behavior..."
	# Set to Current-based Position Control Mode (Operating Mode = 5)
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"group", "name":"all", "reg":"Operating_Mode", "value": 5}'
	
	# Waist motor - minimal load, very soft spring
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"waist", "reg":"Current_Limit", "value": 2000}'
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"waist", "reg":"Position_P_Gain", "value": 15}'
	
	# Shoulder motor - high current limit but very low P gain to avoid oscillation
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"shoulder", "reg":"Current_Limit", "value": 2000}'
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"shoulder", "reg":"Position_P_Gain", "value": 25}'
	
	# Elbow motor - high current limit but low P gain
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"elbow", "reg":"Current_Limit", "value": 2000}'
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"elbow", "reg":"Position_P_Gain", "value": 20}'
	
	# Forearm roll motor - medium current limit, low P gain
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"forearm_roll", "reg":"Current_Limit", "value": 2000}'
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"forearm_roll", "reg":"Position_P_Gain", "value": 15}'
	
	# Wrist angle motor - moderate current limit, very low P gain
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"wrist_angle", "reg":"Current_Limit", "value": 400}'
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"wrist_angle", "reg":"Position_P_Gain", "value": 10}'
	
	# Wrist rotate motor - low current limit, very low P gain
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"wrist_rotate", "reg":"Current_Limit", "value": 300}'
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"wrist_rotate", "reg":"Position_P_Gain", "value": 10}'
	
	# Set all motors to zero I gain and moderate D gain for stability
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"group", "name":"all", "reg":"Position_I_Gain", "value": 0}'
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"group", "name":"all", "reg":"Position_D_Gain", "value": 20}'
	
	@echo "WX250S spring mode: All 6 joints configured for stable compliant behavior"

_set_gravity_compensation:
	@echo "Setting up gravity compensation mode..."
	# First, go to home pose in normal position control mode
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"group", "name":"all", "reg":"Operating_Mode", "value": 3}'
	ros2 topic pub -1 /wx250s/commands/joint_group interbotix_xs_msgs/msg/JointGroupCommand '{"name":"arm", "cmd":[0,0,0,0,0,0]}'
	
	@echo "Waiting for robot to reach home position..."
	sleep 3
	
	# Read current from each motor and store values
	@echo "Reading current values for gravity compensation..."
	@waist_current=$$(ros2 service call /wx250s/get_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"waist", "reg":"Present_Current"}' | grep -o 'value: [-0-9]*' | head -1 | cut -d' ' -f2); \
	if [ -z "$$waist_current" ]; then waist_current=0; fi; \
	shoulder_current=$$(ros2 service call /wx250s/get_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"shoulder", "reg":"Present_Current"}' | grep -o 'value: [-0-9]*' | head -1 | cut -d' ' -f2); \
	if [ -z "$$shoulder_current" ]; then shoulder_current=0; fi; \
	elbow_current=$$(ros2 service call /wx250s/get_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"elbow", "reg":"Present_Current"}' | grep -o 'value: [-0-9]*' | head -1 | cut -d' ' -f2); \
	if [ -z "$$elbow_current" ]; then elbow_current=0; fi; \
	forearm_current=$$(ros2 service call /wx250s/get_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"forearm_roll", "reg":"Present_Current"}' | grep -o 'value: [-0-9]*' | head -1 | cut -d' ' -f2); \
	if [ -z "$$forearm_current" ]; then forearm_current=0; fi; \
	wrist_angle_current=$$(ros2 service call /wx250s/get_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"wrist_angle", "reg":"Present_Current"}' | grep -o 'value: [-0-9]*' | head -1 | cut -d' ' -f2); \
	if [ -z "$$wrist_angle_current" ]; then wrist_angle_current=0; fi; \
	wrist_rotate_current=$$(ros2 service call /wx250s/get_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"wrist_rotate", "reg":"Present_Current"}' | grep -o 'value: [-0-9]*' | head -1 | cut -d' ' -f2); \
	if [ -z "$$wrist_rotate_current" ]; then wrist_rotate_current=0; fi; \
	echo "Current readings - Waist: $$waist_current, Shoulder: $$shoulder_current, Elbow: $$elbow_current, Forearm: $$forearm_current, Wrist_angle: $$wrist_angle_current, Wrist_rotate: $$wrist_rotate_current"; \
	\
	echo "Switching to Current Control Mode (Mode 0) with gravity compensation currents..."; \
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"group", "name":"all", "reg":"Operating_Mode", "value": 0}'; \
	\
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues "{\"cmd_type\":\"single\", \"name\":\"waist\", \"reg\":\"Goal_Current\", \"value\": $$waist_current}"; \
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues "{\"cmd_type\":\"single\", \"name\":\"shoulder\", \"reg\":\"Goal_Current\", \"value\": $$shoulder_current}"; \
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues "{\"cmd_type\":\"single\", \"name\":\"elbow\", \"reg\":\"Goal_Current\", \"value\": $$elbow_current}"; \
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues "{\"cmd_type\":\"single\", \"name\":\"forearm_roll\", \"reg\":\"Goal_Current\", \"value\": $$forearm_current}"; \
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues "{\"cmd_type\":\"single\", \"name\":\"wrist_angle\", \"reg\":\"Goal_Current\", \"value\": $$wrist_angle_current}"; \
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues "{\"cmd_type\":\"single\", \"name\":\"wrist_rotate\", \"reg\":\"Goal_Current\", \"value\": $$wrist_rotate_current}"
	
	@echo "Gravity compensation mode active - motors providing exact current to counteract gravity"

_debug_current_reading:
	@echo "Debug: Testing current reading for shoulder motor..."
	@ros2 service call /wx250s/get_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"single", "name":"shoulder", "reg":"Present_Current"}' 
	@echo "If the above shows an empty response or error, Present_Current might not be available"

_home_gravity_comp: _set_gravity_compensation

_set_normal_mode:
	@echo "Restoring normal position control mode..."
	# Set back to Position Control Mode (Operating Mode = 3)
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"group", "name":"all", "reg":"Operating_Mode", "value": 3}'
	# Restore default current limit
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"group", "name":"all", "reg":"Current_Limit", "value": 1750}'
	# Restore default Position P Gain
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"group", "name":"all", "reg":"Position_P_Gain", "value": 400}'
	# Restore default Position D Gain  
	ros2 service call /wx250s/set_motor_registers interbotix_xs_msgs/srv/RegisterValues '{"cmd_type":"group", "name":"all", "reg":"Position_D_Gain", "value": 0}'
	@echo "Normal mode restored"