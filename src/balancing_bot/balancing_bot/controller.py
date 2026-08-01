#!/usr/bin/env python3
"""
Self-Balancing Robot PID Controller for Webots (ROS 2 Humble + webots_ros2_driver).

Based on sezan92/self_balancing_robot PID approach.
Reads IMU pitch, computes PID correction, drives both wheel motors.
Subscribes to cmd_vel to allow driving the robot.

PID gains are exposed as ROS2 parameters so you can live-tune them:
  ros2 param set /balancer/balancer Kp 100.0
  ros2 param set /balancer/balancer Ki 1.0
  ros2 param set /balancer/balancer Kd 5.0
  ros2 param set /balancer/balancer target_pitch 0.0
"""
import rclpy
import math
from std_msgs.msg import Float64
from geometry_msgs.msg import Twist


class BalancerController:
    def init(self, webots_node, properties):
        self.robot = webots_node.robot
        self.timestep = int(self.robot.getBasicTimeStep())

        rclpy.init(args=None)
        self.node = rclpy.create_node('balancer_controller', namespace='balancer')

        self.node.get_logger().info("=== Self-Balancing Bot Controller ===")
        self.node.get_logger().info("Initializing motors and sensors...")

        # ---------- Motors ----------
        self.left_motor = self.robot.getDevice('Left_wheel_Joint')
        self.right_motor = self.robot.getDevice('Right_wheel_Joint')

        if self.left_motor and self.right_motor:
            self.left_motor.setPosition(float('inf'))
            self.right_motor.setPosition(float('inf'))
            self.left_motor.setVelocity(0.0)
            self.right_motor.setVelocity(0.0)
            self.node.get_logger().info("Motors initialized.")
        else:
            self.node.get_logger().error("Failed to find motors!")

        # ---------- IMU ----------
        self.imu = self.robot.getDevice('imu_link')
        if self.imu:
            self.imu.enable(self.timestep)
            self.node.get_logger().info("IMU initialized.")
        else:
            self.node.get_logger().error("Failed to find IMU!")

        # ---------- Webots Keyboard ----------
        self.keyboard = self.robot.getKeyboard()
        if self.keyboard:
            self.keyboard.enable(self.timestep)
            self.node.get_logger().info("Webots Keyboard plugin initialized.")

        # ---------- cmd_vel Subscriber ----------
        self.target_speed = 0.0
        self.target_yaw_rate = 0.0
        self.cmd_sub = self.node.create_subscription(
            Twist,
            '/cmd_vel',
            self.cmd_vel_callback,
            10
        )

        # ---------- PID Parameters (live-tunable via ros2 param set) ----------
        self.node.get_logger().info(f"Custom properties loaded from URDF: {properties}")
        kp_default = float(properties.get('Kp', 180.0))
        ki_default = float(properties.get('Ki', 8.0))
        kd_default = float(properties.get('Kd', 15.0))
        max_vel_default = float(properties.get('max_velocity', 30.0))

        self.node.declare_parameter('Kp', kp_default)
        self.node.declare_parameter('Ki', ki_default)
        self.node.declare_parameter('Kd', kd_default)
        self.node.declare_parameter('target_pitch', 0.0)
        self.node.declare_parameter('max_velocity', max_vel_default)
        self.node.declare_parameter('integral_clamp', 10.0)

        # PID state
        self.prev_error = 0.0
        self.integral = 0.0

        # ---------- Diagnostic Publishers ----------
        self.pub_pitch = self.node.create_publisher(Float64, 'pitch', 10)
        self.pub_output = self.node.create_publisher(Float64, 'pid_output', 10)

        # ---------- Pokémon Battle Mode State ----------
        # Health ranges from 0.0 to 100.0. Falls if pitch tilts too far or if random attacks trigger.
        self.health = 100.0
        self.max_health = 100.0
        self.active_move = "None"
        self.move_timer = 0.0
        self.stiff_pid_active = False

        self.pub_health = self.node.create_publisher(Float64, 'battle_health', 10)

        # Attack settings
        self.attack_cooldown = 0
        self.attack_warning_timer = 0
        self.attack_active = False
        self.attack_force = 0.0

        # Subscribe to battle move calls
        self.move_sub = self.node.create_subscription(
            Twist, # We reuse Twist: linear.x triggers Move ID, angular.z sets attributes
            '/balancer/battle_move',
            self.battle_move_callback,
            10
        )

        self.node.get_logger().info(f"PID initialized: Kp={kp_default}, Ki={ki_default}, Kd={kd_default}")
        self.node.get_logger().info("=== Pokémon Battle Mode Enabled ===")
        self.node.get_logger().info("=== Controller Ready ===")

    def battle_move_callback(self, msg):
        move_id = int(msg.linear.x)
        if move_id == 1: # Swift
            self.active_move = "Swift"
            self.move_timer = 3.0 # lasts 3 seconds
            self.node.get_logger().info("⚡ Pikachu used SWIFT! Speed boost active!")
        elif move_id == 2: # Iron Defense
            self.active_move = "Iron Defense"
            self.move_timer = 5.0 # lasts 5 seconds
            self.stiff_pid_active = True
            self.node.get_logger().info("🛡️ Pikachu used IRON DEFENSE! Stiff PID active!")
        elif move_id == 3: # Heal
            self.health = min(100.0, self.health + 30.0)
            self.active_move = "Heal"
            self.move_timer = 2.0
            self.node.get_logger().info("🍎 Pikachu ate a BERRY! Restored 30 HP!")

    def cmd_vel_callback(self, msg):
        self.node.get_logger().info(f"Received cmd_vel: linear.x={msg.linear.x}, angular.z={msg.angular.z}")
        self.target_speed = msg.linear.x
        self.target_yaw_rate = msg.angular.z

    def step(self):
        rclpy.spin_once(self.node, timeout_sec=0)

        if not self.imu or not self.left_motor or not self.right_motor:
            return

        # Read Keyboard inputs directly from Webots
        # Webots keys: UP=315, DOWN=317, LEFT=314, RIGHT=316
        key = self.keyboard.getKey() if self.keyboard else -1
        
        # Initialize local speed offsets for keyboard
        key_speed = 0.0
        key_yaw = 0.0
        if key == 315:  # UP
            key_speed = 1.5
        elif key == 317:  # DOWN
            key_speed = -1.5
        elif key == 314:  # LEFT
            key_yaw = 1.2
        elif key == 316:  # RIGHT
            key_yaw = -1.2

        # Combine both webpage (target_speed) and keyboard (key_speed) commands
        current_target_speed = self.target_speed + key_speed
        current_target_yaw = self.target_yaw_rate + key_yaw


        # ---------- Read PID params (allows live tuning) ----------
        kp = self.node.get_parameter('Kp').get_parameter_value().double_value
        ki = self.node.get_parameter('Ki').get_parameter_value().double_value
        kd = self.node.get_parameter('Kd').get_parameter_value().double_value
        target_pitch = self.node.get_parameter('target_pitch').get_parameter_value().double_value
        max_vel = self.node.get_parameter('max_velocity').get_parameter_value().double_value
        integral_clamp = self.node.get_parameter('integral_clamp').get_parameter_value().double_value

        # ---------- Read IMU ----------
        rpy = self.imu.getRollPitchYaw()
        pitch = rpy[1]

        # ---------- PID Calculation ----------
        dt = self.timestep / 1000.0
        if dt <= 0:
            return

        # ---------- Pokémon Battle Mode Logic ----------
        # Update move timers
        if self.move_timer > 0.0:
            self.move_timer -= dt
            if self.move_timer <= 0.0:
                self.move_timer = 0.0
                self.active_move = "None"
                self.stiff_pid_active = False

        # Apply Iron Defense parameter boosts
        if self.stiff_pid_active:
            kp = kp * 1.8  # Increase stiffness to resist impacts
            kd = kd * 1.5

        # Speed booster for Swift
        current_target_speed = self.target_speed
        if self.active_move == "Swift":
            current_target_speed *= 1.8

        # --- Attack Simulation (Wild Attacks) ---
        # Generate random attacks pushing the robot
        self.attack_cooldown -= 1
        if self.attack_cooldown <= 0:
            import random
            # Set cooldown for next attack (between 10 and 20 seconds equivalent in steps)
            self.attack_cooldown = int(random.uniform(10.0, 20.0) / dt)
            self.attack_warning_timer = int(2.0 / dt)  # warning phase (2s)
            self.node.get_logger().info("⚠️ Warning! A wild Pokémon is preparing an attack!")

        if self.attack_warning_timer > 0:
            self.attack_warning_timer -= 1
            if self.attack_warning_timer == 0:
                # Fire impact force!
                import random
                self.attack_force = random.choice([-8.0, 8.0])
                self.attack_active = True
                self.node.get_logger().warn(f"💥 IMPACT! Wild Pokémon hit you with {abs(self.attack_force)} force!")

        # --- Health Monitoring ---
        # Reduce health if tilted too far (falling)
        # pitch values above 0.3 rad indicate leaning heavily. Above 0.8 is fallen.
        abs_pitch = abs(pitch)
        if abs_pitch > 0.35:
            # Gradually lose health as it struggles
            self.health = max(0.0, self.health - (15.0 * dt))
        if abs_pitch > 0.8:
            # Fast health drain when flat on ground
            self.health = max(0.0, self.health - (50.0 * dt))

        # Restore health slightly when perfectly balanced
        if abs_pitch < 0.05 and self.health > 0.0:
            self.health = min(100.0, self.health + (2.0 * dt))

        # ---------- PID Calculation ----------
        error = target_pitch - pitch

        # Proportional
        p_term = kp * error

        # Integral with anti-windup
        self.integral += error * dt
        self.integral = max(-integral_clamp, min(integral_clamp, self.integral))
        i_term = ki * self.integral

        # Derivative
        derivative = (error - self.prev_error) / dt
        self.prev_error = error
        d_term = kd * derivative

        # Total balancing velocity output
        balance_output = p_term + i_term + d_term

        # Inject attack force impact directly to motor offsets if active
        if self.attack_active:
            balance_output += self.attack_force
            self.attack_active = False # consumed

        # Add linear drive command and yaw differential command
        # Driving forward adds direct offset speed to both wheels, yaw differentials rotate
        # Revert balancing output sign direction to correct the falling movement
        left_output = -balance_output - current_target_speed - (current_target_yaw * 2.0)
        right_output = -balance_output - current_target_speed + (current_target_yaw * 2.0)

        # Clamp outputs
        left_output = max(-max_vel, min(max_vel, left_output))
        right_output = max(-max_vel, min(max_vel, right_output))

        # ---------- Drive Motors ----------
        self.left_motor.setVelocity(left_output)
        self.right_motor.setVelocity(right_output)

        # ---------- Publish Diagnostics ----------
        pitch_msg = Float64()
        pitch_msg.data = pitch
        self.pub_pitch.publish(pitch_msg)

        output_msg = Float64()
        output_msg.data = balance_output
        self.pub_output.publish(output_msg)

        # Publish Battle Health
        health_msg = Float64()
        health_msg.data = float(self.health)
        self.pub_health.publish(health_msg)
