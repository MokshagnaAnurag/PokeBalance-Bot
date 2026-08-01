#!/usr/bin/env python3
"""
Self-Balancing Robot PID Controller for Gazebo/Ignition (ROS 2 Humble).

Subscribes to /balancer/imu, publishes /balancer/cmd_vel.
PID gains are exposed as ROS2 parameters for live tuning:
  ros2 param set /balancer_pid_node Kp 100.0
  ros2 param set /balancer_pid_node Ki 1.0
  ros2 param set /balancer_pid_node Kd 5.0

Also publishes diagnostics:
  /balancer/pitch       -> Float64
  /balancer/pid_output  -> Float64
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Twist
from std_msgs.msg import Float64
import math


def quaternion_to_euler(x, y, z, w):
    """Convert quaternion to Euler angles (roll, pitch, yaw)."""
    # Roll (x-axis rotation)
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    # Pitch (y-axis rotation)
    sinp = 2.0 * (w * y - z * x)
    if abs(sinp) >= 1:
        pitch = math.copysign(math.pi / 2, sinp)
    else:
        pitch = math.asin(sinp)

    # Yaw (z-axis rotation)
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return roll, pitch, yaw


class BalancerPIDNode(Node):
    def __init__(self):
        super().__init__('balancer_pid_node')

        # Declare tunable PID parameters (defaults set to 100.0, 1.0, 5.0)
        self.declare_parameter('Kp', 100.0)
        self.declare_parameter('Ki', 1.0)
        self.declare_parameter('Kd', 5.0)
        self.declare_parameter('target_pitch', 0.0)
        self.declare_parameter('max_velocity', 25.0)
        self.declare_parameter('integral_clamp', 10.0)
        self.declare_parameter('control_rate', 100.0)  # Hz

        # PID state
        self.prev_error = 0.0
        self.integral = 0.0
        self.current_pitch = 0.0
        self.imu_received = False

        # Publishers
        self.cmd_pub = self.create_publisher(Twist, '/balancer/cmd_vel', 10)
        self.pitch_pub = self.create_publisher(Float64, '/balancer/pitch', 10)
        self.output_pub = self.create_publisher(Float64, '/balancer/pid_output', 10)

        # IMU subscriber
        self.imu_sub = self.create_subscription(
            Imu, '/balancer/imu', self.imu_callback, 10)

        # Control loop timer
        rate = self.get_parameter('control_rate').get_parameter_value().double_value
        self.timer = self.create_timer(1.0 / rate, self.control_loop)

        self.get_logger().info("=== Gazebo Self-Balancing PID Controller ===")
        self.get_logger().info("  Subscribing to: /balancer/imu")
        self.get_logger().info("  Publishing to:  /balancer/cmd_vel")
        self.get_logger().info("  PID Kp=100.0, Ki=1.0, Kd=5.0")
        self.get_logger().info("  Tune: ros2 param set /balancer_pid_node Kp <value>")
        self.get_logger().info("=== Waiting for IMU data... ===")

    def imu_callback(self, msg):
        """Extract pitch from IMU quaternion."""
        q = msg.orientation
        _, pitch, _ = quaternion_to_euler(q.x, q.y, q.z, q.w)
        self.current_pitch = pitch
        if not self.imu_received:
            self.imu_received = True
            self.get_logger().info("IMU data received! PID control active.")

    def control_loop(self):
        """Run PID control at fixed rate."""
        if not self.imu_received:
            return

        # Read tunable parameters
        kp = self.get_parameter('Kp').get_parameter_value().double_value
        ki = self.get_parameter('Ki').get_parameter_value().double_value
        kd = self.get_parameter('Kd').get_parameter_value().double_value
        target = self.get_parameter('target_pitch').get_parameter_value().double_value
        max_vel = self.get_parameter('max_velocity').get_parameter_value().double_value
        i_clamp = self.get_parameter('integral_clamp').get_parameter_value().double_value
        rate = self.get_parameter('control_rate').get_parameter_value().double_value

        dt = 1.0 / rate
        pitch = self.current_pitch

        # PID
        error = target - pitch

        # P
        p_term = kp * error

        # I (with anti-windup)
        self.integral += error * dt
        self.integral = max(-i_clamp, min(i_clamp, self.integral))
        i_term = ki * self.integral

        # D
        derivative = (error - self.prev_error) / dt
        self.prev_error = error
        d_term = kd * derivative

        output = p_term + i_term + d_term
        output = max(-max_vel, min(max_vel, output))

        # Publish cmd_vel
        twist = Twist()
        twist.linear.x = -output  # Negative: pitch forward → drive forward
        twist.angular.z = 0.0
        self.cmd_pub.publish(twist)

        # Publish diagnostics
        pitch_msg = Float64()
        pitch_msg.data = pitch
        self.pitch_pub.publish(pitch_msg)

        out_msg = Float64()
        out_msg.data = output
        self.output_pub.publish(out_msg)


def main(args=None):
    rclpy.init(args=args)
    node = BalancerPIDNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
