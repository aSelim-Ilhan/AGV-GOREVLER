import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
import math

class OdomAvoider(Node):
    def __init__(self):
        super().__init__('odom_avoider_node')

        # --- Topic settings ---
        # Send velocity commands to the robot
        self.cmd_pub = self.create_publisher(Twist, '/akiba_1/cmd_vel', 10)
        
        # Lidar data
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        
        # ODOMETRY DATA
        # Listen to the topic published by mps_to_odom.py
        self.odom_sub = self.create_subscription(Odometry, '/wheel_odom', self.odom_callback, 10)

        # Variables
        self.current_yaw = 0.0
        self.start_yaw = 0.0
        self.target_angle = 90.0  # turn 90 degrees
        self.state = "FORWARD" 
        
        self.obstacle_distance = 10.0
        self.wait_start_time = None # Stores when the wait started
        
        # Timer: 10 Hz (loop runs 10 times per second)
        self.timer = self.create_timer(0.1, self.control_loop)
        
        self.get_logger().info("Odom (wheel) based obstacle avoidance started!")

    def odom_callback(self, msg):
        """
        Processes the /wheel_odom data coming from mps_to_odom.py.
        Converts quaternion -> Euler (yaw).
        """
        q = msg.pose.pose.orientation
        
        # Quaternion to Euler (yaw) conversion
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        yaw_rad = math.atan2(siny_cosp, cosy_cosp)
        
        # Convert radians to degrees
        self.current_yaw = math.degrees(yaw_rad)

    def scan_callback(self, msg):
        """Computes the distance straight ahead from the lidar data"""
        # Take the distance from the angles directly ahead
        mid_i = len(msg.ranges) // 2
        
        # Check a thin 10-degree slice straight ahead
        ranges = msg.ranges[mid_i-10 : mid_i+10]
        
        # Keep only valid readings (between 0.05 m and 10 m)
        valid = [r for r in ranges if 0.05 < r < 10.0]
        
        if valid:
            self.obstacle_distance = sum(valid) / len(valid)
        else:
            self.obstacle_distance = 10.0

    def normalize_angle(self, angle):
        """Wraps the angle to the range -180 to +180"""
        while angle > 180: angle -= 360
        while angle < -180: angle += 360 
        return angle

    def control_loop(self):
        cmd = Twist()

        # --- STATE 1: DRIVE STRAIGHT ---
        if self.state == "FORWARD":
            if self.obstacle_distance < 0.5: # Stop 0.5 m before the obstacle
                self.get_logger().warn(f"Obstacle detected ({self.obstacle_distance:.2f}m)! Stopping...")
                self.state = "WAIT"
                self.wait_start_time = self.get_clock().now() # Start the timer
                cmd.linear.x = 0.0
            else:
                cmd.linear.x = 0.2
                cmd.angular.z = 0.0

        # --- STATE 2: WAIT (5 SECONDS) ---
        elif self.state == "WAIT":
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            
            # Compute the elapsed time
            current_time = self.get_clock().now()
            elapsed_time = (current_time - self.wait_start_time).nanoseconds / 1e9 
            
            if elapsed_time >= 5.0:
                self.get_logger().info("5 seconds passed. Checking whether the obstacle is still there...")
                self.state = "CHECK_OBSTACLE"

        # --- STATE 3: OBSTACLE CHECK ---
        elif self.state == "CHECK_OBSTACLE":
            cmd.linear.x = 0.0
            
            if self.obstacle_distance > 1.0:
                # The obstacle is gone!
                self.get_logger().info("Obstacle cleared! Continuing.")
                self.state = "FORWARD"
            else:
                # The obstacle is still there!
                self.get_logger().warn("Obstacle still there! Turning right.")
                self.start_yaw = self.current_yaw # Use the current angle as the reference
                self.state = "TURN_RIGHT"

        # --- STATE 4: TURN RIGHT (USING ODOMETRY) ---
        elif self.state == "TURN_RIGHT":
            # Compute how far we have turned (normalized difference)
            diff = self.normalize_angle(self.current_yaw - self.start_yaw)
            turned_amount = abs(diff)
            
            if turned_amount >= self.target_angle:
                self.get_logger().info("90-degree right turn completed! Waiting 3 seconds...")
                # CHANGED HERE: instead of going FORWARD right away, switch to a new wait state.
                self.state = "WAIT_AFTER_TURN"
                self.wait_start_time = self.get_clock().now() # Start a new timer
                
                cmd.angular.z = 0.0
                cmd.linear.x = 0.0
            else:
                cmd.linear.x = 0.0
                # NEGATIVE ANGULAR VELOCITY FOR A RIGHT TURN
                cmd.angular.z = -0.3 

        # --- STATE 5: WAIT AFTER THE TURN (NEWLY ADDED) ---
        elif self.state == "WAIT_AFTER_TURN":
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0

            # Compute the elapsed time
            current_time = self.get_clock().now()
            elapsed_time = (current_time - self.wait_start_time).nanoseconds / 1e9

            if elapsed_time >= 3.0:
                self.get_logger().info("3-second wait after the turn is over. Continuing.")
                self.state = "FORWARD"

        # Publish the message
        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = OdomAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Stopping...")
    finally:
        # Leave the robot in a safe state when stopping
        stop_cmd = Twist()
        node.cmd_pub.publish(stop_cmd)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
