import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
import subprocess
import os

class StraightDriver(Node):
    def __init__(self):
        super().__init__('straight_driver_node')
        
        # Velocity command publisher
        self.cmd_pub = self.create_publisher(Twist, '/akiba_1/cmd_vel', 10)
        
        # Parameters
        self.linear_speed = 0.2  # m/s
        self.drive_duration = 20.0  # 20 seconds
        
        # State variables
        self.start_time = None
        self.map_saved = False
        self.driving_complete = False
        
        # Map save directory
        self.map_dir = os.path.expanduser("~/haritalar")
        if not os.path.exists(self.map_dir):
            os.makedirs(self.map_dir)
            self.get_logger().info(f"Map directory created: {self.map_dir}")
        
        # Timer: 10Hz
        self.timer = self.create_timer(0.1, self.control_loop)
        
        self.get_logger().info(f"Straight drive started! Driving at {self.linear_speed} m/s for {self.drive_duration} seconds.")
    
    def save_map(self):
        """Saves the map with SLAM Toolbox"""
        try:
            # Full file path
            map_path = os.path.join(self.map_dir, "straight_drive_map")
            
            self.get_logger().info(f"Saving map: {map_path}")
            
            # slam_toolbox's serialize_map service
            result = subprocess.run(
                [
                    'ros2', 'service', 'call',
                    '/slam_toolbox/serialize_map',
                    'slam_toolbox/srv/SerializePoseGraph',
                    f"{{filename: '{map_path}'}}"
                ],
                capture_output=True,
                text=True,
                timeout=10
            )
            
            # Log the service response
            if result.stdout:
                self.get_logger().info(f"Service response: {result.stdout.strip()}")
            
            if result.returncode == 0:
                self.get_logger().info(f"✓ Map saved successfully!")
                self.get_logger().info(f"   📁 Location: {self.map_dir}")
                self.get_logger().info(f"   📄 File: straight_drive_map.posegraph")
                self.get_logger().info(f"   📄 File: straight_drive_map.data")
                self.map_saved = True
                
                # Check whether the files exist
                posegraph_exists = os.path.exists(f"{map_path}.posegraph")
                data_exists = os.path.exists(f"{map_path}.data")
                
                if posegraph_exists:
                    size = os.path.getsize(f"{map_path}.posegraph")
                    self.get_logger().info(f"   ✓ .posegraph file created ({size} bytes)")
                else:
                    self.get_logger().warn("   ⚠ .posegraph file not found")
                    
                if data_exists:
                    size = os.path.getsize(f"{map_path}.data")
                    self.get_logger().info(f"   ✓ .data file created ({size} bytes)")
                else:
                    self.get_logger().warn("   ⚠ .data file not found")
            else:
                self.get_logger().error(f"❌ Could not save the map!")
                self.get_logger().error(f"Error code: {result.returncode}")
                if result.stderr:
                    self.get_logger().error(f"Error message: {result.stderr.strip()}")
                
        except subprocess.TimeoutExpired:
            self.get_logger().error("❌ Map saving timed out!")
        except Exception as e:
            self.get_logger().error(f"❌ Map saving error: {str(e)}")
    
    def control_loop(self):
        cmd = Twist()
        
        # Record the start time on the first call
        if self.start_time is None:
            self.start_time = self.get_clock().now()
            self.get_logger().info("🚀 Straight drive started!")
        
        # Compute the elapsed time
        current_time = self.get_clock().now()
        elapsed_time = (current_time - self.start_time).nanoseconds / 1e9
        
        # Drive straight for 20 seconds
        if elapsed_time < self.drive_duration:
            cmd.linear.x = self.linear_speed
            cmd.angular.z = 0.0
            
            # Report once per second
            if int(elapsed_time) != int(elapsed_time - 0.1):
                remaining = self.drive_duration - elapsed_time
                self.get_logger().info(f"🏃 Driving... Time left: {remaining:.1f} seconds")
        
        # 20 seconds are up
        elif not self.driving_complete:
            self.get_logger().info(f"✓ {self.drive_duration} seconds completed! Robot stopping...")
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.cmd_pub.publish(cmd)
            self.driving_complete = True
            
        # Save the map
        elif self.driving_complete and not self.map_saved:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.save_map()
        
        # Everything is done
        elif self.map_saved:
            cmd.linear.x = 0.0
            cmd.angular.z = 0.0
            self.get_logger().info("✅ Task completed!")
            self.get_logger().info(f"📂 Map location: {self.map_dir}")
            self.cmd_pub.publish(cmd)
            self.timer.cancel()
            return
        
        # Publish the command
        self.cmd_pub.publish(cmd)

def main(args=None):
    rclpy.init(args=args)
    node = StraightDriver()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("⚠ Stopped by the user...")
    finally:
        # Stop the robot safely
        stop_cmd = Twist()
        node.cmd_pub.publish(stop_cmd)
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
