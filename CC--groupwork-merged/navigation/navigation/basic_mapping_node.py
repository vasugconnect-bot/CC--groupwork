#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry, OccupancyGrid
from geometry_msgs.msg import Pose
import numpy as np
import math

class BasicMappingNode(Node):
    def __init__(self):
        super().__init__('basic_mapping_node')
        
        # Map parameters
        self.map_resolution = 0.1  # meters per cell
        self.map_width = 200       # cells (20m)
        self.map_height = 200      # cells (20m)
        self.map_origin_x = -10.0  # meters
        self.map_origin_y = -10.0  # meters
        
        # Initialize map with unknown (-1)
        self.map_data = np.full((self.map_height, self.map_width), -1, dtype=np.int8)
        
        # Track visited cells
        self.visited_radius = 5  # cells around robot marked as free
        
        # Subscribe to ground truth odometry
        self.odom_sub = self.create_subscription(
            Odometry,
            '/atlas/odom_ground_truth',
            self.odom_callback,
            10
        )
        
        # Publish occupancy grid
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', 10)
        
        # Timer to publish map periodically
        self.map_timer = self.create_timer(1.0, self.publish_map)
        
        self.get_logger().info('Basic Mapping Node started')
        self.get_logger().info(f'Map: {self.map_width}x{self.map_height} cells, resolution={self.map_resolution}m')
    
    def world_to_map(self, wx, wy):
        """Convert world coordinates to map cell indices"""
        mx = int((wx - self.map_origin_x) / self.map_resolution)
        my = int((wy - self.map_origin_y) / self.map_resolution)
        return mx, my
    
    def odom_callback(self, msg):
        """Mark cells around robot position as free space"""
        wx = msg.pose.pose.position.x
        wy = msg.pose.pose.position.y
        
        mx, my = self.world_to_map(wx, wy)
        
        # Mark cells in radius around robot as free (0)
        for dx in range(-self.visited_radius, self.visited_radius + 1):
            for dy in range(-self.visited_radius, self.visited_radius + 1):
                nx, ny = mx + dx, my + dy
                if 0 <= nx < self.map_width and 0 <= ny < self.map_height:
                    if dx*dx + dy*dy <= self.visited_radius * self.visited_radius:
                        self.map_data[ny][nx] = 0  # free space
    
    def publish_map(self):
        """Publish the occupancy grid"""
        msg = OccupancyGrid()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'odom'
        
        msg.info.resolution = self.map_resolution
        msg.info.width = self.map_width
        msg.info.height = self.map_height
        msg.info.origin.position.x = self.map_origin_x
        msg.info.origin.position.y = self.map_origin_y
        msg.info.origin.position.z = 0.0
        
        # Flatten and convert to list
        msg.data = self.map_data.flatten().tolist()
        
        self.map_pub.publish(msg)

def main(args=None):
    rclpy.init(args=args)
    node = BasicMappingNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
