#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from yolo_msgs.msg import DetectionArray
import math
import csv
import os

class GoalDetectionNode(Node):
    def __init__(self):
        super().__init__('goal_logic')
        
        # Parameters
        self.declare_parameter('camera_fov_h', 1.2113)
        self.declare_parameter('image_width', 640)
        self.declare_parameter('estimated_depth', 1.5)
        self.declare_parameter('conf_threshold', 0.5)
        
        self.fov_h = self.get_parameter('camera_fov_h').value
        self.img_w = self.get_parameter('image_width').value
        self.depth = self.get_parameter('estimated_depth').value
        self.conf_limit = self.get_parameter('conf_threshold').value

        # State of Robot 
        self.robot_x, self.robot_y, self.robot_yaw = 0.0, 0.0, 0.0
        
        # Memory to avoid spamming the same spot
        self.detected_landmarks = {}

        # Landmark counts
        self.landmark_counts = {}

        # Subscriptions
        self.odom_sub = self.create_subscription(
            Odometry, '/atlas/odom_ground_truth', self.odom_cb, 10)
        self.yolo_sub = self.create_subscription(
            DetectionArray, '/yolo/detections', self.yolo_cb, 10)

        # Publisher
        self.goal_pub = self.create_publisher(PoseStamped, '/detected_goal', 10)
        
        self.get_logger().info('Goal Logic: Multi-Object Mode Active (No class filter)')

    def odom_cb(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        # Basic Yaw calculation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny_cosp, cosy_cosp)

    def yolo_cb(self, msg):
        for det in msg.detections:
            label = det.class_name
            conf = det.score

            if conf < self.conf_limit:
                continue

            bbox_x = det.bbox.center.position.x
            angle_offset = ((bbox_x / self.img_w) - 0.5) * self.fov_h
            bearing = self.robot_yaw + angle_offset
            gx = self.robot_x + self.depth * math.cos(bearing)
            gy = self.robot_y + self.depth * math.sin(bearing)

            if label in self.detected_landmarks:
                px, py = self.detected_landmarks[label]
                dist_to_prev = math.sqrt((gx - px)**2 + (gy - py)**2)
                if dist_to_prev < 1.5:  # 1.5m buffer to prevent arrow spamming
                    continue

            self.detected_landmarks[label] = (gx, gy)
            self.landmark_counts[label] = self.landmark_counts.get(label, 0) + 1
            
            goal_msg = PoseStamped()
            goal_msg.header.stamp = self.get_clock().now().to_msg()
            goal_msg.header.frame_id = 'odom'
            goal_msg.pose.position.x = gx
            goal_msg.pose.position.y = gy
            goal_msg.pose.orientation.w = 1.0
            
            self.goal_pub.publish(goal_msg)
            self.get_logger().info(
                f"LANDMARK: Detected {label} at ({gx:.2f}, {gy:.2f}) | count={self.landmark_counts[label]}"
            )

    def save_landmarks_to_csv(self):
        filename = os.path.expanduser('~/detected_landmarks.csv')
        try:
            with open(filename, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['Object_Type', 'Map_X', 'Map_Y'])
                for label, coords in self.detected_landmarks.items():
                    writer.writerow([label, coords[0], coords[1]])
            self.get_logger().info(f'Successfully saved landmarks to {filename}')
        except Exception as e:
            self.get_logger().error(f'Failed to save landmark CSV: {e}')

    def save_landmark_counts_to_csv(self):
        filename = os.path.expanduser('~/detected_landmark_counts.csv')
        try:
            with open(filename, 'w', newline='') as f:
                writer = csv.writer(f)
                writer.writerow(['Object_Type', 'Detection_Count'])
                for label, count in self.landmark_counts.items():
                    writer.writerow([label, count])
            self.get_logger().info(f'Successfully saved landmark counts to {filename}')
        except Exception as e:
            self.get_logger().error(f'Failed to save landmark count CSV: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = GoalDetectionNode()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('Shutting down... saving landmarks.')
        node.save_landmarks_to_csv()
        node.save_landmark_counts_to_csv()
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
