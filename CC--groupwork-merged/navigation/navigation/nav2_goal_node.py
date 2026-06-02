#!/usr/bin/env python3
"""
Requirement 6: Enhanced Navigation
This functionality enables the robot to autonomously navigate towards specified goal positions using continuous odometry feedback. 
It incorporates obstacle avoidance by processing data from LaserScan and/or PointCloud sensors, effectively demonstrating a Nav2-style autonomous navigation system.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2
import math
import struct
import numpy as np
import csv
import os


class Nav2GoalNode(Node):
    def __init__(self):
        super().__init__('nav2_goal_node')

        # Robot state
        self.robot_x = 0.0
        self.robot_y = 0.0
        self.robot_yaw = 0.0

        # Goal
        self.goal_x = None
        self.goal_y = None
        self.goal_reached = True
        self.goal_tolerance = 0.40

        # Obstacle detection
        self.front_clear = True
        self.left_clear = True
        self.right_clear = True
        self.front_dist = float('inf')
        self.obstacle_threshold = 0.7

        # Navigation state
        self.current_state = 'IDLE'

        # CSV logging
        self.csv_path = os.path.expanduser('~/ros2_ws/navigation_state_log.csv')
        file_exists = os.path.exists(self.csv_path)
        self.csv_file = open(self.csv_path, 'a', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        if not file_exists:
            self.csv_writer.writerow([
                'timestamp_sec',
                'state',
                'robot_x',
                'robot_y',
                'goal_x',
                'goal_y',
                'distance_to_goal',
                'front_obstacle_distance'
            ])
            self.csv_file.flush()

        # Subscribers
        self.odom_sub = self.create_subscription(
            Odometry, '/atlas/odom_ground_truth', self.odom_cb, 10)
        self.goal_sub = self.create_subscription(
            PoseStamped, '/goal_pose', self.goal_cb, 10)
        self.pc_sub = self.create_subscription(
            PointCloud2, '/atlas/rgbd_camera/points', self.pc_cb, 10)

        # Publisher
        self.cmd_pub = self.create_publisher(Twist, '/atlas/cmd_vel', 10)

        # Control timer
        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info('Nav2 Goal Node started')
        self.get_logger().info(f'Navigation state CSV logging enabled: {self.csv_path}')
        self.get_logger().info('Send goals on /goal_pose or use:')
        self.get_logger().info('  ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped '
                               '"{header: {frame_id: odom}, pose: {position: {x: -1.0, y: -3.0}, orientation: {w: 1.0}}}"')

    def odom_cb(self, msg):
        self.robot_x = msg.pose.pose.position.x
        self.robot_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.robot_yaw = math.atan2(siny, cosy)

    def goal_cb(self, msg):
        self.goal_x = msg.pose.position.x
        self.goal_y = msg.pose.position.y
        self.goal_reached = False
        self.update_state('GOAL RECEIVED')
        self.get_logger().info(
            f'New goal received: ({self.goal_x:.2f}, {self.goal_y:.2f})')

    def pc_cb(self, msg):
        """Extract obstacle distances from pointcloud."""
        point_step = msg.point_step
        data = msg.data

        field_offsets = {}
        for field in msg.fields:
            field_offsets[field.name] = field.offset

        if 'x' not in field_offsets:
            return

        ox = field_offsets['x']
        oy = field_offsets['y']
        oz = field_offsets['z']

        front_min = float('inf')
        left_min = float('inf')
        right_min = float('inf')

        for i in range(0, len(data) - point_step + 1, point_step * 4):  # Skip points for speed
            try:
                x = struct.unpack_from('f', data, i + ox)[0]
                y = struct.unpack_from('f', data, i + oy)[0]
                z = struct.unpack_from('f', data, i + oz)[0]
            except:
                continue

            if math.isnan(x) or math.isnan(y) or math.isnan(z):
                continue
            if z < -0.1 or z > 0.5:
                continue

            dist = math.sqrt(x * x + y * y)
            angle = math.atan2(y, x)

            if -0.4 < angle < 0.4:  # Front
                front_min = min(front_min, dist)
            elif 0.4 <= angle < 1.2:  # Left
                left_min = min(left_min, dist)
            elif -1.2 < angle <= -0.4:  # Right
                right_min = min(right_min, dist)

        self.front_dist = front_min
        self.front_clear = front_min > self.obstacle_threshold
        self.left_clear = left_min > self.obstacle_threshold
        self.right_clear = right_min > self.obstacle_threshold

    def update_state(self, new_state, distance_to_goal=None):
        if self.current_state != new_state:
            self.current_state = new_state
            self.get_logger().info(f'Navigation state: {self.current_state}')

            now = self.get_clock().now().nanoseconds / 1e9
            goal_x = self.goal_x if self.goal_x is not None else ''
            goal_y = self.goal_y if self.goal_y is not None else ''
            dist = distance_to_goal if distance_to_goal is not None else ''
            front_dist = self.front_dist if math.isfinite(self.front_dist) else ''

            self.csv_writer.writerow([
                f'{now:.3f}',
                self.current_state,
                f'{self.robot_x:.3f}',
                f'{self.robot_y:.3f}',
                goal_x if goal_x == '' else f'{goal_x:.3f}',
                goal_y if goal_y == '' else f'{goal_y:.3f}',
                dist if dist == '' else f'{dist:.3f}',
                front_dist if front_dist == '' else f'{front_dist:.3f}',
            ])
            self.csv_file.flush()

    def control_loop(self):
        cmd = Twist()

        if self.goal_x is None or self.goal_reached:
            self.update_state('IDLE')
            self.cmd_pub.publish(cmd)
            return

        # Distance and angle to goal
        dx = self.goal_x - self.robot_x
        dy = self.goal_y - self.robot_y
        dist = math.sqrt(dx * dx + dy * dy)
        goal_angle = math.atan2(dy, dx)
        angle_diff = goal_angle - self.robot_yaw

        # Normalize angle to [-pi, pi]
        while angle_diff > math.pi:
            angle_diff -= 2.0 * math.pi
        while angle_diff < -math.pi:
            angle_diff += 2.0 * math.pi

        # Check if goal reached
        if dist < self.goal_tolerance:
            self.goal_reached = True
            self.update_state('GOAL REACHED', dist)
            self.get_logger().warn(
                f'GOAL REACHED! Goal=({self.goal_x:.2f}, {self.goal_y:.2f}) final_dist={dist:.2f}m')
            self.cmd_pub.publish(cmd)
            return

        # Navigation with obstacle avoidance
        if not self.front_clear:
            # Obstacle ahead — turn away
            if self.left_clear:
                self.update_state('AVOIDING OBSTACLE - TURNING LEFT', dist)
                cmd.linear.x = 0.05
                cmd.angular.z = 0.5
                self.get_logger().info(f'Obstacle at {self.front_dist:.2f}m — turning left')
            elif self.right_clear:
                self.update_state('AVOIDING OBSTACLE - TURNING RIGHT', dist)
                cmd.linear.x = 0.05
                cmd.angular.z = -0.5
                self.get_logger().info(f'Obstacle at {self.front_dist:.2f}m — turning right')
            else:
                self.update_state('BOXED IN - BACKING UP', dist)
                cmd.linear.x = -0.1
                cmd.angular.z = 0.8
                self.get_logger().info('Boxed in — backing up')
        elif abs(angle_diff) > 0.3:
            # Turn towards goal
            self.update_state('TURNING TO GOAL', dist)
            cmd.linear.x = 0.05
            cmd.angular.z = 0.5 if angle_diff > 0 else -0.5
        else:
            # Drive towards goal
            self.update_state('MOVING TO GOAL', dist)
            cmd.linear.x = min(0.2, dist * 0.5)
            cmd.angular.z = angle_diff * 0.5

        self.cmd_pub.publish(cmd)
        self.get_logger().info(
            f'Navigating to ({self.goal_x:.2f},{self.goal_y:.2f}) '
            f'dist={dist:.2f} angle={math.degrees(angle_diff):.0f}° '
            f'front={self.front_dist:.2f}m')

    def destroy_node(self):
        if hasattr(self, 'csv_file') and not self.csv_file.closed:
            self.csv_file.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = Nav2GoalNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()

