#!/usr/bin/env python3
"""
Requirement 5: Traffic Rules
This module dynamically adjusts the robot’s velocity based on detected traffic signs. Upon detecting a stop_sign,
 the robot halts for 3 seconds; a slow_sign reduces the robot’s speed to 40% of its normal value; and a fast_sign increases the speed to 180%, enabling context-aware motion behaviour.
"""
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from yolo_msgs.msg import DetectionArray
import time
import csv
import os

class TrafficRulesNode(Node):
    def __init__(self):
        super().__init__('traffic_rules_node')
        self.declare_parameter('confidence_threshold', 0.5)
        self.declare_parameter('stop_duration', 3.0)
        self.declare_parameter('slow_factor', 0.40)
        self.declare_parameter('fast_factor', 1.8)
        self.declare_parameter('detection_cooldown', 5.0)
        self.conf_threshold = self.get_parameter('confidence_threshold').value
        self.stop_duration = self.get_parameter('stop_duration').value
        self.slow_factor = self.get_parameter('slow_factor').value
        self.fast_factor = self.get_parameter('fast_factor').value
        self.cooldown = self.get_parameter('detection_cooldown').value
        self.current_speed_factor = 1.0
        self.is_stopped = False
        self.stop_until = 0.0
        self.last_trigger = {}

        # CSV logging for sign events
        self.csv_path = os.path.expanduser('~/ros2_ws/traffic_sign_events.csv')
        file_exists = os.path.exists(self.csv_path)
        self.csv_file = open(self.csv_path, 'a', newline='')
        self.csv_writer = csv.writer(self.csv_file)
        if not file_exists:
            self.csv_writer.writerow([
                'timestamp_sec',
                'sign_class',
                'confidence',
                'action_taken',
                'speed_factor',
                'duplicate_filtered'
            ])
            self.csv_file.flush()

        self.cmd_vel_sub = self.create_subscription(
            Twist, '/atlas/cmd_vel_raw', self.cmd_vel_callback, 10)
        self.detection_sub = self.create_subscription(
            DetectionArray, '/yolo/detections', self.detection_callback, 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/atlas/cmd_vel', 10)
        self.timer = self.create_timer(0.1, self.timer_callback)
        self.get_logger().info('Traffic Rules Node started')
        self.get_logger().info(f'Traffic sign CSV logging enabled: {self.csv_path}')

    def log_sign_event(self, class_name, score, action_taken, speed_factor, duplicate_filtered):
        now = time.time()
        self.csv_writer.writerow([
            f'{now:.3f}',
            class_name,
            f'{score:.3f}',
            action_taken,
            f'{speed_factor:.3f}',
            duplicate_filtered
        ])
        self.csv_file.flush()

    def detection_callback(self, msg):
        now = time.time()
        for det in msg.detections:
            if det.score < self.conf_threshold:
                continue
            class_name = det.class_name

            # Duplicate sign filtering using cooldown
            if class_name in self.last_trigger:
                if now - self.last_trigger[class_name] < self.cooldown:
                    self.get_logger().info(
                        f'Duplicate {class_name} ignored during cooldown')
                    self.log_sign_event(
                        class_name,
                        det.score,
                        'ignored_duplicate_during_cooldown',
                        self.current_speed_factor,
                        True
                    )
                    continue

            if class_name == 'stop_sign':
                self.is_stopped = True
                self.stop_until = now + self.stop_duration
                self.last_trigger[class_name] = now
                self.get_logger().info(
                    f'STOP SIGN detected! Stopping for {self.stop_duration}s')
                self.log_sign_event(
                    class_name,
                    det.score,
                    f'stopped_for_{self.stop_duration:.1f}s',
                    0.0,
                    False
                )
            elif class_name == 'slow_sign':
                self.current_speed_factor = self.slow_factor
                self.last_trigger[class_name] = now
                self.get_logger().info(
                    f'SLOW SIGN detected! Speed reduced to {self.slow_factor*100:.0f}%')
                self.log_sign_event(
                    class_name,
                    det.score,
                    'reduced_speed',
                    self.current_speed_factor,
                    False
                )
            elif class_name == 'fast_sign':
                self.current_speed_factor = self.fast_factor
                self.last_trigger[class_name] = now
                self.get_logger().info(
                    f'FAST SIGN detected! Speed increased to {self.fast_factor*100:.0f}%')
                self.log_sign_event(
                    class_name,
                    det.score,
                    'increased_speed',
                    self.current_speed_factor,
                    False
                )

    def timer_callback(self):
        if self.is_stopped and time.time() > self.stop_until:
            self.is_stopped = False
            self.current_speed_factor = 1.0
            self.get_logger().info('Stop complete. Resuming normal speed.')
            self.log_sign_event(
                'stop_sign',
                1.0,
                'stop_complete_resume_normal_speed',
                self.current_speed_factor,
                False
            )

    def cmd_vel_callback(self, msg):
        out = Twist()
        if self.is_stopped:
            out.linear.x = 0.0
            out.angular.z = 0.0
        else:
            out.linear.x = msg.linear.x * self.current_speed_factor
            out.angular.z = msg.angular.z
        self.cmd_vel_pub.publish(out)

    def destroy_node(self):
        if hasattr(self, 'csv_file') and not self.csv_file.closed:
            self.csv_file.close()
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = TrafficRulesNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
