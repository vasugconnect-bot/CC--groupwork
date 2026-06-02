import rclpy
from rclpy.node import Node
from yolo_msgs.msg import DetectionArray 
import csv
import os

class AtlasObjectCounter(Node):
    def __init__(self):
        super().__init__('atlas_object_counter')
        
        self.subscription = self.create_subscription(
            DetectionArray,
            '/yolo/detections',
            self.listener_callback,
            10)

        self.max_counts = {}

    def listener_callback(self, msg):

        frame_counts = {}

        for detection in msg.detections:
            label = detection.class_name
            frame_counts[label] = frame_counts.get(label, 0) + 1


        for label, count in frame_counts.items():
            if count > self.max_counts.get(label, 0):
                self.max_counts[label] = count
                self.get_logger().info(f"Most seen: {count} {label}(s) ")



    def report_final_counts(self):
        self.get_logger().info('Total Counts: ')
        for label, count in self.max_counts.items():
            self.get_logger().info(f"Total {label}s detected: {count}")


    def save_final_results_to_csv(self):

        filename = os.path.expanduser('~/robot_landmark.csv')
        try:
            with open(filename, 'w', newline='') as f:

                writer = csv.writer(f)
                writer.writerow(['Object_Type', 'Final_Count'])
 
                for label, count in self.max_counts.items():
                    writer.writerow([label, count])
            
            self.get_logger().info('saved')
        except Exception as e:
            self.get_logger().error('Failed to save')



def main(args=None):
    rclpy.init(args=args)
    node = AtlasObjectCounter()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        node.report_final_counts()
        node.save_final_results_to_csv()

    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()

if __name__ == '__main__':
    main()
