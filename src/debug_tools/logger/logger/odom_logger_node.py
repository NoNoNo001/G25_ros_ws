import csv
from datetime import datetime
import math
import os
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

class LidarLoggerNode(Node):
  def __init__(self):
    super().__init__('lidar_logger_node')
    self.get_logger().info('')
    self.subscription = self.create_subscription(
      LaserScan, '/odom', self.scan_callback, 10
    )
    # ファイル作成
    log_dir = os.path.expanduser('logs')
    os.makedirs(log_dir, exist_ok=True)
    timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
    self.csv_path = os.path.join(log_dir, f'lidar_data_{timestamp}.csv')
    self.csv_file = open(self.csv_path, mode='w', newline='', buffering=1)
    self.csv_writer = csv.writer(self.csv_file)
    self.header_written = False
    self.get_logger().info(f'csv file opened: {self.csv_path}')
    # ヘッダー書き込み
    headers = [
      'timestamp',
      'pos_x', 'pos_y', 'pos_z',
      'ori_x', 'ori_y', 'ori_z', 'ori_w',
      'yaw_rad', 'yaw_deg',
      'vel_linear_x', 'vel_linear_y', 'vel_angular_z'
    ]
    self.csv_writer.writerow(headers)

  def scan_callback(self, msg):
    time_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    self.get_logger().info(f'time: {time_sec} Received LIDAR scan with {len(msg.ranges)} ranges')

    q = msg.pose.pose.orientation
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    row = [
      f'{time_sec:.9f}',
      msg.pose.pose.position.x,
      msg.pose.pose.position.y,
      msg.pose.pose.position.z,
      
    ]
    self.csv_writer.writerow(row)
  def destroy_node(self):
    if hasattr(self, 'csv_file') and not self.csv_file.closed:
      self.csv_file.close()
      self.get_logger().info(f'CSV file closed')
      super().destroy_node()
    

def main(args=None):
  rclpy.init(args=args)
  node = LidarLoggerNode()
  try:
    rclpy.spin(node)
  except KeyboardInterrupt:
    pass
  finally:
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
  main()
