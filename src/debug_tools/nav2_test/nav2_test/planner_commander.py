import math
import rclpy
import time
from nav2_simple_commander.robot_navigator import BasicNavigator
from geometry_msgs.msg import PoseStamped
from gazebo_msgs.srv import SetEntityState

def degrees_to_quaternion(degrees):
    radians = math.radians(degrees)
    # Z軸まわりの回転
    qz = math.sin(radians / 2.0)
    qw = math.cos(radians / 2.0)
    return qz, qw

def main():
  rclpy.init()
  navigator = BasicNavigator()

  start = PoseStamped()
  goal = PoseStamped()
  goal.header.frame_id = 'map'
  goal.pose.position.x = 2.0
  goal.pose.position.y = -2.0
  goal.pose.position.z = 0.0
  qz, qw = degrees_to_quaternion(-90)
  goal.pose.orientation.x = 0.0
  goal.pose.orientation.y = 0.0
  goal.pose.orientation.z = qz
  goal.pose.orientation.w = qw
  print("経路生成を開始します")
  try:
    while rclpy.ok():
      now = navigator.get_clock().now().to_msg()
      start.header.stamp = now
      goal.header.stamp = now

      path = navigator.getPath(start, goal, planner_id='GridBased', use_start=False)
      if path is not None and len(path.poses) > 0:
        print("success")
      time.sleep(1.0)
  except KeyboardInterrupt:
    print("終了します")
  finally:
    rclpy.shutdown()

if __name__ == '__main__':
  main()