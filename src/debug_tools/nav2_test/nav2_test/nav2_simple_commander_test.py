import math
import rclpy
import os
import xacro
import time
from ament_index_python.packages import get_package_share_directory
from rclpy.executors import MultiThreadedExecutor
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from geometry_msgs.msg import PoseStamped
from gazebo_msgs.srv import SetEntityState

def move_robot(node, x, y):
  gazebo_client = node.create_client(SetEntityState, '/gazebo/set_entity_state')
    
  if gazebo_client.wait_for_service(timeout_sec=2.0):
    req = SetEntityState.Request()
    req.state.name = "robot"
    req.state.pose.position.x = x
    req.state.pose.position.y = y
    req.state.pose.orientation.w = 1.0
    req.state.twist.linear.x = 0.0
    req.state.twist.linear.y = 0.0
    req.state.twist.angular.z = 0.0
    req.state.reference_frame = "world"
    req.state.reference_frame = "world"
    
    # 同期的にリクエスト完了を待つ
    future = gazebo_client.call_async(req)
    rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
    node.get_logger().info("Gazebo physical teleportation requested.")
  else:
    node.get_logger().error("Gazebo SetEntityState service not available!")

def degrees_to_quaternion(degrees):
    radians = math.radians(degrees)
    # Z軸まわりの回転
    qz = math.sin(radians / 2.0)
    qw = math.cos(radians / 2.0)
    return qz, qw

def main():
  max = 10
  succeed_count = 0
  rclpy.init()
  navigator = BasicNavigator()
  executor = MultiThreadedExecutor()
  executor.add_node(navigator)
  for trial in range(max):
    move_robot(navigator, 0.0, 0.0)

    # 初期位置
    initial_pose = PoseStamped()
    initial_pose.header.frame_id = 'map'
    navigator.setInitialPose(initial_pose)

    navigator.waitUntilNav2Active(localizer='bt_navigator') 

    # ゴール位置
    goal_pose = PoseStamped()
    goal_pose.header.frame_id = 'map'
    goal_pose.header.stamp = navigator.get_clock().now().to_msg()

    goal_pose.pose.position.x = 2.0
    goal_pose.pose.position.y = -2.0
    goal_pose.pose.position.z = 0.0

    qz, qw = degrees_to_quaternion(-90)
    goal_pose.pose.orientation.x = 0.0
    goal_pose.pose.orientation.y = 0.0
    goal_pose.pose.orientation.z = qz
    goal_pose.pose.orientation.w = qw

    print("Moing to goal...")
    navigator.goToPose(goal_pose)

    while not navigator.isTaskComplete():
      feedback = navigator.getFeedback()
      current_pose = feedback.current_pose.pose
      x = current_pose.position.x
      y = current_pose.position.y
      # print(f"[LOG] Robot Position -> X: {x:.3f}, Y: {y:.3f}, distance_remaining: {feedback.distance_remaining}")
    print("Navigation result: " + str(navigator.getResult()))
    if(navigator.getResult() == TaskResult.SUCCEEDED):
      succeed_count += 1
    print(f"result: {succeed_count} / {trial+1} / {max} (success / trial / max)")
    time.sleep(1.0)
  rclpy.shutdown()

if __name__ == '__main__':
  main()