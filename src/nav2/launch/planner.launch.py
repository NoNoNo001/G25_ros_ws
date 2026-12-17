import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from nav2_common.launch import RewrittenYaml

# plannerテスト用
def generate_launch_description():
  use_sim_time = True
  params_file = os.path.join(
    get_package_share_directory('nav2'),
    'config',
    'nav2_config_hybrid_rpp.yaml'
    )


  configured_params = RewrittenYaml(
      source_file=params_file,
      param_rewrites={'use_sim_time': str(use_sim_time)},
      convert_types=True
  )

  planner_node = Node(
      package='nav2_planner',
      executable='planner_server',
      name='planner_server',
      output='screen',
      parameters=[configured_params],
      remappings=[('/scan', '/filtered_scan')]
  )

  # Controller Server（ロボットを動かさないため /cmd_vel を無効化）
  controller_node = Node(
      package='nav2_controller',
      executable='controller_server',
      name='controller_server',
      output='screen',
      parameters=[configured_params],
      remappings=[
          ('/scan', '/filtered_scan'),
          ('/cmd_vel', '/cmd_vel_unused')
      ]
  )

  lifecycle_manager_node = Node(
      package='nav2_lifecycle_manager',
      executable='lifecycle_manager',
      name='lifecycle_manager_navigation',
      output='screen',
      parameters=[{
          'use_sim_time': use_sim_time,
          'autostart': True,
          'node_names': [
              'planner_server',
          ]
      }]
  )

  return LaunchDescription([
      planner_node,
      controller_node,
      lifecycle_manager_node
  ])