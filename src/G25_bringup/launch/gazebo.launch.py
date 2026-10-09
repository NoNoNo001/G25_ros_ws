import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import xacro

def generate_launch_description():
    # パッケージ名（ご自身の環境に合わせて変更してください）
    package_name = 'robot_description'

    # 1. Xacroファイルのパスを取得してパース
    xacro_file = os.path.join(get_package_share_directory(package_name), 'urdf', 'robot.urdf.xacro')
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    # 2. Gazeboのworldを取得
    world_path = os.path.join(FindPackageShare('turtlebot3_gazebo').find('turtlebot3_gazebo'), 'worlds', 'turtlebot3_world.world')
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py'
        )),
        launch_arguments={'world': world_path}.items()
    )

    # Gazebo空間にロボットを出現させる
    spawn_entity = Node(
        package='gazebo_ros',
        executable='spawn_entity.py', # ROS 2では spawn_model ではなく spawn_entity.py を使います
        arguments=['-topic', 'robot_description', '-entity', 'robot',
                '-x', '-2.5'],
        output='screen'
    )

    # 4. Robot State Publisher ノード（Gazeboにモデル情報を同期するために必須）
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_raw,
            'use_sim_time': True
        }]
    )

    return LaunchDescription([
        gazebo,
        #robot_state_publisher,
        spawn_entity
    ])