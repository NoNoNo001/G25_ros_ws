import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import xacro

def generate_launch_description():
    # URDFの読み込み
    package_name = 'robot_description'
    xacro_file = os.path.join(get_package_share_directory(package_name), 'urdf', 'robot.urdf.xacro')
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    # Gazeboのworldを取得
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
        executable='spawn_entity.py',
        arguments=['-topic', 'robot_description', '-entity', 'robot', '-x', '-2.5'],
        output='screen'
    )

    # ロボットの状態を配信
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description_raw,
            'use_sim_time': True
        }]
    )

    # rviz2の起動
    rviz_config_dir = os.path.join(
        get_package_share_directory('nav2_bringup'),
        'rviz',
        'nav2_default_view.rviz'
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=[
            '-d', rviz_config_dir
        ],
        parameters=[{'use_sim_time': True}]
    )

    # slam
    slam_toolbox_node = Node(
        package='slam_toolbox',
        executable='async_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[
            get_package_share_directory('nav2') + '/config/my_slam_config.yaml',
            {'use_sim_time': True}
        ],
        remappings=[
            ('/scan', '/filtered_scan')
        ]
    )

    # scanをフィルタ
    laser_interface_node = Node(
        package='laser_interface',
        executable='laser_interface_node',
        name='laser_interface'
    )

    return LaunchDescription([
        gazebo,
        robot_state_publisher,
        spawn_entity,
        rviz_node,
        slam_toolbox_node,
        laser_interface_node
    ])
