import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
import xacro

def generate_launch_description():
    # URDFの読み込み
    package_name = 'robot_description'
    xacro_file = os.path.join(get_package_share_directory(package_name), 'urdf', 'robot.urdf.xacro')
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    # slamを使うか、amclを使うか
    use_slam_arg = DeclareLaunchArgument(
        'use_slam',
        default_value='True',
        description='Whether run a SLAM'
    )
    use_slam = LaunchConfiguration('use_slam')

    # Gazeboのworldとamclのmapを取得（対応するファイルの名前を同じにする）
    world_name_arg = DeclareLaunchArgument(
        'world_name',
        default_value='',
        description='Gazebo world name'
    )
    world_name = LaunchConfiguration('world_name')
    world_path = PathJoinSubstitution([
        get_package_share_directory('nav2_test'), 'world', [world_name, '.world']
    ])
    map_path = PathJoinSubstitution([
        get_package_share_directory('nav2'), 'maps', [world_name, '.yaml']
    ])
    
    # gazebo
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
        arguments=['-topic', 'robot_description', '-entity', 'robot', '-x', '-0.5'],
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
        condition=IfCondition(use_slam),
        parameters=[
            get_package_share_directory('nav2') + '/config/my_slam_config.yaml',
            {'use_sim_time': True}
        ],
        remappings=[
            ('/scan', '/filtered_scan')
        ]
    )

    param_file = os.path.join(
        get_package_share_directory('nav2'),
        'config/nav2_config_nav_dwb.yaml')
    # amcl
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'localization_launch.py'
        )),
        condition=UnlessCondition(use_slam),
        launch_arguments={
            'map': map_path,
            'use_sim_time': 'True',
            'params_file': param_file
        }.items()
    )

    # scanをフィルタ
    laser_interface_node = Node(
        package='laser_interface',
        executable='laser_interface_node',
        name='laser_interface'
    )

    return LaunchDescription([
        use_slam_arg,
        world_name_arg,
        gazebo,
        robot_state_publisher,
        spawn_entity,
        rviz_node,
        slam_toolbox_node,
        laser_interface_node,
        localization
    ])
