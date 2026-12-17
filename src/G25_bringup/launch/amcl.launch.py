import os
from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from launch.actions import IncludeLaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition, UnlessCondition

def generate_launch_description():
    # 引数の設定
    use_sim_arg = DeclareLaunchArgument(
        'use_sim',
        default_value='false',
        description='Use simulation (Gazebo) if true'
    )
    # シミュレーション環境を使用する場合trueにする
    use_sim = LaunchConfiguration('use_sim')

    map_path = ""
    param_file = os.path.join(
        get_package_share_directory('nav2'),
        'config/amcl_config.yaml')
    # amcl
    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('nav2_bringup'), 'launch', 'localization_launch.py'
        )),
        launch_arguments={
            'map': map_path,
            'use_sim_time': 'True',
            'params_file': param_file
        }.items()
    )
    odom_node = Node(
                package='can_odom',
                executable='can_odom_node',
                name='can_odom',
                parameters=[
                    {'use_sim_time': use_sim}
                ],
                # Gazeboを使用する場合は起動しない
                condition=UnlessCondition(use_sim)
            )
    laser_interface_node = Node(
                package='laser_interface',
                executable='laser_interface_node',
                name='laser_interface',
            )
    robot_state_publisher_node = IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    get_package_share_directory('robot_description') + '/launch/rsp.launch.py'
                )
            )
    # rviz2の起動
    rviz_config_dir = os.path.join(
        get_package_share_directory('G25_bringup'),
        'config',
        'rviz_config.rviz'
    )
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        arguments=[
            '-d', rviz_config_dir
        ],
        parameters=[{'use_sim_time': use_sim}]
    )
    
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        # Gazeboを使用する場合は起動しない
        condition=UnlessCondition(use_sim)
    )

    return LaunchDescription([
        use_sim_arg,
        localization,
        odom_node,
        laser_interface_node,
        robot_state_publisher_node,
        joint_state_publisher_node,
        rviz_node
    ])