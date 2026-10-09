import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time if true'
    )
    use_sim_time = LaunchConfiguration('use_sim_time')

    # robot_descriptionパッケージのディレクトリを取得
    pkg_robot_description = get_package_share_directory('robot_description')
    
    # xacroファイルのパス
    xacro_file_path = os.path.join(pkg_robot_description, 'urdf', 'robot.urdf.xacro')
    
    # xacroファイルを解析
    doc = xacro.process_file(xacro_file_path)
    robot_description = {'robot_description': doc.toxml()}

    # ノードの定義
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[
            robot_description,
            {'use_sim_time': use_sim_time}
        ]
    )

    return LaunchDescription([
        use_sim_time_arg,
        node_robot_state_publisher,
    ])