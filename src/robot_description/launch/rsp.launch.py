import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro


def generate_launch_description():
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
        parameters=[robot_description]
    )

    return LaunchDescription([
        node_robot_state_publisher,
    ])