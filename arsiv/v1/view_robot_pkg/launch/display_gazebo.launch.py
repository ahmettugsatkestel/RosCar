import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    pkg_name = 'view_robot_pkg'
    pkg_share = get_package_share_directory(pkg_name)
    urdf_file = os.path.join(pkg_share, 'urdf', 'robot_description.urdf')

    with open(urdf_file, 'r') as infp:
        robot_desc = infp.read()

    # MİMARİ DÜZELTME: Gazebo Classic'in .STL dosyalarını bulabilmesi için üst dizin gösterildi
    gazebo_model_path = SetEnvironmentVariable(
        name='GAZEBO_MODEL_PATH',
        value=os.path.dirname(pkg_share)
    )

    # 1. Robot State Publisher (URDF Yayıncısı)
    rsp_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_desc, 'use_sim_time': True}]
    )

    # 2. Gazebo Classic Sunucusunu Başlatma
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('gazebo_ros'), 'launch', 'gazebo.launch.py')
        )
    )

    # 3. Robotu Gazebo'da Doğurma (Spawn)
    spawn_node = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'otonom_arac',
            '-z', '0.05' # Z ekseninde robotun hafif yukarıdan bırakılması
        ],
        output='screen'
    )

    return LaunchDescription([
        gazebo_model_path,
        rsp_node,
        gazebo_launch,
        spawn_node
    ])
