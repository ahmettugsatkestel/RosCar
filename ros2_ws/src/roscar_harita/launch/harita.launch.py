"""RosCar haritalama: odom->TF, base_link->lazer_link, slam_toolbox (async), RViz.

    ros2 launch roscar_harita harita.launch.py              # ajanı ayrı terminalde çalıştırıyorsan
    ros2 launch roscar_harita harita.launch.py ajan:=true   # micro-ROS ajanını Docker ile burada başlat
    ros2 launch roscar_harita harita.launch.py rviz:=false
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Sensörün yerden yüksekliği (firmware/roscar_mikroros/include/ayarlar.h TOF_Z_M). Tarama değerleri zaten
# dönme merkezine göre verildiği için x = y = 0.
LAZER_Z = "0.047"


def generate_launch_description():
    paket = FindPackageShare("roscar_harita")
    return LaunchDescription([
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("ajan", default_value="false",
                              description="true: micro-ROS ajanını Docker ile başlat (UDP 8888)"),

        ExecuteProcess(
            cmd=["docker", "run", "--rm", "--net=host", "microros/micro-ros-agent:jazzy",
                 "udp4", "--port", "8888"],
            output="screen", condition=IfCondition(LaunchConfiguration("ajan"))),

        Node(package="roscar_harita", executable="odom_tf", name="odom_tf", output="screen"),

        Node(package="tf2_ros", executable="static_transform_publisher", name="lazer_tf",
             arguments=["--x", "0", "--y", "0", "--z", LAZER_Z,
                        "--frame-id", "base_link", "--child-frame-id", "lazer_link"]),

        # VL53L0X'lerin yeri (roscar_mikroros/include/ayarlar.h TOF_*): /mesafe, /mesafe_sol, /mesafe_sag bu çerçevelerde.
        *[Node(package="tf2_ros", executable="static_transform_publisher", name=f"{ad}_tf",
               arguments=["--x", x, "--y", y, "--z", z, "--yaw", yaw,
                          "--frame-id", "base_link", "--child-frame-id", ad])
          for ad, x, y, z, yaw in [("tof_on_link", "0.052", "0", "0.047", "0"),
                                   ("tof_sol_link", "0.018", "0.052", "0.052", "1.5708"),
                                   ("tof_sag_link", "0.018", "-0.052", "0.052", "-1.5708")]],

        # Jazzy'de slam_toolbox bir yaşam döngüsü (lifecycle) düğümü: kendi launch dosyası onu yapılandırıp etkinleştirir.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution([FindPackageShare("slam_toolbox"), "launch", "online_async_launch.py"])),
            launch_arguments={
                "slam_params_file": PathJoinSubstitution([paket, "config", "slam.yaml"]),
                "use_sim_time": "false",
            }.items()),

        Node(package="rviz2", executable="rviz2", name="rviz2",
             arguments=["-d", PathJoinSubstitution([paket, "config", "harita.rviz"])],
             condition=IfCondition(LaunchConfiguration("rviz"))),
    ])
