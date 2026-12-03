"""RosCar v2 — Gazebo Harmonic labirent simülasyonu + RViz.

  ros2 launch roscar_sim sim.launch.py                 # Gazebo + RViz + rosbridge
  ros2 launch roscar_sim sim.launch.py kesif:=true     # robot labirenti kendisi gezer, hedefte durur
  ros2 launch roscar_sim sim.launch.py kesif:=true tam_kesif:=true   # bütün labirenti gezip haritasını çıkarır,
                                                                     # sonra RViz '2D Goal Pose' ile hedefe gider
  ros2 launch roscar_sim sim.launch.py planla:=true   # kayıtlı haritayla (~/.ros/roscar_harita.json) yalnız planlama
  ros2 launch roscar_sim sim.launch.py gz_arayuz:=false rviz:=true
  ros2 launch roscar_sim sim.launch.py labirent:=labirent_5x5   (önce labirent_uret.py ile üret)
"""
import json
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction,
                            SetEnvironmentVariable)
from launch.conditions import IfCondition
from launch.launch_description_sources import (AnyLaunchDescriptionSource,
                                               PythonLaunchDescriptionSource)
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def kur(context):
    pay = get_package_share_directory("roscar_sim")
    ad = LaunchConfiguration("labirent").perform(context)
    gz_arayuz = LaunchConfiguration("gz_arayuz").perform(context).lower() == "true"
    dunya = os.path.join(pay, "worlds", ad + ".sdf")
    lab_json = os.path.join(pay, "config", ad + ".json")
    with open(lab_json) as f:
        lab = json.load(f)
    bx, by, byaw = lab["baslangic"]
    tam_kesif = LaunchConfiguration("tam_kesif").perform(context).lower() == "true"
    planla = LaunchConfiguration("planla").perform(context).lower() == "true"
    kesif = LaunchConfiguration("kesif").perform(context).lower() == "true"
    konum_dugumu = kesif or planla        # kesif düğümü map->odom'u da yayınlar

    robot = xacro.process_file(os.path.join(pay, "urdf", "roscar.urdf.xacro")).toxml()
    zaman = {"use_sim_time": True}

    gz_args = f"-r -v 2 {dunya}" + ("" if gz_arayuz else " -s")
    eylemler = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")),
            launch_arguments={"gz_args": gz_args, "on_exit_shutdown": "true"}.items()),

        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot}, zaman], output="screen"),

        Node(package="ros_gz_sim", executable="create", output="screen",
             arguments=["-name", "roscar", "-topic", "robot_description",
                        "-x", str(bx), "-y", str(by), "-z", "0.002", "-Y", str(byaw)]),

        Node(package="ros_gz_bridge", executable="parameter_bridge", output="screen",
             parameters=[{"config_file": os.path.join(pay, "config", "kopru.yaml")}, zaman]),

        # map -> odom: keşif açıksa kesif düğümü (IMU + duvara ortalama ile düzeltilmiş konum)
        # yayınlar; değilse robotun başlangıç konumu sabit yayınlanır
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--x", str(bx), "--y", str(by), "--yaw", str(byaw),
                        "--frame-id", "map", "--child-frame-id", "odom"],
             parameters=[zaman], condition=IfCondition(str(not konum_dugumu))),

        Node(package="roscar_sim", executable="tof_menzil", parameters=[zaman]),
        Node(package="roscar_sim", executable="labirent_rviz",
             parameters=[{"labirent_json": lab_json}, zaman]),
        # haritalama: yalnız VL53L0X + konum; gerçek duvar listesini kullanmaz (yalnız ızgara boyutu)
        Node(package="roscar_sim", executable="haritalama", output="screen",
             parameters=[{"alan": float(lab["adim"] * lab["n"]), "n": int(lab["n"]),
                          # planlama kipinde kayıtlı haritanın üstüne yazma
                          "cikti": "~/.ros/roscar_harita_canli.json" if planla
                          else "~/.ros/roscar_harita.json"}, zaman]),
        # ön kamera ile renkli şekil bulma (gerçek araçta TinyML/FOMO)
        Node(package="roscar_sim", executable="sekil_bul", output="screen", parameters=[zaman]),
        Node(package="roscar_sim", executable="kesif", output="screen",
             parameters=[{"labirent_json": lab_json, "tam_kesif": tam_kesif, "planla": planla}, zaman],
             condition=IfCondition(str(konum_dugumu))),

        Node(package="rviz2", executable="rviz2", output="screen",
             arguments=["-d", os.path.join(pay, "rviz", "roscar.rviz")], parameters=[zaman],
             condition=IfCondition(LaunchConfiguration("rviz"))),

        # ROS 2 MCP sunucusu (ros-mcp) bu websocket üzerinden bağlanır: ws://localhost:9090
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(os.path.join(
                get_package_share_directory("rosbridge_server"), "launch",
                "rosbridge_websocket_launch.xml")),
            condition=IfCondition(LaunchConfiguration("rosbridge"))),
    ]
    return eylemler


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("labirent", default_value="labirent_1m"),
        DeclareLaunchArgument("gz_arayuz", default_value="true", description="Gazebo penceresi"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("kesif", default_value="false",
                              description="true: robot dur-dön-bak ile labirenti gezer"),
        DeclareLaunchArgument("tam_kesif", default_value="false",
                              description="true: hedefte durma, bütün labirenti gez (haritalama)"),
        DeclareLaunchArgument("planla", default_value="false",
                              description="true: keşif yok, kayıtlı haritayla hedefe git (2D Goal Pose)"),
        DeclareLaunchArgument("rosbridge", default_value="true",
                              description="ROS 2 MCP için rosbridge websocket (9090)"),
        # Gazebo Harmonic + ROS 2 Humble: ros_gz paketleri harmonic için derlenmiş olmalı
        SetEnvironmentVariable("GZ_VERSION", "harmonic"),
        OpaqueFunction(function=kur),
    ])
