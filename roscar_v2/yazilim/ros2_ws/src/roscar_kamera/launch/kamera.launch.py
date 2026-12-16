"""Kamera yayını + nesne tanıma.

USB kablosuyla (masada deneme):
  ros2 launch roscar_kamera kamera.launch.py
Wi-Fi ile (CameraWebServer yüklü kamera, IP'si seri monitörde yazar):
  ros2 launch roscar_kamera kamera.launch.py kaynak:=http url:=http://192.168.1.50:81/stream
Görüntü:  ros2 run rqt_image_view rqt_image_view /kamera/tespit_resmi/compressed
Tespitler: ros2 topic echo /kamera/tespitler
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as L
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue as V


def generate_launch_description():
    arg = [
        DeclareLaunchArgument("kaynak", default_value="seri", description="seri | http"),
        DeclareLaunchArgument("port", default_value="/dev/ttyACM0"),
        DeclareLaunchArgument("url", default_value="http://192.168.4.2:81/stream"),
        DeclareLaunchArgument("model_yolu", default_value="~/roscar_modeller/nanodet_2022nov.onnx"),
        DeclareLaunchArgument("esik", default_value="0.40"),
        DeclareLaunchArgument("duz_alan", default_value="", description="kalibrasyon/duz_alan.npz yolu (isteğe bağlı)"),
        DeclareLaunchArgument("cevir", default_value="false"),
        DeclareLaunchArgument("tani", default_value="true", description="false: yalnız görüntü yayını"),
    ]
    return LaunchDescription(arg + [
        Node(package="roscar_kamera", executable="kamera_yayin", output="screen",
             parameters=[{"kaynak": V(L("kaynak"), value_type=str), "port": V(L("port"), value_type=str),
                          "url": V(L("url"), value_type=str)}]),
        Node(package="roscar_kamera", executable="nesne_tani", output="screen", condition=IfCondition(L("tani")),
             parameters=[{"model_yolu": V(L("model_yolu"), value_type=str), "esik": V(L("esik"), value_type=float),
                          "duz_alan": V(L("duz_alan"), value_type=str), "cevir": V(L("cevir"), value_type=bool)}]),
    ])
