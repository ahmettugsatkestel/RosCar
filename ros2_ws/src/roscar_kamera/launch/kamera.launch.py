"""Kamera yayını + nesne tanıma.

Kameranın kendi USB'siyle (masada deneme; CH343 girişi, 2 Mbaud):
  ros2 launch roscar_kamera kamera.launch.py port:=/dev/ttyACM0
Wi-Fi ile (kamera ağa ana karttan katılır; adresi: ros2 topic echo --once /kamera/url):
  ros2 launch roscar_kamera kamera.launch.py kaynak:=http url:=http://192.168.1.50:81/stream
  ros2 launch roscar_kamera kamera.launch.py kaynak:=http url:=oto     # adresi /kamera/url'den al
Yalnız bardak görülünce resim (+ klasöre kayıt):
  ros2 launch roscar_kamera kamera.launch.py kaynak:=http url:=... aranan:=bardak kayit:=~/roscar_bulunan
  ros2 run rqt_image_view rqt_image_view /kamera/bulunan/compressed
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
        DeclareLaunchArgument("baud", default_value="2000000"),
        DeclareLaunchArgument("url", default_value="http://192.168.4.2:81/stream"),
        DeclareLaunchArgument("model_yolu", default_value="~/roscar_modeller/nanodet_2022nov.onnx"),
        DeclareLaunchArgument("esik", default_value="0.40"),
        DeclareLaunchArgument("duz_alan", default_value="", description="kalibrasyon/duz_alan.npz yolu (isteğe bağlı)"),
        DeclareLaunchArgument("cevir", default_value="false"),
        DeclareLaunchArgument("tani", default_value="true", description="false: yalnız görüntü yayını"),
        DeclareLaunchArgument("aranan", default_value="", description='virgüllü Türkçe tür adları, ör. "bardak"'),
        DeclareLaunchArgument("aralik_s", default_value="2.0"),
        DeclareLaunchArgument("kayit", default_value="", description="bulunan resimlerin kaydedileceği klasör"),
    ]
    return LaunchDescription(arg + [
        Node(package="roscar_kamera", executable="kamera_yayin", output="screen",
             parameters=[{"kaynak": V(L("kaynak"), value_type=str), "port": V(L("port"), value_type=str),
                          "baud": V(L("baud"), value_type=int), "url": V(L("url"), value_type=str)}]),
        Node(package="roscar_kamera", executable="nesne_tani", output="screen", condition=IfCondition(L("tani")),
             parameters=[{"model_yolu": V(L("model_yolu"), value_type=str), "esik": V(L("esik"), value_type=float),
                          "duz_alan": V(L("duz_alan"), value_type=str), "cevir": V(L("cevir"), value_type=bool),
                          "aranan": V(L("aranan"), value_type=str), "aralik_s": V(L("aralik_s"), value_type=float),
                          "kayit": V(L("kayit"), value_type=str)}]),
    ])
