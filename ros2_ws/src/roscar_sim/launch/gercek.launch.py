"""Gerçek RosCar v2: WiFi köprüsü + VL53L0X haritalama + RViz (Gazebo yok).

  ros2 launch roscar_sim gercek.launch.py                       # serbest alan: canlı harita, elle sür
  ros2 launch roscar_sim gercek.launch.py kesif:=true           # serbest alan: dön - en açık yöne git
  ros2 launch roscar_sim gercek.launch.py labirent:=labirent_1m # LABİRENT: hücre hücre dur-dön-bak,
                                                                # sol el kuralıyla bütün labirenti gezer
  ros2 launch roscar_sim gercek.launch.py labirent:=labirent_1m oto:=false
                                    # LABİRENT, elle sür (roscar_klavye): hücre haritası yine çıkar
  ros2 launch roscar_sim gercek.launch.py labirent:=labirent_1m adim:=0.20 n:=5 oto:=false
                                    # FARKLI labirent: 5x5 hücre, 20 cm; araç sol alt hücrede, yüzü içeri
  ros2 launch roscar_sim gercek.launch.py esp_ip:=10.1.2.3      # araç yayını gelmiyorsa IP'yi elle ver
  ros2 launch roscar_sim gercek.launch.py ekf:=false            # EKF'siz (köprünün kendi odometrisi)

Bardak arama (kamera J4'te, ana kart Wi-Fi bilgisini kameraya verir, adres /kamera/url'den alınır):
  ros2 launch roscar_sim gercek.launch.py labirent:=labirent_1m nesne:=bardak   # labirenti gez, bardağı görünce dur
  ros2 launch roscar_sim gercek.launch.py kesif:=true nesne:=bardak             # serbest alan: dön-keşfet, görünce dur
  ros2 launch roscar_sim gercek.launch.py kamera:=true                          # yalnız kamera + tanıma (arama yok)
  kamera_url:=http://<ip>:81/stream  adres elle;  yan_tof:=false  yalnız ön VL53L0X (dur-dön-bak)

Labirent kipi: config/<labirent>.json'dan yalnız hücre boyu (adim), hücre sayısı (n), duvar kalınlığı
ve başlangıç (baslangic: x, y, yön) okunur; duvarların yeri bilinmez, araç kendisi bulur.
labirent_1m: 1 m x 1 m, 4 x 4 hücre (25 cm). Araç SOL ALT hücrenin ortasına, yüzü YUKARI
(labirentin içine, +Y) bakacak şekilde konur.
"""
import json
import math
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def kur(context):
    pay = get_package_share_directory("roscar_sim")
    robot = xacro.process_file(os.path.join(pay, "urdf", "roscar.urdf.xacro"),
                               mappings={"yan_tof": LaunchConfiguration("yan_tof").perform(context)}).toxml()
    arg = lambda ad: LaunchConfiguration(ad).perform(context)
    yan_tof = arg("yan_tof").lower() == "true"
    nesne = arg("nesne").strip()
    taramalar = ["vl53l0x/scan"] + (["vl53l0x_sol/scan", "vl53l0x_sag/scan"] if yan_tof else [])
    kesif = arg("kesif").lower() == "true"
    labirent = arg("labirent").strip()

    ekf = arg("ekf").lower() == "true"
    kopru_ayar = {"esp_ip": arg("esp_ip")}
    if ekf:   # /odom ve TF'yi EKF üretir; köprü ham teker odometrisini verir
        kopru_ayar.update({"odom_konu": "odom_teker", "tf_yayinla": False, "yaw_imu": False})

    ortak = [
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot}]),
        Node(package="roscar_sim", executable="roscar_kopru", output="screen",
             parameters=[kopru_ayar]),
        Node(package="robot_localization", executable="ekf_node", name="ekf_filter_node",
             output="screen", parameters=[os.path.join(pay, "config", "ekf.yaml")],
             remappings=[("odometry/filtered", "odom")],
             condition=IfCondition(LaunchConfiguration("ekf"))),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", os.path.join(pay, "rviz", "roscar.rviz")],
             condition=IfCondition(LaunchConfiguration("rviz"))),
        IncludeLaunchDescription(
            AnyLaunchDescriptionSource(os.path.join(
                get_package_share_directory("rosbridge_server"), "launch",
                "rosbridge_websocket_launch.xml")),
            condition=IfCondition(LaunchConfiguration("rosbridge"))),
    ]
    if nesne or arg("kamera").lower() == "true":
        # Kamera (Wi-Fi akışı) + NanoDet; aranan görülünce kutulu resim /kamera/bulunan/compressed ve ~/roscar_bulunan
        ortak.append(IncludeLaunchDescription(
            AnyLaunchDescriptionSource(os.path.join(
                get_package_share_directory("roscar_kamera"), "launch", "kamera.launch.py")),
            launch_arguments={"kaynak": "http", "url": arg("kamera_url"), "aranan": nesne,
                              "esik": arg("esik"), "cevir": arg("cevir"),
                              "kayit": os.path.expanduser("~/roscar_bulunan") if nesne else ""}.items()))
    if nesne:
        os.makedirs(os.path.expanduser("~/roscar_bulunan"), exist_ok=True)
        # tespiti haritaya koyar; /nesne_bulundu ile kesif'i, /kesif_aktif ile don_kesfet'i durdurur
        ortak.append(Node(package="roscar_sim", executable="nesne_konum", output="screen",
                          parameters=[{"aranan": nesne, "esik": float(arg("esik"))}]))

    if labirent:
        lab_json = os.path.join(pay, "config", labirent + ".json")
        with open(lab_json) as f:
            lab = json.load(f)
        # farklı labirent: hücre boyu / sayısı komut satırından; araç sol alt hücrede, yüzü +Y
        if arg("adim") or arg("n"):
            lab["adim"] = float(arg("adim") or lab["adim"])
            lab["n"] = int(arg("n") or lab["n"])
            lab["kalinlik"] = float(arg("kalinlik") or lab.get("kalinlik", 0.012))
            k = -lab["adim"] * lab["n"] / 2 + lab["adim"] / 2
            lab["baslangic"] = [k, k, math.pi / 2]
            lab["hedef"] = [-k, -k]
            lab_json = os.path.join(tempfile.gettempdir(), "roscar_labirent_ozel.json")
            with open(lab_json, "w") as f:
                json.dump(lab, f)
        harita = Node(package="roscar_sim", executable="haritalama", output="screen",
                      parameters=[{"alan": float(lab["adim"] * lab["n"]), "n": int(lab["n"]),
                                   "taramalar": taramalar,
                                   "cikti": "~/.ros/roscar_harita.json"}])
        if arg("oto").lower() != "true":
            # elle sürüş: map -> odom sabit, araç başlangıç hücresinde başlar
            bx, by, byaw = lab["baslangic"]
            return ortak + [harita, Node(
                package="tf2_ros", executable="static_transform_publisher",
                arguments=["--x", str(bx), "--y", str(by), "--yaw", str(byaw),
                           "--frame-id", "map", "--child-frame-id", "odom"])]
        return ortak + [
            # map -> odom'u kesif yayınlar (IMU yönü + duvara ortalama ile düzeltilmiş konum)
            Node(package="roscar_sim", executable="haritalama", output="screen",
                 parameters=[{"alan": float(lab["adim"] * lab["n"]), "n": int(lab["n"]),
                              "taramalar": taramalar,
                              "cikti": "~/.ros/roscar_harita.json"}]),
            Node(package="roscar_sim", executable="kesif", output="screen",
                 parameters=[{"labirent_json": lab_json, "yan_sensor": yan_tof, "nesne_ara": bool(nesne),
                              "tam_kesif": arg("tam_kesif").lower() == "true"}]),
        ]

    return ortak + [
        Node(package="tf2_ros", executable="static_transform_publisher",
             arguments=["--frame-id", "map", "--child-frame-id", "odom"]),
        # 4 m x 4 m, 1 cm; başlangıç noktası ortada. Labirent hücre haritası kapalı.
        Node(package="roscar_sim", executable="haritalama", output="screen",
             parameters=[{"alan": 4.0, "n": 1, "pay": 0.0, "bos_sinir": 1.2,
                          "hucre_haritasi": False, "taramalar": taramalar,
                          "cikti": "~/.ros/roscar_gercek_harita.json"}]),
        Node(package="roscar_sim", executable="don_kesfet", output="screen",
             parameters=[{"aktif": kesif, "adim": float(arg("kesif_adim") or 0.30),
                          "dur_mesafe": 0.06, "guvenli": 0.15, "tarama_w": 0.4}]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("esp_ip", default_value="",
                              description="boş: aracın 8889 yayınından bul"),
        DeclareLaunchArgument("labirent", default_value="",
                              description="ör. labirent_1m: labirent keşfi (config/<ad>.json)"),
        DeclareLaunchArgument("kesif_adim", default_value="0.30",
                              description="serbest keşif: iki tarama arası en uzun yol (m)"),
        DeclareLaunchArgument("adim", default_value="", description="labirent hücre boyu (m), ör. 0.18"),
        DeclareLaunchArgument("n", default_value="", description="labirent bir kenardaki hücre sayısı"),
        DeclareLaunchArgument("kalinlik", default_value="", description="duvar kalınlığı (m)"),
        DeclareLaunchArgument("oto", default_value="true",
                              description="labirent: false = otomatik keşif yok, elle sür"),
        DeclareLaunchArgument("tam_kesif", default_value="true",
                              description="labirent: hedefte durma, bütün hücreleri gez"),
        DeclareLaunchArgument("kesif", default_value="false",
                              description="serbest alan: hemen dön-keşfete başla"),
        DeclareLaunchArgument("ekf", default_value="true",
                              description="robot_localization EKF (teker + gyro); false: köprü odometrisi"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("yan_tof", default_value="true",
                              description="sol/sağ VL53L0X takılı (J7/J8); false: yalnız ön"),
        DeclareLaunchArgument("nesne", default_value="",
                              description='aranan nesne(ler), roscar_kamera Türkçe adı, ör. "bardak"'),
        DeclareLaunchArgument("kamera", default_value="false",
                              description="true: arama olmadan da kamera + nesne tanıma"),
        DeclareLaunchArgument("kamera_url", default_value="oto",
                              description="oto: araçtan gelen /kamera/url; ya da http://<ip>:81/stream"),
        DeclareLaunchArgument("esik", default_value="0.35", description="nesne tanıma güven eşiği"),
        DeclareLaunchArgument("cevir", default_value="false",
                              description="true: kamera görüntüsünü tanımadan önce 180° çevir (ters görüntü)"),
        DeclareLaunchArgument("rosbridge", default_value="true",
                              description="ROS MCP için ws://localhost:9090"),
        OpaqueFunction(function=kur),
    ])
