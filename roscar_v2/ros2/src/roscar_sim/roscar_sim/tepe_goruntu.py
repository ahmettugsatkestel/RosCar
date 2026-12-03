"""Tepe kamerasından bir kare alıp PNG olarak kaydeder (robotu yukarıdan görmek için).

  ros2 run roscar_sim tepe_goruntu [dosya.png]     # varsayılan ~/.ros/tepe_kamera.png
"""
import os
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


def main():
    rclpy.init()
    dosya = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith("--")
                               else "~/.ros/tepe_kamera.png")
    n = Node("tepe_goruntu")
    kare = []
    n.create_subscription(Image, "tepe_kamera", lambda m: kare.append(m), qos_profile_sensor_data)
    while rclpy.ok() and not kare:
        rclpy.spin_once(n, timeout_sec=0.5)
    m = kare[0]
    goruntu = np.frombuffer(bytes(m.data), dtype=np.uint8).reshape(m.height, m.width, -1)[:, :, :3]
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    plt.imsave(dosya, goruntu)
    print("kaydedildi:", dosya)


if __name__ == "__main__":
    main()
