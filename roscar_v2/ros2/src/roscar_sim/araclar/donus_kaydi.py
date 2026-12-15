#!/usr/bin/env python3
"""Yerinde dönüş sırasında IMU ve encoder yaw'ını 50 Hz kaydeder, karşılaştırır.

Araç kendi komutuyla döner (cmd_vel), kayıt CSV'ye yazılır ve özet basılır:
saniye saniye IMU/encoder açı artışı ve IMU'daki en büyük tek-örnek sıçraması.

Kullanım: python3 donus_kaydi.py [--w 1.0] [--sure 6.0] [--csv donus.csv]
"""
import argparse
import csv
import math
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu, JointState

TEKER_R, IZ = 0.01625, 0.0851


def yaw_q(q):
    return 2 * math.atan2(q.z, q.w)


def fark(a, b):
    return math.atan2(math.sin(a - b), math.cos(a - b))


class Kayit(Node):
    def __init__(self, w, sure):
        super().__init__("donus_kaydi")
        self.w, self.sure = w, sure
        self.pub = self.create_publisher(Twist, "cmd_vel", 10)
        self.create_subscription(Imu, "imu", self.imu_cb, qos_profile_sensor_data)
        self.create_subscription(JointState, "joint_states", self.js_cb, 20)
        self.imu_yaw = None          # tümlenmiş (sarmasız)
        self.imu_ham = None
        self.gz = 0.0
        self.js0 = None
        self.enc_yaw = 0.0
        self.satirlar = []
        self.t0 = time.time()
        self.create_timer(0.02, self.dongu)

    def imu_cb(self, m):
        y = yaw_q(m.orientation)
        if self.imu_ham is None:
            self.imu_ham, self.imu_yaw = y, 0.0
        else:
            self.imu_yaw += fark(y, self.imu_ham)
            self.imu_ham = y
        self.gz = m.angular_velocity.z

    def js_cb(self, m):
        if len(m.position) < 2:
            return
        if self.js0 is None:
            self.js0 = list(m.position)
        dl = (m.position[0] - self.js0[0]) * TEKER_R
        dr = (m.position[1] - self.js0[1]) * TEKER_R
        self.enc_yaw = (dr - dl) / IZ

    def dongu(self):
        t = time.time() - self.t0
        if self.imu_yaw is None or self.js0 is None:
            self.t0 = time.time()
            return
        tw = Twist()
        if 1.0 <= t < 1.0 + self.sure:
            tw.angular.z = self.w
        self.pub.publish(tw)
        self.satirlar.append((round(t, 3), math.degrees(self.imu_yaw), math.degrees(self.enc_yaw),
                              self.gz, tw.angular.z))
        if t > self.sure + 3.0:
            self.pub.publish(Twist())
            raise SystemExit


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--w", type=float, default=1.0)
    ap.add_argument("--sure", type=float, default=6.0)
    ap.add_argument("--csv", default="donus_kaydi.csv")
    a = ap.parse_args()
    rclpy.init()
    n = Kayit(a.w, a.sure)
    try:
        rclpy.spin(n)
    except SystemExit:
        pass
    finally:
        n.pub.publish(Twist())
    s = n.satirlar
    with open(a.csv, "w", newline="") as f:
        y = csv.writer(f)
        y.writerow(["t", "imu_deg", "enc_deg", "gz", "komut_w"])
        y.writerows(s)
    print(f"{len(s)} satır -> {a.csv}")
    print(" t(s)   IMU(°)   ENC(°)   fark(°)")
    son = -1
    for r in s:
        if int(r[0]) != son:
            son = int(r[0])
            print(f"{r[0]:5.1f} {r[1]:8.1f} {r[2]:8.1f} {r[1] - r[2]:8.1f}")
    print(f"SON  {s[-1][1]:8.1f} {s[-1][2]:8.1f} {s[-1][1] - s[-1][2]:8.1f}")
    sic = max(abs(s[i][1] - s[i - 1][1]) for i in range(1, len(s)))
    print(f"IMU en büyük tek adım (20 ms): {sic:.1f}°")


if __name__ == "__main__":
    main()
