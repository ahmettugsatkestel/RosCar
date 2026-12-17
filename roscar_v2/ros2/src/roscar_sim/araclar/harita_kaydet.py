#!/usr/bin/env python3
"""/map (OccupancyGrid) haritasını PGM + YAML (map_server biçimi) ve büyütülmüş PNG olarak kaydeder.

Kullanım: python3 harita_kaydet.py [cikti_adi]   (varsayılan ~/ros2_workspaces/RosCar/roscar_v2/haritalar/harita)
"""
import os
import sys

import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile


def main():
    ad = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else
                            "~/ros2_workspaces/RosCar/roscar_v2/haritalar/harita")
    rclpy.init()
    n = rclpy.create_node("harita_kaydet")
    gelen = []
    for dur in (DurabilityPolicy.TRANSIENT_LOCAL, DurabilityPolicy.VOLATILE):
        n.create_subscription(OccupancyGrid, "map", gelen.append, QoSProfile(depth=1, durability=dur))
    while not gelen:
        rclpy.spin_once(n, timeout_sec=0.5)
    m = gelen[0]
    w, h = m.info.width, m.info.height
    v = np.array(m.data, dtype=np.int16).reshape(h, w)
    img = np.full((h, w), 205, np.uint8)          # bilinmiyor: gri
    img[(v >= 0) & (v < 25)] = 254                # boş: beyaz
    img[v >= 65] = 0                              # dolu: siyah
    img = np.flipud(img)                          # PGM üst satır = en büyük y

    # yalnız görülen bölgeyi kırp (10 cm pay)
    gor = np.argwhere(img != 205)
    if len(gor):
        pay = int(0.10 / m.info.resolution)
        r0, c0 = np.maximum(gor.min(0) - pay, 0)
        r1, c1 = np.minimum(gor.max(0) + pay + 1, [h, w])
    else:
        r0, c0, r1, c1 = 0, 0, h, w
    kirp = img[r0:r1, c0:c1]
    ox = m.info.origin.position.x + c0 * m.info.resolution
    oy = m.info.origin.position.y + (h - r1) * m.info.resolution

    os.makedirs(os.path.dirname(ad), exist_ok=True)
    with open(ad + ".pgm", "wb") as f:
        f.write(f"P5\n{kirp.shape[1]} {kirp.shape[0]}\n255\n".encode())
        f.write(kirp.tobytes())
    with open(ad + ".yaml", "w") as f:
        f.write(f"image: {os.path.basename(ad)}.pgm\nmode: trinary\nresolution: {m.info.resolution}\n"
                f"origin: [{ox:.3f}, {oy:.3f}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\n"
                f"free_thresh: 0.25\n")
    try:
        from PIL import Image
        Image.fromarray(kirp).resize((kirp.shape[1] * 4, kirp.shape[0] * 4), Image.NEAREST).save(ad + ".png")
    except ImportError:
        pass
    print(f"kaydedildi: {ad}.pgm/.yaml/.png  ({kirp.shape[1]}x{kirp.shape[0]} hücre, "
          f"{kirp.shape[1] * m.info.resolution:.2f} x {kirp.shape[0] * m.info.resolution:.2f} m), "
          f"boş {int((kirp == 254).sum())}, dolu {int((kirp == 0).sum())} hücre")
    n.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
