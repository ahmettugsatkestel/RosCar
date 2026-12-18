import os
from glob import glob

from setuptools import setup

paket = "roscar_sim"


def dosyalar(klasor, desen="*"):
    return (os.path.join("share", paket, klasor), glob(os.path.join(klasor, desen)))


setup(
    name=paket,
    version="0.1.0",
    packages=[paket],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + paket]),
        ("share/" + paket, ["package.xml"]),
        dosyalar("launch", "*.py"),
        dosyalar("urdf"),
        dosyalar("meshes"),
        dosyalar("worlds"),
        dosyalar("config"),
        dosyalar("rviz"),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="ahmettugsatkestel",
    maintainer_email="ahmettugsatkestel@users.noreply.github.com",
    description="RosCar v2 Gazebo Harmonic labirent simülasyonu (ön VL53L0X)",
    license="MIT",
    entry_points={
        "console_scripts": [
            "tof_menzil = roscar_sim.tof_menzil:main",
            "labirent_rviz = roscar_sim.labirent_rviz:main",
            "kesif = roscar_sim.kesif:main",
            "haritalama = roscar_sim.haritalama:main",
            "tepe_goruntu = roscar_sim.tepe_goruntu:main",
            "sekil_bul = roscar_sim.sekil_bul:main",
            "roscar_kopru = roscar_sim.roscar_kopru:main",
            "don_kesfet = roscar_sim.don_kesfet:main",
            "roscar_klavye = roscar_sim.roscar_klavye:main",
            "nesne_konum = roscar_sim.nesne_konum:main",
        ],
    },
)
