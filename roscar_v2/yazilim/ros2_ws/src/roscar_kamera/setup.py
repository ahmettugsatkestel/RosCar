from glob import glob
from setuptools import setup

paket = "roscar_kamera"
setup(
    name=paket,
    version="0.1.0",
    packages=[paket],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + paket]),
        ("share/" + paket, ["package.xml"]),
        ("share/" + paket + "/launch", glob("launch/*.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="RosCar v2 kamera: JPEG yayını ve hazır nesne tanıma",
    license="MIT",
    tests_require=["pytest"],
    entry_points={"console_scripts": [
        "kamera_yayin = roscar_kamera.kamera_yayin:main",
        "nesne_tani = roscar_kamera.nesne_tani:main",
    ]},
)
