from glob import glob
from setuptools import setup

paket = "roscar_harita"
setup(
    name=paket,
    version="0.1.0",
    packages=[paket],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + paket]),
        ("share/" + paket, ["package.xml"]),
        ("share/" + paket + "/launch", glob("launch/*.py")),
        ("share/" + paket + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="RosCar v2 dönerek tarama ile harita",
    license="MIT",
    entry_points={"console_scripts": ["odom_tf = roscar_harita.odom_tf:main"]},
)
