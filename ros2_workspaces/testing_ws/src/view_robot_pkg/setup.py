import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'view_robot_pkg'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        
        # --- TÜM MİMARİ DOSYALARIN DİNAMİK OLARAK SHARE DİZİNİNE AKTARILMASI ---
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        # Tüm URDF ve XACRO uzantılarını yakalaması için *.* kullanıldı:
        (os.path.join('share', package_name, 'urdf'), glob(os.path.join('urdf', '*.*'))),
        # Mesh dosyalarında büyük/küçük harf (STL/stl/dae) hatasını önlemek için *.* kullanıldı:
        (os.path.join('share', package_name, 'meshes'), glob(os.path.join('meshes', '*.*'))),
        (os.path.join('share', package_name, 'rviz'), glob(os.path.join('rviz', '*.rviz'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='owner',
    maintainer_email='ahmet@selcuk.edu.tr',
    description=' Karar/Kontrol Paketi',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'encoder_odometry = view_robot_pkg.encoder_odometry:main',
            'task_b_node = view_robot_pkg.task_b_node:main',
            'mission_commander = view_robot_pkg.mission_commander:main',
            'circle_commander = view_robot_pkg.circle_commander:main',
            'path_tracker = view_robot_pkg.path_tracker:main',
            'twin_commander = view_robot_pkg.twin_commander:main',
            'memory_commander = view_robot_pkg.memory_commander:main',
            'imu_fusion = view_robot_pkg.imu_fusion:main',
        ],
    },
)
