from setuptools import setup
import os
from glob import glob
package_name = 'falak_localization'
setup(
    name=package_name, version='0.1.0', packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'], zip_safe=True,
    entry_points={'console_scripts': [
        'lidar_imu_localizer = falak_localization.localizer:main',
    ]},
)
