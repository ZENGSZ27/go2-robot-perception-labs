from glob import glob
import os
from setuptools import setup

package_name = 'go2w_perception'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='george',
    maintainer_email='george@unitree-go2w.local',
    description='Go2-W perception and PointCloud2-to-LaserScan filtering',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'cloud_to_scan_node = go2w_perception.cloud_to_scan_node:main',
        ],
    },
)
