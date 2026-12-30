from setuptools import setup

package_name = 'go2w_docking'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='george',
    maintainer_email='george@unitree-go2w.local',
    description='Go2-W LiDAR precision shelf docking node',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'lidar_docking = go2w_docking.lidar_docking:main',
        ],
    },
)
