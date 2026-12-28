from setuptools import setup

package_name = 'go2w_driver'

setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/config', ['config/go2_edu_lidar.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='george',
    maintainer_email='george@unitree-go2w.local',
    description='Unitree Go2-W driver bridges',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'cmd_vel_bridge = go2w_driver.cmd_vel_bridge:main',
            'real_slam_bridge = go2w_driver.real_slam_bridge:main',
            'sim_odom_bridge = go2w_driver.sim_odom_bridge:main',
        ],
    },
)
