from setuptools import setup

package_name = 'go2w_safety'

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
    description='Go2-W competition safety monitor and velocity multiplexer',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'safety_monitor = go2w_safety.safety_monitor:main',
        ],
    },
)
