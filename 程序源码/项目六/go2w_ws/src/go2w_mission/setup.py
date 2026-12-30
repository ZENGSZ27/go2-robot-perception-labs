from setuptools import setup

package_name = 'go2w_mission'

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
    description='Go2-W competition finite state machine mission controller',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'competition_fsm = go2w_mission.competition_fsm:main',
        ],
    },
)
