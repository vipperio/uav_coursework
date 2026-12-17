from glob import glob

from setuptools import find_packages, setup

PACKAGE_NAME = 'uav_mission'

setup(
    name=PACKAGE_NAME,
    version='0.1.0',
    packages=find_packages(exclude=['test', 'test.*']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + PACKAGE_NAME]),
        ('share/' + PACKAGE_NAME, ['package.xml']),
        ('share/' + PACKAGE_NAME + '/config', glob('config/*.yaml') + glob('config/*.lua')
         + glob('config/*.config') + glob('config/*.rviz')),
        ('share/' + PACKAGE_NAME + '/config/scenarios', glob('config/scenarios/*.yaml')),
        ('share/' + PACKAGE_NAME + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='vipperio',
    maintainer_email='vipperio@users.noreply.github.com',
    description='Autonomous UAV mission: mapping, A* planning, path following, replanning.',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        f'{name} = {PACKAGE_NAME}.nodes.{name}:main'
        for name in ('mission_manager', 'planner', 'path_follower', 'safety_monitor',
                     'mission_logger', 'obstacle_placer', 'sensor_relay',
                     'demo_visualizer')]},
)
