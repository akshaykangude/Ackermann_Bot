import os
from glob import glob
from setuptools import setup

package_name = 'ackermann_bot'


def files(pattern):
    return [f for f in glob(pattern) if os.path.isfile(f)]


setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name, package_name + '.gui'],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), files('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), files('urdf/*')),
        (os.path.join('share', package_name, 'worlds'), files('worlds/*')),
        (os.path.join('share', package_name, 'config'), files('config/*')),
        (os.path.join('share', package_name, 'rviz'), files('rviz/*')),
        (os.path.join('share', package_name, 'web'), files('ackermann_bot/web/*')),
        (os.path.join('share', package_name, 'docs'), files('docs/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Akshay Kangude',
    maintainer_email='akshaykangude35@gmail.com',
    description='Ackermann robot on Raspberry Pi 5 with sim, RViz and live dashboard',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'base_driver = ackermann_bot.base_driver:main',
            'wit_imu = ackermann_bot.wit_imu_node:main',
            'dashboard = ackermann_bot.dashboard_node:main',
            'demo_drive = ackermann_bot.demo_drive:main',
            'control_center = ackermann_bot.gui.app:main',
        ],
    },
)
