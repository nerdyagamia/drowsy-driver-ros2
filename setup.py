import os
from glob import glob
from setuptools import setup

package_name = 'drowsy_car'


def files(pattern):
    return [f for f in glob(pattern) if os.path.isfile(f)]


setup(
    name=package_name,
    version='1.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'launch'), files('launch/*.py')),
        (os.path.join('share', package_name, 'config'), files('config/*')),
        (os.path.join('share', package_name, 'urdf'), files('urdf/*')),
        (os.path.join('share', package_name, 'worlds'), files('worlds/*.sdf')),
        (os.path.join('share', package_name, 'models'), files('models/*')),
        
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nerdyagamia',
    maintainer_email='nerdyagamia@users.noreply.github.com',
    description='Drowsy driver pull-over system (camera + ROS 2 + Gazebo + Arduino)',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'detector = drowsy_car.detector_node:main',
            'controller = drowsy_car.controller_node:main',
            'alarm = drowsy_car.alarm_node:main',
            'motor_mixer = drowsy_car.motor_mixer:main',
            'sim_sonar = drowsy_car.sim_nodes:sonar_main',
            'sim_traffic = drowsy_car.sim_nodes:traffic_main',
            'sim_blinker = drowsy_car.sim_nodes:blinker_main',
            'standalone_sim = drowsy_car.standalone_sim:main',
            'train_eye_classifier = drowsy_car.train_eye_classifier:main',
        ],
    },
)
