from setuptools import find_packages, setup
import os
from glob import glob

package_name = 'autopilot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='max',
    maintainer_email='maxime.ringler@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'takeoff = autopilot.takeoff:main',
            'tf_broadcaster = autopilot.drone_tf_broadcaster:main',
            'keyboard_control = autopilot.keyboard_control:main',
            'nav2_bridge = autopilot.nav2_px4_bridge:main',
        ],
    },
)
