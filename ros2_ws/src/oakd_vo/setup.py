from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'oakd_vo'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name],
        ),
        (
            os.path.join('share', package_name),
            ['package.xml'],
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py'),
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.yaml'),
        ),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='mayank',
    maintainer_email='mayankkhatwani007@gmail.com',
    description='Stereo RGB-D visual odometry integration for OAK-D cameras',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'camera_diagnostic = oakd_vo.oakd_camera_node:main',
            'visual_odometry = oakd_vo.visual_odometry_node:main',
        ],
    },
)
