from glob import glob
import os

from setuptools import find_packages, setup

package_name = 'scout_mini_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Smit Patel',
    maintainer_email='smit.r.patel5@gmail.com',
    description='Human stop for the Scout Mini: halt when a person is in the forward corridor.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'human_stop = scout_mini_perception.human_stop_node:main',
        ],
    },
)
