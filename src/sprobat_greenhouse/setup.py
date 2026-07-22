import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'sprobat_greenhouse'


def data_files():
    files = [
        ('share/ament_index/resource_index/packages',
         [os.path.join('resource', package_name)]),
        (os.path.join('share', package_name), ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.xml')),
    ]
    return files


setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=data_files(),
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='Valentin Biller',
    maintainer_email='valentin.biller@online.de',
    description='Sprobat Greenhouse Demonstration',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mission_node = sprobat_greenhouse.mission_node:main',
            'world_markers_node = sprobat_greenhouse.world_markers_node:main',
        ],
    },
)
