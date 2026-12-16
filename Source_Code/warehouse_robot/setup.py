import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'warehouse_robot'

setup(
    name=package_name,
    version='0.0.1',
    packages=find_packages(exclude=['test']),
    data_files=[
        (
            'share/ament_index/resource_index/packages',
            ['resource/' + package_name]
        ),
        (
            'share/' + package_name,
            ['package.xml']
        ),
        (
            os.path.join('share', package_name, 'launch'),
            glob('launch/*.launch.py')
        ),
        (
            os.path.join('share', package_name, 'worlds'),
            glob('worlds/*.sdf')
        ),
        (
            os.path.join('share', package_name, 'config'),
            glob('config/*.json')
        ),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='Cristian J. Segarra Marcucci',
    maintainer_email='warehouse-robot@example.invalid',
    description=(
        'Autonomous Parts Delivery in a '
        'Simulated Manufacturing Warehouse'
    ),
    license='LicenseRef-NotSpecified',
    entry_points={
        'console_scripts': [
        ],
    },
)
