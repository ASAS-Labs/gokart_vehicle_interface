from setuptools import setup
import os
from glob import glob

package_name = 'gokart_vehicle_interface'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.xml')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'pyserial'],
    zip_safe=True,
    maintainer='Nishant',
    maintainer_email='nishantpushparaju@gmail.com',
    description='Autoware <-> ESP32 vehicle interface for the go-kart',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'vehicle_interface = gokart_vehicle_interface.vehicle_interface:main',
        ],
    },
)
