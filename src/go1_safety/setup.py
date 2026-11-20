import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'go1_safety'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'models'),
            glob('models/*.xml') + glob('models/*.csv') + glob('models/*.md')),
        (os.path.join('share', package_name, 'models', 'assets'),
    	    glob('models/assets/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Hack Go1 Team',
    maintainer_email='team@example.com',
    description='Safety Block for Unitree Go1',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'safety_node = go1_safety.safety_node:main',
        ],
    },
)
