from glob import glob
from setuptools import find_packages, setup

package_name = 'go1_rl_controller'
setup(
    name=package_name, version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/models', glob('models/*.onnx') + glob('models/*.json')),
    ],
    install_requires=['setuptools', 'numpy', 'PyYAML', 'onnxruntime==1.22.1'],
    zip_safe=False,
    maintainer='Hack Go1 Team', maintainer_email='team@example.com',
    description='CPU ONNX locomotion controller for Unitree Go1 T3',
    license='Apache-2.0',
    entry_points={'console_scripts': [
        'controller_node = go1_rl_controller.controller_node:main',
    ]},
)
