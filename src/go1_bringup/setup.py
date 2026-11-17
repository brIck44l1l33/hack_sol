from glob import glob

from setuptools import setup

package_name = 'go1_bringup'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='hack_sol team',
    maintainer_email='team@example.com',
    description='Launch-файлы заданий T2–T5 и узел-заглушка для проверки T1',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'stub_node = go1_bringup.stub_node:main',
        ],
    },
)
