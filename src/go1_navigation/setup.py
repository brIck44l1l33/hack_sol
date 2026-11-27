from glob import glob
from setuptools import setup
setup(name='go1_navigation', version='0.1.43', packages=['go1_navigation'],
      data_files=[('share/ament_index/resource_index/packages',['resource/go1_navigation']),
                  ('share/go1_navigation',['package.xml']),
                  ('share/go1_navigation/launch',glob('launch/*.py')),
                  ('share/go1_navigation/config',glob('config/*'))],
      install_requires=['setuptools'], zip_safe=True, maintainer='hack_sol team',
      maintainer_email='team@example.com', description='Go1 T5 online SLAM and Nav2 exploration',
      license='Apache-2.0', entry_points={'console_scripts':[
          'turn_path_server = go1_navigation.turn_path_server:main',
          'mission_manager = go1_navigation.mission:main',
          'perception = go1_navigation.perception:main',
          'command_guard = go1_navigation.command_guard:main',
          'scan_self_filter = go1_navigation.scan_self_filter:main']})
