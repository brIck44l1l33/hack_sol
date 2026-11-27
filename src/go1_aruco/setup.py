from setuptools import setup
setup(name='go1_aruco',version='0.1.1',packages=['go1_aruco'],
 data_files=[('share/ament_index/resource_index/packages',['resource/go1_aruco']),
             ('share/go1_aruco',['package.xml'])],install_requires=['setuptools'],zip_safe=True,
 maintainer='hack_sol team',maintainer_email='team@example.com',
 description='Five-camera dual-scale DICT_4X4_50 detections for Go1 T5',license='Apache-2.0',
 entry_points={'console_scripts':['detector = go1_aruco.detector_node:main',
                                 'detector_node = go1_aruco.detector_node:main']})
