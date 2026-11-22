from glob import glob
from setuptools import setup

setup(name='robomini_vision', version='1.0.0', packages=['robomini_vision'],
      data_files=[('share/ament_index/resource_index/packages', ['resource/robomini_vision']),
                  ('share/robomini_vision', ['package.xml']),
                  ('share/robomini_vision/config', glob('config/*.yaml'))],
      install_requires=['setuptools'], zip_safe=True,
      maintainer='ROBOMINI vision project', maintainer_email='local@example.invalid',
      description='Image-based ROBOMINI lamp recognition, pose estimation and predictive aiming.',
      license='MIT', entry_points={'console_scripts': ['vision_node = robomini_vision.node:main',
                   'camera_node = robomini_vision.camera:main', 'serial_bridge = robomini_vision.serial_bridge:main',
                   'assessment = robomini_vision.assessment:main']})
