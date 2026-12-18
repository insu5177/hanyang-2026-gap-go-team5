from glob import glob
from setuptools import find_packages, setup

setup(
    name='f1tenth_current_control', version='0.1.0', packages=find_packages(),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/f1tenth_current_control']),
        ('share/f1tenth_current_control', ['package.xml']),
        ('share/f1tenth_current_control/config', glob('config/*.yaml')),
        ('share/f1tenth_current_control/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'], zip_safe=True,
    maintainer='Project team', maintainer_email='maintainer@example.com',
    description='F1TENTH current-command longitudinal control', license='MIT',
    entry_points={'console_scripts': [
        'current_controller = f1tenth_current_control.current_node:main',
        'joy_reference = f1tenth_current_control.joy_reference:main',
        'path_tracker = f1tenth_current_control.path_node:main',
    ]},
)
