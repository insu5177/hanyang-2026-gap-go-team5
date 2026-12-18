from glob import glob

from setuptools import find_packages, setup


package_name = 'f1tenth_section_switch'

setup(
    name=package_name,
    version='0.3.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        ('share/' + package_name + '/models', glob('models/*.npz')),
        ('share/' + package_name + '/config', glob('config/*.yaml')),
        ('share/' + package_name + '/launch', glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools', 'numpy'],
    zip_safe=True,
    maintainer='F1TENTH Team 5',
    maintainer_email='team@example.invalid',
    description='Camera and LiDAR section switching with isolated preview',
    license='MIT',
    entry_points={
        'console_scripts': [
            'sac_hybrid = f1tenth_section_switch.sac_node:main',
            'section_switch = f1tenth_section_switch.node:main',
            'camera_cmd_adapter = f1tenth_section_switch.camera_node:main',
            'stamped_lane_detector = f1tenth_section_switch.stamped_lane_node:main',
            'yellow_lane_filter = f1tenth_section_switch.yellow_filter:main',
        ],
    },
)
