import os
from glob import glob
from setuptools import Extension, find_packages, setup

package_name = 'camera_perception'

setup(
    name=package_name,
    version='0.0.0',
    ext_modules=[Extension(
        'camera_perception._tape_native',
        ['camera_perception/tape_native.cpp'],
        language='c++', extra_compile_args=['-O3', '-std=c++11', '-ffp-contract=off'],
    )],
    packages=find_packages(exclude=['test']),
    data_files=[
    ('share/ament_index/resource_index/packages',
        ['resource/' + package_name]),
    ('share/' + package_name, ['package.xml']),
    (os.path.join('share', package_name, 'launch'),
        glob('launch/*.launch.py')),
    (os.path.join('share', package_name, 'config'),
        ['config/flir_camera.yaml', 'config/yolo11n.pt']),
],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='gaeun',
    maintainer_email='gaeun@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
        entry_points={
    'console_scripts': [
        'camera_node = camera_perception.camera_node:main',
        'bev_node = camera_perception.bev_node:main',
        'lane_detection = camera_perception.lane_detection:main',
        'lane_following = camera_perception.lane_following:main',
        'yolo_detection = camera_perception.yolo_detection:main',
	'undistort_node = camera_perception.undistort_node:main' ,
    ],
},
)
