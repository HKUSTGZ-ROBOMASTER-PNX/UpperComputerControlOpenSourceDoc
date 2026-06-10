from glob import glob
import os

from generate_parameter_library_py.setup_helper import generate_parameter_module
from setuptools import find_packages, setup


package_name = 'arm_data_recorder'

generate_parameter_module(
    'arm_data_recorder_parameters',
    os.path.join(os.path.dirname(__file__), 'config', 'arm_data_recorder_parameters.yaml'),
)

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pnx',
    maintainer_email='183842220@qq.com',
    description='Record selected JointState data to CSV for arm parameter identification',
    license='Apache-2.0',
    extras_require={
        'test': ['pytest'],
    },
    entry_points={
        'console_scripts': [
            'arm_data_recorder_node = arm_data_recorder.arm_data_recorder_node:main',
        ],
    },
)
