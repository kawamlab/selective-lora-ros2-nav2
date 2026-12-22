import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'communication_confirm'
submodules = 'communication_confirm/submodules'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=["test", "test.*"]),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='klab_klab',
    maintainer_email='122339088+tokugi11@users.noreply.github.com',
    description='ROS 2 research implementation for selective LoRa state and velocity-command communication',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'parameter_server = communication_confirm.parameter_server:main',
            'agv_client = communication_confirm.agv_client:main',
            'agv_lora = communication_confirm.agv_lora:main',
            'pc_client = communication_confirm.pc_client:main',
            'pc_lora = communication_confirm.pc_lora:main',
            'pc_lora_estimate = communication_confirm.pc_lora_estimate:main',
            'pc_lora_estimate_kalman = communication_confirm.pc_lora_estimate_kalman:main',
            'multi_goal_navigator = communication_confirm.nav2_multi_goal:main',
            'tf_estimator_node = communication_confirm.tf_estimator_node:main',
            'tf_estimator_node_nontxt = communication_confirm.tf_estimator_node_nontxt:main',
            'experiment_observer = communication_confirm.experiment_observer:main',
        ],
    },
)
