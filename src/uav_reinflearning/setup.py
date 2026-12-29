from glob import glob
import os

from setuptools import setup

package_name = 'uav_reinflearning'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Panagiota Grosdouli',
    maintainer_email='panagiotagrosdouli@gmail.com',
    description='Q-learning return policy: surrogate training and ROS 2 agent',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'uav_agent = uav_reinflearning.agent_node:main',
            'train_q_policy = uav_reinflearning.train:main',
        ],
    },
)
