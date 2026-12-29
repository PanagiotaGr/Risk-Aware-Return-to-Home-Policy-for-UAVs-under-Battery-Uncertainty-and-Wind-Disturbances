from setuptools import setup

package_name = 'uav_planner'

setup(
    name=package_name,
    version='0.2.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Panagiota Grosdouli',
    maintainer_email='panagiotagrosdouli@gmail.com',
    description='ROS 2 adapter for the core risk-aware mission supervisor',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'uav_planner = uav_planner.planner_node:main',
            'baseline_planner = uav_planner.baseline_node:main',
        ],
    },
)
