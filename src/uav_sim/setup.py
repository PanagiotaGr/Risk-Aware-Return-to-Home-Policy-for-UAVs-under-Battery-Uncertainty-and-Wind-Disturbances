from setuptools import setup

package_name = 'uav_sim'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='panagiotagrosd',
    maintainer_email='panagiotagrosdouli@gmail.com',
    description='Vehicle, wind, battery and recording nodes for the RTH simulation',
    license='MIT',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'uav_sim = uav_sim.sim_node:main',
            'mission_manager = uav_sim.mission_manager:main',
            'wind_field = uav_sim.wind_field:main',
            'battery_estimator = uav_sim.battery_estimator:main',
            'flight_recorder = uav_sim.flight_recorder:main',
            'flight_view = uav_sim.flight_view:main',
        ],
    },
)
