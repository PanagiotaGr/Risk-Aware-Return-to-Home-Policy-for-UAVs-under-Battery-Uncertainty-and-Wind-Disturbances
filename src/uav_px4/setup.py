from setuptools import setup

package_name = "uav_px4"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Panagiota Grosdouli",
    maintainer_email="panagiotagrosdouli@gmail.com",
    description="PX4 SITL adapters for the risk-aware RTH research stack",
    license="MIT",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "offboard_mission = uav_px4.offboard_mission:main",
            "ground_station = uav_px4.ground_station:main",
            "telemetry_adapter = uav_px4.telemetry_adapter:main",
            "mission_executor = uav_px4.mission_executor:main",
            "deterministic_scenario = uav_px4.deterministic_scenario:main",
            "sitl_probe = uav_px4.sitl_probe:main",
            "navigation_view = uav_px4.navigation_view:main",
            "evidence_recorder = uav_px4.evidence_recorder:main",
            "risk_route_sitl = uav_px4.risk_route_sitl:main",
            "route_sitl_fixture = uav_px4.route_sitl_fixture:main",
        ],
    },
)
