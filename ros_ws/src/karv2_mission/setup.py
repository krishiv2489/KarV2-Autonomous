from setuptools import find_packages, setup

package_name = "karv2_mission"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Krishiv",
    maintainer_email="krishiv@karv2.local",
    description="Competition mission state machine and Nav2 action orchestrator for KarV2.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "karv2_mission_node = karv2_mission.mission_node:main",
            "karv2_stop_sign_node = karv2_mission.stop_sign_detector:main",
        ],
    },
)
