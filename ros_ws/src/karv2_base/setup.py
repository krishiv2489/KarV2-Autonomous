from setuptools import find_packages, setup

package_name = "karv2_base"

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
    description="Base kinematics, IMU/odometry publisher, and safety supervisor for KarV2.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "karv2_base_node = karv2_base.base_supervisor_node:main",
            "karv2_sim_mcu_node = karv2_base.sim_mcu_node:main",
            "karv2_ranges = karv2_base.range_node:main",
        ],
    },
)
