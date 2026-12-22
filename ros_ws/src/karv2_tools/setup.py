from setuptools import find_packages, setup

package_name = "karv2_tools"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    package_data={package_name: ["static/manual.html"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="Krishiv",
    maintainer_email="krishiv@karv2.local",
    description="CLI, Textual TUI, calibration wizards, and diagnostics for KarV2.",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "karv2 = karv2_tools.cli:main",
            "karv2_manual_web = karv2_tools.manual_web:main",
        ],
    },
)
