from glob import glob
from setuptools import setup

name = "karv2_gazebo"
setup(
    name=name, version="0.1.0", packages=[name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + name]),
        ("share/" + name, ["package.xml"]),
        ("share/" + name + "/launch", glob("launch/*.launch.py")),
        ("share/" + name + "/worlds", glob("worlds/*.sdf")),
    ],
    install_requires=["setuptools"], tests_require=["pytest"],
    entry_points={"console_scripts": ["gazebo_mcu = karv2_gazebo.adapter:main"]},
)
