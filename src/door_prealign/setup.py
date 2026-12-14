from glob import glob

from setuptools import setup

package_name = "door_prealign"
setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/config", glob("config/*")),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="FW-mid",
    maintainer_email="maintainer@example.com",
    description="窄门预判 + 预对正（Nav2 之上的一层，不发速度指令）",
    license="Apache-2.0",
    entry_points={"console_scripts": ["door_prealign_node = door_prealign.node:main"]},
)
