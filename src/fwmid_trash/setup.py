from setuptools import setup
import glob
package_name = "fwmid_trash"
setup(
    name=package_name, version="0.1.0", packages=[package_name],
    data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]),
                ("share/" + package_name, ["package.xml"]),
                ("share/" + package_name + "/config", glob.glob("config/*")),
                ("share/" + package_name + "/launch", glob.glob("launch/*.py"))],
    install_requires=["setuptools"], zip_safe=True, maintainer="maintainer", maintainer_email="maintainer@example.com",
    description="FW-mid 巡视捡垃圾（巡逻→发现→站位→臂观察→抓取→分类放置），仿真识别/夹爪替身", license="Apache-2.0",
    entry_points={"console_scripts": [
        "picker = fwmid_trash.picker:main",
            "pgr_approach = fwmid_trash.pgr_approach:main", "sim_detector = fwmid_trash.sim_detector:main",
        "trash_spawner = fwmid_trash.trash_spawner:main", "grasp_attach = fwmid_trash.grasp_attach:main",
        "front_detector = fwmid_trash.front_detector:main",
        "tf_gap_monitor = fwmid_trash.tf_gap_monitor:main"]},
)
