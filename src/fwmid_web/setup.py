from setuptools import setup
import glob
package_name = "fwmid_web"
setup(name=package_name, version="0.1.0", packages=[package_name],
      data_files=[("share/ament_index/resource_index/packages", ["resource/" + package_name]), ("share/" + package_name, ["package.xml"]),
                  ("share/" + package_name + "/www", glob.glob("www/*")), ("share/" + package_name + "/launch", glob.glob("launch/*.py"))],
      install_requires=["setuptools"], zip_safe=True, maintainer="maintainer", maintainer_email="maintainer@example.com",
      description="FW-mid 网页客户端（rosbridge + 静态页）", license="Apache-2.0",
      entry_points={"console_scripts": ["web_server = fwmid_web.web_server:main"]})
