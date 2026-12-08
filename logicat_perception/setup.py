from glob import glob

from setuptools import setup

package_name = "logicat_perception"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml", "README.md"]),
        ("share/" + package_name + "/config", glob("config/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="LogiCat",
    maintainer_email="noreply@example.com",
    description="/detect action server: floor objects, floor plane, bin AprilTags",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={"console_scripts": ["detect_server = logicat_perception.detect_server:main",
                                  "detect_check = logicat_perception.detect_check:main"]},
)
