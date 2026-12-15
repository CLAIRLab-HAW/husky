"""Package setup of the ``husky_launch`` ROS 2 package (ament_python)."""

from setuptools import find_packages, setup

package_name = "husky_launch"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Hannes Voss",
    maintainer_email="hannes.voss@haw-hamburg.de",
    description="What the husky launch files declare alike: whether their nodes respawn, and after how long.",
    license="MIT",
)
