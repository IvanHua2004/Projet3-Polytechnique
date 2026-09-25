from setuptools import find_packages, setup

package_name = "go2_controller"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="INF3995-102",
    maintainer_email="INF3995-102@poly.com",
    description="Starts and stops mission algorithms for the website backend, over rosbridge.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "node_controller = go2_controller.node_controller:main",
        ],
    },
)
