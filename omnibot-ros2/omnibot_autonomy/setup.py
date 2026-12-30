from glob import glob

from setuptools import setup

package_name = "omnibot_autonomy"

setup(
    name=package_name,
    version="1.0.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.launch.py")),
        ("share/" + package_name + "/config/plans", glob("config/plans/*.json")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="varunvaidhiya",
    maintainer_email="varun@ohho-robotics.com",
    description="Splits a task between base and arm, and picks a method for each",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "autonomy_manager = omnibot_autonomy.autonomy_manager_node:main",
            "sim_object_pose = omnibot_autonomy.sim_object_pose:main",
        ],
    },
)
