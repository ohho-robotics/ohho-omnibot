from setuptools import setup, find_packages
import os
from glob import glob

package_name = "ohho_webrtc"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test", "tests"]),
    package_data={"ohho_webrtc": ["static/index.html"]},
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (
            os.path.join("share", package_name, "static"),
            ["ohho_webrtc/static/index.html"],
        ),
    ],
    install_requires=["setuptools", "numpy", "pyyaml"],
    extras_require={"media": ["aiortc>=1.9,<1.18"]},
    zip_safe=True,
    maintainer="Varun Vaidhiya",
    maintainer_email="varunvaidhiya@example.com",
    description="Robot-side WebRTC streamer for OmniBot camera topics",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "ohho-webrtc = ohho_webrtc.cli:main",
            "webrtc_streamer = ohho_webrtc.node:main",
        ],
    },
)
