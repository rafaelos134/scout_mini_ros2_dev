from setuptools import find_packages, setup

package_name = "ip_camera"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages",
            ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", ["launch/axis.launch.py", "launch/axis_snapshot.launch.py"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="scout",
    maintainer_email="oraculoclaudio@gmail.com",
    description="Le um stream RTSP (camera IP Axis) via OpenCV e publica sensor_msgs/Image.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "rtsp_node = ip_camera.rtsp_node:main",
            "snapshot_node = ip_camera.snapshot_node:main",
            "ptz_node = ip_camera.ptz_node:main",
        ],
    },
)
