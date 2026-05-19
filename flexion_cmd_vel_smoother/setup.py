from setuptools import find_packages, setup

package_name = "flexion_cmd_vel_smoother"

setup(
    name=package_name,
    version="0.0.1",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (
            "share/" + package_name + "/launch",
            ["launch/cmd_vel_smoother.launch.py", "launch/cmd_vel_pipeline.launch.py"],
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="flexion",
    maintainer_email="devnull@example.com",
    description="CmdVel smoother with accel/decel limits",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "cmd_vel_smoother = flexion_cmd_vel_smoother.cmd_vel_smoother:main",
            "cmd_vel_mux = flexion_cmd_vel_smoother.cmd_vel_mux:main",
        ],
    },
)
