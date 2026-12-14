from setuptools import setup

package_name = "robotics_final"
nodes = ["line_follower", "mission_manager", "so101_pick_place", "so101_mode_mux", "so101_teleop",
         "leader_udp_sender", "r1_check", "teleop_check"]

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    description="Isaac Sim Duckiebot + SO-101 loading mission",
    license="Apache-2.0",
    entry_points={"console_scripts": [f"{n} = {package_name}.{n}:main" for n in nodes]},
)
