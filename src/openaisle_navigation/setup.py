from pathlib import Path

from setuptools import setup

setup(
    name="openaisle_navigation",
    version="0.2.0",
    packages=["openaisle_navigation"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/openaisle_navigation"]),
        ("share/openaisle_navigation", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    description="Robot heartbeats, docking and frontier exploration.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
            "robot_status = openaisle_navigation.nodes:robot_status_main",
            "dock_server = openaisle_navigation.nodes:dock_server_main",
            "frontier_explorer = openaisle_navigation.nodes:frontier_explorer_main",
    ]},
)
