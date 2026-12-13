from pathlib import Path

from setuptools import setup

setup(
    name="openaisle_perception",
    version="0.2.0",
    packages=["openaisle_perception"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/openaisle_perception"]),
        ("share/openaisle_perception", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    description="ArUco shelf detection, RGB-D slot analysis and shelf registration.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
            "slot_observer = openaisle_perception.nodes:slot_observer_main",
            "shelf_registrar = openaisle_perception.nodes:shelf_registrar_main",
    ]},
)
