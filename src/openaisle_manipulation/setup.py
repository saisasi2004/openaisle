from pathlib import Path

from setuptools import setup

setup(
    name="openaisle_manipulation",
    version="0.2.0",
    packages=["openaisle_manipulation"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/openaisle_manipulation"]),
        ("share/openaisle_manipulation", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    description="Pick and place action servers for the fixed angled dual-tool wrist.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
            "manipulation_server = openaisle_manipulation.manipulation_server:main",
    ]},
)
