from pathlib import Path

from setuptools import setup

setup(
    name="openaisle_layout",
    version="0.2.0",
    packages=["openaisle_layout"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/openaisle_layout"]),
        ("share/openaisle_layout", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    description="Validated YAML configuration and deterministic store generation (AisleBuilder).",
    license="Apache-2.0",
    entry_points={"console_scripts": [
            "openaisle_layout = openaisle_layout.__main__:main",
    ]},
)
