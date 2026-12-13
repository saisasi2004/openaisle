from pathlib import Path

from setuptools import setup

setup(
    name="openaisle_analytics",
    version="0.2.0",
    packages=["openaisle_analytics"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/openaisle_analytics"]),
        ("share/openaisle_analytics", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    description="Telemetry collection, store analytics, heatmaps and recommendations.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
            "collector_node = openaisle_analytics.collector_node:main",
    ]},
)
