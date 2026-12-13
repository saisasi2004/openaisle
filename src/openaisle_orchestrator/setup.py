from pathlib import Path

from setuptools import setup

setup(
    name="openaisle_orchestrator",
    version="0.2.0",
    packages=["openaisle_orchestrator"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/openaisle_orchestrator"]),
        ("share/openaisle_orchestrator", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    description="Authoritative task engine, inventory, orders, aisle reservations and replenishment.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
            "orchestrator_node = openaisle_orchestrator.orchestrator_node:main",
    ]},
)
