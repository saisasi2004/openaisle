from setuptools import setup

setup(
    name="openaisle_robot",
    version="0.3.0",
    packages=["openaisle_robot"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/openaisle_robot"]),
        ("share/openaisle_robot", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    description="Lightweight on-board GooseBot stack.",
    license="Apache-2.0",
    entry_points={"console_scripts": ["goose_bot_node = openaisle_robot.goose_bot_node:main"]},
)
