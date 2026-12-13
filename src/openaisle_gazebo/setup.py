from pathlib import Path

from setuptools import setup


def _data_dirs(*roots):
    """One data_files entry per directory, so nested folders install in order."""
    groups = {}
    for root in roots:
        for path in sorted(Path(root).rglob("*")):
            if path.is_file():
                groups.setdefault(f"share/openaisle_gazebo/{path.parent}", []).append(str(path))
    return sorted(groups.items())

setup(
    name="openaisle_gazebo",
    version="0.2.0",
    packages=["openaisle_gazebo"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/openaisle_gazebo"]),
        ("share/openaisle_gazebo", ["package.xml"]),
        *_data_dirs("urdf", "config", "meshes"),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    description="GooseBot robot description and simulation-only Gazebo helpers.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
            "grasp_gate = openaisle_gazebo.grasp_gate:main",
            "battery_sim = openaisle_gazebo.battery_sim:main",
            "sim_world = openaisle_gazebo.sim_world:main",
    ]},
)
