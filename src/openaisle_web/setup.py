from pathlib import Path

from setuptools import setup

setup(
    name="openaisle_web",
    version="0.2.0",
    # The static folders are listed as (data-only) packages so setuptools installs them without warnings.
    packages=["openaisle_web", "openaisle_web.static",
              *(f"openaisle_web.static.{d}" for d in ("css", "js", "vendor"))],
    package_data={"openaisle_web": ["static/**/*", "static/*"],
                  **{f"openaisle_web.static.{d}": ["*"] for d in ("css", "js", "vendor")}},
    include_package_data=True,
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/openaisle_web"]),
        ("share/openaisle_web", ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=False,
    description="FastAPI storefront, operations dashboard, AisleBuilder and analytics API.",
    license="Apache-2.0",
    entry_points={"console_scripts": [
            "web_server = openaisle_web.__main__:main",
    ]},
)
