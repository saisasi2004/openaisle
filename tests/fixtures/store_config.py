"""Configuration for test stores.

The default store keeps all stock on the racks and leaves automatic replenishment off. The tests also
exercise restocking, so their stores turn it back on: restocking bins hold stock and the scheduler
refills low shelves. Everything else is the canonical configuration.
"""

from __future__ import annotations

from pathlib import Path
import shutil

import yaml

from openaisle_layout.config import deep_merge, resolve, validate

RESTOCKING_ON = {
    "inventory": {"replenishment_bin_units": 4},
    "facilities": {"restocking": {"automatic_replenishment": True}},
}


def restocking_store_config(config_path: Path, profile: str):
    """The validated configuration for ``profile`` with restocking enabled."""
    data, hardware = resolve(config_path, profile)
    return validate(deep_merge(data, RESTOCKING_ON), hardware, profile=profile, source=str(config_path))


def copy_config_with_restocking(config_dir: Path, destination: Path) -> Path:
    """Copy a configuration folder with restocking enabled in its canonical file; returns the file."""
    shutil.copytree(config_dir, destination, ignore=shutil.ignore_patterns(".history"))
    canonical = destination / "openaisle.yaml"
    data = yaml.safe_load(canonical.read_text(encoding="utf-8"))
    canonical.write_text(yaml.safe_dump(deep_merge(data, RESTOCKING_ON), sort_keys=False), encoding="utf-8")
    return canonical
