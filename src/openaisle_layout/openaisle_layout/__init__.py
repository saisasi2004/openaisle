"""AisleBuilder: validated YAML configuration to a reproducible OpenAisle store.

Typical use::

    python -m openaisle_layout generate --config config/openaisle.yaml --profile small
"""

from __future__ import annotations

import hashlib
import json
from pathlib import Path

import yaml

from .config import Config, ConfigError, load_config, validate  # noqa: F401
from .inventory_seed import build_inventory_seed
from .layout_validation import validate_layout, write_plan_map
from .markers import write_quad, write_textures
from .store_layout_generator import GENERATOR_VERSION, build_manifest
from .world import build_world, display_group, item_model_sdf, item_visual_sdf

__all__ = ["Config", "ConfigError", "load_config", "validate", "plan", "generate", "GENERATOR_VERSION"]


def plan(config: Config) -> dict:
    """Build every generated artefact in memory. Raises ConfigError on problems."""
    manifest = build_manifest(config)
    manifest["warnings"].extend(validate_layout(manifest, config.hardware))
    seed, ground_truth = build_inventory_seed(config, manifest)
    if not config.data["simulation"]["spawn_products"]:
        manifest["warnings"].append("simulation.spawn_products is false: shelves start empty in the world and "
                                    "in the inventory seed")
    world = build_world(config, manifest, seed, ground_truth)
    return {"manifest": manifest, "seed": seed, "ground_truth": ground_truth, "world": world}


def _dump_json(data) -> str:
    return json.dumps(data, indent=2, sort_keys=False) + "\n"


def generate(config_path: Path, profile: str | None, output: Path) -> dict:
    """Validate, build and write a new run directory. Refuses existing paths."""
    config, _ = load_config(config_path, profile)
    artefacts = plan(config)
    output = Path(output)
    if output.exists():
        raise FileExistsError(f"{output} already exists; generated runs are never overwritten. "
                              "Choose a new --output directory (an inventory database may be in use there).")
    products = {product["sku_id"]: product for product in artefacts["seed"]["products"]}
    output.mkdir(parents=True)
    files = {
        "resolved.yaml": yaml.safe_dump(config.data, sort_keys=True),
        "hardware.yaml": yaml.safe_dump(config.hardware, sort_keys=True),
        "manifest.json": _dump_json(artefacts["manifest"]),
        "inventory_seed.json": _dump_json(artefacts["seed"]),
        "ground_truth.json": _dump_json(artefacts["ground_truth"]),
        "sim_attachables.json": _dump_json({
            "purpose": "Gazebo plumbing for on-demand item physics and contact-gated grasps; not perception data.",
            "item_physics": config.data["simulation"]["item_physics"],
            "items": [{"model": item["model"], "link": "body", "location_id": item["location_id"],
                       "compatible_tools": item["compatible_tools"], "display": display_group(item),
                       "visual_sdf": item_visual_sdf(item, products[item["sku_id"]]),
                       "dynamic_sdf": item_model_sdf(item, products[item["sku_id"]])}
                      for item in artefacts["ground_truth"]["items"]],
        }),
        "openaisle.sdf": artefacts["world"],
    }
    for name, text in files.items():
        (output / name).write_text(text, encoding="utf-8")
    write_textures(artefacts["manifest"], output / "markers")
    write_quad(output / "markers")
    write_plan_map(artefacts["manifest"], output)
    hashes = {}
    for path in sorted(output.rglob("*")):
        if path.is_file():
            hashes[str(path.relative_to(output))] = hashlib.sha256(path.read_bytes()).hexdigest()
    run = {
        "generator": artefacts["manifest"]["generator"],
        "profile": config.profile,
        "config_source": str(config_path),
        "config_sha256": config.sha256,
        "random_seed": config.seed,
        "counts": artefacts["manifest"]["counts"],
        "assets": hashes,
    }
    (output / "asset_manifest.json").write_text(_dump_json(run), encoding="utf-8")
    return {"output": output, "config": config, **artefacts}
