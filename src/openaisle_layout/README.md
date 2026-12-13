# openaisle_layout

Turns the YAML configuration into a complete store: the **AisleBuilder** generator.

## Modules

| Module | Purpose |
| --- | --- |
| `config.py` | Load the canonical file, merge a profile, validate against the schema with readable errors |
| `store_layout_generator.py` | Deterministic procedural layout: racks, aisles, cross aisles, stations, cubbies, standoff poses, robots |
| `inventory_seed.py` | Assign SKUs to slots and derive the initial stock |
| `nav_graph.py` | Corridor graph for routing and aisle reservations |
| `reachability.py` | Analytic check that the mounted UR5 can reach each cubby with each tool |
| `markers.py` | Real ArUco marker textures |
| `world.py` | Render the layout as a Gazebo SDF 1.9 world |
| `layout_validation.py` | Geometric checks of the layout and the plan occupancy map |

## Use it

```bash
.venv/bin/python -m openaisle_layout validate --profile default --json
```

```bash
.venv/bin/python -m openaisle_layout generate --profile default --output generated/my_store
```

`generate` writes the run directory: `openaisle.sdf`, `manifest.json`, `plan_map.pgm`/`.yaml`,
`inventory_seed.json`, `resolved.yaml`, `hardware.yaml`, marker textures and `sim_attachables.json`. Runs are
never overwritten.

From Python:

```python
from openaisle_layout import load_config, plan
config, _ = load_config("config/openaisle.yaml", "small")
```

Reference: [docs/configuration.md](../../docs/configuration.md).
