# config

Configuration for every OpenAisle store. Full reference: [docs/configuration.md](../docs/configuration.md).

| Path | What it is |
| --- | --- |
| `openaisle.yaml` | The canonical configuration: store, fleet, facilities, catalogue, inventory, perception, simulation, web, analytics. Its values are the default store (10 racks, 4 GooseBots). |
| `profiles/*.yaml` | Named store sizes (`default`, `small`, `medium`, `large`, `warehouse`, `racks24`) that deep-merge over `openaisle.yaml`. Lists replace in full. |
| `robots/husky_ur5_dual_gripper.yaml` | The GooseBot hardware profile: base, arm, dual tool, tote, sensors, battery. |

## Use it

Validate a profile:

```bash
.venv/bin/python -m openaisle_layout validate --profile small
```

Generate a store from it:

```bash
.venv/bin/python -m openaisle_layout generate --profile small --output generated/my_small_store
```

Or launch it directly (the launch generates the run directory if it's missing):

```bash
ros2 launch openaisle_bringup simulation.launch.py config:=$PWD/config/openaisle.yaml profile:=small run_dir:=$PWD/generated/my_small_store web:=true
```

## Add a profile

1. Copy the closest profile, for example `cp config/profiles/small.yaml config/profiles/mine.yaml`.
2. Keep only the keys you want to change; everything else comes from `openaisle.yaml`.
3. Validate it with `--profile mine` and fix any errors it names.

You can also build a store in the dashboard's **AisleBuilder** tab and save it as a profile.

A run directory is tied to the configuration it was generated from, so after editing any file here use a
new `run_dir`.
