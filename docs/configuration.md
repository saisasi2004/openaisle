# Configuration

Everything about a store lives in three kinds of YAML file:

| File | Holds |
| --- | --- |
| [`config/openaisle.yaml`](../config/openaisle.yaml) | The canonical configuration: store geometry, fleet, facilities, catalogue, inventory, perception, simulation, web and analytics |
| [`config/profiles/<name>.yaml`](../config/profiles/) | Overrides for a named store size, merged over the canonical file |
| [`config/robots/<hardware_profile>.yaml`](../config/robots/husky_ur5_dual_gripper.yaml) | Robot hardware: base, arm, dual tool, tote, sensors, battery |

## How profiles merge

A profile deep-merges over `openaisle.yaml`: mappings merge key by key, and **lists replace in full**. The
merged result is validated before anything is generated, and every error names the setting and what to
change.

```bash
.venv/bin/python -m openaisle_layout validate --profile large
```

```bash
.venv/bin/python -m openaisle_layout validate --profile large --json
```

`--json` prints the derived counts (racks, aisles, cubbies, reachable cubbies, floor size), warnings
and errors.

## Generating a store

```bash
.venv/bin/python -m openaisle_layout generate --profile default --output generated/my_store
```

Runs are never overwritten: a new store needs a new `--output` (or a new `run_dir:=` at launch). The
launch file generates the run directory if it is missing, reuses it if it matches the configuration,
and refuses it if the configuration has changed since it was generated.

## Profiles

| Profile | GooseBots | Racks | Cubbies | Use it for |
| --- | ---: | ---: | ---: | --- |
| `default` | 4 | 10 | 600 | the standard store |
| `small` | 1 | 2 | 48 | quick development runs |
| `medium` | 2 | 4 | 96 | two-robot traffic |
| `large` | 9 | 12 | 288 | fleet-scale tests (slow) |
| `warehouse` | 4 | 11 | 1232 | a taller visual store; upper levels are manual-only |
| `racks24` | 1 | 24 | 576 | a wide store saved from AisleBuilder |

To make your own, copy a profile, change what you need and validate it.

## The canonical file, section by section

### `store`

- `racks`: `count`, `double_sided`, `cubbies_per_tier`, `shelf_heights_m` (one entry per tier),
  `cubby_width_m`, `cubby_depth_m`, `top_clearance_m`, and `unreachable_slot_policy` (`flag` leaves
  cubbies the arm can't reach empty and manual-only; `reject` fails validation).
- `aisles`: `width_m`, `cross_aisle_width_m`, `traffic_locking`, `single_lane` (`auto` decides from
  the robot width), `standoff_m` (how far from a rack face a robot stops to pick), `lease_s` (aisle
  reservation lease).
- `stations`: footprint and spacing of docks, dispatch counters and other stations.
- `auto_calculate_dimensions`: size the floor from the racks; set it to `false` and give
  `dimensions_m: {width, length}` to fix the floor size.

### `fleet`

- `robot_count`, `namespace_prefix` (`goose_bot` → `goose_bot_1`, ...), `hardware_profile` (a file in
  `config/robots/`).
- `order_slots_per_robot`: tote compartments, so the most orders one robot carries at once.
- `initial_mode`: the operating mode a new store starts in. `FULFILLMENT_ACTIVE` dispatches orders
  straight away; `IDLE` waits for an operator. Modes: `IDLE`, `EXPLORE_MAPPING`, `FULFILLMENT_ACTIVE`,
  `NIGHT_SHIFT`, `EMERGENCY_STOP`.
- `battery`: low threshold and recharge target; `dual_gripper`: enable or disable each tool.

### `facilities`

Which stations exist (receiving, reserve storage, restocking, exception handling, maintenance,
charging docks, dispatch bays) and how many. `restocking.automatic_replenishment` controls whether
robots refill shelves from restocking bins; it is off by default.

### `catalog`

The product list. Each product has a size, mass, shape (`box` or `cylinder`), colour, the tool that
grasps it (`MECHANICAL_GRIP` or `PNEUMATIC_SUCTION`), the tools that can, and a grip force.
`facing_gap_m` sets the spacing between items on a shelf per tool, so the jaw has room for its fingers.

### `inventory`

`initial_fill_ratio` (how full shelves start), reorder point, reserve units per SKU,
`replenishment_bin_units` (stock placed on restocking tables; 0 keeps all stock on the racks), and
order limits.

### `perception`

ArUco dictionary and marker size, `marker_scope` (`cubby`: one marker per cubby; `bay`: one per bay
column, for stores with more cubbies than the dictionary has markers), RGB-D settings, and audit
thresholds.

### `simulation`

Physics engine (DART, needed for contact sensors and runtime joints), step size, `item_physics`
(`on_demand` keeps products static until a robot works on their cubby; `always` makes every product
dynamic and is very slow), render engine and sensor rates.

### `web`

`host` and `port` of the web server (default `127.0.0.1:8000`), and `admin_token_env`, the environment
variable that overrides the stored admin token.

### `analytics`

Pose sampling rate, heatmap cell size, retention and export formats.

## The hardware profile

[`config/robots/husky_ur5_dual_gripper.yaml`](../config/robots/husky_ur5_dual_gripper.yaml) describes the
GooseBot:

- `base`: Husky A200 dimensions, speed and acceleration limits, footprint margin.
- `arm`: UR5 mount, DH parameters, joint limits, and the `stow` and `observe` joint poses.
- `dual_gripper`: bracket angle and spacer, jaw opening and finger size, suction cups.
- `tote`: mount, size and the four compartments.
- `sensors`: lidar, IMU, wrist RGB-D camera and forward camera.
- `battery`: the simulated energy model.

Changing the hardware profile changes the robot model, the controllers and the reachability check, so
generate a fresh run directory afterwards.

## Editing in the browser

The **AisleBuilder** tab in the operations dashboard edits the canonical configuration with live
validation and a 2D preview, and can save a configuration as a new profile.
