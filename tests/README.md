# tests

| Folder | What it tests | Needs |
| --- | --- | --- |
| `unit/` | Layout generation, inventory and orders, analytics, perception on synthetic depth images, robot motion and kinematics | Python only |
| `integration/` | The task engine end to end with scripted robots (`test_engine_flows.py`), and the web API (`test_web_api.py`) | Python only |
| `simulation/` | Spawns one GooseBot headless and checks sensors, controllers and TF | ROS 2 Jazzy, Gazebo, a built workspace |
| `fixtures/` | `scripted_adapter.py`: a test double that stands in for the robots and returns scripted action results. `store_config.py`: test stores turn restocking on (the default store keeps it off) so replenishment is covered | |

`conftest.py` provides generated stores, seeded databases and engines as fixtures.

## Run them

```bash
.venv/bin/python -m pytest
```

One file, or one test:

```bash
.venv/bin/python -m pytest tests/unit/test_robot_motion.py -k lane
```

The simulation test is opt-in:

```bash
OPENAISLE_SIM_TESTS=1 .venv/bin/python -m pytest tests/simulation -m simulation
```

## Writing tests

- Put pure logic tests in `unit/` and anything that drives the task engine or the API in `integration/`.
- Use the fixtures in `conftest.py` rather than generating stores yourself; they are cached per profile.
- Test the behaviour you changed, and keep tests deterministic (the layout generator is seeded).
