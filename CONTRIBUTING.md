# Contributing to OpenAisle

Thanks for your interest. OpenAisle is a simulation and research project, and contributions of every
size are welcome: bug reports, documentation, new store profiles, perception or motion improvements,
tests, and dashboard work.

By participating you agree to follow the [Code of Conduct](CODE_OF_CONDUCT.md).

## Ways to contribute

- **Report a bug** with the bug report template. Include the command you ran, the profile, the number
  of robots and the relevant log lines (robot logs are tagged `[goose_bot_N.goose_bot]`).
- **Suggest a feature** with the feature request template. Say which part of the stack it touches.
- **Improve the docs.** Every folder has a `README.md`, and `docs/` holds the guides. A fix to a
  confusing sentence is a real contribution.
- **Pick an issue** labelled `good first issue` or `help wanted`, and comment that you're on it.
- **Work on a known issue** from [docs/known-issues.md](docs/known-issues.md).

## Development setup

You can work on most of the code without ROS. See [docs/getting-started.md](docs/getting-started.md)
for both paths:

- **Python only** (layout generator, orchestrator, analytics, web backend, unit and integration tests):
  Ubuntu's `python3-numpy python3-scipy python3-opencv`, a virtual environment with
  `--system-site-packages`, and `pip install -e ".[web,test]"`.
- **Full simulation** (Gazebo, robots): Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, then
  `colcon build --base-paths src --symlink-install`.

## Workflow

1. Fork the repository and create a branch from `main` (`fix/tote-verification`, `feat/new-profile`).
2. Make focused changes. One topic per pull request is much easier to review.
3. Add or update tests for behaviour you change (see [tests/README.md](tests/README.md)).
4. Run the checks below.
5. Open a pull request and fill in the template, including how you verified the change.

### Checks before opening a pull request

```bash
.venv/bin/python -m pytest
```

If you changed anything a robot does in the simulator (`openaisle_robot`, `openaisle_gazebo`, the URDF,
the hardware profile or the layout), also run a short simulation and place an order:

```bash
ros2 launch openaisle_bringup simulation.launch.py config:=$PWD/config/openaisle.yaml profile:=default run_dir:=$PWD/generated/dev robots:=1 web:=true
```

Say in the pull request what you ran and what you saw. Simulation behaviour is easy to break without a
unit test noticing, so a short description ("ordered pasta and tea; both picked first try, both in the
tote at the counter") is valuable.

The opt-in simulation test spawns one robot headless and checks sensors, controllers and TF:

```bash
OPENAISLE_SIM_TESTS=1 .venv/bin/python -m pytest tests/simulation -m simulation
```

## Code style

- Python 3.10+, standard library first, then third-party, then local imports.
- Follow the style of the surrounding code: type hints on public functions, a docstring on each module
  and on non-obvious functions, comments that explain *why* rather than *what*.
- Lines up to 120 characters.
- ROS nodes import `rclpy` lazily inside `main()`, so the pure-Python parts stay importable and testable
  without ROS. Keep it that way.
- Anything that only exists because of the simulator is labelled `SIMULATION ONLY` in its docstring.

## Honesty rules

These keep the project trustworthy, and pull requests that break them won't be merged:

- **No fake telemetry.** The dashboards show what robots report. If data is unavailable, say so.
- **No ground-truth shortcuts in perception.** Robots locate shelves and items from their sensors and
  the plan map, never from the simulator's true poses. Simulator-only plumbing (grasp attachment, item
  physics activation) lives in `openaisle_gazebo` and is labelled as such.
- **Document gaps.** If something works only partly, write it down in
  [docs/known-issues.md](docs/known-issues.md).

## Commit messages

Use the imperative mood and explain the reason in the body when it isn't obvious:

```
Lower items to just above the tote contents

Dropped from above the rim, a box landing on a can bounced out of the
compartment. ...
```

## Licence

OpenAisle is licensed under the [Apache License 2.0](LICENSE). By submitting a contribution you agree
that it is licensed under the same terms (section 5 of the licence). Don't submit code or assets you
don't have the right to license this way. Third-party assets must be listed in [NOTICE](NOTICE)
together with their licence.

## Getting help

Open a GitHub Discussion or an issue with the `question` label. Please don't use security advisories
for questions; see [SECURITY.md](SECURITY.md) for what they're for.
