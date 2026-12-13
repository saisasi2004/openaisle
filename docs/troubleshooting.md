# Troubleshooting

## Setup

**`colcon build` prints "Package would be ignored" warnings for `openaisle_web.static`.**
Fixed in the current `setup.py`. Pull the latest code and rebuild. The `byte-compiling is disabled`
warnings colcon prints for every Python package are normal.

**`ModuleNotFoundError: No module named 'uvicorn'` (or `fastapi`) when the launch starts the web server.**
The web server uses the project's virtual environment. Create it at the repository root
(`python3 -m venv --system-site-packages .venv` and `.venv/bin/pip install -e ".[web,test]"`);
the launch finds `.venv` next to the configuration file or in the folder you launch from.

**`No module named 'scipy'`.** Install it: `sudo apt install python3-scipy` on Ubuntu, or reinstall the
project (`.venv/bin/pip install -e ".[web,test]"`), which now declares it.

**`cv2` has no attribute `aruco`.** Install OpenCV with the contrib modules: `sudo apt install python3-opencv`
on Ubuntu 24.04, or `.venv/bin/pip install -e ".[vision]"`.

## Launching

**The launch refuses the run directory: "generated from a different configuration".**
A run directory is tied to the configuration it was generated from. After changing any YAML file (including
the hardware profile), pass a new `run_dir:=...`.

**Gazebo opens but no robots appear.** Robots spawn one after another; on a busy machine the fourth can take
a minute. Check the log for `goose_bot_N lite stack ready`.

**Everything is slow.** Four robots run at about half real time. Use `robots:=1`, `profile:=small` or
`headless:=true`.

## Web dashboard

**"That token is not valid."** Use the shared token:

```bash
cat ~/.config/openaisle/admin_token
```

A browser's saved password may be an old per-store token from an earlier version; replace it. If
`OPENAISLE_ADMIN_TOKEN` is set in the environment the server was started from, that value is the token.

**`127.0.0.1 refused to connect`.** The web server isn't running. Launch with `web:=true`, or start it on
its own with `python -m openaisle_web --run <run_dir>`. Check the launch log for errors from the
`openaisle_web` process.

**The fleet shows as offline.** The orchestrator and robots aren't running; the web server alone only
shows the store, inventory and configuration.

**The Cameras tab says feeds are unavailable.** The camera hub reads Gazebo transport topics, so it needs
the simulator running on the same machine, and the web server started from a shell where ROS 2 Jazzy is
sourced (the launch does this).

## Orders

**I placed an order but nothing moves.** Check the operating mode in the dashboard's top bar. Robots only
work in `FULFILLMENT_ACTIVE` (or `NIGHT_SHIFT`). New stores start in `fleet.initial_mode`, which defaults to
`FULFILLMENT_ACTIVE`; the storefront shows a notice when orders are only being queued.

**A task is waiting for an operator.** Open **Alerts** in the dashboard. The alert says what failed (a
blocked aisle, a dropped item, an item still held). Resolve it and acknowledge the alert, or cancel the
order.

## Reporting a problem

Open an issue with the bug report template and include the launch command, the profile, the number of
robots and the relevant log lines.
