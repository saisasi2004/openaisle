# Getting started

There are two ways to run OpenAisle:

- **Python only**: generate stores, run the orchestrator logic, the web dashboard and the tests. Works on
  any Linux machine with Python 3.10+. No robots move.
- **Full simulation**: Gazebo with GooseBots picking real orders. Needs Ubuntu 24.04, ROS 2 Jazzy and
  Gazebo Harmonic.

## 1. Python only

```bash
git clone https://github.com/saisasi2004/openaisle.git
```

```bash
cd openaisle
```

On Ubuntu 24.04, install NumPy, SciPy and OpenCV (with the ArUco module) from the system:

```bash
sudo apt install python3-venv python3-numpy python3-scipy python3-opencv
```

```bash
python3 -m venv --system-site-packages .venv
```

```bash
.venv/bin/pip install -e ".[web,test]"
```

`--system-site-packages` lets the virtual environment use the system OpenCV 4.6, which is what the tests
and CI run against. On other systems, install OpenCV from pip instead with `.venv/bin/pip install -e
".[web,test,vision]"`; newer OpenCV versions estimate marker poses slightly differently, so one
perception test's tolerance may be exceeded.

Generate a small store and create its database:

```bash
.venv/bin/python -m openaisle_layout generate --profile small
```

```bash
.venv/bin/python -m openaisle_orchestrator init-db --run generated/small
```

Run the tests:

```bash
.venv/bin/python -m pytest
```

Start the web server:

```bash
.venv/bin/python -m openaisle_web --run generated/small
```

Open http://127.0.0.1:8000/ for the storefront and http://127.0.0.1:8000/admin for the operations
dashboard. The admin token is printed in the server log; it is stored in
`~/.config/openaisle/admin_token`:

```bash
cat ~/.config/openaisle/admin_token
```

Without the simulator the dashboard shows the store, inventory and configuration and labels the fleet
as offline.

## 2. Full simulation

### Install ROS 2 Jazzy and Gazebo Harmonic

Follow the official [ROS 2 Jazzy installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
for Ubuntu 24.04, then install the packages OpenAisle uses:

```bash
sudo apt install ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers ros-jazzy-xacro ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox ros-jazzy-moveit ros-jazzy-cv-bridge ros-jazzy-tf2-geometry-msgs python3-opencv
```

Or use the [development container](../docker/README.md), which has all of this preinstalled.

### Build

Do the Python-only setup above first (the launch uses the virtual environment for the web server), then
from the repository root:

```bash
source /opt/ros/jazzy/setup.bash
```

```bash
colcon build --base-paths src --symlink-install
```

```bash
source install/local_setup.bash
```

### Launch the default store

```bash
ros2 launch openaisle_bringup simulation.launch.py config:=$PWD/config/openaisle.yaml profile:=default run_dir:=$PWD/generated/default web:=true
```

The first launch generates the store into `run_dir` (about a minute). Gazebo opens with 10 racks and 4
GooseBots. Wait until the log shows `goose_bot_N lite stack ready` for each robot.

### Place your first order

1. Open http://127.0.0.1:8000/, add a few products to the basket and check out. Keep the tracking page
   open.
2. Open http://127.0.0.1:8000/admin, sign in with any operator name and the admin token, and go to
   **Fleet & map** to watch the robot drive, or **Cameras** to see what it sees.
3. The robot picks each item into its tote and drives to a dispatch counter. The order then shows
   **Ready at counter** with a pickup code.

A run of two orders takes a few minutes of simulated time. Four robots run at about half real time on a
laptop; use `robots:=1` for a faster single-robot run.

## Next steps

- Change the store: [configuration.md](configuration.md)
- Understand the moving parts: [architecture.md](architecture.md)
- Contribute: [CONTRIBUTING.md](../CONTRIBUTING.md)
