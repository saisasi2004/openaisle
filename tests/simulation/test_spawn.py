"""Simulation acceptance (specification section 6): staged bring-up of one GooseBot.

Opt-in: needs ROS 2 Jazzy, Gazebo Harmonic and a built workspace
(colcon build --base-paths src --symlink-install). Run with

    OPENAISLE_SIM_TESTS=1 python -m pytest tests/simulation -m simulation

The test launches the small store headless in an isolated ROS domain and
Gazebo partition with Nav2, MoveIt and the autonomy nodes off, then checks
that the robot spawned without errors, sensors publish, the three controllers
are active and the robot's TF tree (wheel odometry and tool frames) resolves.
"""

import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

import pytest

ROOT = Path(__file__).resolve().parents[2]
pytestmark = [pytest.mark.simulation, pytest.mark.slow,
              pytest.mark.skipif(os.environ.get("OPENAISLE_SIM_TESTS") != "1"
                                 or not Path("/opt/ros/jazzy/setup.bash").exists()
                                 or not (ROOT / "install" / "local_setup.bash").exists(),
                                 reason="set OPENAISLE_SIM_TESTS=1 with ROS 2 Jazzy, Gazebo and a built workspace")]

ENV = (f"source /opt/ros/jazzy/setup.bash && source {ROOT}/install/local_setup.bash && "
       f"export PYTHONPATH={ROOT}/.venv/lib/python3.12/site-packages:$PYTHONPATH && ")


def ros(command: str, timeout: float = 20.0, env=None) -> str:
    return subprocess.run(["bash", "-c", ENV + command], capture_output=True, text=True, timeout=timeout,
                          env=env).stdout


def test_single_goose_bot_spawns_with_sensors_controllers_and_tf(tmp_path):
    env = {**os.environ, "ROS_DOMAIN_ID": "91", "GZ_PARTITION": f"oa_test_{os.getpid()}"}
    run = tmp_path / "run"
    launch = subprocess.Popen(
        ["bash", "-c", ENV + f"exec ros2 launch openaisle_bringup simulation.launch.py config:={ROOT}/config/openaisle.yaml "
         f"profile:=small run_dir:={run} headless:=true nav:=false moveit:=false autonomy:=false "
         "orchestrator:=false analytics:=false"], env=env, stdout=open(tmp_path / "launch.log", "w"),
        stderr=subprocess.STDOUT, start_new_session=True)
    try:
        deadline = time.monotonic() + 90
        controllers = ""
        while time.monotonic() < deadline and controllers.count("active") < 3:
            time.sleep(5)
            controllers = ros("ros2 control list_controllers -c /goose_bot_1/controller_manager", env=env)
        assert controllers.count("active") == 3, controllers
        topics = ros("ros2 topic list", env=env)
        for topic in ("/goose_bot_1/scan", "/goose_bot_1/imu", "/goose_bot_1/odom", "/goose_bot_1/wrist_camera/image",
                      "/goose_bot_1/wrist_camera/depth_image", "/goose_bot_1/suction_contact", "/map"):
            assert topic in topics
        assert "ranges" in ros("ros2 topic echo --once /goose_bot_1/scan --field ranges | head -c 40 && echo ranges", env=env)
        probe = Path(__file__).with_name("tf_probe.py")
        out = ros(f"python3 {probe} goose_bot_1/odom:goose_bot_1/base_footprint "
                  "goose_bot_1/base_footprint:goose_bot_1/suction_tcp goose_bot_1/base_footprint:goose_bot_1/crate_slot_a",
                  timeout=40, env=env)
        assert "NOT AVAILABLE" not in out, out
        log = (tmp_path / "launch.log").read_text()
        assert "Traceback" not in log and "process has died" not in log
    finally:
        os.killpg(launch.pid, signal.SIGINT)
        try:
            launch.wait(20)
        except subprocess.TimeoutExpired:
            os.killpg(launch.pid, signal.SIGKILL)
        shutil.rmtree(run, ignore_errors=True)
