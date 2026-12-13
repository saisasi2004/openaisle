"""Orchestrator command line.

    python -m openaisle_orchestrator init-db --run generated/small
    python -m openaisle_orchestrator status --run generated/small

The ROS 2 node is started with ``ros2 run openaisle_orchestrator orchestrator_node``.
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys

from .database import open_run_database, schema_version
from .inventory_manager import InventoryManager


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="python -m openaisle_orchestrator")
    commands = parser.add_subparsers(dest="command", required=True)
    init = commands.add_parser("init-db", help="create and seed <run>/openaisle.sqlite3 from a generated run")
    init.add_argument("--run", type=Path, required=True)
    status = commands.add_parser("status", help="print store, fleet and inventory summary")
    status.add_argument("--run", type=Path, required=True)
    args = parser.parse_args(argv)

    try:
        if args.command == "init-db":
            existed = (args.run / "openaisle.sqlite3").exists()
            conn = open_run_database(args.run, create=True)
            print(("Database already initialised: " if existed else "Initialised ") +
                  f"{args.run / 'openaisle.sqlite3'} (schema v{schema_version(conn)})")
            return 0
        conn = open_run_database(args.run)
        state = dict(conn.execute("SELECT * FROM system_state WHERE id = 1").fetchone())
        robots = [dict(row) for row in conn.execute("SELECT robot_id, status, battery_pct, battery_source, "
                                                    "current_task_id, last_heartbeat_at FROM robots")]
        inventory = InventoryManager(conn)
        print(json.dumps({"mode": state["operating_mode"], "run_id": state["current_run_id"],
                          "orchestrator_heartbeat_at": state["orchestrator_heartbeat_at"], "robots": robots,
                          "stock_by_location_type": inventory.totals_by_type(),
                          "conservation": inventory.conservation_report()}, indent=2))
        return 0
    except (OSError, RuntimeError) as error:
        print(f"openaisle-orchestrator: {error}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
