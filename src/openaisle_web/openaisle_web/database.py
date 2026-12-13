"""Web-side data access.

The web backend never commands robots. It reads state, submits customer
orders and operator requests (receipts, refills, mode changes, commands) and
records operator decisions; the orchestrator's task engine acts on them.
Each request gets its own SQLite connection to the run database.
"""

from __future__ import annotations

from contextlib import contextmanager
import json
from pathlib import Path
import sqlite3

from openaisle_orchestrator.database import connect, migrate
from openaisle_orchestrator.events import EventSink, current_run
from openaisle_orchestrator.inventory_manager import InventoryManager
from openaisle_orchestrator.order_manager import OrderManager
from openaisle_orchestrator.replenishment_scheduler import ReplenishmentScheduler
from openaisle_orchestrator.stock_reconciliation import StockReconciliation


class RunContext:
    """Paths and static artefacts of the run this web server serves."""

    def __init__(self, run_dir: Path, config_path: Path):
        self.run_dir = Path(run_dir)
        self.config_path = Path(config_path)
        self.db_path = self.run_dir / "openaisle.sqlite3"
        if not self.db_path.exists():
            raise FileNotFoundError(f"{self.db_path} not found; run `python -m openaisle_orchestrator init-db "
                                    f"--run {self.run_dir}` first")
        self.manifest = json.loads((self.run_dir / "manifest.json").read_text(encoding="utf-8"))
        import yaml  # noqa: PLC0415

        self.resolved = yaml.safe_load((self.run_dir / "resolved.yaml").read_text(encoding="utf-8"))
        self.hardware = yaml.safe_load((self.run_dir / "hardware.yaml").read_text(encoding="utf-8"))
        conn = connect(self.db_path)
        migrate(conn)
        conn.close()

    @contextmanager
    def session(self):
        conn = connect(self.db_path)
        try:
            yield Session(self, conn)
        finally:
            conn.close()


class Session:
    def __init__(self, context: RunContext, conn: sqlite3.Connection):
        self.context = context
        self.conn = conn
        self.events = EventSink(conn, current_run(conn))
        inventory_cfg = context.resolved["inventory"]
        self.inventory = InventoryManager(conn, self.events)
        self.orders = OrderManager(conn, self.inventory, self.events, max_lines=inventory_cfg["order_max_lines"],
                                   max_units_per_line=inventory_cfg["order_max_units_per_line"],
                                   max_units_per_order=context.hardware["tote"]["max_units_per_slot"])
        self.replenishment = ReplenishmentScheduler(conn, self.inventory, self.events,
                                                    max_units_per_trip=context.hardware["tote"]["max_units_per_slot"])
        self.reconciliation = StockReconciliation(
            conn, self.inventory, self.events,
            auto_update_confidence=context.resolved["perception"]["audit_auto_update_confidence"])

    def clock_t(self) -> float | None:
        """Latest run-clock time published by the orchestrator, if it is running."""
        row = self.conn.execute("SELECT clock_t FROM system_state WHERE id = 1").fetchone()
        return row[0] if row else None

    def close(self) -> None:
        self.events.flush()
