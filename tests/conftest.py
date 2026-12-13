"""Shared fixtures: generated stores, seeded databases and engines.

Engines here are the production TaskEngine wired to the ScriptedAdapter test
double from tests/fixtures; see that module for what it does and does not do.
"""

from __future__ import annotations

import copy
from pathlib import Path
import sys

import pytest

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tests" / "fixtures"))

from openaisle_layout import plan  # noqa: E402
from openaisle_orchestrator.database import connect, migrate, seed_store  # noqa: E402
from openaisle_orchestrator.events import EventSink, start_run  # noqa: E402
from openaisle_orchestrator.task_engine import TaskEngine, set_mode  # noqa: E402
from scripted_adapter import ScriptedAdapter  # noqa: E402
from store_config import restocking_store_config  # noqa: E402

CONFIG = ROOT / "config" / "openaisle.yaml"
_PLANS: dict[str, tuple] = {}


def store_plan(profile: str):
    if profile not in _PLANS:
        config = restocking_store_config(CONFIG, profile)
        _PLANS[profile] = (config, plan(config))
    return _PLANS[profile]


def make_db(tmp_path: Path, profile: str = "small"):
    config, artefacts = store_plan(profile)
    conn = connect(tmp_path / f"{profile}.sqlite3")
    migrate(conn)
    seed_store(conn, artefacts["manifest"], artefacts["seed"])
    return conn, config, artefacts


class Store:
    """A seeded database with a running engine and a scripted adapter."""

    def __init__(self, tmp_path: Path, profile: str = "small"):
        self.conn, self.config, self.artefacts = make_db(tmp_path, profile)
        self.manifest = self.artefacts["manifest"]
        self.run_id = start_run(self.conn, clock_source="test", t=0.0)
        self.events = EventSink(self.conn, self.run_id)
        self.adapter = ScriptedAdapter()
        self.engine = TaskEngine(self.conn, self.manifest, self.config.data, self.config.hardware, self.adapter,
                                 events=self.events)
        self.adapter.engine = self.engine
        self.t = 0.0
        for robot in self.manifest["robots"]:
            self.adapter.bring_online(robot["id"], f"dock_{robot['home_station']}")

    def no_auto_replenishment(self) -> None:
        self.engine.config = copy.deepcopy(self.engine.config)
        self.engine.config["facilities"]["restocking"]["automatic_replenishment"] = False

    def mode(self, mode: str, reason: str = "test") -> None:
        set_mode(self.conn, mode, actor="test", reason=reason)

    def run(self, until=None, steps: int = 600):
        self.t = self.adapter.run(self.engine, self.t, steps=steps, until=until)
        return self.t

    def order(self, *lines, name="Test customer"):
        return self.engine.orders.create_order(name, [{"sku_id": sku, "quantity": qty} for sku, qty in lines], t=self.t)

    def status(self, order_id: int) -> str:
        return self.conn.execute("SELECT status FROM orders WHERE order_id = ?", (order_id,)).fetchone()[0]

    def events_of(self, event_type: str):
        self.events.flush()
        return self.conn.execute("SELECT * FROM telemetry_events WHERE event_type = ? ORDER BY t, rowid",
                                 (event_type,)).fetchall()

    def stocked_sku(self, minimum: int = 1) -> str:
        sellable = self.engine.inventory.sellable()
        return next(sku for sku, qty in sorted(sellable.items(), key=lambda item: (-item[1], item[0])) if qty >= minimum)


@pytest.fixture
def small_store(tmp_path):
    return Store(tmp_path, "small")


@pytest.fixture
def medium_store(tmp_path):
    return Store(tmp_path, "medium")
