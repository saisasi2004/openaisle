# openaisle_orchestrator

The store's authority: it owns the database, turns orders into robot tasks and keeps inventory consistent.

## Modules

| Module | Purpose |
| --- | --- |
| `task_engine.py` | The task state machine: fulfilment, replenishment, audits, charging; dispatches robot actions and applies their results |
| `batch_planner.py` | Groups orders for one robot (one per tote compartment) and orders the shelf visits |
| `order_manager.py` | Orders with atomic stock allocation, status changes and pickup |
| `inventory_manager.py` | Balances and movements |
| `aisle_locks.py` | Single-lane aisle reservations with leases |
| `fleet.py` | Robot registry, heartbeats and readiness |
| `replenishment_scheduler.py` | Shelf refills from restocking bins (off by default) |
| `stock_reconciliation.py` | Discrepancies and audits |
| `battery_policy.py` | Charge thresholds and energy estimates |
| `database.py` | SQLite schema, migrations and seeding |
| `events.py` | Telemetry events and run bookkeeping |
| `orchestrator_node.py` | The ROS 2 node: robot status in, actions out, aisle services |

## Use it

Create and seed a store database, and print a summary:

```bash
.venv/bin/python -m openaisle_orchestrator init-db --run generated/small
```

```bash
.venv/bin/python -m openaisle_orchestrator status --run generated/small
```

In simulation the launch starts the node (`orchestrator_node`) and points it at the run directory.

The engine is tested without ROS through `tests/fixtures/scripted_adapter.py`, a stand-in for the robots.
