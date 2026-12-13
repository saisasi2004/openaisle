# Web dashboard and API

The web server (`openaisle_web`, FastAPI) serves three things from one run directory:

| URL | What |
| --- | --- |
| `http://127.0.0.1:8000/` | Storefront: browse products, place an order, track it, collect it |
| `http://127.0.0.1:8000/admin` | Operations dashboard (needs the admin token) |
| `http://127.0.0.1:8000/docs` | Interactive API documentation (OpenAPI) |

Start it with the simulation (`web:=true`) or on its own:

```bash
.venv/bin/python -m openaisle_web --run generated/small
```

Options: `--config` (the configuration AisleBuilder edits), `--host`, `--port`.

## Signing in

Administrative pages and routes need a bearer token. It comes from the environment variable named by
`web.admin_token_env` (`OPENAISLE_ADMIN_TOKEN`) or is generated once per user in
`~/.config/openaisle/admin_token` and shared by every store:

```bash
cat ~/.config/openaisle/admin_token
```

Enter any operator name and that token. The operator name is recorded in the audit log for every
action you take.

## Dashboard tabs

| Tab | What you can do |
| --- | --- |
| Overview | KPIs, fleet cards, active tasks, open alerts |
| Fleet & map | Live store map with robots, aisle reservations and occupancy; per-robot dock and explore commands; aisle clearance and overrides |
| Cameras | Live forward and wrist camera frames for every robot |
| Orders | All orders with status; cancel or unload |
| Inventory | Balances per location, movements, receipts and transfers |
| Replenishment | Restocking tasks and plans (off by default) |
| Shelves & products | Cubbies, markers and the catalogue; approve shelves found by SLAM |
| AisleBuilder | Edit the store configuration with live validation; save as a profile |
| Analytics | Fulfilment, grasp success, fleet utilisation, inventory, traffic heatmap, recommendations, exports |
| Alerts | Alerts and the audit log |

The top bar shows the connection state and the operating mode, and has a **STOP** button. STOP is a
software stop that cancels robot goals and blocks scheduling; it is **not** a safety-rated emergency
stop.

## API

The full, interactive reference is at `/docs`. The main groups:

| Group | Routes | Auth |
| --- | --- | --- |
| Health and modes | `GET /api/health`, `GET /api/modes` | none |
| Storefront | `GET /api/products`, `POST /api/orders`, `GET /api/orders/{id}?code=`, `POST /api/orders/{id}/cancel`, `POST /api/orders/{id}/pickup` | order access code |
| Fleet and mode | `GET /api/fleet`, `GET/POST /api/mode`, `POST /api/estop`, `POST /api/robots/{id}/dock`, `POST /api/mapping/start` | admin |
| Aisles and map | `GET /api/aisles`, `POST /api/aisles/{id}/clearance`, `POST /api/aisles/{id}/override`, `GET /api/layout`, `GET /api/map` | admin |
| Cameras | `GET /api/admin/cameras`, `GET /api/admin/cameras/{robot}/{front\|wrist}.jpg` | admin |
| Orders and tasks | `GET /api/admin/orders`, `POST /api/admin/orders/{id}/unload`, `POST /api/admin/orders/{id}/cancel`, `GET /api/tasks`, `GET /api/commands` | admin |
| Inventory | `GET /api/inventory`, `GET /api/inventory/movements`, `POST /api/receipts`, `POST /api/inventory/transfer`, `GET/POST /api/replenishment/...`, `GET /api/reconciliation`, `POST /api/reconciliation/{id}/resolve`, `POST /api/audits` | admin |
| Shelves and catalogue | `GET /api/shelves`, `POST /api/shelves/{aruco_id}/approve`, `GET /api/admin/products` | admin |
| Alerts | `GET /api/alerts`, `POST /api/alerts/{id}/ack` | admin |
| Configuration | `GET /api/config`, `POST /api/config/validate`, `PUT /api/config`, `GET /api/config/export` | admin |
| Analytics | `GET /api/analytics/{runs,maps,summary,fulfillment,grasp-success,fleet,inventory,heatmap,recommendations,export}`, `POST /api/analytics/recommendations/{id}/decision` | admin |
| Live updates | `WS /ws?token=&channels=fleet,orders,inventory,tasks,alerts,analytics` | admin token |

Admin routes take `Authorization: Bearer <token>` and an optional `X-Operator: <name>` header.

### Example: place an order

```bash
curl -s -X POST -H "Content-Type: application/json" -d '{"customer_name":"Test","items":[{"sku_id":"SKU-COLA-330","quantity":1},{"sku_id":"SKU-TEA-80","quantity":1}]}' http://127.0.0.1:8000/api/orders
```

The response holds `order_id`, an `access_code` for tracking and a `pickup_code` for collection.

### Example: read the fleet

```bash
curl -s -H "Authorization: Bearer $(cat ~/.config/openaisle/admin_token)" http://127.0.0.1:8000/api/fleet
```

## Camera feeds

The Cameras tab reads the robots' simulated camera topics over Gazebo transport and polls each feed
about four times a second. Without the simulator running, the tab says the feeds are unavailable; it
never shows placeholder images.
