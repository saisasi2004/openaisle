# openaisle_web

The FastAPI backend and static frontend: storefront, operations dashboard, AisleBuilder and analytics.

| Path | Purpose |
| --- | --- |
| `openaisle_web/app.py` | The application and every API route |
| `openaisle_web/__main__.py` | `python -m openaisle_web` entry point; loads the admin token |
| `openaisle_web/database.py` | Data access for one run directory |
| `openaisle_web/cameras.py` | Live robot camera frames read over Gazebo transport |
| `openaisle_web/static/index.html`, `js/customer.js` | Storefront |
| `openaisle_web/static/admin.html`, `js/admin.js`, `js/map.js`, `js/analytics.js`, `js/cameras.js` | Operations dashboard |
| `openaisle_web/static/vendor/chart.umd.min.js` | Chart.js 4.4.1 (MIT) |

## Run it

```bash
.venv/bin/python -m openaisle_web --run generated/small
```

Then open http://127.0.0.1:8000/ and http://127.0.0.1:8000/admin. The admin token is in
`~/.config/openaisle/admin_token`.

Guide and API reference: [docs/web-dashboard.md](../../docs/web-dashboard.md). Tests:
`tests/integration/test_web_api.py`.
