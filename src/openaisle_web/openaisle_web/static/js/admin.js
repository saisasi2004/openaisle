// OpenAisle operations dashboard.
(() => {
  "use strict";
  const $ = (id) => document.getElementById(id);
  const OA = (window.OA = window.OA || {});
  const state = (OA.state = { fleet: null, layout: null, products: [], inventory: null, ws: null, tab: "overview" });
  const TITLES = { overview: "Overview", fleet: "Fleet & map", cameras: "Cameras", orders: "Orders", inventory: "Inventory",
    replenishment: "Replenishment", catalog: "Shelves & products", builder: "AisleBuilder", analytics: "Analytics",
    alerts: "Alerts & audit" };
  const STATUS_TONE = { IDLE: "ok", CHARGING: "info", OFFLINE: "bad", FAULT: "bad", ESTOPPED: "bad", WAITING: "warn" };

  const session = {
    get(key) { try { return sessionStorage.getItem(key); } catch { return null; } },
    set(key, value) { try { sessionStorage.setItem(key, value); } catch { /* storage unavailable */ } },
    clear() { try { sessionStorage.clear(); } catch { /* storage unavailable */ } },
  };
  let token = session.get("oa-token");
  let operator = session.get("oa-operator") || "operator";

  const esc = (OA.esc = (value) => String(value ?? "").replace(/[&<>"']/g,
    (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c]));
  const fmt = (OA.fmt = (value, digits = 1) => value == null ? "N/A" : typeof value === "number"
    ? (Number.isInteger(value) ? String(value) : value.toFixed(digits)) : String(value));
  const pct = (OA.pct = (value) => value == null ? "N/A" : `${(value * 100).toFixed(1)}%`);

  const toast = (OA.toast = (message, bad = false) => {
    const node = document.createElement("div");
    node.className = "toast" + (bad ? " bad" : "");
    node.textContent = message;
    $("toasts").append(node);
    setTimeout(() => node.remove(), 5000);
  });

  const api = (OA.api = async (path, options = {}) => {
    const headers = { Authorization: `Bearer ${token}`, "X-Operator": operator, ...(options.headers || {}) };
    if (options.body && !(options.body instanceof FormData)) headers["Content-Type"] = "application/json";
    const response = await fetch(path, { ...options, headers });
    if (response.status === 401) { showLogin("Your session token was rejected."); throw new Error("unauthorised"); }
    const type = response.headers.get("content-type") || "";
    const body = type.includes("json") ? await response.json().catch(() => ({})) : await response.text();
    if (!response.ok) {
      const error = new Error((body && body.message) || response.statusText);
      error.details = body && body.details;
      throw error;
    }
    return body;
  });

  OA.authHeaders = () => ({ Authorization: `Bearer ${token}`, "X-Operator": operator });

  const post = (OA.post = (path, body, method = "POST") => api(path, { method, body: JSON.stringify(body || {}) }));

  function table(columns, rows, empty = "Nothing to show.") {
    if (!rows || !rows.length) return `<div class="empty">${esc(empty)}</div>`;
    const head = columns.map((c) => `<th class="${c.num ? "num" : ""}">${esc(c.label)}</th>`).join("");
    const body = rows.map((row) => `<tr>${columns.map((c) => `<td class="${c.num ? "num" : ""}">${
      c.html ? c.html(row) : esc(fmt(row[c.key]))}</td>`).join("")}</tr>`).join("");
    return `<div class="table-wrap"><table><thead><tr>${head}</tr></thead><tbody>${body}</tbody></table></div>`;
  }
  OA.table = table;

  const pill = (OA.pill = (text, tone = "") => `<span class="pill ${tone}">${esc(text)}</span>`);

  // --------------------------------------------------------------- auth
  function showLogin(message) {
    $("app").hidden = true;
    $("login").hidden = false;
    if (message) { $("login-error").textContent = message; $("login-error").hidden = false; }
    if (state.ws) state.ws.close();
  }

  $("login-form").addEventListener("submit", async (event) => {
    event.preventDefault();
    token = $("login-token").value.trim();
    operator = $("login-name").value.trim() || "operator";
    try {
      await api("/api/mode");
      session.set("oa-token", token);
      session.set("oa-operator", operator);
      start();
    } catch (error) {
      $("login-error").textContent = error.message === "unauthorised" ? "That token is not valid." : error.message;
      $("login-error").hidden = false;
    }
  });
  $("logout").addEventListener("click", () => { session.clear(); token = null; showLogin(); });
  $("theme").addEventListener("click", () => {
    const root = document.documentElement;
    const dark = root.dataset.theme ? root.dataset.theme === "dark"
      : matchMedia("(prefers-color-scheme: dark)").matches;
    root.dataset.theme = dark ? "light" : "dark";
    try { localStorage.setItem("oa-theme", root.dataset.theme); } catch { /* storage unavailable */ }
    OA.fleetMap && OA.fleetMap.setGrid(OA.fleetMap.grid);
    document.dispatchEvent(new Event("oa-theme"));
  });
  try { const saved = localStorage.getItem("oa-theme"); if (saved) document.documentElement.dataset.theme = saved; } catch { /* noop */ }

  // --------------------------------------------------------------- tabs
  function showTab(tab) {
    if (!TITLES[tab]) tab = "overview";
    state.tab = tab;
    for (const button of $("nav").querySelectorAll("button")) button.classList.toggle("active", button.dataset.tab === tab);
    for (const panel of document.querySelectorAll("[data-panel]")) panel.hidden = panel.dataset.panel !== tab;
    $("tab-title").textContent = TITLES[tab];
    if (location.hash !== `#${tab}`) history.replaceState(null, "", `#${tab}`);
    refreshTab();
  }
  window.addEventListener("hashchange", () => { if (token) showTab(location.hash.slice(1)); });
  $("nav").addEventListener("click", (event) => {
    const button = event.target.closest("button[data-tab]");
    if (button) showTab(button.dataset.tab);
  });

  function refreshTab() {
    const loaders = { overview: loadOverview, fleet: loadFleetTab, orders: loadOrders, inventory: loadInventory,
      replenishment: loadReplenishment, catalog: loadCatalog, builder: loadBuilder, alerts: loadAlerts,
      analytics: () => OA.analytics && OA.analytics.load(), cameras: () => OA.cameras && OA.cameras.load() };
    Promise.resolve().then(loaders[state.tab] || (() => {}))
      .catch((error) => error.message !== "unauthorised" && toast(error.message, true));
  }

  // ------------------------------------------------------- live updates
  let wsDelay = 1000;
  function connect() {
    const scheme = location.protocol === "https:" ? "wss" : "ws";
    const ws = new WebSocket(`${scheme}://${location.host}/ws?token=${encodeURIComponent(token)}`);
    state.ws = ws;
    ws.onopen = () => { wsDelay = 1000; setPill("ws-pill", "live", "ok"); };
    ws.onmessage = (event) => {
      const message = JSON.parse(event.data);
      if (message.channel === "fleet") applyFleet(message.data);
      if (message.channel === "alerts") applyAlerts(message.data);
      if (message.channel === "analytics" && state.tab === "analytics") OA.analytics && OA.analytics.liveTick();
      if (["orders", "tasks", "inventory"].includes(message.channel) && state.tab === "overview") loadOverview();
    };
    ws.onclose = (event) => {
      setPill("ws-pill", "reconnecting", "warn");
      if (event.code === 4401) { showLogin("Session expired."); return; }
      if (token) setTimeout(connect, wsDelay);
      wsDelay = Math.min(wsDelay * 2, 15000);
    };
  }

  function setPill(id, text, tone) { const node = $(id); node.textContent = text; node.className = `pill ${tone}`; }

  function applyFleet(fleet) {
    state.fleet = fleet;
    const health = fleet.health;
    $("store-label").textContent = `${health.store} · ${health.profile}`;
    const orch = health.orchestrator;
    setPill("orch-pill", orch.connected ? "orchestrator connected" : "orchestrator offline", orch.connected ? "ok" : "bad");
    $("connection-text").textContent = orch.connected
      ? `Run ${health.run_id || "–"} · clock ${fmt(orch.clock_t, 1)} s (${orch.clock_source || "?"})`
      : "The orchestrator is not running: robot states below are the last recorded values, not live telemetry.";
    const mode = $("mode");
    if (document.activeElement !== mode) mode.value = health.mode;
    mode.classList.toggle("estop", health.mode === "EMERGENCY_STOP");
    if (OA.fleetMap) { OA.fleetMap.setRobots(fleet.robots); OA.fleetMap.setAisles(fleet.aisles); }
    if (state.tab === "overview") renderOverviewFleet();
    if (state.tab === "fleet") renderFleetTables();
  }

  function applyAlerts(alerts) {
    const count = $("alert-count");
    count.hidden = !alerts.length;
    count.textContent = alerts.length;
    if (state.tab === "overview") renderAlertsList($("overview-alerts"), alerts.slice(0, 6));
  }

  async function pollFallback() {
    if (state.ws && state.ws.readyState === WebSocket.OPEN) return;
    try { applyFleet(await api("/api/fleet")); applyAlerts(await api("/api/alerts")); } catch { /* shown via pills */ }
  }

  $("mode").addEventListener("change", async () => {
    const mode = $("mode").value;
    let reason = "";
    if (state.fleet && state.fleet.health.mode === "EMERGENCY_STOP" && mode !== "EMERGENCY_STOP") {
      reason = prompt("Leaving the emergency stop. Confirm the area is safe and describe the check:") || "";
      if (!reason.trim()) { $("mode").value = "EMERGENCY_STOP"; return; }
    }
    try { await post("/api/mode", { mode, reason }); toast(`Mode set to ${mode}`); pollFallback(); }
    catch (error) { toast(error.message, true); }
  });
  $("estop").addEventListener("click", async () => {
    try {
      const result = await post("/api/estop", {});
      toast(result.warning, true);
      pollFallback();
    } catch (error) { toast(error.message, true); }
  });

  // ------------------------------------------------------------ overview
  async function loadOverview() {
    const [fleet, orders, tasks, inventory, alerts] = await Promise.all([api("/api/fleet"),
      api("/api/admin/orders?limit=200"), api("/api/tasks?limit=100"), api("/api/inventory"), api("/api/alerts")]);
    applyFleet(fleet);
    applyAlerts(alerts);
    state.inventory = inventory;
    const online = fleet.robots.filter((r) => !r.stale && r.status !== "OFFLINE").length;
    const byStatus = {};
    for (const order of orders.orders) byStatus[order.status] = (byStatus[order.status] || 0) + 1;
    const low = inventory.locations.filter((l) => l.low).length;
    const active = tasks.tasks.filter((t) => ["ACTIVE", "WAITING", "QUEUED"].includes(t.state));
    const kpis = [
      ["Robots online", `${online}/${fleet.robots.length}`, online ? "" : "no heartbeats received"],
      ["Open orders", (byStatus.ALLOCATED || 0) + (byStatus.BATCHED || 0) + (byStatus.PICKING || 0),
        `${byStatus.READY_AT_COUNTER || 0} at the counter`],
      ["Low-stock slots", low, `${inventory.sellable ? Object.values(inventory.sellable).filter((v) => !v).length : 0} SKUs out of stock`],
      ["Stock records", inventory.conservation.balanced ? "balanced" : "MISMATCH",
        `${inventory.conservation.stored} units on record`],
    ];
    $("overview-kpis").innerHTML = kpis.map(([label, value, sub]) => `<div class="card kpi"><span class="label">${esc(label)}</span>
      <span class="value">${esc(value)}</span><span class="sub">${esc(sub)}</span></div>`).join("");
    $("active-tasks").innerHTML = table([
      { label: "Task", html: (t) => `<span class="mono">${esc(t.task_id)}</span>` }, { label: "Type", key: "task_type" },
      { label: "Robot", key: "robot_id" }, { label: "State", html: (t) => pill(t.state, t.state === "WAITING" ? "warn" : "info") },
      { label: "Step", html: (t) => t.current_step ? `${esc(t.current_step.op)} ${t.step_index + 1}/${t.steps_total}` : "–" },
      { label: "Note", key: "failure_reason" }], active, "No active tasks.");
  }

  function renderOverviewFleet() {
    const fleet = state.fleet;
    $("fleet-summary").textContent = `${fleet.robots.length} GooseBot${fleet.robots.length === 1 ? "" : "s"}`;
    $("robot-cards").innerHTML = fleet.robots.map((robot) => {
      const battery = robot.battery_pct;
      return `<div class="robot-card card" style="box-shadow:none">
        <div class="row spread"><b>${esc(robot.robot_id)}</b>${robot.stale ? pill(`no heartbeat · last ${robot.status}`, "bad")
          : pill(robot.status, STATUS_TONE[robot.status] || "info")}</div>
        <div class="meter" title="${esc(robot.battery_label)}"><i class="${battery != null && battery <= 20 ? "low" : ""}"
          style="width:${battery ?? 0}%"></i></div>
        <dl class="kv"><dt>Battery</dt><dd>${battery == null ? "not reported" : `${battery.toFixed(0)}% (${esc(robot.battery_label)})`}${robot.charging ? " · charging" : ""}</dd>
          <dt>Task</dt><dd class="mono">${esc(robot.current_task_id || "–")}</dd>
          <dt>Heartbeat</dt><dd>${robot.heartbeat_age_s == null ? "never" : `${fmt(robot.heartbeat_age_s)} s ago`}</dd>
          <dt>Ready</dt><dd>${[robot.localized ? "" : "not localised", robot.nav_ready ? "" : "nav down",
            robot.manip_ready ? "" : "arm down"].filter(Boolean).join(", ") || "yes"}</dd>
          ${robot.fault ? `<dt>Fault</dt><dd>${esc(robot.fault)}</dd>` : ""}</dl></div>`;
    }).join("");
  }

  function renderAlertsList(node, alerts) {
    node.innerHTML = alerts.length ? alerts.map((alert) => `<div class="notice ${alert.severity === "CRITICAL" ? "bad"
      : alert.severity === "WARNING" ? "warn" : ""}" style="margin-bottom:6px"><div class="row spread">
      <span>${esc(alert.message)}</span><button class="small" data-ack="${alert.alert_id}">Acknowledge</button></div>
      <small class="muted">${esc(alert.category)} · ${esc(alert.created_at)}</small></div>`).join("")
      : `<div class="empty">No open alerts.</div>`;
  }
  document.addEventListener("click", async (event) => {
    const button = event.target.closest("[data-ack]");
    if (!button) return;
    await post(`/api/alerts/${button.dataset.ack}/ack`);
    pollFallback();
    if (state.tab === "alerts") loadAlerts();
  });

  // ---------------------------------------------------------- fleet tab
  async function loadFleetTab() {
    if (!state.layout) state.layout = await api("/api/layout");
    if (!OA.fleetMap) {
      OA.fleetMap = new OA.MapView($("fleet-map"), { layers: { heatmap: false, markers: false } });
      const toggles = ["occupancy", "plan", "robots", "reservations", "markers"];
      $("map-layers").innerHTML = toggles.map((name) => `<label class="row"><input type="checkbox" data-layer="${name}"
        ${OA.fleetMap.layers[name] ? "checked" : ""}> ${name}</label>`).join("");
      $("map-layers").addEventListener("change", (event) => {
        OA.fleetMap.layers[event.target.dataset.layer] = event.target.checked;
        OA.fleetMap.draw();
      });
      document.querySelectorAll("[data-map-zoom]").forEach((b) => b.addEventListener("click", () => OA.fleetMap.zoom(b.dataset.mapZoom)));
      $("fleet-legend").innerHTML = `<span><i class="swatch" style="background:var(--map-rack)"></i>rack</span>
        <span><i class="swatch" style="background:rgba(232,162,0,.5)"></i>reserved aisle</span>
        <span><i class="swatch" style="background:rgba(194,54,43,.5)"></i>lease expired, awaiting clearance</span>
        <span><i class="swatch" style="background:#2c6aa0;border-radius:50%"></i>robot (reported pose)</span>`;
    }
    OA.fleetMap.setLayout(state.layout);
    try {
      OA.fleetMap.setGrid(await api("/api/map"));
      $("map-note").textContent = `Occupancy grid ${OA.fleetMap.grid.map_version} (${OA.fleetMap.grid.source}). `
        + (OA.fleetMap.planAligned() ? "" : "Plan racks and reservations are hidden until shelves are registered to this map.");
    } catch {
      $("map-note").textContent = "No occupancy grid recorded yet; showing the configured plan. Robot markers appear only when robots report localised poses.";
    }
    OA.fleetMap.setMarkers(await api("/api/shelves"));
    const fleet = await api("/api/fleet");
    applyFleet(fleet);
  }

  function renderFleetTables() {
    const fleet = state.fleet;
    $("aisle-table").innerHTML = table([
      { label: "Aisle", key: "aisle_id" },
      { label: "Lockable", html: (a) => a.lockable ? "single lane" : "no" },
      { label: "State", html: (a) => a.state ? pill(a.state.replaceAll("_", " ").toLowerCase(),
        a.state === "HELD" ? "warn" : "bad") : pill("free", "ok") },
      { label: "Holder", key: "locked_by_robot_id" },
      { label: "", html: (a) => a.state ? `<button class="small" data-clear="${esc(a.aisle_id)}">Confirm clear</button>` : "" },
    ], fleet.aisles);
    $("robot-table").innerHTML = table([
      { label: "Robot", key: "robot_id" }, { label: "Status", html: (r) => r.stale ? pill(`no heartbeat · last ${r.status}`, "bad")
        : pill(r.status, STATUS_TONE[r.status] || "info") },
      { label: "Pose", html: (r) => r.pose_x == null ? "–" : `${r.pose_x.toFixed(2)}, ${r.pose_y.toFixed(2)}` },
      { label: "Aisle", key: "current_aisle" },
      { label: "", html: (r) => `<button class="small" data-dock="${esc(r.robot_id)}">Dock</button>
        <button class="small" data-map-robot="${esc(r.robot_id)}">Explore</button>` },
    ], fleet.robots);
  }

  document.addEventListener("click", async (event) => {
    const target = event.target;
    try {
      if (target.dataset.clear) {
        const note = prompt(`Describe how ${target.dataset.clear} was verified clear (e.g. visual walk-through):`);
        if (note && note.trim()) { await post(`/api/aisles/${target.dataset.clear}/clearance`, { note }); toast("Aisle cleared"); pollFallback(); }
      } else if (target.dataset.dock) {
        await post(`/api/robots/${target.dataset.dock}/dock`); toast("Dock command queued");
      } else if (target.dataset.mapRobot) {
        await post("/api/mapping/start", { robot_id: target.dataset.mapRobot }); toast("Exploration queued");
      }
    } catch (error) { toast(error.message, true); }
  });

  // -------------------------------------------------------------- orders
  async function loadOrders() {
    const status = $("order-filter").value;
    const data = await api(`/api/admin/orders?limit=200${status ? `&status=${status}` : ""}`);
    $("orders-table").innerHTML = table([
      { label: "#", key: "order_id", num: true }, { label: "Customer", key: "customer_name" },
      { label: "Status", html: (o) => pill(o.status + (o.partial ? " (partial)" : ""), o.status === "FAILED" ? "bad"
        : o.status === "READY_AT_COUNTER" ? "ok" : "info") },
      { label: "Items", html: (o) => o.items.map((i) => `${esc(i.sku_id)} ${i.picked_qty}/${i.quantity}`).join("<br>") },
      { label: "Robot / compartment", html: (o) => esc([o.assigned_robot_id, o.assigned_crate_slot].filter(Boolean).join(" · ") || "–") },
      { label: "Bay", key: "dispatch_bay" }, { label: "Pickup code", html: (o) => `<span class="mono">${esc(o.pickup_code)}</span>` },
      { label: "", html: (o) => (o.status === "READY_AT_COUNTER" && o.assigned_crate_slot
        ? `<button class="small" data-unload="${o.order_id}">Unload to bay</button>` : "")
        + (["ALLOCATED", "PENDING"].includes(o.status) ? `<button class="small" data-cancel="${o.order_id}">Cancel</button>` : "") },
    ], data.orders, "No orders yet.");
  }
  $("order-filter").addEventListener("change", loadOrders);
  document.addEventListener("click", async (event) => {
    const t = event.target;
    try {
      if (t.dataset.unload) { await post(`/api/admin/orders/${t.dataset.unload}/unload`); toast("Moved to dispatch bay"); loadOrders(); }
      if (t.dataset.cancel) { await post(`/api/admin/orders/${t.dataset.cancel}/cancel`); toast("Order cancelled"); loadOrders(); }
    } catch (error) { toast(error.message, true); }
  });

  // ----------------------------------------------------------- inventory
  async function loadInventory() {
    const [inventory, products, movements, recs] = await Promise.all([api("/api/inventory"), api("/api/admin/products"),
      api("/api/inventory/movements?limit=60"), api("/api/reconciliation")]);
    state.inventory = inventory; state.products = products;
    const shelf = inventory.locations.filter((l) => l.location_type === "SHELF_SLOT");
    const sellable = Object.values(inventory.sellable).reduce((a, b) => a + b, 0);
    const kpis = [["Sellable units", sellable], ["Low-stock slots", shelf.filter((l) => l.low).length],
      ["Reserve units", (inventory.totals.RESERVE_BIN || 0) + (inventory.totals.REPLENISHMENT_BIN || 0)],
      ["In transit (totes/grippers)", (inventory.totals.TOTE_COMPARTMENT || 0) + (inventory.totals.GRIPPER || 0)]];
    $("inventory-kpis").innerHTML = kpis.map(([l, v]) => `<div class="card kpi"><span class="label">${esc(l)}</span>
      <span class="value">${esc(v)}</span></div>`).join("");
    renderRacks(shelf, products);
    const options = (filter) => inventory.locations.filter(filter).map((l) => `<option>${esc(l.location_id)}</option>`).join("");
    const skuOptions = products.map((p) => `<option value="${esc(p.sku_id)}">${esc(p.name)}</option>`).join("");
    const receipt = $("receipt-form");
    receipt.sku_id.innerHTML = skuOptions;
    receipt.destination.innerHTML = options((l) => ["RECEIVING", "RESERVE_BIN", "REPLENISHMENT_BIN", "QUARANTINE_BIN"].includes(l.location_type));
    const transfer = $("transfer-form");
    transfer.sku_id.innerHTML = skuOptions;
    const movable = (l) => ["RECEIVING", "RESERVE_BIN", "REPLENISHMENT_BIN", "QUARANTINE_BIN", "DISPATCH_BAY", "TOTE_COMPARTMENT"].includes(l.location_type);
    transfer.source.innerHTML = options(movable);
    transfer.destination.innerHTML = options(movable);
    $("bins-table").innerHTML = table([{ label: "Location", key: "location_id" }, { label: "Type", key: "location_type" },
      { label: "SKUs", key: "skus" }, { label: "On hand", key: "on_hand", num: true }, { label: "Reserved", key: "reserved", num: true },
      { label: "Capacity", html: (l) => l.location_type === "RESERVE_BIN" || l.location_type === "RECEIVING" ? "bulk" : esc(l.capacity), num: true }],
    inventory.locations.filter((l) => !["SHELF_SLOT", "GRIPPER"].includes(l.location_type) && (l.on_hand || l.location_type.endsWith("BIN"))));
    $("reconciliation").innerHTML = table([{ label: "Kind", key: "kind" }, { label: "Location", key: "location_id" },
      { label: "SKU", key: "sku_id" }, { label: "Expected", key: "expected_qty", num: true }, { label: "Observed", key: "observed" },
      { label: "", html: (r) => `<button class="small" data-resolve="${esc(r.rec_id)}">Resolve</button>` }], recs,
    "No open exceptions.");
    $("movements").innerHTML = table([{ label: "When", key: "created_at" }, { label: "Type", key: "movement_type" },
      { label: "SKU", key: "sku_id" }, { label: "Qty", key: "quantity", num: true }, { label: "From", key: "source_location" },
      { label: "To", key: "destination_location" }, { label: "By", key: "actor" }, { label: "Note", key: "note" }],
    movements.movements);
  }

  function renderRacks(shelf, products) {
    const names = Object.fromEntries(products.map((p) => [p.sku_id, p.name]));
    const racks = {};
    for (const slot of shelf) (racks[slot.rack_id] = racks[slot.rack_id] || []).push(slot);
    $("rack-view").innerHTML = Object.entries(racks).sort().map(([rack, slots]) => {
      const faces = [1, 2].filter((f) => slots.some((s) => s.face === f)).map((face) => {
        const own = slots.filter((s) => s.face === face);
        const bays = Math.max(...own.map((s) => s.bay)), tiers = Math.max(...own.map((s) => s.tier));
        const cells = [];
        for (let tier = tiers; tier >= 1; tier -= 1) {
          for (let bay = 1; bay <= bays; bay += 1) {
            const s = own.find((x) => x.bay === bay && x.tier === tier);
            if (!s) { cells.push("<div></div>"); continue; }
            const fill = s.capacity ? s.on_hand / s.capacity : 0;
            const color = !s.enabled ? "" : `background:color-mix(in srgb, var(--ok) ${Math.round(fill * 45)}%, var(--muted-soft))`;
            cells.push(`<div class="slot ${s.low ? "low" : ""} ${s.enabled ? "" : "off"}" style="${color}"
              title="${esc(s.location_id)} · ${esc(names[s.permitted_sku] || "manual-only")} · ${s.on_hand}/${s.capacity}, reorder at ${s.reorder_point ?? "–"}"
              data-refill-slot="${esc(s.location_id)}"><b>${s.enabled ? `${s.on_hand}/${s.capacity}` : "–"}</b>
              ${esc((names[s.permitted_sku] || "manual").split(" ").slice(0, 2).join(" "))}</div>`);
          }
        }
        return `<div><small class="muted">Face ${face}</small><div class="face-grid" style="grid-template-columns:repeat(${bays},minmax(0,1fr))">${cells.join("")}</div></div>`;
      }).join("");
      return `<div class="rack"><b>${esc(rack)}</b><div class="rack-faces">${faces}</div></div>`;
    }).join("") || `<div class="empty">No shelf slots.</div>`;
  }

  function formJSON(form) {
    const data = Object.fromEntries(new FormData(form).entries());
    for (const key of Object.keys(data)) if (data[key] === "") delete data[key];
    if (data.quantity) data.quantity = Number(data.quantity);
    return data;
  }
  $("receipt-form").addEventListener("submit", async (event) => {
    event.preventDefault();
    try { await post("/api/receipts", formJSON(event.target)); toast("Receipt recorded"); loadInventory(); }
    catch (error) { toast(error.message, true); }
  });
  $("transfer-form").addEventListener("submit", async (event) => {
    event.preventDefault();
    try { await post("/api/inventory/transfer", formJSON(event.target)); toast("Transfer recorded"); loadInventory(); }
    catch (error) { toast(error.message, true); }
  });
  document.addEventListener("click", async (event) => {
    const t = event.target.closest("[data-resolve],[data-refill-slot]");
    if (!t) return;
    if (t.dataset.refillSlot) { showTab("replenishment"); setTimeout(() => { $("refill-slot").value = t.dataset.refillSlot; previewRefill(); }, 200); return; }
    const choice = prompt("Resolve with ADJUST (enter the counted quantity), NO_CHANGE or DISMISS:", "NO_CHANGE");
    if (!choice) return;
    const counted = Number(choice);
    const body = Number.isInteger(counted) ? { resolution: "ADJUST", counted_qty: counted } : { resolution: choice.trim().toUpperCase() };
    body.note = prompt("Note for the audit log:", "") || "";
    try { await post(`/api/reconciliation/${t.dataset.resolve}/resolve`, body); toast("Resolved"); loadInventory(); }
    catch (error) { toast(error.message, true); }
  });

  // ------------------------------------------------------- replenishment
  async function loadReplenishment() {
    const filter = $("refill-filter").value;
    const [tasks, inventory] = await Promise.all([api(`/api/replenishment/tasks?limit=200${filter ? `&state=${filter}` : ""}`),
      state.inventory ? Promise.resolve(state.inventory) : api("/api/inventory")]);
    state.inventory = inventory;
    const select = $("refill-slot");
    const chosen = select.value;
    select.innerHTML = inventory.locations.filter((l) => l.location_type === "SHELF_SLOT" && l.permitted_sku)
      .map((l) => `<option ${l.location_id === chosen ? "selected" : ""} value="${esc(l.location_id)}">${esc(l.location_id)}
        (${l.on_hand}/${l.capacity}${l.low ? ", low" : ""})</option>`).join("");
    $("refill-table").innerHTML = table([{ label: "Task", html: (t) => `<span class="mono">${esc(t.task_id)}</span>` },
      { label: "SKU", key: "sku_id" }, { label: "From", key: "source_location" }, { label: "To", key: "destination_location" },
      { label: "Qty", html: (t) => `${t.completed_qty}/${t.requested_qty}`, num: true },
      { label: "Shortage", key: "shortage_qty", num: true }, { label: "Trigger", key: "trigger" },
      { label: "State", html: (t) => pill(t.state, t.state === "COMPLETED" ? "ok" : ["FAILED", "RECONCILIATION_REQUIRED"].includes(t.state) ? "bad" : "info") },
      { label: "Robot", key: "robot_id" }, { label: "Note", key: "failure_reason" },
      { label: "", html: (t) => ["QUEUED", "RESERVED"].includes(t.state) ? `<button class="small" data-cancel-refill="${esc(t.task_id)}">Cancel</button>` : "" }],
    tasks.tasks, "No replenishment tasks.");
  }
  async function previewRefill() {
    try {
      const plan = await api(`/api/replenishment/plan/${encodeURIComponent($("refill-slot").value)}`);
      $("refill-plan").innerHTML = `<div class="notice ${plan.trip_quantity ? "" : "warn"}">${esc(plan.sku_id)}: on hand ${plan.on_hand},
        target ${plan.target}, inbound ${plan.inbound}, robot-accessible reserve ${plan.available_reserve} (bulk reserve ${plan.bulk_reserve}).
        Would schedule <b>${plan.trip_quantity}</b> from ${esc(plan.source || "no source bin")}${plan.shortage ? `; shortage ${plan.shortage}` : ""}.</div>`;
    } catch (error) { $("refill-plan").innerHTML = `<div class="notice bad">${esc(error.message)}</div>`; }
  }
  $("refill-preview").addEventListener("click", previewRefill);
  $("refill-filter").addEventListener("change", loadReplenishment);
  $("refill-form").addEventListener("submit", async (event) => {
    event.preventDefault();
    const data = formJSON(event.target);
    data.request_key = `ui-${data.destination}-${Date.now()}`;
    try {
      const result = await post("/api/replenishment/tasks", data);
      toast(result.created ? `Refill of ${result.quantity} queued` : result.duplicate ? "A refill for this slot is already active" : `Not scheduled: ${result.reason}`,
        !result.created && !result.duplicate);
      loadReplenishment();
    } catch (error) { toast(error.message, true); }
  });
  document.addEventListener("click", async (event) => {
    const id = event.target.dataset && event.target.dataset.cancelRefill;
    if (!id) return;
    try { await post(`/api/replenishment/tasks/${id}/cancel`); toast("Refill cancelled"); loadReplenishment(); }
    catch (error) { toast(error.message, true); }
  });

  // ------------------------------------------------------------- catalog
  async function loadCatalog() {
    const [products, markers] = await Promise.all([api("/api/admin/products"), api("/api/shelves")]);
    state.products = products;
    $("products-table").innerHTML = table([{ label: "SKU", key: "sku_id" }, { label: "Name", key: "name" },
      { label: "Shape", html: (p) => `${esc(p.shape)} ${p.size_m.map((v) => (v * 100).toFixed(1)).join("×")} cm` },
      { label: "Mass", html: (p) => `${p.mass_kg} kg`, num: true },
      { label: "Tool", html: (p) => `<select data-product="${esc(p.sku_id)}" data-field="grasp_type">${p.compatible_tools.map((t) =>
        `<option ${t === p.grasp_type ? "selected" : ""}>${t}</option>`).join("")}</select>` },
      { label: "Force preset", html: (p) => `<select data-product="${esc(p.sku_id)}" data-field="grip_force">${["LOW", "MEDIUM", "HIGH"].map((f) =>
        `<option ${f === p.grip_force ? "selected" : ""}>${f}</option>`).join("")}</select>` },
      { label: "Sellable", key: "sellable", num: true },
      { label: "Active", html: (p) => `<input type="checkbox" data-product="${esc(p.sku_id)}" data-field="active" ${p.active ? "checked" : ""}>` }],
    products);
    const observed = markers.filter((m) => m.source === "OBSERVED").length;
    $("marker-summary").textContent = `${markers.length} rows · ${observed} observed during mapping`;
    $("markers-table").innerHTML = table([{ label: "ArUco", key: "aruco_id", num: true }, { label: "Kind", key: "kind" },
      { label: "Ref", key: "ref" }, { label: "Slot", key: "location_id" }, { label: "Source", key: "source" },
      { label: "Map pose", html: (m) => m.map_x == null ? "not observed" : `${m.map_x.toFixed(3)}, ${m.map_y.toFixed(3)}` },
      { label: "Obs.", key: "observations", num: true }, { label: "Spread", html: (m) => m.spread_m == null ? "–" : `${(m.spread_m * 100).toFixed(1)} cm` },
      { label: "", html: (m) => m.source === "OBSERVED" && !m.approved ? `<button class="small" data-approve="${m.aruco_id}">Approve</button>`
        : m.approved ? pill("approved", "ok") : "" }], markers);
  }
  document.addEventListener("change", async (event) => {
    const t = event.target;
    if (!t.dataset.product) return;
    const value = t.type === "checkbox" ? t.checked : t.value;
    try { await post(`/api/admin/products/${t.dataset.product}`, { [t.dataset.field]: value }, "PATCH"); toast("Product updated"); }
    catch (error) { toast(error.message, true); loadCatalog(); }
  });
  document.addEventListener("click", async (event) => {
    const id = event.target.dataset && event.target.dataset.approve;
    if (!id) return;
    try { await post(`/api/shelves/${id}/approve`); loadCatalog(); } catch (error) { toast(error.message, true); }
  });

  // --------------------------------------------------------- AisleBuilder
  const FIELDS = [
    ["store.racks.count", "Racks", "range", 1, 24, 1], ["store.racks.cubbies_per_tier", "Bays per face", "range", 1, 20, 1],
    ["store.racks.shelf_heights_m", "Shelf heights (m, comma separated)", "list"],
    ["store.racks.cubby_width_m", "Cubby width (m)", "number", 0.2, 3, 0.05], ["store.racks.cubby_depth_m", "Cubby depth (m)", "number", 0.2, 1.5, 0.05],
    ["store.aisles.width_m", "Aisle width (m)", "range", 1.5, 5, 0.1], ["store.aisles.cross_aisle_width_m", "Cross-aisle width (m)", "range", 2, 6, 0.1],
    ["store.aisles.traffic_locking", "Aisle traffic locking", "bool"], ["fleet.robot_count", "GooseBots", "range", 1, 16, 1],
    ["fleet.order_slots_per_robot", "Tote compartments", "number", 1, 8, 1], ["facilities.restocking.station_count", "Replenishment stations", "range", 1, 8, 1],
    ["facilities.dispatch.bay_count", "Dispatch bays", "range", 1, 16, 1], ["perception.aruco.marker_scope", "Marker scope", "select", ["cubby", "bay"]],
    ["simulation.random_seed", "Random seed", "number", 0, 2147483647, 1],
  ];
  const builder = { data: null, base: null, overrides: null, path: "" };
  const getPath = (obj, path) => path.split(".").reduce((o, k) => (o == null ? undefined : o[k]), obj);
  function setPath(obj, path, value) {
    const keys = path.split(".");
    let node = obj;
    for (const key of keys.slice(0, -1)) node = node[key] = node[key] && typeof node[key] === "object" ? node[key] : {};
    node[keys[keys.length - 1]] = value;
  }
  function yamlScalar(value) {
    if (value === null || value === undefined) return "null";
    if (typeof value === "boolean" || typeof value === "number") return String(value);
    return /^[A-Za-z0-9_][A-Za-z0-9_ .\-/]*$/.test(value) && !/^(true|false|null|yes|no|on|off|\d)/i.test(value)
      ? value : JSON.stringify(value);
  }
  function toYaml(value, indent = "") {
    if (Array.isArray(value)) {
      if (value.every((v) => v === null || typeof v !== "object")) return `[${value.map(yamlScalar).join(", ")}]`;
      return "\n" + value.map((v) => `${indent}- ${typeof v === "object" ? `{${Object.entries(v).map(([k, x]) =>
        `${k}: ${Array.isArray(x) ? `[${x.map(yamlScalar).join(", ")}]` : yamlScalar(x)}`).join(", ")}}` : yamlScalar(v)}`).join("\n");
    }
    if (value && typeof value === "object") {
      const entries = Object.entries(value);
      if (!entries.length) return "{}";
      return (indent ? "\n" : "") + entries.map(([k, v]) => {
        const nested = toYaml(v, indent + "  ");
        return `${indent}${k}:${nested.startsWith("\n") ? nested : " " + nested}`;
      }).join("\n");
    }
    return yamlScalar(value);
  }

  async function loadBuilder() {
    const profile = $("builder-profile").value || state.builderProfile || "small";
    const data = await api(`/api/config?profile=${encodeURIComponent(profile)}`);
    builder.data = data;
    builder.base = data.base_data;
    builder.overrides = data.profile_data || {};
    $("builder-path").textContent = data.config_path;
    $("builder-profile").innerHTML = data.profiles.map((p) => `<option ${p === profile ? "selected" : ""}>${esc(p)}</option>`).join("");
    $("builder-yaml").value = $("builder-target").value === "base" ? data.base_yaml : data.profile_yaml;
    renderBuilderForm(data.resolved);
    renderPreview(data.preview);
  }

  function renderBuilderForm(resolved) {
    $("builder-form").innerHTML = FIELDS.map(([path, label, kind, a, b, step]) => {
      const value = getPath(resolved, path);
      if (kind === "bool") return `<label class="row"><input type="checkbox" data-path="${path}" ${value ? "checked" : ""}> ${esc(label)}</label>`;
      if (kind === "select") return `<label>${esc(label)}<select data-path="${path}">${a.map((o) => `<option ${o === value ? "selected" : ""}>${o}</option>`).join("")}</select></label>`;
      if (kind === "list") return `<label>${esc(label)}<input data-path="${path}" data-kind="list" value="${esc((value || []).join(", "))}"></label>`;
      return `<label>${esc(label)} <output>${esc(value)}</output><input type="${kind}" data-path="${path}" min="${a}" max="${b}" step="${step}" value="${esc(value)}"></label>`;
    }).join("");
  }

  $("builder-form").addEventListener("input", (event) => {
    const input = event.target;
    if (!input.dataset.path) return;
    let value = input.type === "checkbox" ? input.checked : input.value;
    if (input.dataset.kind === "list") value = value.split(",").map((v) => Number(v.trim())).filter((v) => !Number.isNaN(v));
    else if (input.type === "range" || input.type === "number") value = Number(value);
    const output = input.parentElement.querySelector("output");
    if (output) output.textContent = value;
    const base = $("builder-target").value === "base";
    setPath(base ? builder.base : builder.overrides, input.dataset.path, value);
    $("builder-yaml").value = (base ? "# Regenerated from the form; comments from the original file are not kept.\n" : "")
      + toYaml(base ? builder.base : builder.overrides) + "\n";
    clearTimeout(builder.timer);
    builder.timer = setTimeout(validateBuilder, 350);
  });

  function builderRequest() {
    const base = $("builder-target").value === "base";
    return { yaml_text: $("builder-yaml").value, profile: $("builder-profile").value,
      target: base ? "base" : $("builder-profile").value };
  }

  async function validateBuilder() {
    const result = await post("/api/config/validate", builderRequest());
    if (result.parsed) {
      if ($("builder-target").value === "base") builder.base = result.parsed; else builder.overrides = result.parsed;
    }
    if (result.resolved) renderBuilderForm(result.resolved);
    renderPreview(result);
    return result;
  }

  function renderPreview(result) {
    const messages = $("builder-messages");
    if (!result.valid) {
      messages.innerHTML = `<div class="notice bad"><b>Invalid configuration</b><ul class="errors">${result.errors.map((e) => `<li>${esc(e)}</li>`).join("")}</ul></div>`;
      return;
    }
    messages.innerHTML = `<div class="notice ok">Valid · configuration hash <span class="mono">${esc(result.config_sha256.slice(0, 12))}</span></div>`;
    const c = result.counts;
    $("builder-dims").textContent = `${result.dimensions_m.width.toFixed(1)} m × ${result.dimensions_m.length.toFixed(1)} m`;
    $("builder-counts").innerHTML = [["Racks", c.racks], ["Internal aisles", c.internal_aisles], ["Cubbies", c.cubbies],
      ["Reachable cubbies", c.reachable_cubbies], ["GooseBots", c.robots], ["Tote compartments", c.tote_slots],
      ["Docks", c.docks], ["Markers", c.markers], ["Dispatch bays", c.dispatch_bays]]
      .map(([l, v]) => `<div class="kpi"><span class="label">${l}</span><span class="value" style="font-size:20px">${v}</span></div>`).join("");
    $("builder-warnings").innerHTML = result.warnings.map((w) => `<div class="notice warn" style="margin-top:6px">${esc(w)}</div>`).join("");
    drawSchematic(result);
  }

  function drawSchematic(result) {
    const canvas = $("builder-canvas"), ctx = canvas.getContext("2d");
    const dpr = window.devicePixelRatio || 1, w = canvas.clientWidth, h = canvas.clientHeight;
    canvas.width = w * dpr; canvas.height = h * dpr;
    const d = result.dimensions_m, scale = Math.min(w / (d.width + 1), h / (d.length + 1));
    const css = (n) => getComputedStyle(document.documentElement).getPropertyValue(n).trim();
    ctx.setTransform(scale * dpr, 0, 0, -scale * dpr, (w / 2) * dpr, (h / 2) * dpr);
    ctx.fillStyle = css("--map-floor"); ctx.fillRect(-d.width / 2, -d.length / 2, d.width, d.length);
    ctx.strokeStyle = css("--ink-3"); ctx.lineWidth = 2 / scale; ctx.strokeRect(-d.width / 2, -d.length / 2, d.width, d.length);
    const rect = (r) => ctx.fillRect(r.cx - r.sx / 2, r.cy - r.sy / 2, r.sx, r.sy);
    for (const a of result.preview.aisles) { ctx.fillStyle = a.lockable ? "rgba(232,162,0,.18)" : css("--map-aisle"); rect(a.rect); }
    ctx.fillStyle = css("--map-rack"); result.preview.racks.forEach(rect);
    for (const s of result.preview.stations) { ctx.fillStyle = s.kind === "dock" ? "#1f8a5b" : s.kind === "dispatch" ? "#2c6aa0" : "#b0662a"; ctx.globalAlpha = 0.6; rect(s.rect); ctx.globalAlpha = 1; }
    ctx.fillStyle = "#2c6aa0";
    for (const r of result.preview.robots) if (r) { ctx.beginPath(); ctx.arc(r.x, r.y, 0.35, 0, Math.PI * 2); ctx.fill(); }
  }

  $("builder-validate").addEventListener("click", () => validateBuilder().catch((e) => toast(e.message, true)));
  $("builder-profile").addEventListener("change", () => { state.builderProfile = $("builder-profile").value; loadBuilder(); });
  $("builder-target").addEventListener("change", loadBuilder);
  $("builder-save").addEventListener("click", async () => {
    const request = builderRequest();
    if (!confirm(`Save to ${request.target === "base" ? "the base configuration" : `profile ${request.target}`}? `
      + "The running world is not changed; generate a new run and relaunch to apply.")) return;
    try {
      const result = await post("/api/config", request, "PUT");
      $("builder-messages").innerHTML = `<div class="notice ok">Saved ${esc(result.saved)}. ${esc(result.note)}</div>`;
    } catch (error) {
      const errors = (error.details && error.details.errors) || [error.message];
      $("builder-messages").innerHTML = `<div class="notice bad"><ul class="errors">${errors.map((e) => `<li>${esc(e)}</li>`).join("")}</ul></div>`;
    }
  });
  $("builder-import").addEventListener("change", async (event) => {
    const file = event.target.files[0];
    if (!file) return;
    $("builder-yaml").value = await file.text();
    validateBuilder().catch((e) => toast(e.message, true));
  });
  $("builder-export").addEventListener("click", async () => {
    const text = await api(`/api/config/export?profile=${encodeURIComponent($("builder-profile").value)}`);
    const link = document.createElement("a");
    link.href = URL.createObjectURL(new Blob([text], { type: "application/x-yaml" }));
    link.download = `openaisle-${$("builder-profile").value}.yaml`;
    link.click();
  });

  // -------------------------------------------------------------- alerts
  async function loadAlerts() {
    const all = $("alerts-all").checked;
    const [alerts, commands] = await Promise.all([api(`/api/alerts?open_only=${!all}&limit=200`), api("/api/commands")]);
    $("alerts-table").innerHTML = table([{ label: "When", key: "created_at" }, { label: "Severity", html: (a) =>
      pill(a.severity, a.severity === "CRITICAL" ? "bad" : a.severity === "WARNING" ? "warn" : "info") },
    { label: "Category", key: "category" }, { label: "Message", key: "message" }, { label: "Robot", key: "robot_id" },
    { label: "", html: (a) => a.acknowledged ? `<small class="muted">ack by ${esc(a.acknowledged_by)}</small>`
      : `<button class="small" data-ack="${a.alert_id}">Acknowledge</button>` }], alerts, "No alerts.");
    $("commands-table").innerHTML = table([{ label: "#", key: "command_id", num: true }, { label: "Command", key: "command" },
      { label: "By", key: "issued_by" }, { label: "State", key: "state" }, { label: "Result", key: "result" },
      { label: "When", key: "created_at" }], commands, "No commands issued.");
  }
  $("alerts-all").addEventListener("change", loadAlerts);

  // --------------------------------------------------------------- start
  function start() {
    $("login").hidden = true;
    $("app").hidden = false;
    showTab((location.hash || "#overview").slice(1));
    connect();
    pollFallback();
  }
  setInterval(() => { if (token && !$("app").hidden) { pollFallback(); if (["orders", "replenishment"].includes(state.tab)) refreshTab(); } }, 5000);
  // Start after every script (map.js, analytics.js) has registered itself.
  window.addEventListener("load", () => { if (token) start(); else showLogin(); });
})();
