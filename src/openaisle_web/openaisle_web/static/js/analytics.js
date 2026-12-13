// OpenAisle Analytics tab: KPIs, charts, SLAM traffic heatmap, recommendations and exports.
(() => {
  "use strict";
  const $ = (id) => document.getElementById(id);
  const OA = window.OA;
  const { api, post, esc, fmt, pct, table, pill, toast } = OA;
  const TOOL_COLORS = { MECHANICAL_GRIP: "#2c6aa0", PNEUMATIC_SUCTION: "#e8a200" };
  const UTIL_COLORS = { picking: "#1f8a5b", navigation: "#2c6aa0", restocking: "#b0662a", auditing: "#7a5cc2",
    waiting: "#e8a200", idle: "#9aa39f", charging: "#3aa8a0", mapping: "#5d7a94", fault: "#c2362b",
    offline: "#4c5652", unknown: "#d5d9d3" };
  const charts = {};
  const view = { heat: null, map: null, populated: false, playing: null, lastLive: 0 };

  function css(name) { return getComputedStyle(document.documentElement).getPropertyValue(name).trim(); }

  function filterParams() {
    const params = new URLSearchParams();
    for (const [key, value] of new FormData($("analytics-filters")).entries()) if (value !== "") params.set(key, value);
    return params;
  }

  function chart(id, config) {
    Chart.defaults.color = css("--ink-2");
    Chart.defaults.borderColor = css("--line");
    Chart.defaults.font.family = getComputedStyle(document.body).fontFamily;
    if (charts[id]) charts[id].destroy();
    charts[id] = new Chart($(id), { ...config, options: { responsive: true, maintainAspectRatio: false, animation: false,
      ...config.options, plugins: { legend: { position: "bottom", labels: { boxWidth: 12 } }, ...(config.options?.plugins || {}) } } });
  }

  async function populate() {
    const [runs, products, layout, fleet] = await Promise.all([api("/api/analytics/runs"), api("/api/admin/products"),
      api("/api/layout"), api("/api/fleet")]);
    const form = $("analytics-filters");
    form.run_id.innerHTML = runs.map((r, i) => `<option value="${esc(r.run_id)}">${i === 0 ? "current: " : ""}${esc(r.run_id)}</option>`).join("")
      || `<option value="">no runs recorded</option>`;
    form.robot_id.innerHTML = `<option value="">All</option>` + fleet.robots.map((r) => `<option>${esc(r.robot_id)}</option>`).join("");
    form.sku_id.innerHTML = `<option value="">All</option>` + products.map((p) => `<option value="${esc(p.sku_id)}">${esc(p.name)}</option>`).join("");
    form.aisle_id.innerHTML = `<option value="">All</option>` + layout.aisles.map((a) => `<option>${esc(a.id)}</option>`).join("");
    view.layout = layout;
    view.populated = true;
    if (!view.map) {
      view.map = new OA.MapView($("heat-canvas"), { layers: { reservations: false, markers: false },
        onHover: (info) => { $("heat-note").textContent = `x ${info.x.toFixed(2)} m, y ${info.y.toFixed(2)} m`
          + (info.value == null ? "" : ` · ${fmt(info.value, 2)} ${info.units}`); } });
      const layers = ["occupancy", "heatmap", "robots", "plan", "markers", "reservations"];
      $("heat-layers").innerHTML = layers.map((name) => `<label class="row"><input type="checkbox" data-heat-layer="${name}"
        ${view.map.layers[name] ? "checked" : ""}> ${name === "plan" ? "racks" : name === "markers" ? "ArUco" : name}</label>`).join("");
      $("heat-layers").addEventListener("change", (e) => { view.map.layers[e.target.dataset.heatLayer] = e.target.checked; view.map.draw(); });
      document.querySelectorAll("[data-heat-zoom]").forEach((b) => b.addEventListener("click", () => view.map.zoom(b.dataset.heatZoom)));
    }
    view.map.setLayout(layout);
    $("heat-cell").value = $("heat-cell").value || 0.25;
  }

  function renderFilters(envelope) {
    const chips = Object.entries(envelope.filters).map(([k, v]) => `<span class="chip">${esc(k)} = ${esc(v)}</span>`);
    $("active-filters").innerHTML = chips.join("") || `<span class="muted">No filters</span>`;
    const fresh = envelope.data_freshness;
    $("analytics-freshness").textContent = fresh.last_event_at
      ? `Latest event ${fresh.last_event_at} (${fmt(fresh.age_s, 0)} s ago) · units: seconds of run clock` : "No telemetry recorded for this run";
    $("analytics-banner").innerHTML = envelope.orchestrator_connected ? ""
      : `<div class="notice warn">The orchestrator is not connected, so no new telemetry is arriving. Figures below are recorded data only.</div>`;
  }

  async function load() {
    if (!view.populated) await populate();
    const params = filterParams().toString();
    let summary;
    try {
      summary = await api(`/api/analytics/summary?${params}`);
    } catch (error) {
      $("analytics-banner").innerHTML = `<div class="notice bad">${esc(error.message)}</div>`;
      return;
    }
    renderFilters(summary);
    const s = summary.data;
    if (!s.run_id) {
      $("analytics-banner").innerHTML = `<div class="notice">No analytics run has started. Runs begin when the orchestrator starts.</div>`;
    }
    $("analytics-kpis").innerHTML = [
      ["Orders at counter", fmt(s.orders_ready), "complete and partial"],
      ["Mean pick-to-counter", s.mean_pick_to_ready_s == null ? "N/A" : `${fmt(s.mean_pick_to_ready_s)} s`, "complete orders"],
      ["Fulfilled per hour", fmt(s.fulfilled_per_hour, 2), "over the analysis window"],
      ["Grasp success", `${pct(s.grasp_success_rate.MECHANICAL_GRIP)} / ${pct(s.grasp_success_rate.PNEUMATIC_SUCTION)}`, "mechanical / suction"],
      ["Verified tote placement", pct(s.placement_verified_rate), "separate from grasp success"],
      ["Travel distance", `${fmt(s.travel_distance_m, 1)} m`, "all robots, gaps not bridged"],
      ["SKUs with stockouts", fmt(s.stockout_skus), "sellable shelf stock reached zero"],
      ["Replenishments completed", fmt(s.replenishment_completed), ""],
    ].map(([label, value, sub]) => `<div class="card kpi"><span class="label">${esc(label)}</span>
      <span class="value">${esc(value)}</span><span class="sub">${esc(sub)}</span></div>`).join("");
    await Promise.all([loadFulfillment(params), loadGrasp(params), loadFleet(params), loadInventory(params),
      loadHeatmap(), loadRecommendations(params)].map((p) => p.catch((error) => toast(error.message, true))));
  }

  async function loadFulfillment(params) {
    const data = (await api(`/api/analytics/fulfillment?${params}`)).data;
    const series = data.throughput.series;
    chart("chart-throughput", { type: "line", data: {
      labels: series.fulfilled.map((p) => `${(p.t_start / 3600).toFixed(1)} h`),
      datasets: [{ label: "fulfilled (at counter)", data: series.fulfilled.map((p) => p.count), borderColor: "#1f8a5b",
        backgroundColor: "rgba(31,138,91,.15)", fill: true, tension: 0.2 },
      { label: "handed over", data: series.handed_over.map((p) => p.count), borderColor: "#2c6aa0", tension: 0.2 }] },
    options: { scales: { y: { beginAtZero: true, title: { display: true, text: "orders" } } } } });
    const groups = [["complete orders", data.pick_to_ready], ["partial orders", data.pick_to_ready_partial_orders],
      ["created to counter", data.created_to_ready]];
    chart("chart-duration", { type: "bar", data: { labels: groups.map((g) => g[0]), datasets: ["mean_s", "median_s", "p95_s"].map((key, i) => ({
      label: key.replace("_s", ""), data: groups.map((g) => g[1][key]), backgroundColor: ["#2c6aa0", "#1f8a5b", "#e8a200"][i] })) },
    options: { scales: { y: { beginAtZero: true, title: { display: true, text: "seconds" } } } } });
    $("duration-table").innerHTML = table([{ label: "Group", key: "name" }, { label: "Orders", key: "count", num: true },
      { label: "Mean (s)", key: "mean_s", num: true }, { label: "Median (s)", key: "median_s", num: true }, { label: "P95 (s)", key: "p95_s", num: true }],
    groups.map(([name, stats]) => ({ name, ...stats }))) + `<small class="muted">${data.failed_orders} failed and
      ${data.cancelled_orders_excluded} cancelled orders are excluded.</small>`;
  }

  async function loadGrasp(params) {
    const data = (await api(`/api/analytics/grasp-success?${params}`)).data;
    const rows = data.by_sku_tool;
    const skus = [...new Set(rows.map((r) => r.sku_id))];
    chart("chart-grasp", { type: "bar", data: { labels: skus, datasets: Object.keys(TOOL_COLORS).map((tool) => ({
      label: tool.replace("_", " ").toLowerCase(), backgroundColor: TOOL_COLORS[tool],
      data: skus.map((sku) => { const r = rows.find((x) => x.sku_id === sku && x.grasp_type === tool); return r && r.success_rate != null ? r.success_rate * 100 : null; }) })) },
    options: { scales: { y: { min: 0, max: 100, title: { display: true, text: "% verified grasps" } } },
      plugins: { tooltip: { callbacks: { label: (ctx) => {
        const r = rows.find((x) => x.sku_id === ctx.label && x.grasp_type.replace("_", " ").toLowerCase() === ctx.dataset.label);
        return r ? `${ctx.dataset.label}: ${pct(r.success_rate)} (${r.success}/${r.attempts}, ${r.unknown} unknown)` : "no attempts";
      } } } } } });
    $("grasp-table").innerHTML = table([{ label: "SKU", key: "sku_id" }, { label: "Tool", html: (r) => esc(r.grasp_type) + (r.default_tool ? " (default)" : "") },
      { label: "Attempts", key: "attempts", num: true }, { label: "Fail", key: "failure", num: true }, { label: "Unknown", key: "unknown", num: true },
      { label: "Success", html: (r) => pct(r.success_rate), num: true }, { label: "First attempt", html: (r) => pct(r.first_attempt_success_rate), num: true },
      { label: "Eventual", html: (r) => pct(r.eventual_success_rate), num: true }], rows)
      + `<small class="muted">Verified tote placements: ${data.placement.verified}/${data.placement.attempts} (${pct(data.placement.verified_rate)}).</small>`;
  }

  async function loadFleet(params) {
    const data = (await api(`/api/analytics/fleet?${params}`)).data;
    const robots = data.robots;
    chart("chart-utilization", { type: "bar", data: { labels: robots.map((r) => r.robot_id), datasets: Object.keys(UTIL_COLORS).map((key) => ({
      label: key, backgroundColor: UTIL_COLORS[key], data: robots.map((r) => ((r.utilization_fraction || {})[key] || 0) * 100) })) },
    options: { indexAxis: "y", scales: { x: { stacked: true, max: 100, title: { display: true, text: "% of window" } }, y: { stacked: true } } } });
    $("robot-metrics").innerHTML = table([{ label: "Robot", key: "robot_id" }, { label: "Travel (m)", key: "travel_distance_m", num: true },
      { label: "Aisle wait (s)", key: "aisle_wait_s", num: true },
      { label: "Battery used", html: (r) => r.battery_consumed_pct == null ? "N/A" : `${fmt(r.battery_consumed_pct)}%${r.battery_is_estimate ? " (simulated estimate)" : ""}` },
      { label: "Tasks done", key: "tasks_completed", num: true }], robots)
      + `<small class="muted">Denominator: ${fmt(data.window.duration_s, 0)} s window. ${esc(data.denominator || "")}</small>`;
    chart("chart-aisles", { type: "bar", data: { labels: data.aisles.map((a) => a.aisle_id), datasets: [
      { label: "wait (s)", data: data.aisles.map((a) => a.wait_s), backgroundColor: "#e8a200", yAxisID: "y" },
      { label: "denied requests", data: data.aisles.map((a) => a.denials), backgroundColor: "#c2362b", yAxisID: "y1" },
      { label: "entries", data: data.aisles.map((a) => a.entries), backgroundColor: "#2c6aa0", yAxisID: "y1" }] },
    options: { scales: { y: { beginAtZero: true, position: "left", title: { display: true, text: "seconds" } },
      y1: { beginAtZero: true, position: "right", grid: { drawOnChartArea: false }, title: { display: true, text: "count" } } } } });
  }

  async function loadInventory(params) {
    const data = (await api(`/api/analytics/inventory?${params}`)).data;
    const r = data.replenishment;
    $("inventory-analytics").innerHTML = `<div class="grid cols-3">
      <div class="kpi"><span class="label">Refills created</span><span class="value">${r.created}</span><span class="sub">${fmt(r.per_hour, 2)} per hour</span></div>
      <div class="kpi"><span class="label">Completed</span><span class="value">${r.completed}</span><span class="sub">${r.not_completed} not completed</span></div>
      <div class="kpi"><span class="label">Latency (median)</span><span class="value">${r.latency.median_s == null ? "N/A" : fmt(r.latency.median_s, 0) + " s"}</span>
        <span class="sub">P95 ${r.latency.p95_s == null ? "N/A" : fmt(r.latency.p95_s, 0) + " s"}</span></div></div>`
      + table([{ label: "SKU", key: "sku_id" }, { label: "Stockouts", key: "events", num: true },
        { label: "Duration (s)", key: "duration_s", num: true }, { label: "Ongoing", html: (s) => s.ongoing ? pill("yes", "bad") : "no" }],
      data.stockouts, "No stockouts in this window.");
    const top = data.sku_popularity.slice(0, 12);
    chart("chart-popularity", { type: "bar", data: { labels: top.map((s) => s.sku_id), datasets: [
      { label: "units fulfilled", data: top.map((s) => s.units), backgroundColor: "#1f8a5b" },
      { label: "orders", data: top.map((s) => s.orders), backgroundColor: "#9aa39f" }] },
    options: { indexAxis: "y", scales: { x: { beginAtZero: true } } } });
  }

  async function loadHeatmap(window = {}) {
    const params = filterParams();
    for (const [key, value] of Object.entries(window)) params.set(key, value);
    const maps = await api(`/api/analytics/maps${params.get("run_id") ? `?run_id=${params.get("run_id")}` : ""}`);
    const select = $("heat-map");
    const chosen = select.value;
    select.innerHTML = maps.map((m) => `<option value="${esc(m.map_version)}" ${m.map_version === chosen ? "selected" : ""}>${esc(m.map_version)} (${esc(m.source)})</option>`).join("")
      || `<option value="">no map recorded</option>`;
    if (!maps.length) {
      view.map.setGrid(null);
      view.map.setHeat(null);
      $("heat-legend").textContent = "No occupancy grid recorded for this run. The heatmap needs the live SLAM or map-server grid.";
      return;
    }
    params.set("mode", $("heat-mode").value);
    params.set("cell_size", $("heat-cell").value || 0.25);
    params.set("map_version", select.value);
    if ($("heat-scale").value === "fixed" && $("heat-scale-max").value) params.set("scale_max", $("heat-scale-max").value);
    const [mapPayload, heat] = await Promise.all([
      view.map.grid && view.map.grid.map_version === select.value && view.map.grid.updated_t === maps.find((m) => m.map_version === select.value).updated_t
        ? Promise.resolve(view.map.grid) : api(`/api/map?map_version=${encodeURIComponent(select.value)}&run_id=${encodeURIComponent(params.get("run_id") || "")}`),
      api(`/api/analytics/heatmap?${params}`)]);
    if (mapPayload !== view.map.grid) view.map.setGrid(mapPayload);
    view.map.opacity = Number($("heat-opacity").value);
    view.map.setHeat(heat.data);
    const d = heat.data;
    $("heat-legend").textContent = `0 – ${fmt(d.scale_max, 2)} ${d.units} per ${d.cell_size_m} m cell (${d.normalization} scale) · total ${fmt(d.total, 1)} ${d.units}`
      + ` · excluded: ${d.excluded.gap} gaps, ${d.excluded.teleport} jumps, ${d.excluded.invalid} invalid, ${d.excluded.masked} masked cells`
      + (d.unregistered_pick_locations ? ` · ${d.unregistered_pick_locations} picks at unregistered shelves not shown` : "");
    try {
      const fleet = await api("/api/fleet");
      view.map.setRobots(fleet.robots);
      view.map.setAisles(fleet.aisles);
      view.map.setMarkers(await api("/api/shelves"));
    } catch { /* overlays are optional */ }
    return heat.data;
  }

  async function loadRecommendations(params) {
    const data = (await api(`/api/analytics/recommendations?${params}`)).data;
    const stored = data.stored;
    const swaps = stored.filter((r) => r.kind === "SLOT_SWAP");
    const tools = stored.filter((r) => r.kind === "GRASP_TOOL");
    const decide = (r) => r.status === "PROPOSED" ? `<button class="small" data-rec="${esc(r.rec_id)}" data-approve-rec="1">Approve</button>
      <button class="small" data-rec="${esc(r.rec_id)}" data-approve-rec="0">Reject</button>` : pill(r.status, r.status === "APPROVED" ? "ok" : "");
    $("recommendations").innerHTML = `<h3>Slot swaps</h3>` + table([
      { label: "Move", html: (r) => r.payload.move.map((m) => `${esc(m.sku_id)}: ${esc(m.from)} → ${esc(m.to)}`).join("<br>") },
      { label: "Demand (units)", html: (r) => Object.entries(r.payload.demand_units).map(([k, v]) => `${esc(k)} ${v}`).join("<br>") },
      { label: "Travel now → proposed (m)", html: (r) => `${fmt(r.payload.current_travel_m)} → ${fmt(r.payload.proposed_travel_m)}` },
      { label: "Restock Δ (m)", html: (r) => fmt(r.payload.restocking_travel_delta_m) },
      { label: "Saving (m)", html: (r) => fmt(r.payload.estimated_saving_m), num: true }, { label: "", html: decide }], swaps,
    "No slot swaps are justified by the recorded demand.")
      + `<small class="muted">Evidence: ${data.slot_swaps.evidence_window ? `${data.slot_swaps.evidence_window.fulfilled_units} fulfilled units` : "none"}.
        Assumptions: ${esc((data.slot_swaps.assumptions || []).join("; "))}.</small>`
      + `<h3 style="margin-top:14px">Grasp tools</h3>` + table([{ label: "SKU", html: (r) => esc(r.payload.sku_id) },
        { label: "Current", html: (r) => `${esc(r.payload.current_tool)} ${pct(r.payload.current.success_rate)} (n=${r.payload.current.attempts})` },
        { label: "Recommended", html: (r) => `${esc(r.payload.recommended_tool)} ${pct(r.payload.alternative.success_rate)} (n=${r.payload.alternative.attempts})` },
        { label: "", html: decide }], tools,
      `No tool changes: each compatible tool needs at least ${data.grasp_tools.minimum_attempts} attempts and a ${data.grasp_tools.margin * 100}-point advantage.`);
  }

  document.addEventListener("click", async (event) => {
    const id = event.target.dataset && event.target.dataset.rec;
    if (!id) return;
    const approve = event.target.dataset.approveRec === "1";
    const note = prompt(approve ? "Approval note (what will be done, by whom):" : "Reason for rejecting:", "") ?? null;
    if (note === null) return;
    try {
      const result = await post(`/api/analytics/recommendations/${id}/decision`, { approve, note });
      toast(result.note);
      loadRecommendations(filterParams().toString());
    } catch (error) { toast(error.message, true); }
  });

  async function download(format) {
    const params = filterParams();
    params.set("format", format);
    params.set("dataset", $("export-dataset").value);
    try {
      const response = await fetch(`/api/analytics/export?${params}`, { headers: OA.authHeaders() });
      if (!response.ok) throw new Error((await response.json().catch(() => ({}))).message || response.statusText);
      const link = document.createElement("a");
      link.href = URL.createObjectURL(await response.blob());
      link.download = (response.headers.get("content-disposition") || "").split("filename=")[1]?.replaceAll('"', "") || `openaisle.${format}`;
      link.click();
    } catch (error) { toast(error.message, true); }
  }

  async function play() {
    if (view.playing) { clearInterval(view.playing); view.playing = null; $("heat-play").textContent = "Play history"; return; }
    const full = await loadHeatmap();
    const fleet = (await api(`/api/analytics/fleet?${filterParams()}`)).data.window;
    if (!full || fleet.t_from == null) return;
    const span = fleet.t_to - fleet.t_from, step = Math.max(span / 30, 1), width = Math.max(span / 6, step);
    $("heat-scale").value = "fixed";
    $("heat-scale-max").hidden = false;
    $("heat-scale-max").value = full.scale_max;
    let t = fleet.t_from;
    $("heat-play").textContent = "Stop";
    view.playing = setInterval(async () => {
      if (t > fleet.t_to) { play(); return; }
      await loadHeatmap({ t_from: t, t_to: t + width });
      $("heat-note").textContent = `Window ${fmt(t, 0)} – ${fmt(t + width, 0)} s (fixed colour scale)`;
      t += step;
    }, 700);
  }

  $("analytics-filters").addEventListener("submit", (event) => { event.preventDefault(); load(); });
  $("analytics-reset").addEventListener("click", () => { $("analytics-filters").reset(); load(); });
  $("export-csv").addEventListener("click", () => download("csv"));
  $("export-json").addEventListener("click", () => download("json"));
  for (const id of ["heat-mode", "heat-cell", "heat-map", "heat-scale-max"]) $(id).addEventListener("change", () => loadHeatmap());
  $("heat-scale").addEventListener("change", () => { $("heat-scale-max").hidden = $("heat-scale").value !== "fixed"; loadHeatmap(); });
  $("heat-opacity").addEventListener("input", () => { view.map.opacity = Number($("heat-opacity").value); view.map.draw(); });
  $("heat-play").addEventListener("click", play);
  document.addEventListener("oa-theme", () => { if (OA.state.tab === "analytics") load(); });

  OA.analytics = {
    load,
    liveTick() {
      // Live refresh at a bounded rate, and only while no fixed end time is set.
      if (view.playing || $("analytics-filters").t_to.value || Date.now() - view.lastLive < 10000) return;
      view.lastLive = Date.now();
      load();
    },
  };
})();
