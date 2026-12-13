// OpenAisle storefront: catalogue, basket, order tracking and pickup.
(() => {
  "use strict";
  const $ = (id) => document.getElementById(id);
  const STATUS_TEXT = {
    PENDING: "Received", ALLOCATED: "Reserved", BATCHED: "Assigned to a robot", PICKING: "Being picked",
    READY_AT_COUNTER: "Ready at counter", COMPLETED: "Collected", FAILED: "Could not be fulfilled",
    CANCELLED: "Cancelled",
  };
  const STATUS_TONE = { READY_AT_COUNTER: "ok", COMPLETED: "ok", FAILED: "bad", CANCELLED: "bad", PICKING: "warn" };
  let products = [];
  const cart = new Map();
  let tracking = null;
  let pollTimer = null;

  const store = {
    get(key) { try { return JSON.parse(localStorage.getItem(key)); } catch { return null; } },
    set(key, value) { try { localStorage.setItem(key, JSON.stringify(value)); } catch { /* storage unavailable */ } },
    drop(key) { try { localStorage.removeItem(key); } catch { /* storage unavailable */ } },
  };

  function toast(message, bad = false) {
    const node = document.createElement("div");
    node.className = "toast" + (bad ? " bad" : "");
    node.textContent = message;
    $("toasts").append(node);
    setTimeout(() => node.remove(), 4200);
  }

  async function api(path, options = {}) {
    const response = await fetch(path, { headers: { "Content-Type": "application/json" }, ...options });
    const body = await response.json().catch(() => ({}));
    if (!response.ok) {
      const error = new Error(body.message || response.statusText);
      error.details = body.details || {};
      throw error;
    }
    return body;
  }

  function money(value) { return value.toFixed(2); }

  function esc(value) {
    return String(value ?? "").replace(/[&<>"']/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;", '"': "&quot;", "'": "&#39;" })[c]);
  }

  function art(product) {
    const [r, g, b] = product.color.map((c) => Math.round(c * 255));
    const fill = `rgb(${r},${g},${b})`;
    const [, width, height] = product.size_m;
    const h = Math.min(84, 30 + height * 220), w = Math.min(70, 18 + width * 300);
    const x = 60 - w / 2, y = 94 - h;
    const shape = product.shape === "cylinder"
      ? `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="${w / 2.6}" fill="${fill}"/>
         <ellipse cx="60" cy="${y + 5}" rx="${w / 2}" ry="5" fill="rgba(255,255,255,.35)"/>`
      : `<rect x="${x}" y="${y}" width="${w}" height="${h}" rx="4" fill="${fill}"/>
         <rect x="${x + 6}" y="${y + h * 0.35}" width="${w - 12}" height="${h * 0.22}" rx="2" fill="rgba(255,255,255,.55)"/>`;
    return `<svg viewBox="0 0 120 100" width="120" height="100" role="img" aria-label="${product.shape}">${shape}</svg>`;
  }

  function renderCatalogue() {
    const query = $("search").value.trim().toLowerCase();
    const category = $("category").value;
    const items = products.filter((p) => (!category || p.category === category)
      && (!query || p.name.toLowerCase().includes(query)));
    const root = $("catalogue");
    root.innerHTML = "";
    if (!items.length) {
      root.innerHTML = `<div class="empty">No products match.</div>`;
      return;
    }
    for (const product of items) {
      const inCart = cart.get(product.sku_id) || 0;
      const left = product.available - inCart;
      const card = document.createElement("article");
      card.className = "card product";
      card.innerHTML = `<div class="art">${art(product)}</div>
        <div class="name">${esc(product.name)}</div>
        <div class="row spread"><span class="price">${money(product.price)}</span>
          <span class="pill ${product.available ? (product.available < 3 ? "warn" : "ok") : "bad"}">
            ${product.available ? `${product.available} in stock` : "Out of stock"}</span></div>
        <button class="${left > 0 ? "primary" : ""}" ${left > 0 ? "" : "disabled"}>Add</button>`;
      card.querySelector("button").addEventListener("click", () => changeQty(product.sku_id, 1));
      root.append(card);
    }
  }

  function changeQty(sku, delta) {
    const product = products.find((p) => p.sku_id === sku);
    const next = Math.max(0, Math.min((cart.get(sku) || 0) + delta, product.available, 4));
    if (next) cart.set(sku, next); else cart.delete(sku);
    renderCart();
    renderCatalogue();
  }

  function renderCart() {
    const lines = $("cart-lines");
    lines.innerHTML = "";
    let total = 0, count = 0;
    for (const [sku, qty] of cart) {
      const product = products.find((p) => p.sku_id === sku);
      if (!product) continue;
      total += product.price * qty;
      count += qty;
      const line = document.createElement("div");
      line.className = "cart-line";
      line.innerHTML = `<span>${esc(product.name)}</span><span class="qty">
          <button class="small" aria-label="Remove one">−</button><b>${qty}</b>
          <button class="small" aria-label="Add one">+</button></span>`;
      const [minus, plus] = line.querySelectorAll("button");
      minus.addEventListener("click", () => changeQty(sku, -1));
      plus.addEventListener("click", () => changeQty(sku, 1));
      lines.append(line);
    }
    if (!count) lines.innerHTML = `<div class="empty">Add products to start an order.</div>`;
    $("cart-total").textContent = money(total);
    $("cart-count").textContent = `${count} item${count === 1 ? "" : "s"}`;
    $("place-order").disabled = !count || count > 6;
  }

  async function loadProducts() {
    try {
      products = await api("/api/products");
      const categories = [...new Set(products.map((p) => p.category))].sort();
      const select = $("category");
      const chosen = select.value;
      select.innerHTML = `<option value="">All categories</option>` +
        categories.map((c) => `<option ${c === chosen ? "selected" : ""}>${c}</option>`).join("");
      for (const [sku, qty] of cart) {
        const product = products.find((p) => p.sku_id === sku);
        if (!product || product.available < qty) changeQty(sku, (product ? product.available : 0) - qty);
      }
      renderCatalogue();
      renderCart();
      $("status-banner").hidden = true;
    } catch (error) {
      $("status-banner").hidden = false;
      $("status-banner").className = "notice bad";
      $("status-banner").textContent = `The store is not reachable right now (${error.message}).`;
    }
  }

  async function placeOrder() {
    const name = $("customer-name").value.trim();
    $("order-error").hidden = true;
    if (!name) { $("customer-name").focus(); toast("Enter a name for pickup.", true); return; }
    $("place-order").disabled = true;
    try {
      const items = [...cart].map(([sku_id, quantity]) => ({ sku_id, quantity }));
      const result = await api("/api/orders", { method: "POST", body: JSON.stringify({ customer_name: name, items }) });
      cart.clear();
      tracking = { id: result.order_id, code: result.access_code, pickup: result.pickup_code };
      store.set("openaisle-order", tracking);
      history.replaceState(null, "", `/?order=${result.order_id}&code=${encodeURIComponent(result.access_code)}`);
      renderCart();
      startTracking();
      loadProducts();
    } catch (error) {
      const shortages = error.details && error.details.shortages;
      const detail = shortages ? " " + Object.entries(shortages)
        .map(([sku, s]) => `${products.find((p) => p.sku_id === sku)?.name || sku}: ${s.available ?? 0} left`).join(", ") : "";
      $("order-error").textContent = error.message + "." + detail;
      $("order-error").hidden = false;
      renderCart();
      loadProducts();
    }
  }

  function renderOrder(order) {
    $("tracker").hidden = false;
    $("track-id").textContent = `#${order.order_id}`;
    const status = $("track-status");
    status.textContent = STATUS_TEXT[order.status] || order.status;
    status.className = "pill " + (STATUS_TONE[order.status] || "info");
    const steps = [...$("track-steps").children];
    steps.forEach((node, index) => {
      node.className = order.progress_step === null ? "" : index < order.progress_step ? "done"
        : index === order.progress_step ? (order.status === "COMPLETED" ? "done" : "now") : "";
    });
    const items = order.items.map((item) => `<div class="row spread"><span>${esc(item.name)} × ${item.quantity}</span>
      <span class="muted">${item.item_status === "UNAVAILABLE" ? "unavailable" : `${item.picked_qty}/${item.quantity} picked`}</span></div>`).join("");
    const note = order.partial ? `<div class="notice warn">Some items could not be picked; you are only charged for what is in your bag.</div>` : "";
    const failed = order.status === "FAILED" ? `<div class="notice bad">${esc(order.failure_reason || "This order could not be fulfilled.")}</div>` : "";
    $("track-detail").innerHTML = `<div class="stack">${items}${note}${failed}</div>`;
    $("pickup-box").hidden = order.status !== "READY_AT_COUNTER";
    $("pickup-bay").textContent = (order.dispatch_bay || "the counter").replace("DISPATCH_", "handover bay ");
    $("cancel-order").hidden = !["PENDING", "ALLOCATED"].includes(order.status);
    const showCode = tracking.pickup && !["COMPLETED", "CANCELLED", "FAILED"].includes(order.status);
    $("code-box").hidden = !showCode;
    $("code-value").textContent = tracking.pickup || "";
    if (["COMPLETED", "CANCELLED", "FAILED"].includes(order.status)) stopPolling();
  }

  async function poll() {
    if (!tracking) return;
    try {
      renderOrder(await api(`/api/orders/${tracking.id}?code=${encodeURIComponent(tracking.code)}`));
    } catch (error) {
      $("track-detail").innerHTML = `<div class="notice bad">Could not load the order: ${error.message}</div>`;
    }
  }

  function startTracking() {
    stopPolling();
    poll();
    pollTimer = setInterval(poll, 3000);
  }

  function stopPolling() { if (pollTimer) clearInterval(pollTimer); pollTimer = null; }

  $("search").addEventListener("input", renderCatalogue);
  $("category").addEventListener("change", renderCatalogue);
  $("place-order").addEventListener("click", placeOrder);
  $("confirm-pickup").addEventListener("click", async () => {
    try {
      await api(`/api/orders/${tracking.id}/pickup`, { method: "POST", body: JSON.stringify({ code: $("pickup-code").value.trim() }) });
      toast("Enjoy your groceries.");
      poll();
    } catch (error) { toast(error.message, true); }
  });
  $("cancel-order").addEventListener("click", async () => {
    try {
      await api(`/api/orders/${tracking.id}/cancel`, { method: "POST", body: JSON.stringify({ code: tracking.code }) });
      toast("Order cancelled.");
      poll();
      loadProducts();
    } catch (error) { toast(error.message, true); }
  });
  $("new-order").addEventListener("click", () => {
    stopPolling();
    tracking = null;
    store.drop("openaisle-order");
    history.replaceState(null, "", "/");
    $("tracker").hidden = true;
  });

  const params = new URLSearchParams(location.search);
  const saved = store.get("openaisle-order");
  if (params.get("order") && params.get("code")) {
    tracking = { id: Number(params.get("order")), code: params.get("code"),
      pickup: saved && saved.id === Number(params.get("order")) ? saved.pickup : null };
  } else if (saved) {
    tracking = saved;
  }
  // Orders are accepted in any mode; say so plainly when robots will not pick them yet.
  const loadHealth = () => fetch("/api/health").then((r) => r.json()).then((health) => {
    $("store-name").textContent = health.store || "OpenAisle Store";
    document.title = health.store || "OpenAisle Store";
    const picking = ["FULFILLMENT_ACTIVE", "NIGHT_SHIFT"].includes(health.mode);
    let note = "";
    if (!health.orchestrator || !health.orchestrator.connected) {
      note = "The robot fleet is offline, so orders are queued until the simulation is running.";
    } else if (!picking) {
      note = `The store is in ${health.mode} mode, so orders are queued. An operator can start fulfilment from the admin page.`;
    }
    $("store-notice").textContent = note;
    $("store-notice").hidden = !note;
  }).catch(() => {});
  loadHealth();
  loadProducts();
  setInterval(() => { loadProducts(); loadHealth(); }, 15000);
  if (tracking) startTracking();
})();
