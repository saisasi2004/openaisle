// OpenAisle Cameras tab: latest frames from every GooseBot's front and wrist cameras.
(() => {
  "use strict";
  const $ = (id) => document.getElementById(id);
  const OA = window.OA;
  const { api, esc } = OA;
  const POLL_MS = 250;
  const STALE_S = 3;
  const feeds = new Map(); // "robot/feed" -> { img, age, busy, url }
  let timer = null;

  function build(status) {
    feeds.clear();
    $("camera-grid").innerHTML = status.robots.map((robot) => `
      <div class="card camera-card"><header><h2>${esc(robot.robot_id)}</h2></header>
        <div class="camera-pair">${robot.feeds.map((feed) => `
          <figure class="camera-feed" data-key="${esc(robot.robot_id)}/${esc(feed.feed)}">
            <div class="camera-frame"><img alt="${esc(feed.label)} of ${esc(robot.robot_id)}">
              <span class="camera-empty">Waiting for frames…</span></div>
            <figcaption><span>${esc(feed.label)}</span><span class="muted camera-age"></span></figcaption>
          </figure>`).join("")}</div></div>`).join("");
    for (const node of $("camera-grid").querySelectorAll(".camera-feed")) {
      feeds.set(node.dataset.key, { img: node.querySelector("img"), empty: node.querySelector(".camera-empty"),
        age: node.querySelector(".camera-age"), busy: false, url: null });
    }
  }

  async function fetchFrame(key, feed) {
    if (feed.busy) return;
    feed.busy = true;
    try {
      const response = await fetch(`/api/admin/cameras/${key}.jpg`, { headers: OA.authHeaders(), cache: "no-store" });
      if (response.status === 401) { stop(); return; }
      if (!response.ok) { feed.empty.textContent = "No frames from this camera yet."; feed.empty.hidden = false; return; }
      const age = Number(response.headers.get("X-Frame-Age"));
      const url = URL.createObjectURL(await response.blob());
      feed.img.src = url;
      if (feed.url) URL.revokeObjectURL(feed.url);
      feed.url = url;
      feed.empty.hidden = true;
      feed.age.textContent = age > STALE_S ? `stale: ${age.toFixed(0)} s old` : "live";
      feed.age.classList.toggle("stale", age > STALE_S);
    } catch { /* transient network error; next poll retries */ } finally {
      feed.busy = false;
    }
  }

  function poll() {
    if (OA.state.tab !== "cameras") { stop(); return; }
    for (const [key, feed] of feeds) fetchFrame(key, feed);
  }

  function stop() {
    clearInterval(timer);
    timer = null;
  }

  async function load() {
    const status = await api("/api/admin/cameras");
    $("camera-note").textContent = status.available
      ? "Live frames from each GooseBot's simulated cameras (front: driving view; wrist: the RGB-D camera used for picking)."
      : `Camera feeds unavailable: ${status.reason}. They need the simulation running.`;
    if (feeds.size === 0) build(status);
    if (status.available && !timer) timer = setInterval(poll, POLL_MS);
  }

  OA.cameras = { load };
})();
