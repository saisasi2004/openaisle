// Shared 2D map renderer for the fleet map and the analytics heatmap.
//
// Everything is drawn in the shared map frame (metres, y up). One canvas
// transform maps it to screen pixels with the Y axis inverted. The occupancy
// grid and heat cells are drawn in the grid frame by applying the map origin
// translation and rotation, then scaling by resolution or cell size, so every
// layer uses the same origin, orientation and inversion.
(() => {
  "use strict";
  const HEAT_STOPS = [[255, 247, 209], [246, 198, 75], [232, 115, 12], [179, 32, 13], [92, 11, 6]];
  const LOCK_COLORS = { HELD: "rgba(232,162,0,0.42)", OVERRIDE: "rgba(140,80,200,0.42)",
    EXPIRED_PENDING_CLEARANCE: "rgba(194,54,43,0.45)" };
  const STATION_COLORS = { dock: "#1f8a5b", park: "#4c7a6a", dispatch: "#2c6aa0", replenishment: "#b0662a",
    exception: "#a8322a", maintenance: "#666c73", receiving: "#2f7894", reserve_storage: "#7d5937" };

  function css(name) { return getComputedStyle(document.documentElement).getPropertyValue(name).trim(); }

  function heatColor(fraction, alpha) {
    const f = Math.max(0, Math.min(1, fraction)) * (HEAT_STOPS.length - 1);
    const i = Math.min(HEAT_STOPS.length - 2, Math.floor(f));
    const t = f - i;
    const c = HEAT_STOPS[i].map((v, k) => Math.round(v + (HEAT_STOPS[i + 1][k] - v) * t));
    return `rgba(${c[0]},${c[1]},${c[2]},${alpha})`;
  }

  class MapView {
    constructor(canvas, options = {}) {
      this.canvas = canvas;
      this.ctx = canvas.getContext("2d");
      this.layers = { occupancy: true, plan: true, robots: true, reservations: true, markers: false, heatmap: true,
        ...(options.layers || {}) };
      this.onHover = options.onHover || (() => {});
      this.opacity = 0.7;
      this.view = { cx: 0, cy: 0, scale: 20 };
      this.layout = null; this.grid = null; this.gridImage = null; this.heat = null;
      this.robots = []; this.aisles = []; this.markers = []; this.fitted = false;
      this._bind();
      new ResizeObserver(() => this.draw()).observe(canvas.parentElement);
    }

    _bind() {
      let drag = null;
      this.canvas.addEventListener("wheel", (event) => {
        event.preventDefault();
        const rect = this.canvas.getBoundingClientRect();
        this.zoomAt(event.deltaY < 0 ? 1.2 : 1 / 1.2, event.clientX - rect.left, event.clientY - rect.top);
      }, { passive: false });
      this.canvas.addEventListener("pointerdown", (event) => {
        drag = { x: event.clientX, y: event.clientY, cx: this.view.cx, cy: this.view.cy };
        this.canvas.setPointerCapture(event.pointerId);
      });
      this.canvas.addEventListener("pointermove", (event) => {
        const rect = this.canvas.getBoundingClientRect();
        if (drag) {
          this.view.cx = drag.cx - (event.clientX - drag.x) / this.view.scale;
          this.view.cy = drag.cy + (event.clientY - drag.y) / this.view.scale;
          this.draw();
        }
        this.onHover(this.hoverInfo(event.clientX - rect.left, event.clientY - rect.top));
      });
      this.canvas.addEventListener("pointerup", () => { drag = null; });
      this.canvas.addEventListener("dblclick", () => this.fit());
    }

    toWorld(px, py) {
      const { width, height } = this.size();
      return { x: this.view.cx + (px - width / 2) / this.view.scale, y: this.view.cy - (py - height / 2) / this.view.scale };
    }

    toScreen(x, y) {
      const { width, height } = this.size();
      return { x: width / 2 + (x - this.view.cx) * this.view.scale, y: height / 2 - (y - this.view.cy) * this.view.scale };
    }

    size() { return { width: this.canvas.clientWidth, height: this.canvas.clientHeight }; }

    zoomAt(factor, px, py) {
      const before = this.toWorld(px, py);
      this.view.scale = Math.max(2, Math.min(400, this.view.scale * factor));
      const after = this.toWorld(px, py);
      this.view.cx += before.x - after.x;
      this.view.cy += before.y - after.y;
      this.draw();
    }

    zoom(direction) {
      if (direction === "fit") return this.fit();
      const { width, height } = this.size();
      this.zoomAt(direction === "in" ? 1.3 : 1 / 1.3, width / 2, height / 2);
    }

    bounds() {
      if (this.grid) {
        const g = this.grid, w = g.width * g.resolution, h = g.height * g.resolution;
        const c = Math.cos(g.origin.yaw), s = Math.sin(g.origin.yaw);
        const pts = [[0, 0], [w, 0], [0, h], [w, h]].map(([x, y]) => [g.origin.x + c * x - s * y, g.origin.y + s * x + c * y]);
        return { x0: Math.min(...pts.map((p) => p[0])), x1: Math.max(...pts.map((p) => p[0])),
          y0: Math.min(...pts.map((p) => p[1])), y1: Math.max(...pts.map((p) => p[1])) };
      }
      if (this.layout) {
        const d = this.layout.dimensions_m;
        return { x0: -d.width / 2, x1: d.width / 2, y0: -d.length / 2, y1: d.length / 2 };
      }
      return { x0: -5, x1: 5, y0: -5, y1: 5 };
    }

    fit() {
      const b = this.bounds();
      const { width, height } = this.size();
      if (!width || !height) return;
      this.view.cx = (b.x0 + b.x1) / 2;
      this.view.cy = (b.y0 + b.y1) / 2;
      this.view.scale = Math.min(width / (b.x1 - b.x0 + 1), height / (b.y1 - b.y0 + 1));
      this.fitted = true;
      this.draw();
    }

    // Plan geometry is in the store plan frame. It is drawn only when it is the
    // map frame: no recorded grid, or a grid that is the generated plan map.
    planAligned() { return !this.grid || this.grid.source === "PLAN"; }

    setLayout(layout) { this.layout = layout; if (!this.fitted) this.fit(); else this.draw(); }

    setGrid(payload) {
      this.grid = payload;
      this.gridImage = null;
      if (payload) {
        const raw = Uint8Array.from(atob(payload.data_b64), (ch) => ch.charCodeAt(0));
        const image = document.createElement("canvas");
        image.width = payload.width; image.height = payload.height;
        const ictx = image.getContext("2d");
        const data = ictx.createImageData(payload.width, payload.height);
        const dark = getComputedStyle(document.documentElement).colorScheme === "dark";
        const free = dark ? [33, 41, 37] : [250, 250, 246], occupied = dark ? [200, 206, 202] : [36, 44, 40];
        const unknown = dark ? [22, 28, 26] : [205, 209, 202];
        for (let i = 0; i < raw.length; i += 1) {
          const v = raw[i] > 127 ? raw[i] - 256 : raw[i];
          const color = v < 0 ? unknown : free.map((f, k) => Math.round(f + (occupied[k] - f) * Math.min(100, v) / 100));
          data.data.set([...color, 255], i * 4);
        }
        ictx.putImageData(data, 0, 0);
        this.gridImage = image;
      }
      if (!this.fitted || payload) this.fit(); else this.draw();
    }

    setHeat(heat) { this.heat = heat; this.draw(); }
    setRobots(robots) { this.robots = robots || []; this.draw(); }
    setAisles(aisles) { this.aisles = aisles || []; this.draw(); }
    setMarkers(markers) { this.markers = markers || []; this.draw(); }

    gridTransform(ctx, unit) {
      const g = this.grid;
      ctx.translate(g.origin.x, g.origin.y);
      ctx.rotate(g.origin.yaw);
      ctx.scale(unit, unit);
    }

    hoverInfo(px, py) {
      const p = this.toWorld(px, py);
      const info = { x: p.x, y: p.y, value: null };
      if (this.heat && this.grid) {
        const dx = p.x - this.grid.origin.x, dy = p.y - this.grid.origin.y;
        const c = Math.cos(-this.grid.origin.yaw), s = Math.sin(-this.grid.origin.yaw);
        const i = Math.floor((c * dx - s * dy) / this.heat.cell_size_m);
        const j = Math.floor((s * dx + c * dy) / this.heat.cell_size_m);
        const cell = this.heat.cells.find((entry) => entry[0] === i && entry[1] === j);
        info.value = cell ? cell[2] : 0;
        info.units = this.heat.units;
      }
      return info;
    }

    draw() {
      const canvas = this.canvas, ctx = this.ctx;
      const dpr = window.devicePixelRatio || 1;
      const { width, height } = this.size();
      if (!width || !height) return;
      if (canvas.width !== Math.round(width * dpr) || canvas.height !== Math.round(height * dpr)) {
        canvas.width = Math.round(width * dpr); canvas.height = Math.round(height * dpr);
      }
      ctx.setTransform(1, 0, 0, 1, 0, 0);
      ctx.fillStyle = css("--map-floor") || "#f8f8f4";
      ctx.fillRect(0, 0, canvas.width, canvas.height);
      const s = this.view.scale;
      ctx.setTransform(s * dpr, 0, 0, -s * dpr, (width / 2 - this.view.cx * s) * dpr, (height / 2 + this.view.cy * s) * dpr);
      ctx.imageSmoothingEnabled = false;

      if (this.layers.occupancy && this.gridImage) {
        ctx.save(); this.gridTransform(ctx, this.grid.resolution); ctx.drawImage(this.gridImage, 0, 0); ctx.restore();
      }
      const plan = this.layout && this.planAligned();
      if (plan && this.layers.plan) this.drawPlan(ctx);
      if (plan && this.layers.reservations) this.drawLocks(ctx);
      if (this.layers.heatmap && this.heat && this.grid) {
        const scaleMax = this.heat.scale_max || 1;
        ctx.save(); this.gridTransform(ctx, this.heat.cell_size_m);
        for (const [i, j, value] of this.heat.cells) {
          ctx.fillStyle = heatColor(value / scaleMax, this.opacity);
          ctx.fillRect(i, j, 1, 1);
        }
        ctx.restore();
      }
      if (this.layers.markers) this.drawMarkers(ctx, plan);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      if (this.layers.robots) this.drawRobots(ctx);
      this.drawScale(ctx);
    }

    drawPlan(ctx) {
      for (const aisle of this.layout.aisles) {
        const r = aisle.rect;
        ctx.fillStyle = css("--map-aisle");
        ctx.fillRect(r.cx - r.sx / 2, r.cy - r.sy / 2, r.sx, r.sy);
      }
      ctx.fillStyle = css("--map-rack");
      for (const rack of this.layout.racks) {
        const r = rack.rect;
        ctx.fillRect(r.cx - r.sx / 2, r.cy - r.sy / 2, r.sx, r.sy);
      }
      for (const station of this.layout.stations) {
        const r = station.rect;
        ctx.globalAlpha = 0.55;
        ctx.fillStyle = STATION_COLORS[station.kind] || "#888";
        ctx.fillRect(r.cx - r.sx / 2, r.cy - r.sy / 2, r.sx, r.sy);
        ctx.globalAlpha = 1;
      }
    }

    drawLocks(ctx) {
      const rects = Object.fromEntries(this.layout.aisles.map((a) => [a.id, a.rect]));
      for (const aisle of this.aisles) {
        const r = rects[aisle.aisle_id];
        if (!r || !aisle.state) continue;
        ctx.fillStyle = LOCK_COLORS[aisle.state] || "rgba(0,0,0,0.2)";
        ctx.fillRect(r.cx - r.sx / 2, r.cy - r.sy / 2, r.sx, r.sy);
      }
    }

    drawMarkers(ctx, plan) {
      ctx.fillStyle = "#e8a200";
      for (const marker of this.markers) {
        const observed = marker.source === "OBSERVED" && marker.approved;
        if (!observed && !plan) continue;
        const x = observed ? marker.map_x : marker.plan_x, y = observed ? marker.map_y : marker.plan_y;
        if (x == null) continue;
        ctx.fillRect(x - 0.06, y - 0.06, 0.12, 0.12);
      }
    }

    drawRobots(ctx) {
      for (const robot of this.robots) {
        if (robot.pose_x == null) continue;
        const p = this.toScreen(robot.pose_x, robot.pose_y);
        const offline = robot.status === "OFFLINE" || robot.stale;
        const radius = Math.max(5, 0.4 * this.view.scale);
        ctx.beginPath();
        ctx.arc(p.x, p.y, radius, 0, Math.PI * 2);
        ctx.fillStyle = offline ? "rgba(124,133,129,0.6)" : robot.status === "ESTOPPED" ? "#c2362b" : "#2c6aa0";
        ctx.fill();
        ctx.strokeStyle = "#fff"; ctx.lineWidth = 2; ctx.stroke();
        const yaw = robot.pose_yaw || 0;
        ctx.beginPath();
        ctx.moveTo(p.x, p.y);
        ctx.lineTo(p.x + Math.cos(yaw) * radius * 1.6, p.y - Math.sin(yaw) * radius * 1.6);
        ctx.stroke();
        ctx.font = "600 11px system-ui, sans-serif";
        ctx.fillStyle = css("--ink");
        ctx.fillText(`${robot.robot_id.replace(/^.*_/, "#")} ${offline ? "(last known)" : robot.status.toLowerCase()}`,
          p.x + radius + 4, p.y - radius);
      }
    }

    drawScale(ctx) {
      const { height } = this.size();
      const metres = [0.5, 1, 2, 5, 10, 20].find((m) => m * this.view.scale > 60) || 50;
      const px = metres * this.view.scale;
      ctx.fillStyle = css("--ink-2");
      ctx.fillRect(12, height - 16, px, 3);
      ctx.font = "11px system-ui, sans-serif";
      ctx.fillText(`${metres} m`, 12, height - 22);
    }
  }

  window.OA = window.OA || {};
  window.OA.MapView = MapView;
  window.OA.heatColor = heatColor;
})();
