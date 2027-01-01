(() => {
  "use strict";

  const $ = (id) => document.getElementById(id);
  const MOBILE_BP = 960;

  const state = {
    mode: "2d",
    tool: "pan",
    editAction: "move",
    mobileView: "map",
    systemSub: "settings",
    mapSheet: "",
    camSrc: "map",
    driveCamMode: "hud",
    driveSpeedPreset: 0.45,
    mapData: null,
    originalSnapshot: null,
    dirtyTargets: new Set(),
    lidarPoints: null,
    lidarBounds: { minZ: -0.3, maxZ: 2.5 },
    maskImg: null,
    liveState: null,
    plan: null,
    hasFittedOnce: false,
    layers: {
      lidar: true,
      mask: false,
      zones: true,
      inner: true,
      nogo: true,
      walls: true,
      roads: true,
      charger: true,
      history: true,
      plan: true,
      trail: true,
      ai: true,
      robot: true,
    },
    aiSnapshot: null,
    selectedAiEventId: null,
    view2d: { cx: 0, cy: 0, scale: 18 },
    view3d: { yaw: 0.65, pitch: 0.58, zoom: 1.0, panX: 0, panY: 0 },
    measurePts: [],
    drawPts: [],
    dragVertex: null,
    driveTimer: null,
    driveActivePointer: null,
    driveCamTimer: null,
    driveCamInFlight: false,
    lidarCache: null,
    rafPending: false,
    lastDrawSig: null,
  };

  // Pre-computed 256-entry color lookup tables for zero-allocation LiDAR rendering
  const LIDAR_RGBA_BYTES = new Uint8Array(256 * 4);
  const LIDAR_CSS_LUT = new Array(256);
  for (let i = 0; i < 256; i++) {
    const t = i / 255;
    let r, g, b, a;
    if (t < 0.35) {
      const u = t / 0.35;
      r = Math.round(35 + u * 25);
      g = Math.round(90 + u * 100);
      b = Math.round(145 + u * 100);
      a = 0.58;
    } else if (t < 0.72) {
      const u = (t - 0.35) / 0.37;
      r = Math.round(60 + u * 115);
      g = Math.round(190 + u * 35);
      b = Math.round(245 - u * 130);
      a = 0.65;
    } else {
      const u = (t - 0.72) / 0.28;
      r = Math.round(175 + u * 70);
      g = Math.round(225 - u * 90);
      b = Math.round(115 - u * 55);
      a = 0.72;
    }
    LIDAR_RGBA_BYTES[i * 4] = r;
    LIDAR_RGBA_BYTES[i * 4 + 1] = g;
    LIDAR_RGBA_BYTES[i * 4 + 2] = b;
    LIDAR_RGBA_BYTES[i * 4 + 3] = Math.round(a * 255);
    LIDAR_CSS_LUT[i] = `rgba(${r},${g},${b},${a})`;
  }

  function scheduleDraw() {
    if (state.rafPending) return;
    state.rafPending = true;
    requestAnimationFrame(() => {
      state.rafPending = false;
      if (state.mode === "2d") draw2d();
      else draw3d();
    });
  }

  function heightLutIndex(z) {
    const minZ = state.lidarBounds.minZ;
    const span = Math.max(0.5, state.lidarBounds.maxZ - minZ);
    const t = Math.max(0, Math.min(1, (z - minZ) / span));
    return (t * 255) | 0;
  }

  function buildLidar2dCache(arr, bounds) {
    if (!arr || arr.length < 3) return null;
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    for (let i = 0; i < arr.length; i += 3) {
      const x = arr[i], y = arr[i + 1];
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
    }
    if (!isFinite(minX)) return null;
    minX -= 0.5;
    maxX += 0.5;
    minY -= 0.5;
    maxY += 0.5;
    const worldW = Math.max(1, maxX - minX);
    const worldH = Math.max(1, maxY - minY);
    const res = Math.max(0.03, Math.max(worldW, worldH) / 1600);
    const cw = Math.max(1, Math.min(1600, Math.ceil(worldW / res)));
    const ch = Math.max(1, Math.min(1600, Math.ceil(worldH / res)));
    const off = document.createElement("canvas");
    off.width = cw;
    off.height = ch;
    const octx = off.getContext("2d");
    const img = octx.createImageData(cw, ch);
    const data = img.data;
    const minZ = bounds.minZ;
    const span = Math.max(0.5, bounds.maxZ - minZ);
    const invRes = 1 / res;

    for (let i = 0; i < arr.length; i += 3) {
      const px = ((arr[i] - minX) * invRes) | 0;
      const py = ((maxY - arr[i + 1]) * invRes) | 0;
      if (px < 0 || py < 0 || px >= cw || py >= ch) continue;
      const t = Math.max(0, Math.min(1, (arr[i + 2] - minZ) / span));
      const li = ((t * 255) | 0) * 4;
      const cr = LIDAR_RGBA_BYTES[li];
      const cg = LIDAR_RGBA_BYTES[li + 1];
      const cb = LIDAR_RGBA_BYTES[li + 2];
      const ca = LIDAR_RGBA_BYTES[li + 3];
      for (let dy = 0; dy < 2; dy++) {
        const yy = py + dy;
        if (yy >= ch) continue;
        for (let dx = 0; dx < 2; dx++) {
          const xx = px + dx;
          if (xx >= cw) continue;
          const o = (yy * cw + xx) * 4;
          if (ca >= data[o + 3]) {
            data[o] = cr;
            data[o + 1] = cg;
            data[o + 2] = cb;
            data[o + 3] = ca;
          }
        }
      }
    }
    octx.putImageData(img, 0, 0);
    return { canvas: off, minX, maxY, widthM: cw * res, heightM: ch * res };
  }

  const c2d = $("canvas-2d");
  const ctx2d = c2d.getContext("2d");
  const c3d = $("canvas-3d");
  const ctx3d = c3d.getContext("2d");

  let toastTimer = null;
  function toast(msg) {
    const el = $("toast");
    if (!el) return;
    el.textContent = msg;
    el.classList.remove("hidden");
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => el.classList.add("hidden"), 2800);
  }

  function isMobileLayout() {
    return window.innerWidth <= MOBILE_BP;
  }

  function resizeCanvases() {
    const parent = c2d.parentElement;
    if (!parent) return;
    const rect = parent.getBoundingClientRect();
    if (rect.width < 2 || rect.height < 2) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 3);
    for (const c of [c2d, c3d]) {
      const targetW = Math.max(1, Math.floor(rect.width * dpr));
      const targetH = Math.max(1, Math.floor(rect.height * dpr));
      if (c.width !== targetW || c.height !== targetH) {
        c.width = targetW;
        c.height = targetH;
      }
      c.style.width = `${rect.width}px`;
      c.style.height = `${rect.height}px`;
    }
    if (state.mapData && !state.hasFittedOnce) {
      state.hasFittedOnce = true;
      fitView2d();
      return;
    }
    scheduleDraw();
  }

  function canvasDpr() {
    return Math.min(window.devicePixelRatio || 1, 3);
  }

  function flatToPts(flat) {
    const out = [];
    if (!Array.isArray(flat)) return out;
    for (let i = 0; i + 1 < flat.length; i += 2) out.push([flat[i], flat[i + 1]]);
    return out;
  }

  function ptsToFlat(pts) {
    const out = [];
    for (const p of pts) { out.push(p[0], p[1]); }
    return out;
  }

  function polyArea(pts) {
    if (pts.length < 3) return 0;
    let s = 0;
    for (let i = 0; i < pts.length; i++) {
      const j = (i + 1) % pts.length;
      s += pts[i][0] * pts[j][1] - pts[j][0] * pts[i][1];
    }
    return Math.abs(s) * 0.5;
  }

  function polyLen(pts) {
    let len = 0;
    for (let i = 1; i < pts.length; i++) {
      len += Math.hypot(pts[i][0] - pts[i - 1][0], pts[i][1] - pts[i - 1][1]);
    }
    return len;
  }

  function worldToScreen(wx, wy) {
    const dpr = canvasDpr();
    const w = c2d.width / dpr;
    const h = c2d.height / dpr;
    return [
      w * 0.5 + (wx - state.view2d.cx) * state.view2d.scale,
      h * 0.5 - (wy - state.view2d.cy) * state.view2d.scale,
    ];
  }

  function screenToWorld(sx, sy) {
    const dpr = canvasDpr();
    const w = c2d.width / dpr;
    const h = c2d.height / dpr;
    return [
      state.view2d.cx + (sx - w * 0.5) / state.view2d.scale,
      state.view2d.cy - (sy - h * 0.5) / state.view2d.scale,
    ];
  }

  function fitView2d() {
    if (!state.mapData) return;
    let minX = Infinity, maxX = -Infinity, minY = Infinity, maxY = -Infinity;
    const expand = (x, y) => {
      if (x < minX) minX = x;
      if (x > maxX) maxX = x;
      if (y < minY) minY = y;
      if (y > maxY) maxY = y;
    };
    const zones = state.mapData.zones || {};
    for (const k of Object.keys(zones)) {
      if (k.startsWith("element_")) {
        for (const p of flatToPts(zones[k].points)) expand(p[0], p[1]);
      }
    }
    const ch = state.mapData.charger_pose && state.mapData.charger_pose.charge_pos_0;
    if (ch) expand(ch.x, ch.y);
    if (!isFinite(minX)) {
      state.view2d = { cx: 0, cy: 0, scale: 18 };
      draw2d();
      return;
    }
    const dpr = canvasDpr();
    const w = c2d.width / dpr;
    const h = c2d.height / dpr;
    if (w < 10 || h < 10) return;
    const bw = Math.max(1, maxX - minX + 3);
    const bh = Math.max(1, maxY - minY + 3);
    const padX = isMobileLayout() ? 28 : 60;
    const padY = isMobileLayout() ? 92 : 60;
    state.view2d.cx = (minX + maxX) * 0.5;
    state.view2d.cy = (minY + maxY) * 0.5;
    state.view2d.scale = Math.max(3, Math.min((w - padX) / bw, (h - padY) / bh));
    draw2d();
  }

  function centerOnRobot() {
    if (!state.liveState || !state.liveState.pose) {
      toast("No live robot pose yet");
      return;
    }
    if (state.mode !== "2d") setViewportMode("2d");
    const p = state.liveState.pose;
    state.view2d.cx = p.x;
    state.view2d.cy = p.y;
    if (state.view2d.scale < 28) state.view2d.scale = 34;
    draw2d();
  }

  function heightRgb(z) {
    return LIDAR_CSS_LUT[heightLutIndex(z)];
  }

  function draw2d() {
    if (isMobileLayout() && state.mobileView !== "map") return;
    const dpr = canvasDpr();
    const w = c2d.width / dpr;
    const h = c2d.height / dpr;
    if (w < 2 || h < 2) return;
    ctx2d.save();
    ctx2d.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx2d.fillStyle = "#070b11";
    ctx2d.fillRect(0, 0, w, h);

    // Subtle metric grid
    const tl = screenToWorld(0, 0);
    const br = screenToWorld(w, h);
    const step = state.view2d.scale > 45 ? 1 : state.view2d.scale > 14 ? 2 : 5;
    ctx2d.lineWidth = 1;
    for (let x = Math.floor(tl[0] / step) * step; x <= br[0]; x += step) {
      const [sx] = worldToScreen(x, 0);
      ctx2d.strokeStyle = x === 0 ? "rgba(56,189,248,0.28)" : "rgba(148,163,184,0.08)";
      ctx2d.beginPath();
      ctx2d.moveTo(sx, 0);
      ctx2d.lineTo(sx, h);
      ctx2d.stroke();
    }
    for (let y = Math.floor(br[1] / step) * step; y <= tl[1]; y += step) {
      const [, sy] = worldToScreen(0, y);
      ctx2d.strokeStyle = y === 0 ? "rgba(56,189,248,0.28)" : "rgba(148,163,184,0.08)";
      ctx2d.beginPath();
      ctx2d.moveTo(0, sy);
      ctx2d.lineTo(w, sy);
      ctx2d.stroke();
    }

    const md = state.mapData;
    if (md) {
      // Optional raster mask overlay
      if (state.layers.mask && state.maskImg && md.mask_info) {
        const mi = md.mask_info;
        const mw = state.maskImg.width * mi.resolution;
        const mh = state.maskImg.height * mi.resolution;
        const [x0, y0] = worldToScreen(mi.origin_x, mi.origin_y + mh);
        const [x1, y1] = worldToScreen(mi.origin_x + mw, mi.origin_y);
        ctx2d.save();
        ctx2d.globalAlpha = 0.35;
        ctx2d.drawImage(state.maskImg, x0, y0, x1 - x0, y1 - y0);
        ctx2d.restore();
      }

      // LiDAR point cloud (cached offscreen bitmap blit)
      if (state.layers.lidar) {
        if (state.lidarCache) {
          const lc = state.lidarCache;
          const [x0, y0] = worldToScreen(lc.minX, lc.maxY);
          const [x1, y1] = worldToScreen(lc.minX + lc.widthM, lc.maxY - lc.heightM);
          ctx2d.drawImage(lc.canvas, x0, y0, x1 - x0, y1 - y0);
        } else if (state.lidarPoints) {
          const pts = state.lidarPoints;
          const stride = pts.length > 90000 ? 6 : 3;
          for (let i = 0; i < pts.length; i += stride) {
            const [sx, sy] = worldToScreen(pts[i], pts[i + 1]);
            if (sx < -2 || sy < -2 || sx > w + 2 || sy > h + 2) continue;
            ctx2d.fillStyle = LIDAR_CSS_LUT[heightLutIndex(pts[i + 2])];
            ctx2d.fillRect(sx, sy, 1.8, 1.8);
          }
        }
      }

      // Mowing zones with even-odd cutouts
      if (state.layers.zones && md.zones) {
        const holes = collectElements(md.inner_boundary)
          .concat(collectElements(md.manual_no_go_zones))
          .concat(collectElements(md.no_go_zones));
        for (const el of collectElements(md.zones)) {
          const outer = flatToPts(el.data.points);
          if (outer.length < 3) continue;
          ctx2d.beginPath();
          tracePoly(ctx2d, outer, true);
          for (const hObj of holes) {
            if (hObj.data.belong_to === -1 || hObj.data.belong_to === el.data.id) {
              const hp = flatToPts(hObj.data.points);
              if (hp.length >= 3) tracePoly(ctx2d, hp, true);
            }
          }
          ctx2d.fillStyle = "rgba(16, 185, 129, 0.22)";
          ctx2d.fill("evenodd");
          ctx2d.beginPath();
          tracePoly(ctx2d, outer, true);
          ctx2d.strokeStyle = "#34d399";
          ctx2d.lineWidth = 2;
          ctx2d.stroke();
        }
      }

      // Inner boundaries
      if (state.layers.inner && md.inner_boundary) {
        for (const el of collectElements(md.inner_boundary)) {
          const pts = flatToPts(el.data.points);
          if (pts.length < 3) continue;
          ctx2d.beginPath();
          tracePoly(ctx2d, pts, true);
          ctx2d.fillStyle = "rgba(12, 18, 27, 0.85)";
          ctx2d.fill();
          ctx2d.strokeStyle = "#f59e0b";
          ctx2d.lineWidth = 1.6;
          ctx2d.stroke();
        }
      }

      // No-Go zones
      if (state.layers.nogo) {
        const list = collectElements(md.manual_no_go_zones).concat(collectElements(md.no_go_zones));
        for (const el of list) {
          const pts = flatToPts(el.data.points);
          if (pts.length < 3) continue;
          ctx2d.beginPath();
          tracePoly(ctx2d, pts, true);
          ctx2d.fillStyle = "rgba(239, 68, 68, 0.28)";
          ctx2d.fill();
          ctx2d.strokeStyle = "#ef4444";
          ctx2d.lineWidth = 1.8;
          ctx2d.stroke();
        }
      }

      // Virtual walls
      if (state.layers.walls && md.manual_virtual_walls) {
        ctx2d.strokeStyle = "#f43f5e";
        ctx2d.lineWidth = 3;
        for (const el of collectElements(md.manual_virtual_walls)) {
          const pts = flatToPts(el.data.points);
          if (pts.length < 2) continue;
          ctx2d.beginPath();
          tracePoly(ctx2d, pts, false);
          ctx2d.stroke();
        }
      }

      // Historical work report path
      if (state.layers.history && md.latest_work_report && md.latest_work_report.paths) {
        ctx2d.strokeStyle = "rgba(148, 163, 184, 0.35)";
        ctx2d.lineWidth = 1;
        for (const seg of md.latest_work_report.paths) {
          if (seg.length < 2) continue;
          ctx2d.beginPath();
          tracePoly(ctx2d, seg, false);
          ctx2d.stroke();
        }
      }

      // Live coverage stripe plan
      if (state.layers.plan && state.plan && state.plan.stripes) {
        ctx2d.strokeStyle = "rgba(56, 189, 248, 0.58)";
        ctx2d.lineWidth = 1;
        ctx2d.beginPath();
        for (const s of state.plan.stripes) {
          const [x0, y0] = worldToScreen(s[0][0], s[0][1]);
          const [x1, y1] = worldToScreen(s[1][0], s[1][1]);
          ctx2d.moveTo(x0, y0);
          ctx2d.lineTo(x1, y1);
        }
        ctx2d.stroke();
      }

      // Connecting roads
      if (state.layers.roads && md.connect_road) {
        ctx2d.strokeStyle = "#facc15";
        ctx2d.lineWidth = 2.6;
        ctx2d.setLineDash([7, 5]);
        for (const k of Object.keys(md.connect_road)) {
          if (!k.startsWith("connected_road")) continue;
          const pts = flatToPts(md.connect_road[k].points);
          if (pts.length < 2) continue;
          ctx2d.beginPath();
          tracePoly(ctx2d, pts, false);
          ctx2d.stroke();
        }
        ctx2d.setLineDash([]);
      }

      // Editable vertex handles
      if (state.tool === "edit") {
        const targets = [
          { group: "zones", color: "#34d399" },
          { group: "manual_no_go_zones", color: "#ef4444" },
          { group: "manual_virtual_walls", color: "#f43f5e" },
          { group: "inner_boundary", color: "#f59e0b" },
        ];
        const r = isMobileLayout() ? 5.5 : 3.8;
        for (const t of targets) {
          for (const el of collectElements(md[t.group])) {
            const pts = flatToPts(el.data.points);
            for (const p of pts) {
              const [sx, sy] = worldToScreen(p[0], p[1]);
              ctx2d.fillStyle = state.editAction === "del" ? "#f87171" : t.color;
              ctx2d.beginPath();
              ctx2d.arc(sx, sy, r, 0, Math.PI * 2);
              ctx2d.fill();
              ctx2d.strokeStyle = "#070b11";
              ctx2d.lineWidth = 1.2;
              ctx2d.stroke();
            }
          }
        }
      }

      // Active completed trail
      if (state.layers.trail && state.liveState && state.liveState.completed_trail_sample) {
        const trail = state.liveState.completed_trail_sample;
        if (trail.length >= 2) {
          ctx2d.strokeStyle = "#6ee7b7";
          ctx2d.lineWidth = 2.2;
          ctx2d.beginPath();
          tracePoly(ctx2d, trail, false);
          ctx2d.stroke();
        }
      }

      // AI triage event pins and pending BEV semantic auto-map diff overlay
      if (state.layers.ai && state.aiSnapshot) {
        const prop = state.aiSnapshot.pending_automap;
        if (prop) {
          if (Array.isArray(prop.outer_polygon) && prop.outer_polygon.length >= 3) {
            ctx2d.save();
            ctx2d.strokeStyle = "#a78bfa";
            ctx2d.lineWidth = 2.4;
            ctx2d.setLineDash([8, 6]);
            ctx2d.beginPath();
            tracePoly(ctx2d, prop.outer_polygon, true);
            ctx2d.stroke();
            ctx2d.setLineDash([]);
            ctx2d.restore();
          }
          if (Array.isArray(prop.proposed_nogo_polygons)) {
            ctx2d.save();
            ctx2d.strokeStyle = "#c084fc";
            ctx2d.fillStyle = "rgba(192, 132, 252, 0.22)";
            ctx2d.lineWidth = 1.8;
            ctx2d.setLineDash([5, 4]);
            for (const poly of prop.proposed_nogo_polygons) {
              if (!Array.isArray(poly) || poly.length < 3) continue;
              ctx2d.beginPath();
              tracePoly(ctx2d, poly, true);
              ctx2d.fill();
              ctx2d.stroke();
            }
            ctx2d.setLineDash([]);
            ctx2d.restore();
          }
        }
        const evts = state.aiSnapshot.events || [];
        const colorByVerdict = {
          tall_weed_or_grass: "#4ade80",
          animal_or_person: "#facc15",
          bypassable_clutter: "#38bdf8",
          entanglement_or_trap: "#ef4444",
        };
        for (const ev of evts) {
          if (!Array.isArray(ev.world_xy) || ev.world_xy.length < 2) continue;
          const [ex, ey] = worldToScreen(ev.world_xy[0], ev.world_xy[1]);
          const col = colorByVerdict[ev.verdict] || "#a78bfa";
          ctx2d.fillStyle = col;
          ctx2d.beginPath();
          ctx2d.arc(ex, ey, state.selectedAiEventId === ev.id ? 7 : 5, 0, Math.PI * 2);
          ctx2d.fill();
          ctx2d.strokeStyle = "#070b11";
          ctx2d.lineWidth = 1.5;
          ctx2d.stroke();
        }
      }

      // Charger dock
      if (state.layers.charger && md.charger_pose && md.charger_pose.charge_pos_0) {
        const ch = md.charger_pose.charge_pos_0;
        const [cx, cy] = worldToScreen(ch.x, ch.y);
        ctx2d.fillStyle = "rgba(250, 204, 21, 0.24)";
        ctx2d.beginPath();
        ctx2d.arc(cx, cy, 12, 0, Math.PI * 2);
        ctx2d.fill();
        ctx2d.fillStyle = "#facc15";
        ctx2d.beginPath();
        ctx2d.arc(cx, cy, 5.5, 0, Math.PI * 2);
        ctx2d.fill();
      }

      // Live robot pose + heading cone
      if (state.layers.robot && state.liveState && state.liveState.pose) {
        const p = state.liveState.pose;
        const [rx, ry] = worldToScreen(p.x, p.y);
        const coneLen = 30;
        const spread = 0.42;
        ctx2d.fillStyle = state.liveState.blade_rpm > 100
          ? "rgba(16, 185, 129, 0.34)"
          : "rgba(56, 189, 248, 0.28)";
        ctx2d.beginPath();
        ctx2d.moveTo(rx, ry);
        ctx2d.lineTo(rx + Math.cos(p.yaw + spread) * coneLen, ry - Math.sin(p.yaw + spread) * coneLen);
        ctx2d.lineTo(rx + Math.cos(p.yaw - spread) * coneLen, ry - Math.sin(p.yaw - spread) * coneLen);
        ctx2d.closePath();
        ctx2d.fill();

        ctx2d.fillStyle = "#0b1220";
        ctx2d.beginPath();
        ctx2d.arc(rx, ry, 9, 0, Math.PI * 2);
        ctx2d.fill();
        ctx2d.fillStyle = state.liveState.blade_rpm > 100 ? "#10b981" : "#38bdf8";
        ctx2d.beginPath();
        ctx2d.arc(rx, ry, 6.5, 0, Math.PI * 2);
        ctx2d.fill();
        ctx2d.strokeStyle = "#ffffff";
        ctx2d.lineWidth = 2;
        ctx2d.beginPath();
        ctx2d.moveTo(rx, ry);
        ctx2d.lineTo(rx + Math.cos(p.yaw) * 12, ry - Math.sin(p.yaw) * 12);
        ctx2d.stroke();
      }
    }

    // Active drawing geometry
    if (state.drawPts.length > 0) {
      ctx2d.strokeStyle = "#38bdf8";
      ctx2d.lineWidth = 2.2;
      ctx2d.beginPath();
      tracePoly(ctx2d, state.drawPts, false);
      ctx2d.stroke();
      for (const p of state.drawPts) {
        const [sx, sy] = worldToScreen(p[0], p[1]);
        ctx2d.fillStyle = "#38bdf8";
        ctx2d.beginPath();
        ctx2d.arc(sx, sy, 4.5, 0, Math.PI * 2);
        ctx2d.fill();
        ctx2d.strokeStyle = "#070b11";
        ctx2d.lineWidth = 1.2;
        ctx2d.stroke();
      }
    }

    // Distance measure ruler
    if (state.measurePts.length >= 1) {
      const [a0, a1] = worldToScreen(state.measurePts[0][0], state.measurePts[0][1]);
      ctx2d.fillStyle = "#facc15";
      ctx2d.beginPath();
      ctx2d.arc(a0, a1, 4.5, 0, Math.PI * 2);
      ctx2d.fill();
      if (state.measurePts.length === 2) {
        const [b0, b1] = worldToScreen(state.measurePts[1][0], state.measurePts[1][1]);
        ctx2d.strokeStyle = "#facc15";
        ctx2d.lineWidth = 2;
        ctx2d.beginPath();
        ctx2d.moveTo(a0, a1);
        ctx2d.lineTo(b0, b1);
        ctx2d.stroke();
        ctx2d.beginPath();
        ctx2d.arc(b0, b1, 4.5, 0, Math.PI * 2);
        ctx2d.fill();
      }
    }

    // Scale bar
    const meters = state.view2d.scale > 45 ? 1 : state.view2d.scale > 15 ? 2 : 5;
    const barPx = meters * state.view2d.scale;
    const bx = 14, by = h - 18;
    ctx2d.strokeStyle = "#cbd5e1";
    ctx2d.lineWidth = 2;
    ctx2d.beginPath();
    ctx2d.moveTo(bx, by);
    ctx2d.lineTo(bx + barPx, by);
    ctx2d.moveTo(bx, by - 5);
    ctx2d.lineTo(bx, by + 5);
    ctx2d.moveTo(bx + barPx, by - 5);
    ctx2d.lineTo(bx + barPx, by + 5);
    ctx2d.stroke();
    ctx2d.fillStyle = "#cbd5e1";
    ctx2d.font = "11px monospace";
    ctx2d.fillText(`${meters} m`, bx + barPx + 8, by + 4);

    ctx2d.restore();
  }

  function tracePoly(ctx, pts, close) {
    if (pts.length === 0) return;
    const [x0, y0] = worldToScreen(pts[0][0], pts[0][1]);
    ctx.moveTo(x0, y0);
    for (let i = 1; i < pts.length; i++) {
      const [sx, sy] = worldToScreen(pts[i][0], pts[i][1]);
      ctx.lineTo(sx, sy);
    }
    if (close) ctx.closePath();
  }

  function draw3d() {
    const dpr = canvasDpr();
    const w = c3d.width / dpr;
    const h = c3d.height / dpr;
    if (w < 2 || h < 2) return;
    ctx3d.save();
    ctx3d.setTransform(dpr, 0, 0, dpr, 0, 0);
    ctx3d.fillStyle = "#060a0f";
    ctx3d.fillRect(0, 0, w, h);

    const cx = state.view2d.cx;
    const cy = state.view2d.cy;
    const cosY = Math.cos(state.view3d.yaw);
    const sinY = Math.sin(state.view3d.yaw);
    const cosP = Math.cos(state.view3d.pitch);
    const sinP = Math.sin(state.view3d.pitch);
    const dist = 34 / state.view3d.zoom;
    const fov = Math.min(w, h) * 0.92;

    const project = (x, y, z) => {
      const dx = x - cx;
      const dy = y - cy;
      const rx = dx * cosY - dy * sinY;
      const ry = dx * sinY + dy * cosY;
      const rz = z;
      const py = ry * cosP - rz * sinP;
      const pz = ry * sinP + rz * cosP + dist;
      if (pz < 0.8) return null;
      const f = fov / pz;
      return [w * 0.5 + rx * f + state.view3d.panX, h * 0.5 - py * f + state.view3d.panY, pz];
    };

    // Ground zone outline
    if (state.mapData && state.mapData.zones) {
      ctx3d.strokeStyle = "rgba(52, 211, 153, 0.78)";
      ctx3d.lineWidth = 1.6;
      for (const el of collectElements(state.mapData.zones)) {
        const pts = flatToPts(el.data.points);
        if (pts.length < 3) continue;
        ctx3d.beginPath();
        let started = false;
        for (const p of pts) {
          const pr = project(p[0], p[1], 0);
          if (!pr) continue;
          if (!started) { ctx3d.moveTo(pr[0], pr[1]); started = true; }
          else ctx3d.lineTo(pr[0], pr[1]);
        }
        ctx3d.closePath();
        ctx3d.stroke();
      }
    }

    // 3D LiDAR point cloud
    if (state.lidarPoints) {
      const pts = state.lidarPoints;
      const stride = pts.length > 90000 ? 6 : 3;
      for (let i = 0; i < pts.length; i += stride) {
        const pr = project(pts[i], pts[i + 1], pts[i + 2]);
        if (!pr) continue;
        if (pr[0] < 0 || pr[1] < 0 || pr[0] > w || pr[1] > h) continue;
        const size = pr[2] < 20 ? 2.2 : 1.5;
        ctx3d.fillStyle = LIDAR_CSS_LUT[heightLutIndex(pts[i + 2])];
        ctx3d.fillRect(pr[0], pr[1], size, size);
      }
    }

    // Robot marker in 3D
    if (state.liveState && state.liveState.pose) {
      const p = state.liveState.pose;
      const pr = project(p.x, p.y, 0.25);
      if (pr) {
        ctx3d.fillStyle = "#10b981";
        ctx3d.beginPath();
        ctx3d.arc(pr[0], pr[1], 6, 0, Math.PI * 2);
        ctx3d.fill();
        ctx3d.strokeStyle = "#ffffff";
        ctx3d.lineWidth = 1.5;
        ctx3d.stroke();
      }
    }

    ctx3d.fillStyle = "#8ea2bc";
    ctx3d.font = "11px monospace";
    const count = state.lidarPoints ? Math.floor(state.lidarPoints.length / 3) : 0;
    const hint = isMobileLayout()
      ? `${count.toLocaleString()} pts | 1-finger orbit, pinch zoom`
      : `3D LiDAR Cloud (${count.toLocaleString()} pts) | drag to orbit, scroll to zoom`;
    ctx3d.fillText(hint, 14, h - 18);
    ctx3d.restore();
  }

  function collectElements(fileObj) {
    if (!fileObj) return [];
    return Object.keys(fileObj)
      .filter((k) => k.startsWith("element_"))
      .sort((a, b) => parseInt(a.slice(8), 10) - parseInt(b.slice(8), 10))
      .map((k) => ({ key: k, data: fileObj[k] }));
  }

  function markDirty(group) {
    state.dirtyTargets.add(group);
    $("save-bar").classList.remove("hidden");
    updateMobileToolBanner();
  }

  function clearDirty() {
    state.dirtyTargets.clear();
    $("save-bar").classList.add("hidden");
    updateMobileToolBanner();
  }

  function findNearestVertex(sx, sy, isTouch) {
    const md = state.mapData;
    if (!md) return null;
    const groups = ["zones", "manual_no_go_zones", "manual_virtual_walls", "inner_boundary"];
    let best = null;
    let bestD = isTouch ? 22 : 10;
    for (const g of groups) {
      for (const el of collectElements(md[g])) {
        const pts = flatToPts(el.data.points);
        for (let i = 0; i < pts.length; i++) {
          const [px, py] = worldToScreen(pts[i][0], pts[i][1]);
          const d = Math.hypot(px - sx, py - sy);
          if (d < bestD) {
            bestD = d;
            best = { group: g, key: el.key, idx: i };
          }
        }
      }
    }
    return best;
  }

  function tryInsertVertexOnEdge(sx, sy, isTouch) {
    const md = state.mapData;
    if (!md) return false;
    const groups = ["zones", "manual_no_go_zones", "manual_virtual_walls", "inner_boundary"];
    const threshold = isTouch ? 18 : 8;
    for (const g of groups) {
      for (const el of collectElements(md[g])) {
        const pts = flatToPts(el.data.points);
        const closed = g !== "manual_virtual_walls";
        const count = closed ? pts.length : pts.length - 1;
        for (let i = 0; i < count; i++) {
          const j = (i + 1) % pts.length;
          const [ax, ay] = worldToScreen(pts[i][0], pts[i][1]);
          const [bx, by] = worldToScreen(pts[j][0], pts[j][1]);
          const dx = bx - ax, dy = by - ay;
          const lenSq = dx * dx + dy * dy;
          if (lenSq < 1) continue;
          const t = Math.max(0.05, Math.min(0.95, ((sx - ax) * dx + (sy - ay) * dy) / lenSq));
          const px = ax + t * dx, py = ay + t * dy;
          if (Math.hypot(sx - px, sy - py) < threshold) {
            const w = screenToWorld(px, py);
            pts.splice(i + 1, 0, w);
            el.data.points = ptsToFlat(pts);
            el.data.points_num = pts.length;
            markDirty(g);
            draw2d();
            toast("Vertex added");
            return true;
          }
        }
      }
    }
    return false;
  }

  function deleteVertexHit(hit) {
    if (!hit) return;
    const el = state.mapData[hit.group][hit.key];
    const pts = flatToPts(el.points);
    const minPts = hit.group === "manual_virtual_walls" ? 2 : 3;
    if (pts.length <= minPts) {
      toast("Minimum vertex count reached");
      return;
    }
    pts.splice(hit.idx, 1);
    el.points = ptsToFlat(pts);
    el.points_num = pts.length;
    markDirty(hit.group);
    draw2d();
    toast("Vertex removed");
  }

  function updateDrawInfo() {
    if (state.tool === "draw-zone" || state.tool === "draw-nogo") {
      $("draw-info").textContent = `${state.drawPts.length} pts | ${polyArea(state.drawPts).toFixed(1)} m²`;
    } else {
      $("draw-info").textContent = `${state.drawPts.length} pts | ${polyLen(state.drawPts).toFixed(1)} m`;
    }
    updateMobileToolBanner();
  }

  function undoDrawPoint() {
    if (state.drawPts.length > 0) {
      state.drawPts.pop();
      updateDrawInfo();
      draw2d();
    }
  }

  function commitDraw() {
    const md = state.mapData;
    if (!md) return;
    const isPoly = state.tool === "draw-zone" || state.tool === "draw-nogo";
    if (isPoly && state.drawPts.length < 3) {
      toast("Need at least 3 points");
      return;
    }
    if (!isPoly && state.drawPts.length < 2) {
      toast("Need at least 2 points");
      return;
    }
    if (state.tool === "draw-road") {
      const idx = md.connect_road.connect_roads_num || 0;
      const flat = ptsToFlat(state.drawPts);
      md.connect_road[`connected_road${idx}`] = {
        id_pair1: 0,
        id_pair2: 1,
        is_iso_lawn: false,
        origin_points: flat,
        points: flat,
        origin_point_num: state.drawPts.length,
        point_num: state.drawPts.length,
        road_hash: Date.now(),
      };
      md.connect_road.connect_roads_num = idx + 1;
      markDirty("connect_road");
    } else {
      const group = state.tool === "draw-zone"
        ? "zones"
        : state.tool === "draw-nogo"
          ? "manual_no_go_zones"
          : "manual_virtual_walls";
      if (!md[group]) md[group] = { version: "2.0", num: 0 };
      const existing = collectElements(md[group]);
      const nextIdx = existing.length;
      const nextId = existing.reduce((m, e) => Math.max(m, e.data.id || 0), 0) + 1;
      md[group][`element_${nextIdx}`] = {
        belong_to: group === "zones" ? -1 : 1,
        element_id: nextId,
        gen_method: 1,
        hash: Date.now(),
        hash_id: 0,
        hash_visual: 0,
        id: nextId,
        modified: true,
        points: ptsToFlat(state.drawPts),
        points_num: state.drawPts.length,
      };
      md[group].num = nextIdx + 1;
      markDirty(group);
    }
    state.drawPts = [];
    $("draw-bar").classList.add("hidden");
    setTool("pan");
    draw2d();
    toast("Added shape. Tap Save to persist.");
  }

  async function saveDirtyMap() {
    const endpointMap = {
      zones: "/api/elements/zones",
      inner_boundary: "/api/elements/inner_boundary",
      manual_no_go_zones: "/api/elements/no_go_zones",
      manual_virtual_walls: "/api/elements/virtual_walls",
      connect_road: "/api/elements/connect_road",
    };
    for (const g of Array.from(state.dirtyTargets)) {
      const url = endpointMap[g];
      if (!url) continue;
      const res = await fetch(url, {
        method: "PUT",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(state.mapData[g]),
      });
      if (!res.ok) {
        toast(`Failed saving ${g}`);
        return;
      }
    }
    state.originalSnapshot = JSON.stringify(state.mapData);
    clearDirty();
    await refreshPlan();
    toast("Map saved atomically with backup snapshot");
  }

  function updateMobileToolBanner() {
    const banner = $("vp-tool-banner");
    const textEl = $("vp-banner-text");
    const dot = $("tools-active-dot");
    const isDirty = state.dirtyTargets.size > 0;
    const isDraw = state.tool.startsWith("draw-");
    if (dot) dot.classList.toggle("hidden", state.tool === "pan" && !isDirty);
    if (!banner || !textEl) return;

    const show = state.mode === "2d" && (state.tool !== "pan" || isDirty);
    banner.classList.toggle("hidden", !show);
    if (!show) return;

    if (isDraw) {
      const label = state.tool.replace("draw-", "").toUpperCase();
      textEl.textContent = `${label}: ${state.drawPts.length} pts`;
    } else if (state.tool === "edit") {
      const modeLbl = state.editAction === "add" ? "+Add" : state.editAction === "del" ? "-Del" : "Move";
      textEl.textContent = isDirty ? `Edit (${modeLbl}) | Unsaved` : `Edit (${modeLbl})`;
    } else if (state.tool === "measure") {
      textEl.textContent = state.measurePts.length === 2
        ? $("measure-readout").textContent
        : "Tap 2 points to measure";
    } else {
      textEl.textContent = "Unsaved map edits";
    }

    $("vp-btn-undo").classList.toggle("hidden", !isDraw || state.drawPts.length === 0);
    $("vp-btn-finish").classList.toggle("hidden", !isDraw);
    $("vp-btn-save").classList.toggle("hidden", !isDirty);
    $("vp-btn-cancel").textContent = isDraw ? "Cancel" : "Done";
  }

  function setEditAction(action) {
    state.editAction = action;
    document.querySelectorAll("#edit-mode-bar .seg-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.editAction === action);
    });
    updateMobileToolBanner();
  }

  function setTool(tool) {
    state.tool = tool;
    document.querySelectorAll(".tool-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.tool === tool);
    });
    const isDraw = tool.startsWith("draw-");
    $("draw-bar").classList.toggle("hidden", !isDraw);
    $("edit-mode-bar").classList.toggle("hidden", tool !== "edit");
    if (!isDraw) state.drawPts = [];
    if (tool !== "measure") {
      state.measurePts = [];
      $("measure-readout").classList.add("hidden");
    }
    const hints = {
      pan: "Drag to pan, pinch or scroll to zoom.",
      measure: "Tap two points to measure distance.",
      edit: "Use Move, + Add Pt, or - Del Pt (Shift+click / right-click on desktop).",
      "draw-zone": "Tap vertices to outline a mowing zone, then Finish.",
      "draw-nogo": "Tap vertices for a manual no-go zone, then Finish.",
      "draw-wall": "Tap points along a virtual wall, then Finish.",
      "draw-road": "Tap waypoints for a connecting road, then Finish.",
    };
    $("tool-hint").textContent = hints[tool] || "";
    updateMobileToolBanner();
    draw2d();
  }

  function setViewportMode(mode) {
    state.mode = mode;
    const is2d = mode === "2d";
    $("view-2d").classList.toggle("active", is2d);
    $("view-3d").classList.toggle("active", !is2d);
    document.querySelectorAll("[data-view-switch]").forEach((b) => {
      b.classList.toggle("active", b.dataset.viewSwitch === mode);
    });
    c2d.classList.toggle("hidden", !is2d);
    c3d.classList.toggle("hidden", is2d);
    $("tools-section").classList.toggle("hidden", !is2d);
    $("btn-reset-3d").classList.toggle("hidden", is2d);
    $("btn-fit").classList.toggle("hidden", !is2d);
    updateMobileToolBanner();
    if (is2d) draw2d();
    else draw3d();
  }

  function openMapSheet(sheet) {
    if (state.mapSheet === sheet) {
      closeMapSheet();
      return;
    }
    state.mapSheet = sheet;
    document.body.dataset.mapSheet = sheet;
    $("mobile-sheet-title").textContent = sheet === "tools" ? "Map Tools" : "Map Layers";
    $("sheet-backdrop").classList.remove("hidden");
  }

  function closeMapSheet() {
    state.mapSheet = "";
    delete document.body.dataset.mapSheet;
    $("sheet-backdrop").classList.add("hidden");
  }

  function selectInspectorTab(tab) {
    document.querySelectorAll(".tab").forEach((x) => {
      x.classList.toggle("active", x.dataset.tab === tab);
    });
    document.querySelectorAll(".tab-pane").forEach((x) => {
      x.classList.toggle("active", x.id === `pane-${tab}`);
    });
    syncDriveCameraLoop();
  }

  function setSystemSub(sub) {
    state.systemSub = sub;
    document.body.dataset.systemSub = sub;
    document.querySelectorAll("[data-sys-tab]").forEach((b) => {
      b.classList.toggle("active", b.dataset.sysTab === sub);
    });
    if (sub === "settings") selectInspectorTab("settings");
    else if (sub === "backup") selectInspectorTab("backup");
    syncDriveCameraLoop();
  }

  function setMobileView(view) {
    state.mobileView = view;
    document.body.dataset.mobileView = view;
    closeMapSheet();
    document.querySelectorAll(".mnav-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.mobileNav === view);
    });
    if (view === "plan" || view === "ai" || view === "schedules" || view === "drive") {
      selectInspectorTab(view);
    } else if (view === "system") {
      setSystemSub(state.systemSub);
    } else if (view === "map") {
      requestAnimationFrame(resizeCanvases);
    }
    syncDriveCameraLoop();
  }

  function isDrivePaneVisible() {
    if (document.visibilityState !== "visible") return false;
    if (isMobileLayout()) return state.mobileView === "drive";
    const pane = $("pane-drive");
    return Boolean(pane && pane.classList.contains("active"));
  }

  function stopDriveCameraLoop() {
    clearTimeout(state.driveCamTimer);
    state.driveCamTimer = null;
  }

  function scheduleNextDriveFrame() {
    stopDriveCameraLoop();
    if (!isDrivePaneVisible() || state.driveCamMode === "off") return;
    state.driveCamTimer = setTimeout(fetchDriveFrame, 650);
  }

  function fetchDriveFrame() {
    if (!isDrivePaneVisible() || state.driveCamMode === "off" || state.driveCamInFlight) return;
    const img = $("drive-cam-preview");
    if (!img) return;
    state.driveCamInFlight = true;
    const endpoint = state.driveCamMode === "raw" ? "/api/cam0.png" : "/api/snapshot.png";
    const finish = () => {
      state.driveCamInFlight = false;
      scheduleNextDriveFrame();
    };
    img.onload = finish;
    img.onerror = finish;
    img.src = `${endpoint}?t=${Date.now()}`;
  }

  function syncDriveCameraLoop() {
    const offMsg = $("drive-cam-off-msg");
    if (offMsg) offMsg.classList.toggle("hidden", state.driveCamMode !== "off");
    if (isDrivePaneVisible() && state.driveCamMode !== "off") {
      if (!state.driveCamInFlight && !state.driveCamTimer) fetchDriveFrame();
    } else {
      stopDriveCameraLoop();
    }
  }

  function updateAlertBanner(st) {
    const banner = $("alert-banner");
    if (!banner) return;
    const msgs = [];
    if (st.error_message) msgs.push(st.error_message);
    if (st.lifted) msgs.push("Mower lifted");
    if (st.bumper_active) msgs.push("Bumper triggered");
    if (msgs.length) {
      banner.textContent = msgs.join(" | ");
      banner.classList.remove("hidden");
    } else {
      banner.textContent = "";
      banner.classList.add("hidden");
    }
  }

  function updateUIState(st) {
    if (!st) return;
    state.liveState = st;
    const badge = $("state-badge");
    const isCharging = st.docked && st.charging;
    badge.textContent = isCharging ? "CHARGING" : st.mode.toUpperCase();
    badge.className = `state-pill state-${isCharging ? "charging" : st.mode}`;
    document.body.dataset.mowerActive =
      ["mowing", "returning", "paused", "error"].includes(st.mode) ? "true" : "false";

    $("backend-label").textContent = `YUKA mini 2 | ${st.backend_name}`;
    $("metric-battery").textContent = `${st.battery_pct.toFixed(0)}%`;
    if ($("metric-voltage")) {
      $("metric-voltage").textContent = `${(st.battery_voltage || 0).toFixed(1)}V`;
    }
    $("battery-fill").style.width = `${Math.max(0, Math.min(100, st.battery_pct))}%`;
    $("battery-fill").style.background = st.battery_pct < 20 ? "#ef4444" : st.battery_pct < 45 ? "#f59e0b" : "#10b981";
    $("metric-rpm").textContent = `${Math.round(st.blade_rpm)} rpm`;

    const armed = Boolean(st.settings && st.settings.blades_armed);
    const gate = $("blade-gate");
    if (gate) {
      gate.textContent = armed ? "ARMED" : "DRY-RUN";
      gate.className = `blade-gate ${armed ? "gate-armed" : "gate-dry"}`;
    }
    if ($("set-blades-armed")) $("set-blades-armed").checked = armed;
    if ($("drive-blades-armed")) $("drive-blades-armed").checked = armed;
    if ($("set-reverse-safety")) $("set-reverse-safety").checked = st.settings ? st.settings.reverse_safety_mode !== false : true;
    if ($("set-child-protection")) $("set-child-protection").checked = Boolean(st.settings && st.settings.child_protection);

    const obs = st.nearest_obstacle_m;
    const obsTxt = (obs === undefined || obs >= 90) ? "Clear" : `${obs.toFixed(2)} m`;
    $("metric-speed").textContent = `${st.ground_speed_mps.toFixed(2)} m/s`;
    $("metric-progress").textContent = `${st.progress_pct.toFixed(1)}%`;
    if ($("metric-obstacle")) $("metric-obstacle").textContent = obsTxt;
    if ($("drive-telemetry")) {
      $("drive-telemetry").textContent = `${st.ground_speed_mps.toFixed(2)} m/s | Obs: ${obsTxt} | ${armed ? "ARMED" : "DRY-RUN"}`;
    }

    $("stat-area").textContent = `${st.total_lawn_area_m2.toFixed(1)} m²`;
    $("stat-zones").textContent = `${st.active_zone_count}`;
    $("stat-lidar").textContent = `${st.lidar_map_points.toLocaleString()}`;
    $("stat-pose").textContent = `${st.pose.x.toFixed(2)}, ${st.pose.y.toFixed(2)}`;
    $("stat-yaw").textContent = `${((st.pose.yaw * 180) / Math.PI).toFixed(1)}°`;
    if ($("stat-nav-phase")) $("stat-nav-phase").textContent = st.nav_phase || "Idle";
    if ($("stat-conf")) $("stat-conf").textContent = `${((st.localization_confidence || 0) * 100).toFixed(1)}%`;
    if ($("stat-cte")) $("stat-cte").textContent = `${(st.cross_track_error_m || 0).toFixed(3)} m`;
    if ($("stat-obstacle")) $("stat-obstacle").textContent = obsTxt;
    if ($("stat-wifi")) {
      $("stat-wifi").textContent = st.wifi_rssi_dbm ? `${st.wifi_rssi_dbm} dBm` : "-- dBm";
    }

    updateAlertBanner(st);
    const trailLen = Array.isArray(st.completed_trail_sample) ? st.completed_trail_sample.length : 0;
    const prev = state.lastDrawSig;
    const bladeOn = st.blade_rpm > 100;
    const needsDraw = !prev
      || prev.mode !== st.mode
      || prev.bladeOn !== bladeOn
      || prev.trailLen !== trailLen
      || prev.lidarPts !== st.lidar_map_points
      || Math.hypot(st.pose.x - prev.x, st.pose.y - prev.y) > 0.004
      || Math.abs(st.pose.yaw - prev.yaw) > 0.006;
    if (needsDraw) {
      state.lastDrawSig = {
        mode: st.mode,
        bladeOn,
        trailLen,
        lidarPts: st.lidar_map_points,
        x: st.pose.x,
        y: st.pose.y,
        yaw: st.pose.yaw,
      };
      scheduleDraw();
    }
  }

  async function refreshLocalizationStatus() {
    try {
      const res = await fetch("/api/localization");
      if (!res.ok) return;
      const d = await res.json();
      const bms = d.hardware && d.hardware.bms;
      if (bms) {
        if ($("stat-bms-v")) $("stat-bms-v").textContent = `${Number(bms.vol_v || 0).toFixed(2)} V`;
        if ($("stat-bms-i")) {
          const cur = Number(bms.current_a || 0);
          $("stat-bms-i").textContent = `${cur >= 0 ? "+" : ""}${cur.toFixed(2)} A`;
        }
        if ($("stat-bms-temp")) {
          const t = Number(bms.temp_c || 0);
          $("stat-bms-temp").textContent = `${t.toFixed(1)} °C${bms.cold_charge_inhibit ? " (cold)" : ""}`;
        }
      }
      if (typeof d.wifi_rssi_dbm === "number" && $("stat-wifi")) {
        $("stat-wifi").textContent = `${d.wifi_rssi_dbm} dBm`;
      }
    } catch (_) {}
  }

  function populateZonesDropdown() {
    const sel = $("plan-zone");
    sel.innerHTML = "";
    const optAll = document.createElement("option");
    optAll.value = "";
    optAll.textContent = "All Zones";
    sel.appendChild(optAll);
    for (const el of collectElements(state.mapData && state.mapData.zones)) {
      const opt = document.createElement("option");
      opt.value = String(el.data.id);
      opt.textContent = `Zone ${el.data.id} (${polyArea(flatToPts(el.data.points)).toFixed(1)} m²)`;
      sel.appendChild(opt);
    }
  }

  function renderSchedules() {
    const list = $("schedule-list");
    list.innerHTML = "";
    const ts = state.mapData && state.mapData.task_schedule;
    if (ts) {
      const keys = Object.keys(ts).filter((k) => k.startsWith("subtask")).sort();
      if (!keys.length) {
        const empty = document.createElement("div");
        empty.className = "small-text";
        empty.textContent = "No scheduled tasks.";
        list.appendChild(empty);
      }
      for (const k of keys) {
        const task = ts[k];
        const row = document.createElement("div");
        row.className = "sched-item";
        const info = document.createElement("div");
        info.className = "sched-info";
        const title = document.createElement("div");
        title.className = "sched-title";
        title.textContent = task.taskName || k;
        const sub = document.createElement("div");
        sub.className = "sched-sub mono";
        const kh = (task.requestCoverageParam && task.requestCoverageParam.knifeHeight) || "--";
        const enabled = Boolean(task.validFlag) && (!(task.requestCoverageParam && typeof task.requestCoverageParam.planSwitch === "number") || task.requestCoverageParam.planSwitch === 0);
        sub.textContent = `${task.triggerTime || "--:--"} | ${kh} mm | ${enabled ? "ON" : "OFF"}`;
        info.appendChild(title);
        info.appendChild(sub);

        const controls = document.createElement("div");
        controls.className = "sched-controls";
        const tog = document.createElement("button");
        tog.type = "button";
        tog.className = `btn btn-sm ${enabled ? "btn-primary" : ""}`;
        tog.textContent = enabled ? "ON" : "OFF";
        tog.onclick = async () => {
          task.validFlag = true;
          task.requestCoverageParam = task.requestCoverageParam || {};
          task.requestCoverageParam.planSwitch = enabled ? 1 : 0;
          await saveSchedules();
        };
        const del = document.createElement("button");
        del.type = "button";
        del.className = "btn btn-sm btn-danger";
        del.textContent = "Del";
        del.onclick = async () => {
          delete ts[k];
          ts.totalScheduleNum = Math.max(0, (ts.totalScheduleNum || 1) - 1);
          await saveSchedules();
        };
        controls.appendChild(tog);
        controls.appendChild(del);
        row.appendChild(info);
        row.appendChild(controls);
        list.appendChild(row);
      }
    }

    const qh = (state.mapData && state.mapData.no_mower_period) || {};
    const qKeys = Object.keys(qh).filter((k) => k.startsWith("period_")).sort();
    $("quiet-count").textContent = String(qh.totalNoTaskTimeNum || qKeys.length);
    const qList = $("quiet-list");
    if (qList) {
      qList.innerHTML = "";
      for (const qk of qKeys) {
        const p = qh[qk];
        const row = document.createElement("div");
        row.className = "sched-item";
        const info = document.createElement("div");
        info.className = "sched-info";
        const t = document.createElement("div");
        t.className = "sched-title mono";
        t.textContent = `${p.start || "--:--"} - ${p.end || "--:--"}`;
        info.appendChild(t);
        const del = document.createElement("button");
        del.type = "button";
        del.className = "btn btn-sm btn-danger";
        del.textContent = "Del";
        del.onclick = async () => {
          delete qh[qk];
          qh.totalNoTaskTimeNum = Math.max(0, qKeys.length - 1);
          await saveSchedules();
        };
        row.appendChild(info);
        row.appendChild(del);
        qList.appendChild(row);
      }
    }
  }

  async function saveSchedules() {
    const res = await fetch("/api/schedules", {
      method: "PUT",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({
        task_schedule: state.mapData.task_schedule,
        no_mower_period: state.mapData.no_mower_period,
      }),
    });
    if (res.ok) {
      renderSchedules();
      toast("Schedules saved");
    } else {
      toast("Failed saving schedules");
    }
  }

  function updateBackupCounts() {
    const md = state.mapData;
    if (!md) return;
    $("bk-zones").textContent = String(collectElements(md.zones).length);
    $("bk-inner").textContent = String(collectElements(md.inner_boundary).length);
    $("bk-nogo").textContent = String(collectElements(md.manual_no_go_zones).length);
    $("bk-walls").textContent = String(collectElements(md.manual_virtual_walls).length);
    $("bk-roads").textContent = String((md.connect_road && md.connect_road.connect_roads_num) || 0);
    $("stat-obstacles").textContent = String(
      collectElements(md.inner_boundary).length + collectElements(md.manual_no_go_zones).length
    );
  }

  async function refreshPlan() {
    const zoneVal = $("plan-zone").value;
    const body = {
      zone_id: zoneVal ? parseInt(zoneVal, 10) : null,
      angle_deg: parseFloat($("plan-angle").value),
      spacing_cm: parseFloat($("plan-spacing").value),
      border_laps: parseInt($("plan-laps").value, 10),
      speed_mps: parseFloat($("set-speed").value),
    };
    const res = await fetch("/api/plan", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    if (res.ok) {
      state.plan = await res.json();
      $("plan-stripes").textContent = String(state.plan.stripes.length);
      $("plan-length").textContent = `${state.plan.total_length_m.toFixed(1)} m`;
      $("plan-area").textContent = `${state.plan.area_m2.toFixed(1)} m²`;
      $("plan-eta").textContent = `${state.plan.estimated_minutes.toFixed(1)} min`;
      draw2d();
    }
  }

  function refreshPlanCamera() {
    const endpoint = state.camSrc === "front" ? "/api/snapshot.png" : "/api/camera.png";
    $("camera-preview").src = `${endpoint}?t=${Date.now()}`;
  }

  async function sendControl(payload) {
    try {
      const res = await fetch("/api/control", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
      });
      if (res.ok) {
        const data = await res.json();
        if (data.state) updateUIState(data.state);
      } else {
        toast("Command failed");
      }
    } catch (_) {
      toast("Network error sending command");
    }
  }

  async function loadInitial() {
    try {
      const [stRes, mapRes] = await Promise.all([fetch("/api/state"), fetch("/api/map")]);
      if (stRes.ok) {
        const d = await stRes.json();
        $("ha-port").textContent = String(d.esphome_port);
        $("ha-node").textContent = d.node_name;
        const conn = $("conn-badge");
        const pill = $("conn-pill");
        if (conn) {
          conn.textContent = "LIVE";
          conn.style.color = "#6ee7b7";
        }
        if (pill) pill.classList.add("online");
        updateUIState(d.state);
        const s = d.state.settings;
        $("set-height").value = s.cutting_height_mm;
        $("set-height-val").textContent = `${s.cutting_height_mm} mm`;
        $("set-speed").value = s.mowing_speed_mps;
        $("set-speed-val").textContent = `${s.mowing_speed_mps.toFixed(2)} m/s`;
        $("set-spacing").value = s.path_spacing_cm;
        $("set-spacing-val").textContent = `${s.path_spacing_cm} cm`;
        $("set-angle").value = s.mowing_angle_deg;
        $("set-angle-val").textContent = `${s.mowing_angle_deg}°`;
        $("set-laps").value = s.border_laps;
        $("set-laps-val").textContent = String(s.border_laps);
        $("set-animal").checked = s.animal_friendly_mode;
        $("set-rain").checked = s.rain_protection;
        $("set-lights").checked = s.headlights;
        if ($("set-auto-lights")) $("set-auto-lights").checked = s.auto_headlights !== false;
        if ($("set-reverse-safety")) $("set-reverse-safety").checked = s.reverse_safety_mode !== false;
        if ($("set-child-protection")) $("set-child-protection").checked = Boolean(s.child_protection);
        if ($("set-blades-armed")) $("set-blades-armed").checked = Boolean(s.blades_armed);
        if ($("drive-blades-armed")) $("drive-blades-armed").checked = Boolean(s.blades_armed);
        const rtMap = { continue: "Continue", return_and_pause: "Return & Pause", delay: "Delay" };
        $("set-rain-tactics").value = rtMap[s.rain_tactics] || "Continue";
      }
      if (mapRes.ok) {
        state.mapData = await mapRes.json();
        state.originalSnapshot = JSON.stringify(state.mapData);
        state.plan = state.mapData.active_plan;
        if (state.plan) {
          $("plan-stripes").textContent = String(state.plan.stripes.length);
          $("plan-length").textContent = `${state.plan.total_length_m.toFixed(1)} m`;
          $("plan-area").textContent = `${state.plan.area_m2.toFixed(1)} m²`;
          $("plan-eta").textContent = `${state.plan.estimated_minutes.toFixed(1)} min`;
        }
        populateZonesDropdown();
        renderSchedules();
        updateBackupCounts();
        resizeCanvases();
        fitView2d();
        state.hasFittedOnce = true;
        if (state.mapData.has_mask_png) {
          const img = new Image();
          img.onload = () => { state.maskImg = img; draw2d(); };
          img.src = "/api/map/mask.png";
        }
      }
    } catch (_) {
      toast("Failed loading mower state");
    }

    // Start live event stream immediately before slower PCD/AI/bridge fetches
    connectEvents();
    syncDriveCameraLoop();

    // Load binary Float32Array LiDAR cloud and build cached offscreen bitmap
    try {
      const pcdRes = await fetch("/api/map/pcd?max_points=60000&format=bin");
      if (pcdRes.ok) {
        const buf = await pcdRes.arrayBuffer();
        const arr = new Float32Array(buf);
        state.lidarPoints = arr;
        let minZ = Infinity, maxZ = -Infinity;
        for (let i = 2; i < arr.length; i += 3) {
          if (arr[i] < minZ) minZ = arr[i];
          if (arr[i] > maxZ) maxZ = arr[i];
        }
        if (isFinite(minZ)) state.lidarBounds = { minZ, maxZ };
        state.lidarCache = buildLidar2dCache(arr, state.lidarBounds);
        scheduleDraw();
      }
    } catch (_) {}

    refreshPlanCamera();
    await Promise.all([refreshMammotionStatus(), refreshAiStatus(), refreshLocalizationStatus()]);
    setInterval(refreshMammotionStatus, 4000);
    setInterval(refreshAiStatus, 5000);
    setInterval(refreshLocalizationStatus, 5000);
  }

  async function refreshMammotionStatus() {
    const sec = $("mammotion-section");
    if (!sec) return;
    try {
      const res = await fetch("/api/mammotion");
      if (!res.ok) return;
      const m = await res.json();
      sec.classList.toggle("hidden", !m.configured);
      if (!m.configured) return;
      $("mm-device").textContent = m.device_name || "--";
      const cloudEl = $("mm-cloud-status");
      cloudEl.textContent = !m.cloud_enabled ? "OFF" : m.cloud_connected ? "ONLINE" : "CONNECTING";
      cloudEl.style.color = !m.cloud_enabled ? "#8ea2bc" : m.cloud_connected ? "#6ee7b7" : "#fde68a";
      const bleEl = $("mm-ble-status");
      const pairRem = m.ble_pairing_remaining_sec || 0;
      bleEl.textContent = !m.ble_enabled
        ? "OFF"
        : m.ble_connected
          ? "PAIRED"
          : m.ble_pairing_open
            ? `PAIR ${pairRem}s`
            : m.ble_advertising
              ? "ADV"
              : "IDLE";
      bleEl.style.color = !m.ble_enabled
        ? "#8ea2bc"
        : m.ble_pairing_open
          ? "#fde68a"
          : (m.ble_connected || m.ble_advertising)
            ? "#6ee7b7"
            : "#fde68a";
      $("mm-blocked").textContent = String(m.blocked_backdoor_attempts || 0);
      $("sw-mm-cloud").checked = Boolean(m.cloud_enabled);
      $("sw-mm-ble").checked = Boolean(m.ble_enabled);
      if ($("sw-mm-pairing")) $("sw-mm-pairing").checked = Boolean(m.ble_pairing_open);
    } catch (_) {}
  }

  async function setMammotionToggle(patch) {
    try {
      const res = await fetch("/api/mammotion", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(patch),
      });
      if (res.ok) {
        toast("Updated Mammotion bridge");
        await refreshMammotionStatus();
      } else {
        toast("Failed updating Mammotion bridge");
      }
    } catch (_) {
      toast("Network error updating Mammotion bridge");
    }
  }

  async function refreshAiStatus() {
    if (!$("ai-status")) return;
    try {
      const res = await fetch("/api/ai");
      if (!res.ok) return;
      const d = await res.json();
      state.aiSnapshot = d;
      $("ai-status").textContent = d.configured ? "ENABLED" : "OFF";
      $("ai-status").style.color = d.configured ? "#6ee7b7" : "#8ea2bc";
      $("ai-key-status").textContent = d.key_loaded ? "LOADED" : "MISSING";
      $("ai-key-status").style.color = d.key_loaded ? "#6ee7b7" : "#fca5a5";
      $("ai-triage-model").textContent = d.triage_model || "--";
      $("ai-automap-model").textContent = d.automap_model || "--";
      $("ai-last-verdict").textContent = d.last_verdict || "idle";
      $("ai-base-url").textContent = d.base_url || "--";
      if ($("sw-ai-triage")) $("sw-ai-triage").checked = Boolean(d.triage_enabled);
      renderAiEvents(d.events || []);
      renderAiProposal(d.pending_automap || null);
      if (state.mode === "2d") scheduleDraw();
    } catch (_) {}
  }

  function renderAiEvents(events) {
    const list = $("ai-events-list");
    if (!list) return;
    list.innerHTML = "";
    if (!events.length) {
      const empty = document.createElement("div");
      empty.className = "small-text";
      empty.textContent = "No triage events yet.";
      list.appendChild(empty);
      return;
    }
    for (const ev of events) {
      const row = document.createElement("div");
      row.className = `ai-event-item${state.selectedAiEventId === ev.id ? " active" : ""}`;
      const head = document.createElement("div");
      head.className = "ai-event-head";
      const title = document.createElement("span");
      title.textContent = ev.label || ev.verdict;
      const conf = document.createElement("span");
      conf.className = "mono";
      conf.textContent = `${Math.round((ev.confidence || 0) * 100)}%`;
      head.appendChild(title);
      head.appendChild(conf);
      const sub = document.createElement("div");
      sub.className = "ai-event-sub mono";
      sub.textContent = `${ev.verdict} | ${ev.action} | ${ev.latency_ms}ms`;
      row.appendChild(head);
      row.appendChild(sub);
      row.onclick = () => {
        state.selectedAiEventId = ev.id;
        const img = $("ai-event-preview");
        if (img) {
          img.src = `/api/ai/event.png?id=${encodeURIComponent(ev.id)}&t=${Date.now()}`;
          img.classList.remove("hidden");
        }
        renderAiEvents(events);
        if (state.mode === "2d") draw2d();
      };
      list.appendChild(row);
    }
  }

  function renderAiProposal(prop) {
    const box = $("ai-automap-box");
    if (!box) return;
    box.classList.toggle("hidden", !prop);
    if (!prop) return;
    $("ai-prop-zone").textContent = prop.zone_name || "Main Lawn";
    $("ai-prop-area").textContent = `${(prop.zone_area_m2 || 0).toFixed(1)} m²`;
    $("ai-prop-kept").textContent = String(prop.kept_obstacles || 0);
    $("ai-prop-ignored").textContent = String(prop.ignored_obstacles || 0);
    $("ai-prop-summary").textContent = prop.summary || "";
    const bev = $("ai-bev-preview");
    if (bev) bev.src = `/api/ai/automap/bev.png?t=${Date.now()}`;
    const tbl = $("ai-edge-table");
    if (tbl) {
      tbl.innerHTML = "";
      for (const e of (prop.edge_summaries || [])) {
        const r = document.createElement("div");
        r.className = "ai-edge-row";
        const idEl = document.createElement("span");
        idEl.textContent = e.id;
        const typeEl = document.createElement("span");
        typeEl.textContent = e.edge_type;
        const mEl = document.createElement("span");
        mEl.textContent = `${Number(e.margin_m || 0).toFixed(2)}m`;
        r.appendChild(idEl);
        r.appendChild(typeEl);
        r.appendChild(mEl);
        tbl.appendChild(r);
      }
    }
  }

  function connectEvents() {
    const conn = $("conn-badge");
    const pill = $("conn-pill");
    let lastEventAt = Date.now();
    let pollInFlight = false;
    const markLive = () => {
      if (conn) {
        conn.textContent = "LIVE";
        conn.style.color = "#6ee7b7";
      }
      if (pill) pill.classList.add("online");
    };
    const markReconnect = () => {
      if (conn) {
        conn.textContent = "RECONNECT";
        conn.style.color = "#fde68a";
      }
      if (pill) pill.classList.remove("online");
    };

    if (window.EventSource) {
      const es = new EventSource("/api/events");
      es.addEventListener("state", (ev) => {
        lastEventAt = Date.now();
        markLive();
        try { updateUIState(JSON.parse(ev.data)); } catch (_) {}
      });
      es.onerror = () => {
        if (Date.now() - lastEventAt > 3000) markReconnect();
      };
    }

    setInterval(async () => {
      if (pollInFlight || Date.now() - lastEventAt <= 2500) return;
      pollInFlight = true;
      try {
        const r = await fetch("/api/state");
        if (r.ok) {
          const d = await r.json();
          lastEventAt = Date.now();
          markLive();
          updateUIState(d.state);
        }
      } catch (_) {
        markReconnect();
      } finally {
        pollInFlight = false;
      }
    }, 2000);
  }

  // Resize tracking (desktop window resize + mobile orientation / view switches)
  window.addEventListener("resize", () => {
    resizeCanvases();
    syncDriveCameraLoop();
  });
  document.addEventListener("visibilitychange", syncDriveCameraLoop);
  if (typeof ResizeObserver !== "undefined" && c2d.parentElement) {
    const ro = new ResizeObserver(() => resizeCanvases());
    ro.observe(c2d.parentElement);
  }

  // Viewport switching (desktop + mobile floating pill)
  $("view-2d").onclick = () => setViewportMode("2d");
  $("view-3d").onclick = () => setViewportMode("3d");
  document.querySelectorAll("[data-view-switch]").forEach((b) => {
    b.onclick = () => setViewportMode(b.dataset.viewSwitch);
  });
  $("btn-fit").onclick = fitView2d;
  if ($("btn-center-robot")) $("btn-center-robot").onclick = centerOnRobot;
  $("btn-reset-3d").onclick = () => {
    state.view3d = { yaw: 0.65, pitch: 0.58, zoom: 1.0, panX: 0, panY: 0 };
    draw3d();
  };

  // Mobile navigation & sheets
  document.querySelectorAll(".mnav-btn").forEach((b) => {
    b.onclick = () => setMobileView(b.dataset.mobileNav);
  });
  document.querySelectorAll("[data-sys-tab]").forEach((b) => {
    b.onclick = () => setSystemSub(b.dataset.sysTab);
  });
  if ($("btn-open-tools")) $("btn-open-tools").onclick = () => openMapSheet("tools");
  if ($("btn-open-layers")) $("btn-open-layers").onclick = () => openMapSheet("layers");
  if ($("btn-close-sheet")) $("btn-close-sheet").onclick = closeMapSheet;
  if ($("sheet-backdrop")) $("sheet-backdrop").onclick = closeMapSheet;

  // Floating tool banner actions
  if ($("vp-btn-undo")) $("vp-btn-undo").onclick = undoDrawPoint;
  if ($("vp-btn-finish")) $("vp-btn-finish").onclick = commitDraw;
  if ($("vp-btn-save")) $("vp-btn-save").onclick = saveDirtyMap;
  if ($("vp-btn-cancel")) {
    $("vp-btn-cancel").onclick = () => setTool("pan");
  }

  // Tool & edit-mode controls
  document.querySelectorAll(".tool-btn").forEach((b) => {
    b.onclick = () => {
      setTool(b.dataset.tool);
      if (isMobileLayout() && b.dataset.tool !== "pan" && b.dataset.tool !== "edit") {
        closeMapSheet();
      }
    };
  });
  document.querySelectorAll("#edit-mode-bar .seg-btn").forEach((b) => {
    b.onclick = () => setEditAction(b.dataset.editAction);
  });
  if ($("btn-undo-draw")) $("btn-undo-draw").onclick = undoDrawPoint;
  $("btn-finish-draw").onclick = commitDraw;
  $("btn-cancel-draw").onclick = () => setTool("pan");
  $("btn-save-map").onclick = saveDirtyMap;
  $("btn-revert-map").onclick = () => {
    if (state.originalSnapshot) {
      state.mapData = JSON.parse(state.originalSnapshot);
      clearDirty();
      draw2d();
      toast("Reverted unsaved changes");
    }
  };

  // Layer toggles & presets
  document.querySelectorAll("#layer-toggles input[type=checkbox]").forEach((cb) => {
    cb.onchange = () => {
      state.layers[cb.dataset.layer] = cb.checked;
      draw2d();
    };
  });
  if ($("btn-layers-all")) {
    $("btn-layers-all").onclick = () => {
      document.querySelectorAll("#layer-toggles input[type=checkbox]").forEach((cb) => {
        cb.checked = true;
        state.layers[cb.dataset.layer] = true;
      });
      draw2d();
    };
  }
  if ($("btn-layers-min")) {
    $("btn-layers-min").onclick = () => {
      const keep = new Set(["zones", "nogo", "walls", "charger", "plan", "robot"]);
      document.querySelectorAll("#layer-toggles input[type=checkbox]").forEach((cb) => {
        const on = keep.has(cb.dataset.layer);
        cb.checked = on;
        state.layers[cb.dataset.layer] = on;
      });
      draw2d();
    };
  }

  // Desktop inspector tabs
  document.querySelectorAll(".tab").forEach((t) => {
    t.onclick = () => {
      const tab = t.dataset.tab;
      selectInspectorTab(tab);
      if (!isMobileLayout()) {
        if (tab === "settings" || tab === "backup") state.systemSub = tab;
      }
    };
  });

  // Transport controls
  $("btn-start").onclick = () => sendControl({ action: "start" });
  $("btn-pause").onclick = () => sendControl({ action: "pause" });
  $("btn-stop").onclick = () => sendControl({ action: "stop" });
  $("btn-dock").onclick = () => sendControl({ action: "dock" });
  $("btn-resume").onclick = () => sendControl({ action: "resume" });

  // Mammotion bridge switches
  if ($("sw-mm-cloud")) $("sw-mm-cloud").onchange = (e) => setMammotionToggle({ cloud_enabled: e.target.checked });
  if ($("sw-mm-ble")) $("sw-mm-ble").onchange = (e) => setMammotionToggle({ ble_enabled: e.target.checked });
  if ($("sw-mm-pairing")) $("sw-mm-pairing").onchange = (e) => setMammotionToggle({ ble_pairing_open: e.target.checked });

  // AI controls
  if ($("sw-ai-triage")) {
    $("sw-ai-triage").onchange = async (e) => {
      const res = await fetch("/api/ai", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ triage_enabled: e.target.checked }),
      });
      if (res.ok) {
        toast("Updated AI obstacle triage toggle");
        await refreshAiStatus();
      } else {
        toast("Failed updating AI toggle");
      }
    };
  }
  if ($("btn-ai-triage-now")) {
    $("btn-ai-triage-now").onclick = async () => {
      toast("Running AI obstacle triage snapshot...");
      const res = await fetch("/api/ai/triage-now", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ apply: false }),
      });
      const d = await res.json();
      if (res.ok && d.ok && d.event) {
        state.selectedAiEventId = d.event.id;
        const img = $("ai-event-preview");
        if (img) {
          img.src = `/api/ai/event.png?id=${encodeURIComponent(d.event.id)}&t=${Date.now()}`;
          img.classList.remove("hidden");
        }
        toast(`AI: ${d.event.verdict} (${Math.round((d.event.confidence || 0) * 100)}%)`);
        await refreshAiStatus();
      } else {
        toast(`AI triage failed: ${d.error || res.status}`);
      }
    };
  }
  if ($("btn-ai-clear-events")) {
    $("btn-ai-clear-events").onclick = async () => {
      const res = await fetch("/api/ai", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ clear_events: true }),
      });
      if (res.ok) {
        state.selectedAiEventId = null;
        if ($("ai-event-preview")) $("ai-event-preview").classList.add("hidden");
        await refreshAiStatus();
        toast("Cleared AI triage events");
      }
    };
  }
  if ($("btn-ai-automap")) {
    $("btn-ai-automap").onclick = async () => {
      toast("Generating BEV semantic auto-map proposal...");
      const res = await fetch("/api/ai/automap/propose", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({}),
      });
      const d = await res.json();
      if (res.ok && d.ok) {
        toast("AI map proposal ready to review");
        await refreshAiStatus();
      } else {
        toast(`Auto-map failed: ${d.error || res.status}`);
      }
    };
  }
  if ($("btn-ai-apply")) {
    $("btn-ai-apply").onclick = async () => {
      const res = await fetch("/api/ai/automap/apply", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({}),
      });
      const d = await res.json();
      if (res.ok && d.ok) {
        toast("Applied AI map proposal");
        await loadInitial();
      } else {
        toast(`Apply failed: ${d.error || res.status}`);
      }
    };
  }
  if ($("btn-ai-discard")) {
    $("btn-ai-discard").onclick = async () => {
      const res = await fetch("/api/ai/automap/discard", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({}),
      });
      if (res.ok) {
        toast("Discarded AI map proposal");
        await refreshAiStatus();
      }
    };
  }

  async function setBladesArmed(armed) {
    const res = await fetch("/api/settings", {
      method: "PUT",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify({ blades_armed: Boolean(armed) }),
    });
    if (res.ok) {
      const d = await res.json();
      updateUIState(d.state);
      toast(armed ? "Blades ARMED (live cutter enabled)" : "Blades disarmed (DRY-RUN)");
    } else {
      toast("Failed updating blades armed state");
    }
  }
  if ($("set-blades-armed")) $("set-blades-armed").onchange = (e) => setBladesArmed(e.target.checked);
  if ($("drive-blades-armed")) $("drive-blades-armed").onchange = (e) => setBladesArmed(e.target.checked);

  // Plan sliders & actions
  $("plan-angle").oninput = (e) => { $("plan-angle-val").textContent = `${e.target.value}°`; };
  $("plan-spacing").oninput = (e) => { $("plan-spacing-val").textContent = `${e.target.value} cm`; };
  $("plan-laps").oninput = (e) => { $("plan-laps-val").textContent = e.target.value; };
  $("btn-compute-plan").onclick = refreshPlan;
  if ($("btn-relocalize")) {
    $("btn-relocalize").onclick = async () => {
      toast("Running ScanContext + 3D NDT relocalization...");
      const res = await fetch("/api/relocalize", { method: "POST" });
      const d = await res.json();
      if (res.ok && d.ok) {
        toast(`NDT ok: err ${(d.xy_err_m || 0).toFixed(3)}m / ${(d.yaw_err_deg || 0).toFixed(2)}° (${(d.elapsed_ms || 0).toFixed(1)}ms)`);
      } else {
        toast(`NDT failed: ${d.error || res.status}`);
      }
    };
  }
  if ($("btn-optimize-edges")) {
    $("btn-optimize-edges").onclick = async () => {
      toast("Analyzing boundary edges...");
      const res = await fetch("/api/map/optimize-edges", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ apply: false }),
      });
      const d = await res.json();
      if (!res.ok || !d.ok) {
        toast(`Edge optimization failed: ${d.error || res.status}`);
        return;
      }
      const before = d.plan_before && d.plan_before.stripes;
      const after = d.plan_after && d.plan_after.stripes;
      const summary = `Stripes ${before ?? "--"} -> ${after ?? "--"}. Apply optimized boundaries?`;
      if (window.confirm(summary)) {
        const applyRes = await fetch("/api/map/optimize-edges", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({ apply: true }),
        });
        if (applyRes.ok) {
          toast("Optimized boundaries applied");
          await loadInitial();
        } else {
          toast("Failed applying edge optimization");
        }
      } else {
        toast(`Preview: ${before ?? "--"} -> ${after ?? "--"} stripes`);
      }
    };
  }
  $("btn-mow-zone").onclick = () => {
    const val = $("plan-zone").value;
    if (val) sendControl({ action: "mow_zone", zone_id: parseInt(val, 10) });
    else sendControl({ action: "start" });
  };
  document.querySelectorAll("[data-cam-src]").forEach((b) => {
    b.onclick = () => {
      state.camSrc = b.dataset.camSrc;
      document.querySelectorAll("[data-cam-src]").forEach((x) => {
        x.classList.toggle("active", x.dataset.camSrc === state.camSrc);
      });
      refreshPlanCamera();
    };
  });
  $("btn-refresh-cam").onclick = refreshPlanCamera;

  // Settings sliders
  $("set-height").oninput = (e) => { $("set-height-val").textContent = `${e.target.value} mm`; };
  $("set-speed").oninput = (e) => { $("set-speed-val").textContent = `${parseFloat(e.target.value).toFixed(2)} m/s`; };
  $("set-spacing").oninput = (e) => { $("set-spacing-val").textContent = `${e.target.value} cm`; };
  $("set-angle").oninput = (e) => { $("set-angle-val").textContent = `${e.target.value}°`; };
  $("set-laps").oninput = (e) => { $("set-laps-val").textContent = e.target.value; };
  $("btn-save-settings").onclick = async () => {
    const body = {
      cutting_height_mm: parseInt($("set-height").value, 10),
      mowing_speed_mps: parseFloat($("set-speed").value),
      path_spacing_cm: parseInt($("set-spacing").value, 10),
      mowing_angle_deg: parseFloat($("set-angle").value),
      border_laps: parseInt($("set-laps").value, 10),
      rain_tactics: $("set-rain-tactics").value,
      animal_friendly_mode: $("set-animal").checked,
      rain_protection: $("set-rain").checked,
      headlights: $("set-lights").checked,
      auto_headlights: $("set-auto-lights") ? $("set-auto-lights").checked : true,
      reverse_safety_mode: $("set-reverse-safety") ? $("set-reverse-safety").checked : true,
      child_protection: $("set-child-protection") ? $("set-child-protection").checked : false,
      blades_armed: $("set-blades-armed") ? $("set-blades-armed").checked : false,
    };
    const res = await fetch("/api/settings", {
      method: "PUT",
      headers: { "Content-Type": "application/json" },
      body: JSON.stringify(body),
    });
    if (res.ok) {
      const d = await res.json();
      updateUIState(d.state);
      toast("Settings saved");
    } else {
      toast("Failed saving settings");
    }
  };

  // Schedule actions & weekday chips
  document.querySelectorAll("#sched-weekdays .day-chip").forEach((chip) => {
    chip.onclick = () => chip.classList.toggle("active");
  });
  $("btn-add-schedule").onclick = async () => {
    const ts = state.mapData.task_schedule || { maxScheduleIndex: 0, scheduleOccupyArray: [], totalScheduleNum: 0 };
    const existingKeys = Object.keys(ts).filter((k) => k.startsWith("subtask"));
    const nextIdx = existingKeys.reduce((m, k) => Math.max(m, (parseInt(k.slice(7), 10) || 0) + 1), 0);
    const days = Array.from(document.querySelectorAll("#sched-weekdays .day-chip.active"))
      .map((c) => parseInt(c.dataset.weekday, 10));
    ts[`subtask${nextIdx}`] = {
      taskId: String(nextIdx + 1),
      taskName: $("sched-name").value || `Task ${nextIdx + 1}`,
      triggerTime: $("sched-time").value || "08:00",
      validFlag: true,
      weekArray: days.length ? days : [1, 2, 3, 4, 5, 6, 7],
      requestCoverageParam: {
        knifeHeight: parseInt($("sched-height").value, 10) || 55,
        speed: parseFloat($("set-speed").value) || 0.4,
        planSwitch: 0,
      },
    };
    ts.totalScheduleNum = existingKeys.length + 1;
    ts.maxScheduleIndex = Math.max(ts.maxScheduleIndex || 0, nextIdx);
    state.mapData.task_schedule = ts;
    await saveSchedules();
  };
  $("btn-add-quiet").onclick = async () => {
    const qh = state.mapData.no_mower_period || { totalNoTaskTimeNum: 0 };
    const existing = Object.keys(qh).filter((k) => k.startsWith("period_"));
    const idx = existing.reduce((m, k) => Math.max(m, (parseInt(k.slice(7), 10) || 0) + 1), 0);
    qh[`period_${idx}`] = {
      start: $("quiet-start").value || "22:00",
      end: $("quiet-end").value || "07:00",
      enabled: true,
    };
    qh.totalNoTaskTimeNum = existing.length + 1;
    state.mapData.no_mower_period = qh;
    await saveSchedules();
  };

  // Drive camera mode & speed presets
  document.querySelectorAll("[data-drive-cam]").forEach((b) => {
    b.onclick = () => {
      state.driveCamMode = b.dataset.driveCam;
      document.querySelectorAll("[data-drive-cam]").forEach((x) => {
        x.classList.toggle("active", x.dataset.driveCam === state.driveCamMode);
      });
      syncDriveCameraLoop();
    };
  });
  document.querySelectorAll("[data-drive-speed]").forEach((b) => {
    b.onclick = () => {
      state.driveSpeedPreset = parseFloat(b.dataset.driveSpeed) || 0.45;
      document.querySelectorAll("[data-drive-speed]").forEach((x) => {
        x.classList.toggle("active", x.dataset.driveSpeed === b.dataset.driveSpeed);
      });
    };
  });

  // Manual D-pad (pointer-captured & fail-safe zero-velocity stop)
  function startDrive(lin, ang, btn, pointerId) {
    clearInterval(state.driveTimer);
    state.driveActivePointer = pointerId;
    if (btn) btn.classList.add("is-pressed");
    const scale = state.driveSpeedPreset / 0.45;
    const effLin = Math.max(-0.45, Math.min(0.65, lin * scale));
    const send = () => sendControl({
      action: "drive",
      linear: effLin,
      angular: ang,
      blades: $("drive-blades").checked,
    });
    send();
    state.driveTimer = setInterval(send, 200);
  }
  function stopDrive(btn, sendZero) {
    if (btn) btn.classList.remove("is-pressed");
    const wasActive = state.driveTimer !== null;
    clearInterval(state.driveTimer);
    state.driveTimer = null;
    state.driveActivePointer = null;
    if (sendZero && wasActive) {
      sendControl({ action: "drive", linear: 0, angular: 0, blades: false });
    }
  }
  document.querySelectorAll(".dpad-btn[data-lin]").forEach((btn) => {
    const lin = parseFloat(btn.dataset.lin);
    const ang = parseFloat(btn.dataset.ang);
    btn.addEventListener("contextmenu", (e) => e.preventDefault());
    btn.addEventListener("pointerdown", (e) => {
      e.preventDefault();
      try { btn.setPointerCapture(e.pointerId); } catch (_) {}
      startDrive(lin, ang, btn, e.pointerId);
    });
    btn.addEventListener("pointerup", () => stopDrive(btn, true));
    btn.addEventListener("pointercancel", () => stopDrive(btn, true));
    btn.addEventListener("lostpointercapture", () => stopDrive(btn, true));
  });
  $("btn-dpad-stop").onclick = () => {
    stopDrive(null, false);
    sendControl({ action: "stop" });
  };

  // Backup export/import
  $("btn-export-backup").onclick = () => {
    window.location.href = "/api/backup/export";
  };
  $("input-import-backup").onchange = async (e) => {
    const file = e.target.files[0];
    if (!file) return;
    const text = await file.text();
    const res = await fetch("/api/backup/import", {
      method: "POST",
      headers: { "Content-Type": "application/json" },
      body: text,
    });
    if (res.ok) {
      toast("Backup restored, reloading...");
      await loadInitial();
    } else {
      toast("Invalid backup bundle");
    }
    e.target.value = "";
  };

  // ================================================================
  // 2D Multi-Touch Pinch-Zoom, Pan, Draw, Measure & Edit Gestures
  // ================================================================
  const pts2d = new Map();
  let gesture2d = null;

  function begin2dGesture(e) {
    const rect = c2d.getBoundingClientRect();
    const sx = e.clientX - rect.left;
    const sy = e.clientY - rect.top;
    if (pts2d.size === 1) {
      gesture2d = {
        type: "single",
        startX: sx,
        startY: sy,
        startCx: state.view2d.cx,
        startCy: state.view2d.cy,
        moved: false,
        pinched: false,
        pointerType: e.pointerType,
      };
      if (state.tool === "edit" && state.editAction === "move" && !e.shiftKey) {
        const hit = findNearestVertex(sx, sy, e.pointerType === "touch");
        if (hit) state.dragVertex = hit;
      }
    } else if (pts2d.size === 2) {
      state.dragVertex = null;
      const arr = Array.from(pts2d.values());
      const midX = (arr[0].x + arr[1].x) * 0.5;
      const midY = (arr[0].y + arr[1].y) * 0.5;
      const dist = Math.max(8, Math.hypot(arr[1].x - arr[0].x, arr[1].y - arr[0].y));
      gesture2d = {
        type: "pinch",
        startDist: dist,
        startScale: state.view2d.scale,
        anchorWorld: screenToWorld(midX, midY),
        pinched: true,
        moved: true,
      };
    }
  }

  c2d.addEventListener("contextmenu", (e) => {
    e.preventDefault();
    if (state.tool !== "edit") return;
    const rect = c2d.getBoundingClientRect();
    deleteVertexHit(findNearestVertex(e.clientX - rect.left, e.clientY - rect.top, false));
  });

  c2d.addEventListener("pointerdown", (e) => {
    if (e.pointerType === "mouse" && e.button !== 0) return;
    e.preventDefault();
    try { c2d.setPointerCapture(e.pointerId); } catch (_) {}
    const rect = c2d.getBoundingClientRect();
    pts2d.set(e.pointerId, { x: e.clientX - rect.left, y: e.clientY - rect.top });
    begin2dGesture(e);
  });

  c2d.addEventListener("pointermove", (e) => {
    const rect = c2d.getBoundingClientRect();
    const sx = e.clientX - rect.left;
    const sy = e.clientY - rect.top;
    if (state.mode === "2d") {
      const w = screenToWorld(sx, sy);
      $("cursor-coords").textContent = `X ${w[0].toFixed(2)} m  Y ${w[1].toFixed(2)} m`;
    }
    if (!pts2d.has(e.pointerId)) return;
    pts2d.set(e.pointerId, { x: sx, y: sy });

    if (pts2d.size === 2 && gesture2d && gesture2d.type === "pinch") {
      const arr = Array.from(pts2d.values());
      const midX = (arr[0].x + arr[1].x) * 0.5;
      const midY = (arr[0].y + arr[1].y) * 0.5;
      const dist = Math.max(8, Math.hypot(arr[1].x - arr[0].x, arr[1].y - arr[0].y));
      const newScale = Math.max(3, Math.min(240, gesture2d.startScale * (dist / gesture2d.startDist)));
      state.view2d.scale = newScale;
      const dpr = canvasDpr();
      const cw = c2d.width / dpr;
      const ch = c2d.height / dpr;
      state.view2d.cx = gesture2d.anchorWorld[0] - (midX - cw * 0.5) / newScale;
      state.view2d.cy = gesture2d.anchorWorld[1] + (midY - ch * 0.5) / newScale;
      draw2d();
      return;
    }

    if (pts2d.size === 1 && gesture2d && gesture2d.type === "single") {
      const moveDist = Math.hypot(sx - gesture2d.startX, sy - gesture2d.startY);
      if (moveDist > 8) gesture2d.moved = true;

      if (state.dragVertex) {
        const w = screenToWorld(sx, sy);
        const el = state.mapData[state.dragVertex.group][state.dragVertex.key];
        el.points[state.dragVertex.idx * 2] = w[0];
        el.points[state.dragVertex.idx * 2 + 1] = w[1];
        markDirty(state.dragVertex.group);
        draw2d();
      } else if (gesture2d.moved) {
        state.view2d.cx = gesture2d.startCx - (sx - gesture2d.startX) / state.view2d.scale;
        state.view2d.cy = gesture2d.startCy + (sy - gesture2d.startY) / state.view2d.scale;
        draw2d();
      }
    }
  });

  function end2dPointer(e) {
    if (!pts2d.has(e.pointerId)) return;
    const endPt = pts2d.get(e.pointerId);
    pts2d.delete(e.pointerId);
    const wasPinch = gesture2d && gesture2d.pinched;
    const wasMoved = gesture2d && gesture2d.moved;
    const isTouch = e.pointerType === "touch";

    if (state.dragVertex) {
      state.dragVertex = null;
      gesture2d = null;
      return;
    }

    if (pts2d.size === 1) {
      // Smoothly re-anchor single remaining finger so map never jumps
      const rem = Array.from(pts2d.values())[0];
      gesture2d = {
        type: "single",
        startX: rem.x,
        startY: rem.y,
        startCx: state.view2d.cx,
        startCy: state.view2d.cy,
        moved: true,
        pinched: true,
        pointerType: e.pointerType,
      };
      return;
    }

    gesture2d = null;
    if (pts2d.size === 0 && !wasPinch && !wasMoved && endPt) {
      const sx = endPt.x;
      const sy = endPt.y;
      const w = screenToWorld(sx, sy);
      if (state.tool === "measure") {
        if (state.measurePts.length >= 2) state.measurePts = [];
        state.measurePts.push(w);
        if (state.measurePts.length === 2) {
          const d = Math.hypot(
            state.measurePts[1][0] - state.measurePts[0][0],
            state.measurePts[1][1] - state.measurePts[0][1]
          );
          $("measure-readout").textContent = `Dist: ${d.toFixed(2)} m`;
          $("measure-readout").classList.remove("hidden");
        }
        updateMobileToolBanner();
        draw2d();
      } else if (state.tool === "edit") {
        if (e.shiftKey || state.editAction === "add") {
          tryInsertVertexOnEdge(sx, sy, isTouch);
        } else if (state.editAction === "del") {
          deleteVertexHit(findNearestVertex(sx, sy, isTouch));
        }
      } else if (state.tool.startsWith("draw-")) {
        state.drawPts.push(w);
        updateDrawInfo();
        draw2d();
      }
    }
  }
  c2d.addEventListener("pointerup", end2dPointer);
  c2d.addEventListener("pointercancel", end2dPointer);

  c2d.addEventListener("wheel", (e) => {
    e.preventDefault();
    const rect = c2d.getBoundingClientRect();
    const sx = e.clientX - rect.left;
    const sy = e.clientY - rect.top;
    const before = screenToWorld(sx, sy);
    const factor = e.deltaY < 0 ? 1.15 : 0.87;
    state.view2d.scale = Math.max(3, Math.min(240, state.view2d.scale * factor));
    const after = screenToWorld(sx, sy);
    state.view2d.cx += before[0] - after[0];
    state.view2d.cy += before[1] - after[1];
    draw2d();
  }, { passive: false });

  // ================================================================
  // 3D Multi-Touch Orbit, Pinch-Zoom & Pan Gestures
  // ================================================================
  const pts3d = new Map();
  let gesture3d = null;

  c3d.addEventListener("pointerdown", (e) => {
    e.preventDefault();
    try { c3d.setPointerCapture(e.pointerId); } catch (_) {}
    pts3d.set(e.pointerId, { x: e.clientX, y: e.clientY });
    if (pts3d.size === 1) {
      gesture3d = { type: "orbit", x: e.clientX, y: e.clientY };
    } else if (pts3d.size === 2) {
      const arr = Array.from(pts3d.values());
      gesture3d = {
        type: "pinch",
        startDist: Math.max(8, Math.hypot(arr[1].x - arr[0].x, arr[1].y - arr[0].y)),
        startZoom: state.view3d.zoom,
        midX: (arr[0].x + arr[1].x) * 0.5,
        midY: (arr[0].y + arr[1].y) * 0.5,
        startPanX: state.view3d.panX,
        startPanY: state.view3d.panY,
      };
    }
  });

  c3d.addEventListener("pointermove", (e) => {
    if (!pts3d.has(e.pointerId)) return;
    pts3d.set(e.pointerId, { x: e.clientX, y: e.clientY });
    if (pts3d.size === 2 && gesture3d && gesture3d.type === "pinch") {
      const arr = Array.from(pts3d.values());
      const dist = Math.max(8, Math.hypot(arr[1].x - arr[0].x, arr[1].y - arr[0].y));
      const midX = (arr[0].x + arr[1].x) * 0.5;
      const midY = (arr[0].y + arr[1].y) * 0.5;
      state.view3d.zoom = Math.max(0.25, Math.min(6.0, gesture3d.startZoom * (dist / gesture3d.startDist)));
      state.view3d.panX = gesture3d.startPanX + (midX - gesture3d.midX);
      state.view3d.panY = gesture3d.startPanY + (midY - gesture3d.midY);
      draw3d();
    } else if (pts3d.size === 1 && gesture3d && gesture3d.type === "orbit") {
      state.view3d.yaw -= (e.clientX - gesture3d.x) * 0.008;
      state.view3d.pitch = Math.max(-0.2, Math.min(1.45, state.view3d.pitch + (e.clientY - gesture3d.y) * 0.008));
      gesture3d.x = e.clientX;
      gesture3d.y = e.clientY;
      draw3d();
    }
  });

  function end3dPointer(e) {
    pts3d.delete(e.pointerId);
    if (pts3d.size === 1) {
      const rem = Array.from(pts3d.values())[0];
      gesture3d = { type: "orbit", x: rem.x, y: rem.y };
    } else if (pts3d.size === 0) {
      gesture3d = null;
    }
  }
  c3d.addEventListener("pointerup", end3dPointer);
  c3d.addEventListener("pointercancel", end3dPointer);

  c3d.addEventListener("wheel", (e) => {
    e.preventDefault();
    const factor = e.deltaY < 0 ? 1.14 : 0.88;
    state.view3d.zoom = Math.max(0.25, Math.min(6.0, state.view3d.zoom * factor));
    draw3d();
  }, { passive: false });

  resizeCanvases();
  loadInitial();
})();
