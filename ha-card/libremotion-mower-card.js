/* libreMotion Mähroboter - Custom Lovelace Card
 * Self-contained ES module using only Home Assistant APIs (hass.callService,
 * hass.callWS, and authenticated /api/camera_proxy entity_picture URLs).
 */

const CARD_VERSION = "2026.12.31-1";
const TILE_SIZE = 256;

const ENT = {
  lawnMower: "lawn_mower.mahroboter",
  tracker: "device_tracker.mahroboter",
  battery: "sensor.libremotion_battery",
  voltage: "sensor.libremotion_battery_voltage",
  bladeRpm: "sensor.libremotion_blade_rpm",
  speed: "sensor.libremotion_ground_speed",
  progress: "sensor.libremotion_mowing_progress",
  lawnArea: "sensor.libremotion_total_mapped_lawn_area",
  zoneCount: "sensor.libremotion_active_zone_count",
  lidarPts: "sensor.libremotion_lidar_map_points",
  poseX: "sensor.libremotion_pose_x",
  poseY: "sensor.libremotion_pose_y",
  yaw: "sensor.libremotion_heading_yaw",
  errorCode: "sensor.libremotion_last_error_code",
  locConf: "sensor.libremotion_localization_confidence",
  cte: "sensor.libremotion_cross_track_error",
  nearestObs: "sensor.libremotion_nearest_obstacle",
  gpsLat: "sensor.libremotion_gps_latitude",
  gpsLon: "sensor.libremotion_gps_longitude",
  rssi: "sensor.libremotion_wi_fi_signal",
  state: "sensor.libremotion_mower_state",
  activeZone: "sensor.libremotion_active_zone_name",
  navPhase: "sensor.libremotion_navigation_phase",
  errorMsg: "sensor.libremotion_last_error_message",
  bridgeStatus: "sensor.libremotion_mammotion_bridge_status",
  aiVerdict: "sensor.libremotion_ai_last_verdict",
  docked: "binary_sensor.libremotion_docked",
  charging: "binary_sensor.libremotion_charging",
  mowing: "binary_sensor.libremotion_mowing_active",
  rainActive: "binary_sensor.libremotion_rain_protection_active",
  errorPresent: "binary_sensor.libremotion_error_present",
  camReady: "binary_sensor.libremotion_camera_ready",
  bumper: "binary_sensor.libremotion_bumper_active",
  lifted: "binary_sensor.libremotion_lifted",
  btnStart: "button.libremotion_start_mowing",
  btnPause: "button.libremotion_pause",
  btnStop: "button.libremotion_stop",
  btnDock: "button.libremotion_return_to_dock",
  btnResume: "button.libremotion_resume_interrupted_task",
  btnReloc: "button.libremotion_relocalize_lidar_ndt",
  btnAiNow: "button.libremotion_run_ai_obstacle_check",
  numHeight: "number.libremotion_cutting_height",
  numSpeed: "number.libremotion_mowing_speed",
  numSpacing: "number.libremotion_path_spacing",
  numAngle: "number.libremotion_mowing_angle",
  numBorder: "number.libremotion_border_laps",
  selZone: "select.libremotion_target_zone",
  selRain: "select.libremotion_rain_tactics",
  swAnimal: "switch.libremotion_animal_friendly_mode",
  swRain: "switch.libremotion_rain_protection",
  swLights: "switch.libremotion_headlights",
  swBlades: "switch.libremotion_blades_armed_live_cutter",
  swReverse: "switch.libremotion_reverse_safety_mode",
  swChild: "switch.libremotion_child_protection",
  swCloud: "switch.libremotion_mammotion_cloud_bridge",
  swBle: "switch.libremotion_mammotion_ble_bridge",
  swPair: "switch.libremotion_mammotion_ble_pairing_window",
  swAi: "switch.libremotion_ai_obstacle_triage",
  camFront: "camera.libremotion_front_camera",
  camMap: "camera.libremotion_live_garden_map",
};

const STATE_LABELS = {
  docked: "In der Ladestation",
  mowing: "Mäht gerade",
  returning: "Auf dem Rückweg",
  paused: "Pausiert",
  idle: "Bereit",
  manual: "Manuelle Fahrt",
  error: "Fehler",
  charging: "Lädt",
};

const WEEKDAYS = [
  { id: 1, label: "Mo" },
  { id: 2, label: "Di" },
  { id: 3, label: "Mi" },
  { id: 4, label: "Do" },
  { id: 5, label: "Fr" },
  { id: 6, label: "Sa" },
  { id: 0, label: "So" },
];

function esc(v) {
  return String(v ?? "")
    .replace(/&/g, "&amp;")
    .replace(/</g, "&lt;")
    .replace(/>/g, "&gt;")
    .replace(/"/g, "&quot;");
}

function metersPerDeg(latDeg) {
  const rad = (latDeg * Math.PI) / 180;
  return {
    lat: 111132.92 - 559.82 * Math.cos(2 * rad),
    lon: Math.max(1.0, 111412.84 * Math.cos(rad)),
  };
}

function localToLatLon(x, y, anchor, dock) {
  const dx = x - (dock?.x || 0);
  const dy = y - (dock?.y || 0);
  const h = ((anchor?.heading_deg ?? 105) * Math.PI) / 180;
  const sinH = Math.sin(h);
  const cosH = Math.cos(h);
  const east = dx * sinH - dy * cosH;
  const north = dx * cosH + dy * sinH;
  const m = metersPerDeg(anchor?.lat ?? 49.4915191);
  return {
    lat: (anchor?.lat ?? 49.4915191) + north / m.lat,
    lon: (anchor?.lon ?? 10.9288731) + east / m.lon,
  };
}

function latLonToLocal(lat, lon, anchor, dock) {
  const m = metersPerDeg(anchor?.lat ?? 49.4915191);
  const north = (lat - (anchor?.lat ?? 49.4915191)) * m.lat;
  const east = (lon - (anchor?.lon ?? 10.9288731)) * m.lon;
  const h = ((anchor?.heading_deg ?? 105) * Math.PI) / 180;
  const sinH = Math.sin(h);
  const cosH = Math.cos(h);
  return [
    (dock?.x || 0) + east * sinH + north * cosH,
    (dock?.y || 0) - east * cosH + north * sinH,
  ];
}

function latLonToWorldPx(lat, lon, zoom) {
  const scale = TILE_SIZE * Math.pow(2, zoom);
  const clamped = Math.max(-85.0511, Math.min(85.0511, lat));
  const sinLat = Math.sin((clamped * Math.PI) / 180);
  const x = ((lon + 180) / 360) * scale;
  const y = (0.5 - Math.log((1 + sinLat) / (1 - sinLat)) / (4 * Math.PI)) * scale;
  return { x, y };
}

function worldPxToLatLon(wx, wy, zoom) {
  const scale = TILE_SIZE * Math.pow(2, zoom);
  const lon = (wx / scale) * 360 - 180;
  const n = Math.PI - (2 * Math.PI * wy) / scale;
  const lat = (180 / Math.PI) * Math.atan(0.5 * (Math.exp(n) - Math.exp(-n)));
  return { lat, lon };
}

class LibreMotionMowerCard extends HTMLElement {
  constructor() {
    super();
    this.attachShadow({ mode: "open" });
    this._hass = null;
    this._config = { title: "Mähroboter", default_tab: "karte", basemap: "satellite" };
    this._tab = "karte";
    this._basemap = "satellite";
    this._full = null;
    this._previewStripes = null;
    this._previewStats = null;
    this._lastFetchMs = 0;
    this._fetching = false;
    this._toast = null;
    this._toastTimer = null;
    this._refreshTimer = null;
    this._camTimer = null;
    this._camNonce = Date.now();
    this._camSource = "front";
    this._camStream = false;
    this._camAuto = true;
    this._tileCache = new Map();
    this._view = { centerLat: 49.4915191, centerLon: 10.9288731, zoom: 20, fitted: false };
    this._drag = null;
    this._editorLayer = "zones";
    this._editorMode = "view";
    this._editorDraftPts = [];
    this._editorSelectedIdx = 0;
    this._editorZoneA = 1;
    this._editorZoneB = 2;
    this._editorRawJson = "";
    this._anchorDraft = { lat: 49.4915191, lon: 10.9288731, heading_deg: 105.0 };
    this._schedulesDraft = [];
    this._quietDraft = [];
    this._driveSpeed = 0.28;
    this._driveAngular = 0.75;
    this._driveBlades = false;
    this._driveInterval = null;
    this._driveVec = null;
    this._mounted = false;
    this._lastUiSig = "";
    this._onWindowBlur = () => this._stopDrive();
  }

  static getStubConfig() {
    return { title: "Mähroboter", default_tab: "karte", basemap: "satellite" };
  }

  setConfig(config) {
    this._config = {
      title: config?.title || "Mähroboter",
      default_tab: config?.default_tab || "karte",
      basemap: config?.basemap || "satellite",
    };
    this._tab = this._config.default_tab;
    this._basemap = this._config.basemap;
    if (this._mounted) this._renderShell();
  }

  getCardSize() {
    return 10;
  }

  connectedCallback() {
    this._mounted = true;
    this._renderShell();
    this._fetchFullState(true);
    this._refreshTimer = setInterval(() => {
      if (!document.hidden) this._fetchFullState(false);
    }, 4000);
    this._camTimer = setInterval(() => {
      if (!document.hidden && this._camAuto && !this._camStream && (this._tab === "kamera" || this._tab === "manuell")) {
        this._camNonce = Date.now();
        this._updateCameraImg();
      }
    }, 2000);
    window.addEventListener("blur", this._onWindowBlur);
    window.addEventListener("pointerup", this._onWindowBlur);
  }

  disconnectedCallback() {
    this._mounted = false;
    this._stopDrive();
    clearInterval(this._refreshTimer);
    clearInterval(this._camTimer);
    clearTimeout(this._toastTimer);
    window.removeEventListener("blur", this._onWindowBlur);
    window.removeEventListener("pointerup", this._onWindowBlur);
  }

  set hass(hass) {
    const first = !this._hass;
    this._hass = hass;
    if (!this._mounted) return;
    if (first) {
      this._fetchFullState(true);
    }
    const sig = this._uiSignature();
    if (sig !== this._lastUiSig) {
      this._lastUiSig = sig;
      this._updateDynamicUi();
    }
    if (this._tab === "karte" || this._tab === "editor") {
      this._drawMap();
    }
  }

  _st(entityId) {
    return this._hass?.states?.[entityId];
  }

  _val(entityId, fallback = "—") {
    const s = this._st(entityId)?.state;
    return s && s !== "unknown" && s !== "unavailable" ? s : fallback;
  }

  _num(entityId, fallback = null) {
    const v = parseFloat(this._st(entityId)?.state);
    return Number.isFinite(v) ? v : fallback;
  }

  _isOn(entityId) {
    return this._st(entityId)?.state === "on";
  }

  _uiSignature() {
    const keys = [
      ENT.state, ENT.battery, ENT.progress, ENT.activeZone, ENT.navPhase,
      ENT.errorPresent, ENT.errorMsg, ENT.locConf, ENT.rssi, ENT.camReady,
      ENT.bumper, ENT.lifted, ENT.bladeRpm, ENT.speed, ENT.gpsLat, ENT.gpsLon,
      ENT.numHeight, ENT.numSpeed, ENT.numSpacing, ENT.numAngle, ENT.numBorder,
      ENT.selZone, ENT.selRain, ENT.swAnimal, ENT.swRain, ENT.swLights,
      ENT.swBlades, ENT.swReverse, ENT.swChild, ENT.swCloud, ENT.swBle,
      ENT.swPair, ENT.swAi, ENT.aiVerdict, ENT.bridgeStatus,
    ];
    return keys.map((k) => this._st(k)?.state ?? "").join("|");
  }

  _showToast(msg, isError = false) {
    this._toast = { msg, isError };
    const el = this.shadowRoot?.getElementById("lm-toast");
    if (el) {
      el.textContent = msg;
      el.className = isError ? "toast err show" : "toast show";
    }
    clearTimeout(this._toastTimer);
    this._toastTimer = setTimeout(() => {
      if (el) el.className = "toast";
    }, 3200);
  }

  async _callSvc(domain, service, data = {}) {
    if (!this._hass) return;
    try {
      await this._hass.callService(domain, service, data);
    } catch (e) {
      this._showToast(`Fehler: ${e?.message || e}`, true);
    }
  }

  async _callEsp(service, data = {}, expectResponse = false) {
    if (!this._hass) return null;
    try {
      if (expectResponse) {
        const res = await this._hass.callWS({
          type: "call_service",
          domain: "esphome",
          service,
          service_data: data,
          return_response: true,
        });
        return res?.response ?? res;
      }
      await this._hass.callService("esphome", service, data);
      return { ok: true };
    } catch (e) {
      this._showToast(`ESPHome-Fehler (${service}): ${e?.message || e}`, true);
      return null;
    }
  }

  async _fetchFullState(force = false) {
    if (!this._hass || this._fetching) return;
    if (!force && Date.now() - this._lastFetchMs < 2500) return;
    this._fetching = true;
    try {
      const data = await this._callEsp("libremotion_get_full_state", {}, true);
      if (data && typeof data === "object" && data.gps_anchor) {
        const prevAnchor = this._full?.gps_anchor;
        this._full = data;
        this._lastFetchMs = Date.now();
        if (!prevAnchor || force) {
          this._anchorDraft = {
            lat: Number(data.gps_anchor.lat) || 49.4915191,
            lon: Number(data.gps_anchor.lon) || 10.9288731,
            heading_deg: Number(data.gps_anchor.heading_deg) || 105.0,
          };
          this._syncScheduleDraftsFromFull();
          this._syncEditorRawJson();
        }
        if (!this._view.fitted) {
          this._fitMap();
        }
        this._updateDynamicUi();
        this._drawMap();
      }
    } finally {
      this._fetching = false;
    }
  }

  _syncScheduleDraftsFromFull() {
    const subs = [];
    const rawSubs = this._full?.schedules || {};
    for (const [k, v] of Object.entries(rawSubs)) {
      if (k.startsWith("subtask") && v && typeof v === "object") {
        subs.push({
          key: k,
          validFlag: Boolean(v.validFlag) && (typeof v.requestCoverageParam?.planSwitch === "number" ? v.requestCoverageParam.planSwitch === 0 : true),
          triggerTime: v.triggerTime || "08:00",
          weekArray: Array.isArray(v.weekArray) ? v.weekArray.map(Number) : [1, 3, 5],
          knifeHeight: Number(v.requestCoverageParam?.knifeHeight ?? 55),
          speed: Number(v.requestCoverageParam?.speed ?? 0.4),
        });
      }
    }
    subs.sort((a, b) => a.key.localeCompare(b.key));
    this._schedulesDraft = subs;

    const quiet = [];
    const rawQ = this._full?.quiet_hours || {};
    for (const [k, v] of Object.entries(rawQ)) {
      if (v && typeof v === "object" && ("start" in v || "end" in v)) {
        quiet.push({
          key: k,
          enabled: v.enabled !== false,
          start: v.start || "22:00",
          end: v.end || "07:00",
        });
      }
    }
    quiet.sort((a, b) => a.key.localeCompare(b.key));
    this._quietDraft = quiet;
  }

  _layerObjectForSave(layer) {
    if (!this._full) return {};
    if (layer === "zones") {
      const obj = { version: "1.0", num: (this._full.zones || []).length };
      (this._full.zones || []).forEach((z, i) => {
        obj[`element_${i}`] = {
          id: z.id ?? i + 1,
          points: (z.points || []).flat(),
        };
      });
      return obj;
    }
    if (layer === "no_go_zones" || layer === "virtual_walls") {
      const list = layer === "no_go_zones" ? (this._full.nogo_zones || []).filter((e) => e.belong_to !== -99) : this._full.virtual_walls || [];
      const obj = { version: "1.0", num: list.length };
      list.forEach((el, i) => {
        obj[`element_${i}`] = {
          id: el.id ?? i + 1,
          belong_to: el.belong_to ?? -1,
          points: (el.points || []).flat(),
        };
      });
      return obj;
    }
    if (layer === "connect_road") {
      const roads = this._full.connect_roads || [];
      const obj = { connect_roads_num: roads.length, origin_connect_roads_num: roads.length };
      roads.forEach((r, i) => {
        obj[`connected_road${i}`] = {
          id_pair1: r.zone_a ?? 1,
          id_pair2: r.zone_b ?? 2,
          points: (r.points || []).flat(),
        };
      });
      return obj;
    }
    if (layer === "charger_pose") {
      return { charge_pos_0: this._full.charger_pose || { x: 0, y: 0, yaw: 0 } };
    }
    return {};
  }

  _syncEditorRawJson() {
    this._editorRawJson = JSON.stringify(this._layerObjectForSave(this._editorLayer), null, 2);
    const ta = this.shadowRoot?.getElementById("ed-json");
    if (ta) ta.value = this._editorRawJson;
  }

  _fitMap() {
    const anchor = this._full?.gps_anchor || this._anchorDraft;
    const dock = this._full?.charger_pose || { x: 0, y: 0 };
    const lls = [];
    for (const z of this._full?.zones || []) {
      for (const p of z.points || []) lls.push(localToLatLon(p[0], p[1], anchor, dock));
    }
    if (!lls.length) {
      this._view.centerLat = anchor.lat;
      this._view.centerLon = anchor.lon;
      this._view.zoom = 20;
      this._view.fitted = true;
      return;
    }
    let minLat = 90, maxLat = -90, minLon = 180, maxLon = -180;
    for (const ll of lls) {
      if (ll.lat < minLat) minLat = ll.lat;
      if (ll.lat > maxLat) maxLat = ll.lat;
      if (ll.lon < minLon) minLon = ll.lon;
      if (ll.lon > maxLon) maxLon = ll.lon;
    }
    this._view.centerLat = (minLat + maxLat) / 2;
    this._view.centerLon = (minLon + maxLon) / 2;
    const canvas = this.shadowRoot?.getElementById(this._tab === "editor" ? "ed-canvas" : "map-canvas");
    const cw = Math.max(320, canvas?.clientWidth || 720);
    const ch = Math.max(260, canvas?.clientHeight || 440);
    let best = 20;
    for (let z = 21; z >= 15; z--) {
      const a = latLonToWorldPx(maxLat, minLon, z);
      const b = latLonToWorldPx(minLat, maxLon, z);
      if (Math.abs(b.x - a.x) < cw * 0.8 && Math.abs(b.y - a.y) < ch * 0.8) {
        best = z;
        break;
      }
    }
    this._view.zoom = best;
    this._view.fitted = true;
  }

  _cameraUrl(entityId, stream = false) {
    const pic = this._st(entityId)?.attributes?.entity_picture;
    if (!pic) return "";
    if (stream) {
      return pic.replace("/api/camera_proxy/", "/api/camera_proxy_stream/");
    }
    const sep = pic.includes("?") ? "&" : "?";
    return `${pic}${sep}_t=${this._camNonce}`;
  }

  _updateCameraImg() {
    const targetEnt = this._camSource === "map" ? ENT.camMap : ENT.camFront;
    const img1 = this.shadowRoot?.getElementById("cam-main-img");
    if (img1) {
      const url = this._cameraUrl(targetEnt, this._camStream);
      if (url && img1.getAttribute("data-src") !== url) {
        img1.setAttribute("data-src", url);
        img1.src = url;
      }
    }
    const img2 = this.shadowRoot?.getElementById("man-cam-img");
    if (img2) {
      const url2 = this._cameraUrl(ENT.camFront, false);
      if (url2 && img2.getAttribute("data-src") !== url2) {
        img2.setAttribute("data-src", url2);
        img2.src = url2;
      }
    }
  }

  _getTile(provider, z, x, y) {
    const maxTile = Math.pow(2, z);
    if (x < 0 || y < 0 || x >= maxTile || y >= maxTile) return null;
    const key = `${provider}/${z}/${x}/${y}`;
    if (this._tileCache.has(key)) return this._tileCache.get(key);
    const url =
      provider === "osm"
        ? `https://tile.openstreetmap.org/${z}/${x}/${y}.png`
        : `https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/${z}/${y}/${x}`;
    const img = new Image();
    img.crossOrigin = "anonymous";
    const entry = { img, loaded: false, failed: false };
    img.onload = () => {
      entry.loaded = true;
      this._drawMap();
    };
    img.onerror = () => {
      entry.failed = true;
    };
    img.src = url;
    this._tileCache.set(key, entry);
    if (this._tileCache.size > 200) {
      const firstKey = this._tileCache.keys().next().value;
      this._tileCache.delete(firstKey);
    }
    return entry;
  }

  _projectToCanvas(lat, lon, w, h) {
    const z = this._view.zoom;
    const c = latLonToWorldPx(this._view.centerLat, this._view.centerLon, z);
    const p = latLonToWorldPx(lat, lon, z);
    return { x: w / 2 + (p.x - c.x), y: h / 2 + (p.y - c.y) };
  }

  _canvasToLatLon(px, py, w, h) {
    const z = this._view.zoom;
    const c = latLonToWorldPx(this._view.centerLat, this._view.centerLon, z);
    return worldPxToLatLon(c.x + (px - w / 2), c.y + (py - h / 2), z);
  }

  _drawMap() {
    const isEditor = this._tab === "editor";
    const canvas = this.shadowRoot?.getElementById(isEditor ? "ed-canvas" : "map-canvas");
    if (!canvas) return;
    const dpr = Math.min(window.devicePixelRatio || 1, 2);
    const rect = canvas.getBoundingClientRect();
    if (rect.width < 20 || rect.height < 20) return;
    const tw = Math.round(rect.width * dpr);
    const th = Math.round(rect.height * dpr);
    if (canvas.width !== tw || canvas.height !== th) {
      canvas.width = tw;
      canvas.height = th;
    }
    const ctx = canvas.getContext("2d");
    const w = rect.width;
    const h = rect.height;
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

    // Background + basemap tiles.
    ctx.fillStyle = "#101815";
    ctx.fillRect(0, 0, w, h);

    const anchor = isEditor ? this._anchorDraft : (this._full?.gps_anchor || this._anchorDraft);
    const dock = this._full?.charger_pose || { x: 0, y: 0, yaw: 0 };

    if (this._basemap === "osm" || this._basemap === "satellite") {
      const tileZ = Math.min(19, Math.max(15, Math.round(this._view.zoom)));
      const scaleDiff = Math.pow(2, this._view.zoom - tileZ);
      const centerWorld = latLonToWorldPx(this._view.centerLat, this._view.centerLon, tileZ);
      const pxPerTile = TILE_SIZE * scaleDiff;
      const halfTilesX = Math.ceil(w / (2 * pxPerTile)) + 1;
      const halfTilesY = Math.ceil(h / (2 * pxPerTile)) + 1;
      const cxIdx = Math.floor(centerWorld.x / TILE_SIZE);
      const cyIdx = Math.floor(centerWorld.y / TILE_SIZE);
      for (let ty = cyIdx - halfTilesY; ty <= cyIdx + halfTilesY; ty++) {
        for (let tx = cxIdx - halfTilesX; tx <= cxIdx + halfTilesX; tx++) {
          const entry = this._getTile(this._basemap, tileZ, tx, ty);
          if (entry?.loaded) {
            const dx = w / 2 + (tx * TILE_SIZE - centerWorld.x) * scaleDiff;
            const dy = h / 2 + (ty * TILE_SIZE - centerWorld.y) * scaleDiff;
            ctx.drawImage(entry.img, dx, dy, pxPerTile + 0.6, pxPerTile + 0.6);
          }
        }
      }
      ctx.fillStyle = this._basemap === "osm" ? "rgba(12, 20, 16, 0.16)" : "rgba(0, 0, 0, 0.18)";
      ctx.fillRect(0, 0, w, h);
    } else {
      // Crisp 1m local metric grid.
      ctx.strokeStyle = "rgba(120, 175, 140, 0.14)";
      ctx.lineWidth = 1;
      for (let gx = -40; gx <= 40; gx += 2) {
        const a = localToLatLon(gx, -40, anchor, dock);
        const b = localToLatLon(gx, 40, anchor, dock);
        const pa = this._projectToCanvas(a.lat, a.lon, w, h);
        const pb = this._projectToCanvas(b.lat, b.lon, w, h);
        ctx.beginPath();
        ctx.moveTo(pa.x, pa.y);
        ctx.lineTo(pb.x, pb.y);
        ctx.stroke();
      }
      for (let gy = -40; gy <= 40; gy += 2) {
        const a = localToLatLon(-40, gy, anchor, dock);
        const b = localToLatLon(40, gy, anchor, dock);
        const pa = this._projectToCanvas(a.lat, a.lon, w, h);
        const pb = this._projectToCanvas(b.lat, b.lon, w, h);
        ctx.beginPath();
        ctx.moveTo(pa.x, pa.y);
        ctx.lineTo(pb.x, pb.y);
        ctx.stroke();
      }
    }

    const ptLocal = (lx, ly) => {
      const ll = localToLatLon(lx, ly, anchor, dock);
      return this._projectToCanvas(ll.lat, ll.lon, w, h);
    };

    // Zones.
    const activeTarget = this._val(ENT.selZone, "All Zones");
    for (const z of this._full?.zones || []) {
      const pts = z.points || [];
      if (pts.length < 3) continue;
      ctx.beginPath();
      pts.forEach((p, idx) => {
        const cp = ptLocal(p[0], p[1]);
        if (idx === 0) ctx.moveTo(cp.x, cp.y);
        else ctx.lineTo(cp.x, cp.y);
      });
      ctx.closePath();
      const selected = activeTarget === z.name || activeTarget === `Zone ${z.id}`;
      ctx.fillStyle = selected ? "rgba(74, 222, 128, 0.42)" : "rgba(34, 197, 94, 0.28)";
      ctx.fill();
      ctx.lineWidth = selected ? 2.8 : 2;
      ctx.strokeStyle = selected ? "#bbf7d0" : "#4ade80";
      ctx.stroke();

      // Zone centroid label.
      let sx = 0, sy = 0;
      for (const p of pts) {
        const cp = ptLocal(p[0], p[1]);
        sx += cp.x;
        sy += cp.y;
      }
      const cx = sx / pts.length;
      const cy = sy / pts.length;
      const lbl = `${z.name} (${z.area_m2 ?? "?"} m²)`;
      ctx.font = "600 12px system-ui, -apple-system, sans-serif";
      const tw2 = ctx.measureText(lbl).width;
      ctx.fillStyle = "rgba(0,0,0,0.62)";
      ctx.fillRect(cx - tw2 / 2 - 5, cy - 10, tw2 + 10, 20);
      ctx.fillStyle = "#ecfdf5";
      ctx.textAlign = "center";
      ctx.textBaseline = "middle";
      ctx.fillText(lbl, cx, cy);
    }

    // No-go zones.
    for (const ng of this._full?.nogo_zones || []) {
      const pts = ng.points || [];
      if (pts.length < 3) continue;
      ctx.beginPath();
      pts.forEach((p, idx) => {
        const cp = ptLocal(p[0], p[1]);
        if (idx === 0) ctx.moveTo(cp.x, cp.y);
        else ctx.lineTo(cp.x, cp.y);
      });
      ctx.closePath();
      ctx.fillStyle = "rgba(239, 68, 68, 0.34)";
      ctx.fill();
      ctx.strokeStyle = "#f87171";
      ctx.lineWidth = 1.6;
      ctx.stroke();
    }

    // Virtual walls.
    ctx.strokeStyle = "#fb923c";
    ctx.lineWidth = 2.6;
    ctx.setLineDash([6, 4]);
    for (const wl of this._full?.virtual_walls || []) {
      const pts = wl.points || [];
      if (pts.length < 2) continue;
      ctx.beginPath();
      pts.forEach((p, idx) => {
        const cp = ptLocal(p[0], p[1]);
        if (idx === 0) ctx.moveTo(cp.x, cp.y);
        else ctx.lineTo(cp.x, cp.y);
      });
      ctx.stroke();
    }
    ctx.setLineDash([]);

    // Connect roads.
    ctx.strokeStyle = "#38bdf8";
    ctx.lineWidth = 2.5;
    for (const rd of this._full?.connect_roads || []) {
      const pts = rd.points || [];
      if (pts.length < 2) continue;
      ctx.beginPath();
      pts.forEach((p, idx) => {
        const cp = ptLocal(p[0], p[1]);
        if (idx === 0) ctx.moveTo(cp.x, cp.y);
        else ctx.lineTo(cp.x, cp.y);
      });
      ctx.stroke();
    }

    // Plan stripes (or preview stripes in editor).
    const stripes = (isEditor && this._previewStripes) ? this._previewStripes : (this._full?.plan_stripes || []);
    ctx.strokeStyle = isEditor && this._previewStripes ? "rgba(250, 204, 21, 0.85)" : "rgba(255, 255, 255, 0.45)";
    ctx.lineWidth = 1;
    for (const seg of stripes) {
      if (!Array.isArray(seg) || seg.length < 2) continue;
      const a = ptLocal(seg[0][0], seg[0][1]);
      const b = ptLocal(seg[1][0], seg[1][1]);
      ctx.beginPath();
      ctx.moveTo(a.x, a.y);
      ctx.lineTo(b.x, b.y);
      ctx.stroke();
    }

    // Completed trail.
    const trail = this._full?.trail || [];
    if (trail.length > 1) {
      ctx.strokeStyle = "#34d399";
      ctx.lineWidth = 2;
      ctx.beginPath();
      trail.forEach((p, idx) => {
        const cp = ptLocal(p[0], p[1]);
        if (idx === 0) ctx.moveTo(cp.x, cp.y);
        else ctx.lineTo(cp.x, cp.y);
      });
      ctx.stroke();
    }

    // Draft polygon/polyline in editor.
    if (isEditor && this._editorDraftPts.length > 0) {
      ctx.strokeStyle = "#fde047";
      ctx.fillStyle = "rgba(253, 224, 71, 0.22)";
      ctx.lineWidth = 2.4;
      ctx.beginPath();
      this._editorDraftPts.forEach((p, i) => {
        const cp = ptLocal(p[0], p[1]);
        if (i === 0) ctx.moveTo(cp.x, cp.y);
        else ctx.lineTo(cp.x, cp.y);
      });
      if ((this._editorLayer === "zones" || this._editorLayer === "no_go_zones") && this._editorDraftPts.length >= 3) {
        ctx.closePath();
        ctx.fill();
      }
      ctx.stroke();
      for (const p of this._editorDraftPts) {
        const cp = ptLocal(p[0], p[1]);
        ctx.fillStyle = "#facc15";
        ctx.beginPath();
        ctx.arc(cp.x, cp.y, 4.5, 0, Math.PI * 2);
        ctx.fill();
      }
    }

    // Charger dock icon.
    const dp = ptLocal(dock.x || 0, dock.y || 0);
    ctx.fillStyle = "#2563eb";
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.rect(dp.x - 7, dp.y - 7, 14, 14);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = "#ffffff";
    ctx.font = "bold 10px system-ui, sans-serif";
    ctx.textAlign = "center";
    ctx.textBaseline = "middle";
    ctx.fillText("L", dp.x, dp.y + 0.5);

    // Live robot pose & heading arrow.
    const rx = this._num(ENT.poseX, this._full?.state?.pose?.x ?? dock.x ?? 0);
    const ry = this._num(ENT.poseY, this._full?.state?.pose?.y ?? dock.y ?? 0);
    const yawDeg = this._num(ENT.yaw, ((this._full?.state?.pose?.yaw ?? 0) * 180) / Math.PI);
    const rp = ptLocal(rx, ry);
    const rAhead = ptLocal(rx + 0.55 * Math.cos((yawDeg * Math.PI) / 180), ry + 0.55 * Math.sin((yawDeg * Math.PI) / 180));
    const screenAngle = Math.atan2(rAhead.y - rp.y, rAhead.x - rp.x);
    ctx.save();
    ctx.translate(rp.x, rp.y);
    ctx.rotate(screenAngle);
    ctx.fillStyle = this._isOn(ENT.errorPresent) ? "#ef4444" : this._isOn(ENT.mowing) ? "#22c55e" : "#facc15";
    ctx.strokeStyle = "#090d0b";
    ctx.lineWidth = 2;
    ctx.beginPath();
    ctx.moveTo(12, 0);
    ctx.lineTo(-9, -7);
    ctx.lineTo(-5, 0);
    ctx.lineTo(-9, 7);
    ctx.closePath();
    ctx.fill();
    ctx.stroke();
    ctx.restore();

    // Scale attribution.
    ctx.fillStyle = "rgba(0,0,0,0.52)";
    ctx.fillRect(8, h - 22, this._basemap === "grid" ? 130 : 210, 16);
    ctx.fillStyle = "rgba(255,255,255,0.82)";
    ctx.font = "10px system-ui, sans-serif";
    ctx.textAlign = "left";
    ctx.textBaseline = "middle";
    ctx.fillText(
      this._basemap === "osm"
        ? "© OpenStreetMap-Mitwirkende"
        : this._basemap === "satellite"
          ? "Satellit: Esri World Imagery"
          : "Lokales Meter-Raster (2 m)",
      12,
      h - 14
    );
  }

  _bindCanvas(canvasId) {
    const canvas = this.shadowRoot?.getElementById(canvasId);
    if (!canvas) return;
    canvas.onpointerdown = (e) => {
      const rect = canvas.getBoundingClientRect();
      const px = e.clientX - rect.left;
      const py = e.clientY - rect.top;
      if (canvasId === "ed-canvas" && this._editorMode === "draw") {
        const ll = this._canvasToLatLon(px, py, rect.width, rect.height);
        const [lx, ly] = latLonToLocal(ll.lat, ll.lon, this._anchorDraft, this._full?.charger_pose || { x: 0, y: 0 });
        this._editorDraftPts.push([Number(lx.toFixed(3)), Number(ly.toFixed(3))]);
        this._drawMap();
        this._updateEditorHint();
        return;
      }
      this._drag = {
        x: e.clientX,
        y: e.clientY,
        lat: this._view.centerLat,
        lon: this._view.centerLon,
        moved: false,
      };
      canvas.setPointerCapture?.(e.pointerId);
    };
    canvas.onpointermove = (e) => {
      if (!this._drag) return;
      const dx = e.clientX - this._drag.x;
      const dy = e.clientY - this._drag.y;
      if (Math.hypot(dx, dy) > 4) this._drag.moved = true;
      const startW = latLonToWorldPx(this._drag.lat, this._drag.lon, this._view.zoom);
      const next = worldPxToLatLon(startW.x - dx, startW.y - dy, this._view.zoom);
      this._view.centerLat = next.lat;
      this._view.centerLon = next.lon;
      this._drawMap();
    };
    canvas.onpointerup = (e) => {
      if (this._drag && !this._drag.moved && canvasId === "map-canvas") {
        const rect = canvas.getBoundingClientRect();
        const ll = this._canvasToLatLon(e.clientX - rect.left, e.clientY - rect.top, rect.width, rect.height);
        const [lx, ly] = latLonToLocal(ll.lat, ll.lon, this._full?.gps_anchor || this._anchorDraft, this._full?.charger_pose || { x: 0, y: 0 });
        const hit = this._findZoneAt(lx, ly);
        if (hit) {
          this._callSvc("select", "select_option", { entity_id: ENT.selZone, option: hit.name });
          this._showToast(`${hit.name} ausgewählt`);
        }
      }
      this._drag = null;
    };
    canvas.onwheel = (e) => {
      e.preventDefault();
      this._view.zoom = Math.max(15, Math.min(22, this._view.zoom + (e.deltaY < 0 ? 0.5 : -0.5)));
      this._drawMap();
    };
  }

  _findZoneAt(x, y) {
    for (const z of this._full?.zones || []) {
      const pts = z.points || [];
      let inside = false;
      for (let i = 0, j = pts.length - 1; i < pts.length; j = i++) {
        const xi = pts[i][0], yi = pts[i][1];
        const xj = pts[j][0], yj = pts[j][1];
        if ((yi > y) !== (yj > y) && x < ((xj - xi) * (y - yi)) / (yj - yi + 1e-12) + xi) {
          inside = !inside;
        }
      }
      if (inside) return z;
    }
    return null;
  }

  _startDrive(linear, angular) {
    this._driveVec = { linear, angular };
    const send = () => {
      if (!this._driveVec) return;
      this._callEsp(
        "libremotion_manual_drive",
        {
          linear: this._driveVec.linear,
          angular: this._driveVec.angular,
          blades: Boolean(this._driveBlades && this._isOn(ENT.swBlades)),
        },
        false
      );
    };
    send();
    clearInterval(this._driveInterval);
    this._driveInterval = setInterval(send, 250);
  }

  _stopDrive() {
    if (!this._driveInterval && !this._driveVec) return;
    clearInterval(this._driveInterval);
    this._driveInterval = null;
    this._driveVec = null;
    this._callEsp("libremotion_manual_drive", { linear: 0, angular: 0, blades: false }, false);
  }

  _renderShell() {
    const tabs = [
      ["karte", "Karte & Steuerung"],
      ["kamera", "Live-Kamera & KI"],
      ["editor", "Karten-Editor & GPS"],
      ["einstellungen", "Parameter & Sicherheit"],
      ["zeitplan", "Zeitplan & Ruhezeiten"],
      ["manuell", "Manuelle Fahrt"],
    ];
    this.shadowRoot.innerHTML = `
      <style>
        :host { display: block; font-family: var(--paper-font-body1_-_font-family, system-ui, -apple-system, sans-serif); }
        ha-card {
          background: var(--ha-card-background, var(--card-background-color, #181c1a));
          color: var(--primary-text-color, #eef2ef);
          border-radius: var(--ha-card-border-radius, 14px);
          border: 1px solid var(--divider-color, rgba(255,255,255,0.1));
          overflow: hidden;
          position: relative;
        }
        .hdr {
          display: flex; flex-wrap: wrap; align-items: center; justify-content: space-between;
          gap: 10px; padding: 14px 16px; border-bottom: 1px solid var(--divider-color, rgba(255,255,255,0.08));
        }
        .title-row { display: flex; align-items: center; gap: 10px; }
        .dot { width: 11px; height: 11px; border-radius: 50%; background: #22c55e; flex: none; }
        .dot.err { background: #ef4444; }
        .dot.warn { background: #f59e0b; }
        .title { font-size: 18px; font-weight: 700; }
        .sub { font-size: 12px; color: var(--secondary-text-color, #9ca8a0); }
        .pills { display: flex; flex-wrap: wrap; gap: 6px; }
        .pill {
          background: rgba(255,255,255,0.06); border: 1px solid rgba(255,255,255,0.1);
          padding: 4px 9px; border-radius: 999px; font-size: 12px; font-weight: 600;
        }
        .pill.ok { border-color: rgba(34,197,94,0.45); color: #86efac; }
        .pill.err { border-color: rgba(239,68,68,0.6); color: #fca5a5; }
        .tabs {
          display: flex; overflow-x: auto; gap: 2px; padding: 0 12px;
          border-bottom: 1px solid var(--divider-color, rgba(255,255,255,0.08));
          scrollbar-width: thin;
        }
        .tab {
          background: transparent; border: none; border-bottom: 2px solid transparent;
          color: var(--secondary-text-color, #9ca8a0); padding: 10px 12px;
          font-size: 13px; font-weight: 600; cursor: pointer; white-space: nowrap;
        }
        .tab.active { color: var(--primary-color, #4ade80); border-bottom-color: var(--primary-color, #4ade80); }
        .body { padding: 14px 16px; }
        .map-wrap { position: relative; border-radius: 10px; overflow: hidden; border: 1px solid var(--divider-color, rgba(255,255,255,0.12)); }
        canvas { display: block; width: 100%; height: 420px; touch-action: none; cursor: grab; background: #101815; }
        .map-overlay-tools {
          position: absolute; top: 10px; right: 10px; display: flex; flex-wrap: wrap; gap: 6px;
        }
        .btn-row { display: flex; flex-wrap: wrap; gap: 8px; margin-top: 12px; }
        button.btn, select.inp, input.inp {
          background: rgba(255,255,255,0.08); color: var(--primary-text-color, #eef2ef);
          border: 1px solid rgba(255,255,255,0.16); border-radius: 8px; padding: 8px 12px;
          font-size: 13px; font-weight: 600; cursor: pointer;
        }
        button.btn.sm { padding: 5px 9px; font-size: 12px; }
        button.btn.primary { background: #16a34a; border-color: #22c55e; color: #fff; }
        button.btn.danger { background: #b91c1c; border-color: #ef4444; color: #fff; }
        button.btn.warn { background: #b45309; border-color: #f59e0b; color: #fff; }
        button.btn.active { background: #2563eb; border-color: #60a5fa; color: #fff; }
        .grid2 { display: grid; grid-template-columns: repeat(auto-fit, minmax(260px, 1fr)); gap: 12px; }
        .box {
          background: rgba(255,255,255,0.04); border: 1px solid var(--divider-color, rgba(255,255,255,0.08));
          border-radius: 10px; padding: 12px;
        }
        .box h3 { margin: 0 0 10px 0; font-size: 14px; }
        .field { display: flex; align-items: center; justify-content: space-between; gap: 10px; margin-bottom: 10px; font-size: 13px; }
        .field input[type="range"] { flex: 1; max-width: 190px; }
        .cam-box img { display: block; width: 100%; max-height: 520px; object-fit: contain; background: #0c0f0e; border-radius: 10px; }
        textarea.json {
          width: 100%; min-height: 150px; box-sizing: border-box; font-family: ui-monospace, monospace;
          font-size: 12px; background: #0d1210; color: #d1fae5; border: 1px solid rgba(255,255,255,0.14);
          border-radius: 8px; padding: 8px;
        }
        .dpad { display: grid; grid-template-columns: repeat(3, 72px); gap: 8px; justify-content: center; margin: 12px auto; }
        .dpad button { height: 58px; font-size: 18px; user-select: none; -webkit-user-select: none; touch-action: none; }
        .sched-row {
          display: flex; flex-wrap: wrap; align-items: center; gap: 8px; padding: 8px 0;
          border-bottom: 1px solid rgba(255,255,255,0.08); font-size: 12px;
        }
        .days { display: flex; gap: 4px; flex-wrap: wrap; }
        .days label { display: inline-flex; align-items: center; gap: 2px; cursor: pointer; }
        .toast {
          position: absolute; bottom: 14px; left: 50%; transform: translateX(-50%);
          background: rgba(15, 23, 20, 0.94); border: 1px solid #22c55e; color: #dcfce7;
          padding: 8px 14px; border-radius: 8px; font-size: 13px; opacity: 0; pointer-events: none;
          transition: opacity 0.2s; z-index: 20;
        }
        .toast.err { border-color: #ef4444; color: #fecaca; }
        .toast.show { opacity: 1; }
      </style>
      <ha-card>
        <div class="hdr">
          <div class="title-row">
            <div class="dot" id="hdr-dot"></div>
            <div>
              <div class="title" id="hdr-title">${esc(this._config.title)}</div>
              <div class="sub" id="hdr-sub">Verbinde mit ESPHome ...</div>
            </div>
          </div>
          <div class="pills" id="hdr-pills"></div>
        </div>
        <div class="tabs" id="lm-tabs">
          ${tabs.map(([id, label]) => `<button class="tab ${this._tab === id ? "active" : ""}" data-tab="${id}">${esc(label)}</button>`).join("")}
        </div>
        <div class="body" id="lm-body"></div>
        <div class="toast" id="lm-toast"></div>
      </ha-card>
    `;
    this.shadowRoot.getElementById("lm-tabs").onclick = (e) => {
      const btn = e.target.closest("button[data-tab]");
      if (!btn) return;
      this._stopDrive();
      this._tab = btn.dataset.tab;
      this.shadowRoot.querySelectorAll(".tab").forEach((b) => b.classList.toggle("active", b.dataset.tab === this._tab));
      this._renderTab();
    };
    this._updateDynamicUi();
    this._renderTab();
  }

  _updateDynamicUi() {
    const dot = this.shadowRoot?.getElementById("hdr-dot");
    const sub = this.shadowRoot?.getElementById("hdr-sub");
    const pills = this.shadowRoot?.getElementById("hdr-pills");
    if (!dot || !sub || !pills) return;

    const rawState = this._val(ENT.state, "unbekannt");
    const label = STATE_LABELS[rawState] || rawState;
    const err = this._isOn(ENT.errorPresent);
    const batt = this._num(ENT.battery);
    const prog = this._num(ENT.progress);
    const conf = this._num(ENT.locConf);
    const rssi = this._num(ENT.rssi);
    const zone = this._val(ENT.activeZone, "—");
    const phase = this._val(ENT.navPhase, "");

    dot.className = err ? "dot err" : rawState === "paused" ? "dot warn" : "dot";
    sub.textContent = `${label}${phase ? ` · ${phase}` : ""} · Zone: ${zone}${err ? ` · Fehler: ${this._val(ENT.errorMsg, "")}` : ""}`;
    pills.innerHTML = [
      batt !== null ? `<span class="pill ${batt < 20 ? "err" : "ok"}">Akku ${batt.toFixed(0)} %${this._isOn(ENT.charging) ? " ⚡" : ""}</span>` : "",
      prog !== null ? `<span class="pill">Fortschritt ${prog.toFixed(0)} %</span>` : "",
      conf !== null ? `<span class="pill">NDT ${conf.toFixed(0)} %</span>` : "",
      rssi !== null ? `<span class="pill">WLAN ${rssi.toFixed(0)} dBm</span>` : "",
      this._isOn(ENT.camReady) ? `<span class="pill ok">Cam OK</span>` : `<span class="pill">Cam —</span>`,
    ].join("");

    // Keep live parameter/switch readouts fresh when on settings or camera tab.
    if (this._tab === "einstellungen") {
      this._syncSettingsControls();
    } else if (this._tab === "kamera") {
      const vEl = this.shadowRoot?.getElementById("ai-verdict");
      if (vEl) vEl.textContent = this._val(ENT.aiVerdict, "Noch kein Ergebnis");
      const sw = this.shadowRoot?.getElementById("ai-triage-sw");
      if (sw) sw.checked = this._isOn(ENT.swAi);
    } else if (this._tab === "karte") {
      const zSel = this.shadowRoot?.getElementById("quick-zone-sel");
      const opts = this._st(ENT.selZone)?.attributes?.options || [];
      if (zSel && opts.length && zSel.options.length !== opts.length) {
        zSel.innerHTML = opts.map((o) => `<option value="${esc(o)}">${esc(o)}</option>`).join("");
      }
      if (zSel) zSel.value = this._val(ENT.selZone, "All Zones");
    }
  }

  _renderTab() {
    const body = this.shadowRoot?.getElementById("lm-body");
    if (!body) return;
    if (this._tab === "karte") this._renderMapTab(body);
    else if (this._tab === "kamera") this._renderCameraTab(body);
    else if (this._tab === "editor") this._renderEditorTab(body);
    else if (this._tab === "einstellungen") this._renderSettingsTab(body);
    else if (this._tab === "zeitplan") this._renderScheduleTab(body);
    else if (this._tab === "manuell") this._renderManualTab(body);
  }

  _renderMapTab(body) {
    const opts = this._st(ENT.selZone)?.attributes?.options || ["All Zones"];
    const curZone = this._val(ENT.selZone, "All Zones");
    body.innerHTML = `
      <div class="map-wrap">
        <canvas id="map-canvas"></canvas>
        <div class="map-overlay-tools">
          <button class="btn sm ${this._basemap === "satellite" ? "active" : ""}" data-bm="satellite">Satellit</button>
          <button class="btn sm ${this._basemap === "osm" ? "active" : ""}" data-bm="osm">OSM</button>
          <button class="btn sm ${this._basemap === "grid" ? "active" : ""}" data-bm="grid">Raster</button>
          <button class="btn sm" id="map-fit">Zentrieren</button>
        </div>
      </div>
      <div class="btn-row">
        <select class="inp" id="quick-zone-sel">
          ${opts.map((o) => `<option value="${esc(o)}" ${o === curZone ? "selected" : ""}>${esc(o)}</option>`).join("")}
        </select>
        <button class="btn primary" id="act-start">Start</button>
        <button class="btn" id="act-zone">Zone mähen</button>
        <button class="btn warn" id="act-pause">Pause</button>
        <button class="btn" id="act-resume">Fortsetzen</button>
        <button class="btn danger" id="act-stop">Stopp</button>
        <button class="btn" id="act-dock">Zur Ladestation</button>
        <button class="btn" id="act-reloc">Relokalisieren</button>
      </div>
      <div class="btn-row" style="font-size:12px;color:var(--secondary-text-color,#9ca8a0);">
        <span>Tipp: Klicke direkt auf eine Zone in der Karte, um sie als Zielzone auszuwählen. Ziehen = Verschieben, Mausrad = Zoom.</span>
      </div>
    `;
    body.querySelectorAll("[data-bm]").forEach((b) => {
      b.onclick = () => {
        this._basemap = b.dataset.bm;
        this._renderMapTab(body);
      };
    });
    this.shadowRoot.getElementById("map-fit").onclick = () => { this._fitMap(); this._drawMap(); };
    this.shadowRoot.getElementById("quick-zone-sel").onchange = (e) => {
      this._callSvc("select", "select_option", { entity_id: ENT.selZone, option: e.target.value });
    };
    this.shadowRoot.getElementById("act-start").onclick = () => this._callSvc("button", "press", { entity_id: ENT.btnStart });
    this.shadowRoot.getElementById("act-pause").onclick = () => this._callSvc("button", "press", { entity_id: ENT.btnPause });
    this.shadowRoot.getElementById("act-resume").onclick = () => this._callSvc("button", "press", { entity_id: ENT.btnResume });
    this.shadowRoot.getElementById("act-stop").onclick = () => this._callSvc("button", "press", { entity_id: ENT.btnStop });
    this.shadowRoot.getElementById("act-dock").onclick = () => this._callSvc("button", "press", { entity_id: ENT.btnDock });
    this.shadowRoot.getElementById("act-reloc").onclick = () => this._callSvc("button", "press", { entity_id: ENT.btnReloc });
    this.shadowRoot.getElementById("act-zone").onclick = () => {
      const selName = this.shadowRoot.getElementById("quick-zone-sel").value;
      const match = (this._full?.zones || []).find((z) => z.name === selName);
      this._callEsp("libremotion_mow_zone", { zone_id: match ? Number(match.id) : -1 }, false);
    };
    this._bindCanvas("map-canvas");
    requestAnimationFrame(() => this._drawMap());
  }

  _renderCameraTab(body) {
    body.innerHTML = `
      <div class="cam-box">
        <img id="cam-main-img" alt="Mähroboter Kamera" />
      </div>
      <div class="btn-row">
        <button class="btn ${this._camSource === "front" ? "active" : ""}" id="cam-src-front">Frontkamera</button>
        <button class="btn ${this._camSource === "map" ? "active" : ""}" id="cam-src-map">2D-Gartenplan</button>
        <button class="btn ${this._camStream ? "active" : ""}" id="cam-stream-toggle">${this._camStream ? "Stream aktiv" : "MJPEG-Stream"}</button>
        <button class="btn ${this._camAuto ? "active" : ""}" id="cam-auto-toggle">Auto-Refresh 2 s</button>
        <button class="btn" id="cam-refresh">Jetzt aktualisieren</button>
      </div>
      <div class="box" style="margin-top:12px;">
        <h3>KI-Hindernisanalyse</h3>
        <div class="field">
          <span>KI-Triage aktiviert</span>
          <input type="checkbox" id="ai-triage-sw" ${this._isOn(ENT.swAi) ? "checked" : ""} />
        </div>
        <div class="field">
          <span>Letztes Urteil</span>
          <strong id="ai-verdict">${esc(this._val(ENT.aiVerdict, "Noch kein Ergebnis"))}</strong>
        </div>
        <button class="btn primary" id="ai-run-btn">KI-Prüfung jetzt ausführen</button>
      </div>
    `;
    this.shadowRoot.getElementById("cam-src-front").onclick = () => { this._camSource = "front"; this._camNonce = Date.now(); this._renderCameraTab(body); };
    this.shadowRoot.getElementById("cam-src-map").onclick = () => { this._camSource = "map"; this._camNonce = Date.now(); this._renderCameraTab(body); };
    this.shadowRoot.getElementById("cam-stream-toggle").onclick = () => { this._camStream = !this._camStream; this._renderCameraTab(body); };
    this.shadowRoot.getElementById("cam-auto-toggle").onclick = () => { this._camAuto = !this._camAuto; this._renderCameraTab(body); };
    this.shadowRoot.getElementById("cam-refresh").onclick = () => { this._camNonce = Date.now(); this._updateCameraImg(); };
    this.shadowRoot.getElementById("ai-triage-sw").onchange = (e) => this._callSvc("switch", e.target.checked ? "turn_on" : "turn_off", { entity_id: ENT.swAi });
    this.shadowRoot.getElementById("ai-run-btn").onclick = () => {
      this._callSvc("button", "press", { entity_id: ENT.btnAiNow });
      this._showToast("KI-Analyse gestartet");
    };
    this._updateCameraImg();
  }

  _updateEditorHint() {
    const h = this.shadowRoot?.getElementById("ed-hint");
    if (h) h.textContent = `Entwurfspunkte: ${this._editorDraftPts.length} (Modus: ${this._editorMode === "draw" ? "Klick setzt Punkt" : "Karte bewegen"})`;
  }

  _nudgeAnchor(eastM, northM, dHeading) {
    const m = metersPerDeg(this._anchorDraft.lat);
    this._anchorDraft.lat = Number((this._anchorDraft.lat + northM / m.lat).toFixed(7));
    this._anchorDraft.lon = Number((this._anchorDraft.lon + eastM / m.lon).toFixed(7));
    this._anchorDraft.heading_deg = Number((((this._anchorDraft.heading_deg + dHeading) % 360) + 360) % 360);
    const lEl = this.shadowRoot?.getElementById("anc-lat");
    const oEl = this.shadowRoot?.getElementById("anc-lon");
    const hEl = this.shadowRoot?.getElementById("anc-hdg");
    if (lEl) lEl.value = this._anchorDraft.lat;
    if (oEl) oEl.value = this._anchorDraft.lon;
    if (hEl) hEl.value = this._anchorDraft.heading_deg;
    this._drawMap();
  }

  _renderEditorTab(body) {
    body.innerHTML = `
      <div class="map-wrap">
        <canvas id="ed-canvas"></canvas>
        <div class="map-overlay-tools">
          <button class="btn sm ${this._basemap === "satellite" ? "active" : ""}" data-bm="satellite">Satellit</button>
          <button class="btn sm ${this._basemap === "osm" ? "active" : ""}" data-bm="osm">OSM</button>
          <button class="btn sm ${this._basemap === "grid" ? "active" : ""}" data-bm="grid">Raster</button>
        </div>
      </div>
      <div class="grid2" style="margin-top:12px;">
        <div class="box">
          <h3>GPS-Anker (Dock-Overlay ausrichten)</h3>
          <div class="field"><span>Breitengrad</span><input class="inp" id="anc-lat" type="number" step="0.000001" value="${this._anchorDraft.lat}" /></div>
          <div class="field"><span>Längengrad</span><input class="inp" id="anc-lon" type="number" step="0.000001" value="${this._anchorDraft.lon}" /></div>
          <div class="field"><span>Ausrichtung (°)</span><input class="inp" id="anc-hdg" type="number" step="0.5" value="${this._anchorDraft.heading_deg}" /></div>
          <div class="btn-row">
            <button class="btn sm" id="nudge-n">↑ N 0,25 m</button>
            <button class="btn sm" id="nudge-s">↓ S 0,25 m</button>
            <button class="btn sm" id="nudge-w">← W 0,25 m</button>
            <button class="btn sm" id="nudge-e">→ O 0,25 m</button>
            <button class="btn sm" id="nudge-l">↺ -1°</button>
            <button class="btn sm" id="nudge-r">↻ +1°</button>
          </div>
          <div class="btn-row">
            <button class="btn primary" id="anc-save">GPS-Anker speichern</button>
            <button class="btn" id="plan-prev">Mähplan-Vorschau</button>
          </div>
          <div class="sub" id="prev-stats" style="margin-top:6px;">${this._previewStats ? `Vorschau: ${this._previewStats}` : ""}</div>
        </div>
        <div class="box">
          <h3>Kartenebene bearbeiten</h3>
          <div class="field">
            <span>Ebene</span>
            <select class="inp" id="ed-layer">
              <option value="zones" ${this._editorLayer === "zones" ? "selected" : ""}>Mähzonen</option>
              <option value="no_go_zones" ${this._editorLayer === "no_go_zones" ? "selected" : ""}>Sperrzonen (No-Go)</option>
              <option value="virtual_walls" ${this._editorLayer === "virtual_walls" ? "selected" : ""}>Virtuelle Wände</option>
              <option value="connect_road" ${this._editorLayer === "connect_road" ? "selected" : ""}>Verbindungswege</option>
            </select>
          </div>
          <div class="btn-row">
            <button class="btn sm ${this._editorMode === "draw" ? "active" : ""}" id="ed-draw">Zeichnen</button>
            <button class="btn sm" id="ed-undo">Punkt zurück</button>
            <button class="btn sm" id="ed-clear">Entwurf leeren</button>
            <button class="btn sm primary" id="ed-append">In JSON übernehmen</button>
          </div>
          <div class="sub" id="ed-hint" style="margin:6px 0;"></div>
          <textarea class="json" id="ed-json">${esc(this._editorRawJson)}</textarea>
          <div class="btn-row">
            <button class="btn primary" id="ed-save">Ebene auf Mäher speichern</button>
          </div>
        </div>
      </div>
    `;
    body.querySelectorAll("[data-bm]").forEach((b) => {
      b.onclick = () => { this._basemap = b.dataset.bm; this._renderEditorTab(body); };
    });
    const syncAnc = () => {
      this._anchorDraft.lat = parseFloat(this.shadowRoot.getElementById("anc-lat").value) || this._anchorDraft.lat;
      this._anchorDraft.lon = parseFloat(this.shadowRoot.getElementById("anc-lon").value) || this._anchorDraft.lon;
      this._anchorDraft.heading_deg = parseFloat(this.shadowRoot.getElementById("anc-hdg").value) || 0;
      this._drawMap();
    };
    this.shadowRoot.getElementById("anc-lat").oninput = syncAnc;
    this.shadowRoot.getElementById("anc-lon").oninput = syncAnc;
    this.shadowRoot.getElementById("anc-hdg").oninput = syncAnc;
    this.shadowRoot.getElementById("nudge-n").onclick = () => this._nudgeAnchor(0, 0.25, 0);
    this.shadowRoot.getElementById("nudge-s").onclick = () => this._nudgeAnchor(0, -0.25, 0);
    this.shadowRoot.getElementById("nudge-w").onclick = () => this._nudgeAnchor(-0.25, 0, 0);
    this.shadowRoot.getElementById("nudge-e").onclick = () => this._nudgeAnchor(0.25, 0, 0);
    this.shadowRoot.getElementById("nudge-l").onclick = () => this._nudgeAnchor(0, 0, -1);
    this.shadowRoot.getElementById("nudge-r").onclick = () => this._nudgeAnchor(0, 0, 1);
    this.shadowRoot.getElementById("anc-save").onclick = async () => {
      const res = await this._callEsp("libremotion_set_gps_anchor", { anchor_json: JSON.stringify(this._anchorDraft) }, true);
      if (res?.ok) {
        this._showToast("GPS-Anker gespeichert");
        this._fetchFullState(true);
      }
    };
    this.shadowRoot.getElementById("plan-prev").onclick = async () => {
      const res = await this._callEsp(
        "libremotion_preview_plan",
        {
          zone_id: -1,
          spacing_cm: Math.round(this._num(ENT.numSpacing, 12)),
          angle_deg: this._num(ENT.numAngle, 90),
          border_laps: Math.round(this._num(ENT.numBorder, 2)),
        },
        true
      );
      if (res?.ok) {
        this._previewStripes = res.stripes || [];
        this._previewStats = `${res.stripe_count} Bahnen · ${res.total_length_m} m · ca. ${res.estimated_minutes} min`;
        const pEl = this.shadowRoot?.getElementById("prev-stats");
        if (pEl) pEl.textContent = `Vorschau: ${this._previewStats}`;
        this._drawMap();
      }
    };
    this.shadowRoot.getElementById("ed-layer").onchange = (e) => {
      this._editorLayer = e.target.value;
      this._editorDraftPts = [];
      this._syncEditorRawJson();
      this._updateEditorHint();
      this._drawMap();
    };
    this.shadowRoot.getElementById("ed-draw").onclick = () => {
      this._editorMode = this._editorMode === "draw" ? "view" : "draw";
      this._renderEditorTab(body);
    };
    this.shadowRoot.getElementById("ed-undo").onclick = () => {
      this._editorDraftPts.pop();
      this._updateEditorHint();
      this._drawMap();
    };
    this.shadowRoot.getElementById("ed-clear").onclick = () => {
      this._editorDraftPts = [];
      this._updateEditorHint();
      this._drawMap();
    };
    this.shadowRoot.getElementById("ed-append").onclick = () => {
      if (this._editorDraftPts.length < 2) {
        this._showToast("Mindestens 2 Punkte zeichnen", true);
        return;
      }
      try {
        const obj = JSON.parse(this.shadowRoot.getElementById("ed-json").value);
        if (this._editorLayer === "connect_road") {
          const n = obj.connect_roads_num || 0;
          obj[`connected_road${n}`] = { id_pair1: this._editorZoneA, id_pair2: this._editorZoneB, points: this._editorDraftPts.flat() };
          obj.connect_roads_num = n + 1;
          obj.origin_connect_roads_num = Math.max(obj.origin_connect_roads_num || 0, n + 1);
        } else {
          const n = obj.num || 0;
          obj[`element_${n}`] = { id: n + 1, belong_to: -1, points: this._editorDraftPts.flat() };
          obj.num = n + 1;
        }
        this._editorRawJson = JSON.stringify(obj, null, 2);
        this.shadowRoot.getElementById("ed-json").value = this._editorRawJson;
        this._editorDraftPts = [];
        this._updateEditorHint();
        this._showToast("Entwurf ins JSON übernommen");
      } catch (e) {
        this._showToast(`Ungültiges JSON: ${e.message}`, true);
      }
    };
    this.shadowRoot.getElementById("ed-save").onclick = async () => {
      const raw = this.shadowRoot.getElementById("ed-json").value;
      const res = await this._callEsp("libremotion_save_map_layer", { layer: this._editorLayer, payload_json: raw }, true);
      if (res?.ok) {
        this._showToast(`Ebene '${this._editorLayer}' gespeichert`);
        this._fetchFullState(true);
      }
    };
    this._updateEditorHint();
    this._bindCanvas("ed-canvas");
    requestAnimationFrame(() => this._drawMap());
  }

  _renderSettingsTab(body) {
    const rainOpts = this._st(ENT.selRain)?.attributes?.options || ["Continue", "Return and Pause", "Delay"];
    body.innerHTML = `
      <div class="grid2">
        <div class="box">
          <h3>Mähparameter</h3>
          ${this._rangeHtml("Schnitthöhe (mm)", ENT.numHeight, 20, 70, 1)}
          ${this._rangeHtml("Fahrgeschwindigkeit (m/s)", ENT.numSpeed, 0.2, 0.6, 0.05)}
          ${this._rangeHtml("Bahnabstand (cm)", ENT.numSpacing, 8, 25, 1)}
          ${this._rangeHtml("Mähwinkel (°)", ENT.numAngle, -180, 180, 5)}
          ${this._rangeHtml("Randrunden", ENT.numBorder, 0, 8, 1)}
          <div class="field">
            <span>Regentaktik</span>
            <select class="inp" id="set-rain-sel">
              ${rainOpts.map((o) => `<option value="${esc(o)}">${esc(o)}</option>`).join("")}
            </select>
          </div>
        </div>
        <div class="box">
          <h3>Sicherheit & Hardware</h3>
          ${this._switchHtml("Messer scharf (Live-Mähen)", ENT.swBlades)}
          ${this._switchHtml("Rückwärts-Sicherheit (Stopp bei Hindernis)", ENT.swReverse)}
          ${this._switchHtml("Kinderschutz", ENT.swChild)}
          ${this._switchHtml("Tierfreundlicher Modus", ENT.swAnimal)}
          ${this._switchHtml("Regenschutz", ENT.swRain)}
          ${this._switchHtml("Scheinwerfer", ENT.swLights)}
          <hr style="border:none;border-top:1px solid rgba(255,255,255,0.1);margin:10px 0;" />
          <h3>Mammotion-Brücke (optional)</h3>
          ${this._switchHtml("Cloud-Bridge", ENT.swCloud)}
          ${this._switchHtml("BLE-Bridge", ENT.swBle)}
          ${this._switchHtml("BLE-Pairing-Fenster", ENT.swPair)}
          <div class="sub" id="bridge-status">${esc(this._val(ENT.bridgeStatus, "—"))}</div>
        </div>
      </div>
    `;
    body.querySelectorAll("input[data-num]").forEach((inp) => {
      inp.oninput = () => {
        const lbl = this.shadowRoot.getElementById(`lbl-${inp.dataset.num}`);
        if (lbl) lbl.textContent = inp.value;
      };
      inp.onchange = () => {
        this._callSvc("number", "set_value", { entity_id: inp.dataset.num, value: parseFloat(inp.value) });
      };
    });
    body.querySelectorAll("input[data-sw]").forEach((chk) => {
      chk.onchange = () => {
        this._callSvc("switch", chk.checked ? "turn_on" : "turn_off", { entity_id: chk.dataset.sw });
      };
    });
    this.shadowRoot.getElementById("set-rain-sel").onchange = (e) => {
      this._callSvc("select", "select_option", { entity_id: ENT.selRain, option: e.target.value });
    };
    this._syncSettingsControls();
  }

  _rangeHtml(label, entityId, min, max, step) {
    const val = this._num(entityId, min);
    return `
      <div class="field">
        <span>${esc(label)}: <strong id="lbl-${entityId}">${val}</strong></span>
        <input type="range" data-num="${entityId}" min="${min}" max="${max}" step="${step}" value="${val}" />
      </div>
    `;
  }

  _switchHtml(label, entityId) {
    return `
      <div class="field">
        <span>${esc(label)}</span>
        <input type="checkbox" data-sw="${entityId}" ${this._isOn(entityId) ? "checked" : ""} />
      </div>
    `;
  }

  _syncSettingsControls() {
    this.shadowRoot.querySelectorAll("input[data-num]").forEach((inp) => {
      if (this.shadowRoot.activeElement === inp) return;
      const v = this._num(inp.dataset.num);
      if (v !== null) {
        inp.value = String(v);
        const lbl = this.shadowRoot.getElementById(`lbl-${inp.dataset.num}`);
        if (lbl) lbl.textContent = String(v);
      }
    });
    this.shadowRoot.querySelectorAll("input[data-sw]").forEach((chk) => {
      chk.checked = this._isOn(chk.dataset.sw);
    });
    const rs = this.shadowRoot?.getElementById("set-rain-sel");
    if (rs) rs.value = this._val(ENT.selRain, rs.value);
    const bs = this.shadowRoot?.getElementById("bridge-status");
    if (bs) bs.textContent = this._val(ENT.bridgeStatus, "—");
  }

  _renderScheduleTab(body) {
    body.innerHTML = `
      <div class="grid2">
        <div class="box">
          <h3>Mähzeitpläne (UTC)</h3>
          <div id="sched-list">
            ${this._schedulesDraft.length ? this._schedulesDraft.map((s, idx) => `
              <div class="sched-row" data-si="${idx}">
                <input type="checkbox" data-sf="validFlag" ${s.validFlag ? "checked" : ""} />
                <input class="inp" type="time" data-sf="triggerTime" value="${esc(s.triggerTime)}" />
                <div class="days">
                  ${WEEKDAYS.map((d) => `<label><input type="checkbox" data-day="${d.id}" ${s.weekArray.includes(d.id) ? "checked" : ""} />${d.label}</label>`).join("")}
                </div>
                <input class="inp" type="number" style="width:58px" min="20" max="70" data-sf="knifeHeight" value="${s.knifeHeight}" title="Höhe mm" />
                <input class="inp" type="number" style="width:58px" step="0.05" min="0.2" max="0.6" data-sf="speed" value="${s.speed}" title="m/s" />
                <button class="btn sm danger" data-del-sched="${idx}">✕</button>
              </div>
            `).join("") : `<div class="sub">Keine Zeitpläne angelegt.</div>`}
          </div>
          <div class="btn-row">
            <button class="btn" id="sched-add">+ Zeitplan</button>
            <button class="btn primary" id="sched-save">Zeitpläne speichern</button>
          </div>
        </div>
        <div class="box">
          <h3>Ruhezeiten (UTC)</h3>
          <div id="quiet-list">
            ${this._quietDraft.length ? this._quietDraft.map((q, idx) => `
              <div class="sched-row" data-qi="${idx}">
                <input type="checkbox" data-qf="enabled" ${q.enabled ? "checked" : ""} />
                <span>Von</span>
                <input class="inp" type="time" data-qf="start" value="${esc(q.start)}" />
                <span>bis</span>
                <input class="inp" type="time" data-qf="end" value="${esc(q.end)}" />
                <button class="btn sm danger" data-del-quiet="${idx}">✕</button>
              </div>
            `).join("") : `<div class="sub">Keine Ruhezeiten angelegt.</div>`}
          </div>
          <div class="btn-row">
            <button class="btn" id="quiet-add">+ Ruhezeit</button>
            <button class="btn primary" id="quiet-save">Ruhezeiten speichern</button>
          </div>
        </div>
      </div>
    `;
    body.querySelectorAll("[data-si]").forEach((row) => {
      const idx = Number(row.dataset.si);
      row.querySelectorAll("[data-sf]").forEach((inp) => {
        inp.onchange = () => {
          const f = inp.dataset.sf;
          this._schedulesDraft[idx][f] = f === "validFlag" ? inp.checked : f === "triggerTime" ? inp.value : parseFloat(inp.value);
        };
      });
      row.querySelectorAll("[data-day]").forEach((chk) => {
        chk.onchange = () => {
          const d = Number(chk.dataset.day);
          const arr = new Set(this._schedulesDraft[idx].weekArray);
          if (chk.checked) arr.add(d);
          else arr.delete(d);
          this._schedulesDraft[idx].weekArray = [...arr].sort();
        };
      });
    });
    body.querySelectorAll("[data-del-sched]").forEach((b) => {
      b.onclick = () => { this._schedulesDraft.splice(Number(b.dataset.delSched), 1); this._renderScheduleTab(body); };
    });
    body.querySelectorAll("[data-qi]").forEach((row) => {
      const idx = Number(row.dataset.qi);
      row.querySelectorAll("[data-qf]").forEach((inp) => {
        inp.onchange = () => {
          const f = inp.dataset.qf;
          this._quietDraft[idx][f] = f === "enabled" ? inp.checked : inp.value;
        };
      });
    });
    body.querySelectorAll("[data-del-quiet]").forEach((b) => {
      b.onclick = () => { this._quietDraft.splice(Number(b.dataset.delQuiet), 1); this._renderScheduleTab(body); };
    });
    this.shadowRoot.getElementById("sched-add").onclick = () => {
      this._schedulesDraft.push({
        key: `subtask${this._schedulesDraft.length}`,
        validFlag: true,
        triggerTime: "08:00",
        weekArray: [1, 3, 5],
        knifeHeight: 55,
        speed: 0.4,
      });
      this._renderScheduleTab(body);
    };
    this.shadowRoot.getElementById("quiet-add").onclick = () => {
      this._quietDraft.push({ key: `period${this._quietDraft.length}`, enabled: true, start: "22:00", end: "07:00" });
      this._renderScheduleTab(body);
    };
    this.shadowRoot.getElementById("sched-save").onclick = async () => {
      const payload = {
        maxScheduleIndex: Math.max(0, this._schedulesDraft.length - 1),
        scheduleOccupyArray: this._schedulesDraft.map(() => true),
        totalScheduleNum: this._schedulesDraft.length,
      };
      this._schedulesDraft.forEach((s, i) => {
        const existing = this._full?.schedules?.[s.key] || {};
        const existingRcp = existing.requestCoverageParam || {};
        payload[`subtask${i}`] = {
          ...existing,
          validFlag: true,
          triggerTime: s.triggerTime,
          weekArray: s.weekArray,
          requestCoverageParam: {
            ...existingRcp,
            knifeHeight: s.knifeHeight,
            speed: s.speed,
            planSwitch: s.validFlag ? 0 : 1,
          },
        };
      });
      const res = await this._callEsp("libremotion_save_schedules", { kind: "schedules", payload_json: JSON.stringify(payload) }, true);
      if (res?.ok) { this._showToast("Zeitpläne gespeichert"); this._fetchFullState(true); }
    };
    this.shadowRoot.getElementById("quiet-save").onclick = async () => {
      const payload = { totalNoTaskTimeNum: this._quietDraft.length };
      this._quietDraft.forEach((q, i) => {
        payload[`period${i}`] = { enabled: q.enabled, start: q.start, end: q.end };
      });
      const res = await this._callEsp("libremotion_save_schedules", { kind: "quiet_hours", payload_json: JSON.stringify(payload) }, true);
      if (res?.ok) { this._showToast("Ruhezeiten gespeichert"); this._fetchFullState(true); }
    };
  }

  _renderManualTab(body) {
    const armed = this._isOn(ENT.swBlades);
    body.innerHTML = `
      <div class="grid2">
        <div class="cam-box">
          <img id="man-cam-img" alt="Frontkamera Live" />
          <div class="sub" style="margin-top:6px;">Totmann-Sicherung aktiv: Ohne gehaltenen Button stoppt der Mäher nach 0,6 s.</div>
        </div>
        <div class="box">
          <h3>Manuelle Fahrt</h3>
          <div class="field">
            <span>Tempo: <strong id="drv-spd-lbl">${this._driveSpeed.toFixed(2)}</strong> m/s</span>
            <input type="range" id="drv-spd" min="0.1" max="0.6" step="0.05" value="${this._driveSpeed}" />
          </div>
          <div class="field">
            <span>Messer beim Fahren ${armed ? "" : "(erst unter Parameter scharfschalten)"}</span>
            <input type="checkbox" id="drv-blades" ${this._driveBlades && armed ? "checked" : ""} ${armed ? "" : "disabled"} />
          </div>
          <div class="dpad">
            <div></div>
            <button class="btn" data-drv="fwd">▲</button>
            <div></div>
            <button class="btn" data-drv="left">↺</button>
            <button class="btn danger" id="drv-stop">■</button>
            <button class="btn" data-drv="right">↻</button>
            <div></div>
            <button class="btn" data-drv="back">▼</button>
            <div></div>
          </div>
        </div>
      </div>
    `;
    this.shadowRoot.getElementById("drv-spd").oninput = (e) => {
      this._driveSpeed = parseFloat(e.target.value);
      this.shadowRoot.getElementById("drv-spd-lbl").textContent = this._driveSpeed.toFixed(2);
    };
    this.shadowRoot.getElementById("drv-blades").onchange = (e) => {
      this._driveBlades = e.target.checked;
    };
    this.shadowRoot.getElementById("drv-stop").onclick = () => this._stopDrive();
    const vectors = {
      fwd: () => [this._driveSpeed, 0],
      back: () => [-Math.min(this._driveSpeed, 0.25), 0],
      left: () => [0, this._driveAngular],
      right: () => [0, -this._driveAngular],
    };
    body.querySelectorAll("[data-drv]").forEach((btn) => {
      btn.onpointerdown = (e) => {
        e.preventDefault();
        const [lin, ang] = vectors[btn.dataset.drv]();
        this._startDrive(lin, ang);
      };
      btn.onpointerup = () => this._stopDrive();
      btn.onpointerleave = () => this._stopDrive();
      btn.onpointercancel = () => this._stopDrive();
    });
    this._updateCameraImg();
  }
}

if (!customElements.get("libremotion-mower-card")) {
  customElements.define("libremotion-mower-card", LibreMotionMowerCard);
}
window.customCards = window.customCards || [];
if (!window.customCards.some((c) => c.type === "libremotion-mower-card")) {
  window.customCards.push({
    type: "libremotion-mower-card",
    name: "libreMotion Mähroboter",
    description: "Vollständige Steuerung, GPS-Karten-Overlay, Live-Kamera, Editor, Zeitpläne und manuelle Fahrt.",
  });
}
console.info(`LIBREMOTION-MOWER-CARD ${CARD_VERSION}`);
