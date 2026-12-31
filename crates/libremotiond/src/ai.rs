use libremotion_esphome::{AiBridgeHook, SharedBackend};
use libremotion_hw::{
    capture_single_cam0_gray, render_triage_snapshot_png, TriageCaptureContext, TriageDirective,
    TriageVerdictKind,
};
use libremotion_mammotion::crypto::base64_encode;
use libremotion_mammotion::VerifiedTlsStream;
use libremotion_map::{
    build_bev_analysis, compile_proposed_map_diff, AutoMapVlmDecision, BevAnalysis,
    EdgeMarginSummary, ProposedMapDiff,
};
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::fs;
use std::io;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex as StdMutex};
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use tokio::io::{AsyncReadExt, AsyncWriteExt};

const MAX_EVENTS: usize = 25;
const MAX_HTTP_RESPONSE_BYTES: usize = 4 * 1024 * 1024;
const TRIAGE_TIMEOUT: Duration = Duration::from_secs(25);
const AUTOMAP_TIMEOUT: Duration = Duration::from_secs(60);
const TRIAGE_MAX_TOKENS: u32 = 1024;
const AUTOMAP_MAX_TOKENS: u32 = 4096;

const TRIAGE_SYSTEM_PROMPT: &str = "\
You are a lawn mower obstacle triage classifier. \
Inspect the provided front view (real grayscale camera with projected LiDAR points, or synthetic LiDAR perspective plus top-down view) and the cluster telemetry. \
Return ONLY a single JSON object with keys: \
\"verdict\" (one of \"tall_weed_or_grass\", \"animal_or_person\", \"bypassable_clutter\", \"entanglement_or_trap\"), \
\"label\" (short 1-4 word label), \
\"confidence\" (0.0 to 1.0 number), \
\"safety_margin_m\" (0.0 to 1.0 number), \
\"reason\" (one concise sentence). \
When visual evidence is ambiguous or synthetic-only, choose conservatively (\"bypassable_clutter\" for isolated medium clusters, \"animal_or_person\" if silhouette resembles a living creature, \"entanglement_or_trap\" for wires/ropes/mud/dropoffs).";

const AUTOMAP_SYSTEM_PROMPT: &str = "\
You are a metric Bird's-Eye-View (BEV) lawn auto-mapper. \
Inspect the annotated top-down map PNG showing outer boundary edges labeled E0..En, interior obstacle candidates labeled O0..Om, and the dock D. \
Classify every edge surface and every obstacle candidate. \
Return ONLY a single JSON object with keys: \
\"zone_name\" (string), \
\"summary\" (one concise sentence), \
\"preserve_existing_nogo\" (boolean, true unless clearly obsolete), \
\"edges\" (array of {\"id\":\"E0\",\"edge_type\":\"flush_pavers|lawn_edge|mulch_bed|wall_or_fence|gravel|dropoff_or_water\",\"margin_m\":number,\"note\":string}), \
\"obstacles\" (array of {\"id\":\"O0\",\"classification\":\"tree|bush|furniture|structure|noise|tall_grass\",\"keep_nogo\":boolean,\"margin_m\":number,\"note\":string}). Keep every \"note\" under 5 words and return compact JSON with no markdown or prose.";

#[derive(Debug, Clone)]
pub struct AiConfig {
    pub enabled: bool,
    pub base_url: String,
    pub api_key_file: Option<PathBuf>,
    pub triage_model: String,
    pub automap_model: String,
    pub state_file: PathBuf,
    pub events_dir: PathBuf,
    pub default_triage_enabled: bool,
}

impl Default for AiConfig {
    fn default() -> Self {
        Self {
            enabled: false,
            base_url: "https://pwnry.ai/api/ai/v1".to_string(),
            api_key_file: None,
            triage_model: "gemini-3.8-flash".to_string(),
            automap_model: "claude-sonnet-5.5".to_string(),
            state_file: PathBuf::from("/userdata/libremotion-ai.json"),
            events_dir: PathBuf::from("/userdata/ai-events"),
            default_triage_enabled: true,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct AiTriageEvent {
    pub id: String,
    pub ts_ms: u64,
    pub world_xy: [f64; 2],
    pub verdict: String,
    pub label: String,
    pub confidence: f32,
    pub safety_margin_m: f64,
    pub reason: String,
    pub action: String,
    pub applied: bool,
    pub camera_source: String,
    pub model: String,
    pub latency_ms: u64,
    pub png_file: String,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
struct PersistedAiState {
    #[serde(default = "default_true")]
    triage_enabled: bool,
    #[serde(default)]
    events: Vec<AiTriageEvent>,
    #[serde(default)]
    last_verdict: String,
}

fn default_true() -> bool {
    true
}

#[derive(Debug, Clone, Serialize)]
pub struct AutoMapProposalSummary {
    pub zone_name: String,
    pub summary: String,
    pub model: String,
    pub latency_ms: u64,
    pub zone_area_m2: f64,
    pub kept_obstacles: usize,
    pub ignored_obstacles: usize,
    pub edge_summaries: Vec<EdgeMarginSummary>,
    pub outer_polygon: Vec<[f64; 2]>,
    pub proposed_nogo_polygons: Vec<Vec<[f64; 2]>>,
}

struct CachedAutoMapProposal {
    diff: ProposedMapDiff,
    bev_png: Vec<u8>,
    summary: AutoMapProposalSummary,
}

#[derive(Debug, Clone, Serialize)]
pub struct AiSnapshot {
    pub configured: bool,
    pub key_loaded: bool,
    pub base_url: String,
    pub triage_model: String,
    pub automap_model: String,
    pub triage_enabled: bool,
    pub last_verdict: String,
    pub last_error: String,
    pub events_count: usize,
    pub events: Vec<AiTriageEvent>,
    pub has_pending_automap: bool,
    pub pending_automap: Option<AutoMapProposalSummary>,
}

struct AiInner {
    triage_enabled: bool,
    last_verdict: String,
    last_error: String,
    events: Vec<AiTriageEvent>,
    pending_automap: Option<CachedAutoMapProposal>,
    manual_triage_requested: bool,
}

pub struct OpenAiVisionClient {
    base_url: String,
    api_key_file: Option<PathBuf>,
}

impl OpenAiVisionClient {
    pub fn new(base_url: String, api_key_file: Option<PathBuf>) -> Self {
        Self {
            base_url,
            api_key_file,
        }
    }

    pub fn has_key(&self) -> bool {
        self.read_api_key().is_some()
    }

    fn read_api_key(&self) -> Option<String> {
        let path = self.api_key_file.as_ref()?;
        let raw = fs::read_to_string(path).ok()?;
        let trimmed = raw.trim().to_string();
        if trimmed.is_empty() {
            None
        } else {
            Some(trimmed)
        }
    }

    pub async fn chat_json_with_png(
        &self,
        model: &str,
        system_prompt: &str,
        user_text: &str,
        png_bytes: &[u8],
        max_tokens: u32,
        timeout: Duration,
    ) -> Result<Value, String> {
        let api_key = self.read_api_key();
        let (use_tls, host, port, base_path) = parse_base_url(&self.base_url)?;
        let req_path = format!("{}/chat/completions", base_path);
        let img_b64 = base64_encode(png_bytes);
        let data_url = format!("data:image/png;base64,{}", img_b64);

        let payload = json!({
            "model": model,
            "temperature": 0.1,
            "max_tokens": max_tokens,
            "messages": [
                {
                    "role": "system",
                    "content": system_prompt,
                },
                {
                    "role": "user",
                    "content": [
                        { "type": "text", "text": user_text },
                        { "type": "image_url", "image_url": { "url": data_url } }
                    ]
                }
            ]
        });
        let body = serde_json::to_vec(&payload).map_err(|e| format!("encode request: {}", e))?;

        let default_port = if use_tls { 443 } else { 80 };
        let host_header = if port == default_port {
            host.clone()
        } else {
            format!("{}:{}", host, port)
        };
        let auth_header = match api_key {
            Some(ref k) => format!("Authorization: Bearer {}\r\n", k),
            None => String::new(),
        };
        let http_req = format!(
            "POST {} HTTP/1.1\r\n\
             Host: {}\r\n\
             {}\
             Content-Type: application/json\r\n\
             Accept: application/json\r\n\
             Content-Length: {}\r\n\
             Connection: close\r\n\r\n",
            req_path,
            host_header,
            auth_header,
            body.len()
        );

        let raw_resp = tokio::time::timeout(timeout, async {
            let mut out = Vec::with_capacity(8192);
            let mut chunk = [0u8; 4096];
            if use_tls {
                let mut tls = VerifiedTlsStream::connect(&host, port, None)
                    .await
                    .map_err(|e| format!("TLS connect {}:{} failed: {}", host, port, e))?;
                tls.write_all(http_req.as_bytes())
                    .await
                    .map_err(|e| format!("TLS write headers failed: {}", e))?;
                tls.write_all(&body)
                    .await
                    .map_err(|e| format!("TLS write body failed: {}", e))?;
                tls.flush()
                    .await
                    .map_err(|e| format!("TLS flush failed: {}", e))?;
                loop {
                    let n = tls
                        .read(&mut chunk)
                        .await
                        .map_err(|e| format!("TLS read failed: {}", e))?;
                    if n == 0 {
                        break;
                    }
                    out.extend_from_slice(&chunk[..n]);
                    if out.len() > MAX_HTTP_RESPONSE_BYTES {
                        return Err("AI HTTP response exceeded size limit".to_string());
                    }
                }
            } else {
                let mut tcp = tokio::net::TcpStream::connect((host.as_str(), port))
                    .await
                    .map_err(|e| format!("HTTP connect {}:{} failed: {}", host, port, e))?;
                tcp.write_all(http_req.as_bytes())
                    .await
                    .map_err(|e| format!("HTTP write headers failed: {}", e))?;
                tcp.write_all(&body)
                    .await
                    .map_err(|e| format!("HTTP write body failed: {}", e))?;
                tcp.flush()
                    .await
                    .map_err(|e| format!("HTTP flush failed: {}", e))?;
                loop {
                    let n = tcp
                        .read(&mut chunk)
                        .await
                        .map_err(|e| format!("HTTP read failed: {}", e))?;
                    if n == 0 {
                        break;
                    }
                    out.extend_from_slice(&chunk[..n]);
                    if out.len() > MAX_HTTP_RESPONSE_BYTES {
                        return Err("AI HTTP response exceeded size limit".to_string());
                    }
                }
            }
            Ok::<Vec<u8>, String>(out)
        })
        .await
        .map_err(|_| format!("AI gateway request timed out after {}s", timeout.as_secs()))??;

        let hdr_end = raw_resp
            .windows(4)
            .position(|w| w == b"\r\n\r\n")
            .ok_or_else(|| "malformed HTTP response (missing header terminator)".to_string())?;
        let hdr_text = String::from_utf8_lossy(&raw_resp[..hdr_end]);
        let mut lines = hdr_text.split("\r\n");
        let status_line = lines.next().unwrap_or("");
        let status_code = status_line
            .split_whitespace()
            .nth(1)
            .and_then(|s| s.parse::<u16>().ok())
            .ok_or_else(|| format!("malformed HTTP status line: {}", status_line))?;

        let mut is_chunked = false;
        for line in lines {
            if let Some((k, v)) = line.split_once(':') {
                if k.trim().eq_ignore_ascii_case("transfer-encoding")
                    && v.to_ascii_lowercase().contains("chunked")
                {
                    is_chunked = true;
                }
            }
        }

        let raw_body = &raw_resp[hdr_end + 4..];
        let decoded_body = if is_chunked {
            decode_chunked_body(raw_body)?
        } else {
            raw_body.to_vec()
        };

        if !(200..=299).contains(&status_code) {
            let preview = String::from_utf8_lossy(&decoded_body);
            let short: String = preview.chars().take(240).collect();
            return Err(format!("AI gateway HTTP {}: {}", status_code, short.trim()));
        }

        let outer: Value = serde_json::from_slice(&decoded_body)
            .map_err(|e| format!("invalid AI JSON envelope: {}", e))?;
        let content_val = outer
            .get("choices")
            .and_then(Value::as_array)
            .and_then(|a| a.first())
            .and_then(|c| c.get("message"))
            .and_then(|m| m.get("content"))
            .ok_or_else(|| "AI response missing choices[0].message.content".to_string())?;

        let content_str = if let Some(s) = content_val.as_str() {
            s.to_string()
        } else if let Some(arr) = content_val.as_array() {
            arr.iter()
                .filter_map(|part| part.get("text").and_then(Value::as_str))
                .collect::<Vec<_>>()
                .join("\n")
        } else {
            return Err("AI response content had unsupported JSON type".to_string());
        };

        let finish_reason = outer
            .get("choices")
            .and_then(Value::as_array)
            .and_then(|a| a.first())
            .and_then(|c| c.get("finish_reason"))
            .and_then(Value::as_str);

        let json_slice = extract_json_object(&content_str).map_err(|e| match finish_reason {
            Some(reason) => format!("{} (finish_reason={})", e, reason),
            None => e,
        })?;
        serde_json::from_str::<Value>(&json_slice)
            .map_err(|e| format!("invalid JSON inside AI content: {}", e))
    }
}

pub struct AiController {
    config: AiConfig,
    client: OpenAiVisionClient,
    inner: StdMutex<AiInner>,
}

impl AiController {
    pub fn new(config: AiConfig) -> Self {
        let loaded = load_state(&config.state_file);
        let (triage_enabled, events, last_verdict) = match loaded {
            Some(st) => (st.triage_enabled, st.events, st.last_verdict),
            None => (config.default_triage_enabled, Vec::new(), String::new()),
        };
        let client = OpenAiVisionClient::new(config.base_url.clone(), config.api_key_file.clone());
        Self {
            config,
            client,
            inner: StdMutex::new(AiInner {
                triage_enabled,
                last_verdict,
                last_error: String::new(),
                events,
                pending_automap: None,
                manual_triage_requested: false,
            }),
        }
    }

    pub fn is_enabled(&self) -> bool {
        self.config.enabled
    }

    pub fn snapshot(&self) -> AiSnapshot {
        let guard = self.inner.lock().unwrap();
        let pending = guard.pending_automap.as_ref().map(|p| p.summary.clone());
        AiSnapshot {
            configured: self.config.enabled,
            key_loaded: self.client.has_key(),
            base_url: self.config.base_url.clone(),
            triage_model: self.config.triage_model.clone(),
            automap_model: self.config.automap_model.clone(),
            triage_enabled: guard.triage_enabled,
            last_verdict: if guard.last_verdict.is_empty() {
                "idle".to_string()
            } else {
                guard.last_verdict.clone()
            },
            last_error: guard.last_error.clone(),
            events_count: guard.events.len(),
            events: guard.events.clone(),
            has_pending_automap: pending.is_some(),
            pending_automap: pending,
        }
    }

    pub fn events_count(&self) -> usize {
        self.inner.lock().unwrap().events.len()
    }

    pub fn clear_events(&self) {
        let files_to_remove: Vec<PathBuf> = {
            let mut guard = self.inner.lock().unwrap();
            let out = guard
                .events
                .iter()
                .map(|e| self.config.events_dir.join(&e.png_file))
                .collect();
            guard.events.clear();
            guard.last_verdict.clear();
            guard.last_error.clear();
            let _ = persist_state(&self.config.state_file, &guard);
            out
        };
        for p in files_to_remove {
            let _ = fs::remove_file(p);
        }
    }

    pub fn read_event_png(&self, id: &str) -> Result<Vec<u8>, String> {
        if !is_safe_event_id(id) {
            return Err("invalid event id".to_string());
        }
        let png_name = {
            let guard = self.inner.lock().unwrap();
            guard
                .events
                .iter()
                .find(|e| e.id == id)
                .map(|e| e.png_file.clone())
                .ok_or_else(|| "event not found".to_string())?
        };
        if !is_safe_png_name(&png_name) {
            return Err("invalid snapshot filename".to_string());
        }
        fs::read(self.config.events_dir.join(png_name))
            .map_err(|e| format!("snapshot unavailable: {}", e))
    }

    pub fn read_pending_bev_png(&self) -> Option<Vec<u8>> {
        self.inner
            .lock()
            .unwrap()
            .pending_automap
            .as_ref()
            .map(|p| p.bev_png.clone())
    }

    pub fn discard_automap(&self) -> bool {
        let mut guard = self.inner.lock().unwrap();
        guard.pending_automap.take().is_some()
    }

    pub async fn sync_backend_status(&self, backend: &SharedBackend) {
        let (enabled, triage_enabled, verdict, count) = {
            let guard = self.inner.lock().unwrap();
            let v = if guard.last_verdict.is_empty() {
                "idle".to_string()
            } else {
                guard.last_verdict.clone()
            };
            (
                self.config.enabled,
                guard.triage_enabled,
                v,
                guard.events.len(),
            )
        };
        backend
            .lock()
            .await
            .set_ai_status_summary(enabled, triage_enabled, &verdict, count);
    }

    pub async fn triage_now(
        &self,
        backend: &SharedBackend,
        apply: bool,
    ) -> Result<AiTriageEvent, String> {
        if !self.config.enabled {
            return Err("AI integration is disabled".to_string());
        }
        let ctx = backend.lock().await.prepare_triage_capture();
        self.run_triage_for_context(backend, ctx, apply).await
    }

    pub async fn run_triage_for_context(
        &self,
        backend: &SharedBackend,
        ctx: TriageCaptureContext,
        apply: bool,
    ) -> Result<AiTriageEvent, String> {
        if !self.config.enabled {
            return Err("AI integration is disabled".to_string());
        }

        // Prefer the cached frame from the persistent X5 camera worker; only open directly if absent.
        let live_gray = if let Some(cached) = ctx.cached_gray.clone() {
            Some(cached)
        } else if let Some(dev) = ctx.cam0_device.clone() {
            tokio::task::spawn_blocking(move || {
                capture_single_cam0_gray(&dev, Path::new("/dev/i2c-4")).ok()
            })
            .await
            .ok()
            .flatten()
        } else {
            None
        };

        let (png_bytes, camera_source) = render_triage_snapshot_png(
            &ctx,
            live_gray
                .as_ref()
                .map(|(w, h, buf)| (*w, *h, buf.as_slice())),
        );

        let user_prompt = format!(
            "Classify this mower front obstacle.\n\
             source={}\n\
             nav_phase={}\n\
             distance_m={:.2}\n\
             height_above_ground_m={:.2}\n\
             approx_radius_m={:.2}\n\
             point_count={}\n\
             pose_xy_yaw=({:.2}, {:.2}, {:.1}deg)\n\
             cluster_world_xy=({:.2}, {:.2})",
            camera_source,
            ctx.nav_phase,
            ctx.cluster.edge_distance_m,
            ctx.cluster.height_above_ground_m,
            ctx.cluster.approx_radius_m,
            ctx.cluster.point_count,
            ctx.pose.x,
            ctx.pose.y,
            ctx.pose.yaw.to_degrees(),
            ctx.world_xy[0],
            ctx.world_xy[1],
        );

        let started = SystemTime::now();
        let res = self
            .client
            .chat_json_with_png(
                &self.config.triage_model,
                TRIAGE_SYSTEM_PROMPT,
                &user_prompt,
                &png_bytes,
                TRIAGE_MAX_TOKENS,
                TRIAGE_TIMEOUT,
            )
            .await;
        let latency_ms = started.elapsed().map(|d| d.as_millis() as u64).unwrap_or(0);

        let parsed = match res {
            Ok(v) => v,
            Err(e) => {
                self.inner.lock().unwrap().last_error = e.clone();
                return Err(e);
            }
        };

        let raw_verdict = parsed
            .get("verdict")
            .and_then(Value::as_str)
            .unwrap_or("bypassable_clutter");
        let verdict_kind = TriageVerdictKind::from_label(raw_verdict);
        let label = parsed
            .get("label")
            .and_then(Value::as_str)
            .unwrap_or(verdict_kind.as_str())
            .trim()
            .to_string();
        let confidence = parsed
            .get("confidence")
            .and_then(Value::as_f64)
            .unwrap_or(0.5)
            .clamp(0.0, 1.0) as f32;
        let safety_margin_m = parsed
            .get("safety_margin_m")
            .and_then(Value::as_f64)
            .unwrap_or(0.25)
            .clamp(0.0, 1.0);
        let reason = parsed
            .get("reason")
            .and_then(Value::as_str)
            .unwrap_or("")
            .trim()
            .to_string();

        let directive = TriageDirective {
            verdict: verdict_kind,
            label: label.clone(),
            confidence,
            safety_margin_m,
            reason: reason.clone(),
            world_xy: ctx.world_xy,
            approx_radius_m: ctx.cluster.approx_radius_m,
        };

        let action = if apply {
            match backend.lock().await.apply_triage_directive(&directive) {
                Ok(a) => a,
                Err(e) => format!("apply_failed:{}", e),
            }
        } else {
            "preview_only".to_string()
        };

        let ts_ms = now_ms();
        let id = format!("evt-{}-{}", ts_ms, ctx.cluster.point_count);
        let png_file = format!("{}.png", id);

        if let Err(e) = fs::create_dir_all(&self.config.events_dir) {
            eprintln!("ai: failed to create events dir: {}", e);
        } else if let Err(e) = atomic_write_bytes(&self.config.events_dir.join(&png_file), &png_bytes)
        {
            eprintln!("ai: failed to save triage snapshot: {}", e);
        }

        let event = AiTriageEvent {
            id,
            ts_ms,
            world_xy: ctx.world_xy,
            verdict: verdict_kind.as_str().to_string(),
            label,
            confidence,
            safety_margin_m,
            reason,
            action,
            applied: apply,
            camera_source,
            model: self.config.triage_model.clone(),
            latency_ms,
            png_file,
        };

        let pruned_files: Vec<PathBuf> = {
            let mut guard = self.inner.lock().unwrap();
            guard.last_verdict = format!("{} ({:.0}%)", event.verdict, event.confidence * 100.0);
            guard.last_error.clear();
            guard.events.insert(0, event.clone());
            let mut pruned = Vec::new();
            while guard.events.len() > MAX_EVENTS {
                if let Some(old) = guard.events.pop() {
                    pruned.push(self.config.events_dir.join(old.png_file));
                }
            }
            let _ = persist_state(&self.config.state_file, &guard);
            pruned
        };
        for p in pruned_files {
            let _ = fs::remove_file(p);
        }

        self.sync_backend_status(backend).await;
        Ok(event)
    }

    pub async fn propose_automap(
        &self,
        backend: &SharedBackend,
    ) -> Result<AutoMapProposalSummary, String> {
        if !self.config.enabled {
            return Err("AI integration is disabled".to_string());
        }

        let (garden_clone, analysis): (_, BevAnalysis) = {
            let guard = backend.lock().await;
            let g = guard.garden().clone();
            let a = build_bev_analysis(&g, None).map_err(|e| e.to_string())?;
            (g, a)
        };

        let edges_meta: Vec<Value> = analysis
            .edges
            .iter()
            .map(|e| {
                json!({
                    "id": e.id,
                    "length_m": (e.length_m * 100.0).round() / 100.0,
                    "midpoint": [(e.midpoint[0] * 100.0).round() / 100.0, (e.midpoint[1] * 100.0).round() / 100.0],
                })
            })
            .collect();
        let obs_meta: Vec<Value> = analysis
            .obstacles
            .iter()
            .map(|o| {
                json!({
                    "id": o.id,
                    "area_m2": (o.area_m2 * 100.0).round() / 100.0,
                    "max_height_m": (o.max_height_m * 100.0).round() / 100.0,
                    "centroid": [(o.centroid[0] * 100.0).round() / 100.0, (o.centroid[1] * 100.0).round() / 100.0],
                })
            })
            .collect();
        let user_prompt = format!(
            "Classify all labeled boundary edges and obstacle candidates in this BEV map.\n\
             resolution_m_per_px={:.3}\n\
             image_size={}x{}\n\
             edges={}\n\
             obstacles={}",
            analysis.resolution_m,
            analysis.width,
            analysis.height,
            serde_json::to_string(&edges_meta).unwrap_or_else(|_| "[]".to_string()),
            serde_json::to_string(&obs_meta).unwrap_or_else(|_| "[]".to_string()),
        );

        let started = SystemTime::now();
        let raw_val = match self
            .client
            .chat_json_with_png(
                &self.config.automap_model,
                AUTOMAP_SYSTEM_PROMPT,
                &user_prompt,
                &analysis.bev_png,
                AUTOMAP_MAX_TOKENS,
                AUTOMAP_TIMEOUT,
            )
            .await
        {
            Ok(v) => v,
            Err(e) => {
                self.inner.lock().unwrap().last_error = e.clone();
                return Err(e);
            }
        };
        let latency_ms = started.elapsed().map(|d| d.as_millis() as u64).unwrap_or(0);

        let vlm_decision: AutoMapVlmDecision = serde_json::from_value(raw_val)
            .map_err(|e| format!("invalid auto-map decision JSON: {}", e))?;
        let diff = compile_proposed_map_diff(&garden_clone, &analysis, &vlm_decision);

        let nogo_polys: Vec<Vec<[f64; 2]>> = diff
            .manual_no_go_zones
            .elements
            .iter()
            .map(|e| e.polygon())
            .collect();

        let summary = AutoMapProposalSummary {
            zone_name: diff.zone_name.clone(),
            summary: diff.summary.clone(),
            model: self.config.automap_model.clone(),
            latency_ms,
            zone_area_m2: diff.zone_area_m2,
            kept_obstacles: diff.kept_obstacles,
            ignored_obstacles: diff.ignored_obstacles,
            edge_summaries: diff.edge_summaries.clone(),
            outer_polygon: analysis.outer_polygon.clone(),
            proposed_nogo_polygons: nogo_polys,
        };

        let mut guard = self.inner.lock().unwrap();
        guard.last_error.clear();
        guard.pending_automap = Some(CachedAutoMapProposal {
            diff,
            bev_png: analysis.bev_png,
            summary: summary.clone(),
        });
        Ok(summary)
    }

    pub async fn apply_automap(&self, backend: &SharedBackend) -> Result<AutoMapProposalSummary, String> {
        let proposal = {
            let mut guard = self.inner.lock().unwrap();
            guard
                .pending_automap
                .take()
                .ok_or_else(|| "no pending AI auto-map proposal".to_string())?
        };
        let mut zones = proposal.diff.zones.clone();
        zones.ensure_visual_hashes();
        let mut nogo = proposal.diff.manual_no_go_zones.clone();
        nogo.ensure_visual_hashes();
        let road = proposal.diff.connect_road.clone();

        let save_res = {
            let mut guard = backend.lock().await;
            guard.garden_mut().zones = zones;
            guard.garden_mut().manual_no_go_zones = nogo;
            guard.garden_mut().connect_road = road;
            let r = guard
                .garden()
                .save_zones()
                .and_then(|()| guard.garden().save_no_go_zones())
                .and_then(|()| guard.garden().save_connect_road());
            guard.on_garden_mutated();
            r
        };
        if let Err(e) = save_res {
            self.inner.lock().unwrap().pending_automap = Some(proposal);
            return Err(format!("failed saving proposed map: {}", e));
        }
        Ok(proposal.summary)
    }
}

impl AiBridgeHook for AiController {
    fn triage_enabled(&self) -> bool {
        self.inner.lock().unwrap().triage_enabled
    }

    fn last_verdict(&self) -> String {
        let guard = self.inner.lock().unwrap();
        if guard.last_verdict.is_empty() {
            "idle".to_string()
        } else {
            guard.last_verdict.clone()
        }
    }

    fn set_triage_enabled(&self, enabled: bool) {
        let mut guard = self.inner.lock().unwrap();
        guard.triage_enabled = enabled;
        let _ = persist_state(&self.config.state_file, &guard);
    }

    fn request_triage_now(&self) {
        self.inner.lock().unwrap().manual_triage_requested = true;
    }
}

pub async fn run_ai_triage_worker(ai: Arc<AiController>, backend: SharedBackend) {
    let mut ticker = tokio::time::interval(Duration::from_millis(500));
    ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    loop {
        ticker.tick().await;
        if !ai.is_enabled() {
            continue;
        }
        let manual_req = {
            let mut guard = ai.inner.lock().unwrap();
            let req = guard.manual_triage_requested;
            guard.manual_triage_requested = false;
            req
        };
        if manual_req {
            if let Err(e) = ai.triage_now(&backend, false).await {
                eprintln!("ai manual triage error: {}", e);
            }
            ai.sync_backend_status(&backend).await;
            continue;
        }
        if !ai.triage_enabled() {
            continue;
        }
        let pending = backend.lock().await.pending_obstacle_triage();
        if let Some(ctx) = pending {
            if let Err(e) = ai.run_triage_for_context(&backend, ctx, true).await {
                eprintln!("ai triage worker error: {}", e);
            }
            ai.sync_backend_status(&backend).await;
        }
    }
}

pub fn parse_base_url(raw: &str) -> Result<(bool, String, u16, String), String> {
    let trimmed = raw.trim();
    let (use_tls, rest, default_port) = if let Some(r) = trimmed.strip_prefix("https://") {
        (true, r, 443u16)
    } else if let Some(r) = trimmed.strip_prefix("http://") {
        (false, r, 80u16)
    } else {
        return Err("AI base URL must start with http:// or https://".to_string());
    };
    if rest.is_empty() || rest.chars().any(|c| c.is_whitespace() || c.is_control()) {
        return Err("AI base URL contains invalid characters".to_string());
    }
    let (authority, path) = match rest.find('/') {
        Some(idx) => (&rest[..idx], rest[idx..].trim_end_matches('/')),
        None => (rest, ""),
    };
    if authority.is_empty() {
        return Err("AI base URL missing host".to_string());
    }
    let (host, port) = if let Some((h, p)) = authority.rsplit_once(':') {
        if h.contains(']') || !h.contains(':') {
            let parsed = p
                .parse::<u16>()
                .map_err(|_| format!("invalid port in AI base URL: {}", p))?;
            (h.to_string(), parsed)
        } else {
            (authority.to_string(), default_port)
        }
    } else {
        (authority.to_string(), default_port)
    };
    if host.is_empty() {
        return Err("AI base URL host is empty".to_string());
    }
    Ok((use_tls, host, port, path.to_string()))
}

pub fn parse_https_url(raw: &str) -> Result<(String, u16, String), String> {
    let (use_tls, host, port, path) = parse_base_url(raw)?;
    if !use_tls {
        return Err("AI base URL must start with https://".to_string());
    }
    Ok((host, port, path))
}

pub fn decode_chunked_body(raw: &[u8]) -> Result<Vec<u8>, String> {
    let mut out = Vec::new();
    let mut pos = 0usize;
    loop {
        let rel_end = raw[pos..]
            .windows(2)
            .position(|w| w == b"\r\n")
            .ok_or_else(|| "truncated chunk size line".to_string())?;
        let line = std::str::from_utf8(&raw[pos..pos + rel_end])
            .map_err(|_| "non-UTF8 chunk size line".to_string())?;
        let hex_part = line.split(';').next().unwrap_or("").trim();
        let size = usize::from_str_radix(hex_part, 16)
            .map_err(|_| format!("invalid chunk size '{}'", hex_part))?;
        pos += rel_end + 2;
        if size == 0 {
            break;
        }
        if pos + size > raw.len() {
            return Err("truncated chunk payload".to_string());
        }
        out.extend_from_slice(&raw[pos..pos + size]);
        pos += size;
        if raw.get(pos..pos + 2) == Some(b"\r\n") {
            pos += 2;
        } else {
            return Err("missing CRLF after chunk payload".to_string());
        }
    }
    Ok(out)
}

pub fn extract_json_object(raw: &str) -> Result<String, String> {
    let mut s = raw.trim();
    if let Some(rest) = s.strip_prefix("```") {
        let rest = rest
            .strip_prefix("json")
            .or_else(|| rest.strip_prefix("JSON"))
            .unwrap_or(rest);
        let rest = rest.trim_start_matches(['\r', '\n', ' ', '\t']);
        s = if let Some(idx) = rest.rfind("```") {
            rest[..idx].trim()
        } else {
            rest.trim()
        };
    }

    let bytes = s.as_bytes();
    let start = bytes
        .iter()
        .position(|&b| b == b'{')
        .ok_or_else(|| "no JSON object found in model output".to_string())?;
    let mut depth = 0usize;
    let mut in_str = false;
    let mut escaped = false;
    for (offset, &b) in bytes[start..].iter().enumerate() {
        if in_str {
            if escaped {
                escaped = false;
            } else if b == b'\\' {
                escaped = true;
            } else if b == b'"' {
                in_str = false;
            }
            continue;
        }
        match b {
            b'"' => in_str = true,
            b'{' => depth += 1,
            b'}' => {
                depth = depth.saturating_sub(1);
                if depth == 0 {
                    return Ok(s[start..=start + offset].to_string());
                }
            }
            _ => {}
        }
    }
    Err("unterminated JSON object in model output".to_string())
}

fn is_safe_event_id(id: &str) -> bool {
    !id.is_empty()
        && id.len() <= 64
        && id
            .bytes()
            .all(|b| b.is_ascii_alphanumeric() || b == b'-' || b == b'_')
}

fn is_safe_png_name(name: &str) -> bool {
    match name.strip_suffix(".png") {
        Some(stem) => is_safe_event_id(stem),
        None => false,
    }
}

fn now_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

fn load_state(path: &Path) -> Option<PersistedAiState> {
    let raw = fs::read(path).ok()?;
    serde_json::from_slice(&raw).ok()
}

fn persist_state(path: &Path, inner: &AiInner) -> io::Result<()> {
    let st = PersistedAiState {
        triage_enabled: inner.triage_enabled,
        events: inner.events.clone(),
        last_verdict: inner.last_verdict.clone(),
    };
    let bytes = serde_json::to_vec_pretty(&st)
        .map_err(|e| io::Error::new(io::ErrorKind::InvalidData, e))?;
    atomic_write_bytes(path, &bytes)
}

fn atomic_write_bytes(path: &Path, bytes: &[u8]) -> io::Result<()> {
    if let Some(parent) = path.parent() {
        fs::create_dir_all(parent)?;
    }
    let tmp = path.with_extension("tmp");
    fs::write(&tmp, bytes)?;
    fs::rename(&tmp, path)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_https_urls() {
        assert_eq!(
            parse_https_url("https://pwnry.ai/api/ai/v1/").unwrap(),
            ("pwnry.ai".to_string(), 443, "/api/ai/v1".to_string())
        );
        assert_eq!(
            parse_https_url("https://example.test:8443/v1").unwrap(),
            ("example.test".to_string(), 8443, "/v1".to_string())
        );
        assert!(parse_https_url("http://insecure.example/v1").is_err());
        assert!(parse_https_url("https://").is_err());
        assert_eq!(
            parse_base_url("http://192.168.1.50:11434/v1/").unwrap(),
            (false, "192.168.1.50".to_string(), 11434, "/v1".to_string())
        );
        assert_eq!(
            parse_base_url("http://ollama.local/v1").unwrap(),
            (false, "ollama.local".to_string(), 80, "/v1".to_string())
        );
        assert!(parse_base_url("ftp://example.test/v1").is_err());
    }

    #[test]
    fn decodes_chunked_http_bodies() {
        let raw = b"5;ext=1\r\nhello\r\n6\r\n world\r\n0\r\n\r\n";
        assert_eq!(decode_chunked_body(raw).unwrap(), b"hello world");
        assert!(decode_chunked_body(b"4\r\nab\r\n").is_err());
    }

    #[test]
    fn extracts_json_from_plain_fenced_and_prose() {
        let plain = r#"{"verdict":"tall_weed_or_grass","confidence":0.91}"#;
        assert_eq!(extract_json_object(plain).unwrap(), plain);

        let fenced = "```json\n{\"verdict\":\"animal_or_person\",\"reason\":\"a {cat}\"}\n```";
        assert_eq!(
            extract_json_object(fenced).unwrap(),
            r#"{"verdict":"animal_or_person","reason":"a {cat}"}"#
        );

        let prose = "Sure, here is the classification:\n{\"a\":{\"b\":1},\"c\":2}\nHope that helps.";
        assert_eq!(
            extract_json_object(prose).unwrap(),
            r#"{"a":{"b":1},"c":2}"#
        );

        assert!(extract_json_object("no json here").is_err());
        assert!(extract_json_object("{\"unterminated\":1").is_err());
    }

    #[test]
    fn rejects_path_traversal_event_ids() {
        assert!(is_safe_event_id("evt-1700000000-12"));
        assert!(!is_safe_event_id("../etc/passwd"));
        assert!(!is_safe_event_id("a/b"));
        assert!(!is_safe_event_id(""));
        assert!(is_safe_png_name("evt-123.png"));
        assert!(!is_safe_png_name("../evt-123.png"));
    }
}
