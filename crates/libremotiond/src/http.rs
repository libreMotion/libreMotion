use crate::ai::AiController;
use libremotion_esphome::SharedBackend;
use libremotion_hw::{
    all_mower_models, MowerCommand, MowerModelProfile, ParamUpdate, RainTactics,
};
use libremotion_mammotion::config::DEFAULT_PAIRING_WINDOW_SEC;
use libremotion_mammotion::{perform_safe_user_reset, MammotionCompatController};
use libremotion_map::{
    optimize_garden_boundaries, render_map_png, BackupBundle, ConnectRoadFile, ElementsFile,
    NoMowerPeriodFile, PlanOptions, RenderOptions, RobotMarker, TaskScheduleFile,
};
use serde_json::{json, Value};
use std::collections::HashMap;
use std::fs;
use std::sync::Arc;
use std::time::Duration;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream};

const INDEX_HTML: &str = include_str!("../../../web/index.html");
const APP_JS: &str = include_str!("../../../web/app.js");
const STYLES_CSS: &str = include_str!("../../../web/styles.css");

#[derive(Clone)]
pub struct HttpConfig {
    pub node_name: String,
    pub esphome_port: u16,
    pub model: &'static MowerModelProfile,
    pub mammotion: Option<Arc<MammotionCompatController>>,
    pub ai: Option<Arc<AiController>>,
}

pub async fn run_http_server(
    listener: TcpListener,
    config: HttpConfig,
    backend: SharedBackend,
) -> std::io::Result<()> {
    loop {
        let (stream, _) = listener.accept().await?;
        let be = backend.clone();
        let cfg = config.clone();
        tokio::spawn(async move {
            let _ = handle_connection(stream, be, cfg).await;
        });
    }
}

struct HttpRequest {
    method: String,
    path: String,
    query: HashMap<String, String>,
    body: Vec<u8>,
}

async fn read_request(stream: &mut TcpStream) -> std::io::Result<Option<HttpRequest>> {
    let mut buf = Vec::with_capacity(4096);
    let mut tmp = [0u8; 4096];
    let header_end;
    loop {
        let n = stream.read(&mut tmp).await?;
        if n == 0 {
            return Ok(None);
        }
        buf.extend_from_slice(&tmp[..n]);
        if let Some(pos) = find_double_crlf(&buf) {
            header_end = pos;
            break;
        }
        if buf.len() > 65_536 {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidData,
                "headers too large",
            ));
        }
    }

    let header_text = String::from_utf8_lossy(&buf[..header_end]);
    let mut lines = header_text.split("\r\n");
    let req_line = lines.next().unwrap_or("");
    let mut parts = req_line.split_whitespace();
    let method = parts.next().unwrap_or("GET").to_uppercase();
    let raw_target = parts.next().unwrap_or("/");

    let (path, query) = split_target(raw_target);

    let mut content_length = 0usize;
    for line in lines {
        if let Some((k, v)) = line.split_once(':') {
            if k.trim().eq_ignore_ascii_case("content-length") {
                content_length = v.trim().parse::<usize>().unwrap_or(0);
            }
        }
    }

    if content_length > 32 * 1024 * 1024 {
        return Err(std::io::Error::new(
            std::io::ErrorKind::InvalidData,
            "request body too large",
        ));
    }

    let body_start = header_end + 4;
    let mut body = if buf.len() > body_start {
        buf[body_start..].to_vec()
    } else {
        Vec::new()
    };

    while body.len() < content_length {
        let n = stream.read(&mut tmp).await?;
        if n == 0 {
            break;
        }
        body.extend_from_slice(&tmp[..n]);
    }
    body.truncate(content_length);

    Ok(Some(HttpRequest {
        method,
        path,
        query,
        body,
    }))
}

fn find_double_crlf(data: &[u8]) -> Option<usize> {
    data.windows(4).position(|w| w == b"\r\n\r\n")
}

fn split_target(target: &str) -> (String, HashMap<String, String>) {
    let (path, qs) = match target.split_once('?') {
        Some((p, q)) => (p, Some(q)),
        None => (target, None),
    };
    let mut query = HashMap::new();
    if let Some(qs) = qs {
        for pair in qs.split('&') {
            if let Some((k, v)) = pair.split_once('=') {
                query.insert(percent_decode(k), percent_decode(v));
            } else if !pair.is_empty() {
                query.insert(percent_decode(pair), String::new());
            }
        }
    }
    (path.to_string(), query)
}

fn percent_decode(s: &str) -> String {
    let bytes = s.as_bytes();
    let mut out = Vec::with_capacity(bytes.len());
    let mut i = 0;
    while i < bytes.len() {
        if bytes[i] == b'%' && i + 2 < bytes.len() {
            if let Ok(hex) = std::str::from_utf8(&bytes[i + 1..i + 3]) {
                if let Ok(val) = u8::from_str_radix(hex, 16) {
                    out.push(val);
                    i += 3;
                    continue;
                }
            }
        } else if bytes[i] == b'+' {
            out.push(b' ');
            i += 1;
            continue;
        }
        out.push(bytes[i]);
        i += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}

async fn write_response(
    stream: &mut TcpStream,
    status: u16,
    reason: &str,
    content_type: &str,
    body: &[u8],
    extra_headers: &[(&str, &str)],
) -> std::io::Result<()> {
    let mut head = format!(
        "HTTP/1.1 {} {}\r\n\
         Content-Type: {}\r\n\
         Content-Length: {}\r\n\
         Access-Control-Allow-Origin: *\r\n\
         Access-Control-Allow-Methods: GET, POST, PUT, OPTIONS\r\n\
         Access-Control-Allow-Headers: Content-Type\r\n\
         Connection: close\r\n",
        status,
        reason,
        content_type,
        body.len()
    );
    for (k, v) in extra_headers {
        head.push_str(&format!("{}: {}\r\n", k, v));
    }
    head.push_str("\r\n");
    stream.write_all(head.as_bytes()).await?;
    stream.write_all(body).await?;
    stream.flush().await
}

async fn write_json(stream: &mut TcpStream, status: u16, value: &Value) -> std::io::Result<()> {
    let reason = match status {
        200 => "OK",
        400 => "Bad Request",
        404 => "Not Found",
        500 => "Internal Server Error",
        _ => "OK",
    };
    let bytes = serde_json::to_vec(value).unwrap_or_else(|_| b"{}".to_vec());
    write_response(
        stream,
        status,
        reason,
        "application/json; charset=utf-8",
        &bytes,
        &[("Cache-Control", "no-store")],
    )
    .await
}

async fn handle_connection(
    mut stream: TcpStream,
    backend: SharedBackend,
    config: HttpConfig,
) -> std::io::Result<()> {
    let Some(req) = read_request(&mut stream).await? else {
        return Ok(());
    };

    if req.method == "OPTIONS" {
        return write_response(&mut stream, 204, "No Content", "text/plain", &[], &[]).await;
    }

    match (req.method.as_str(), req.path.as_str()) {
        ("GET", "/") | ("GET", "/index.html") => {
            write_response(
                &mut stream,
                200,
                "OK",
                "text/html; charset=utf-8",
                INDEX_HTML.as_bytes(),
                &[("Cache-Control", "no-cache")],
            )
            .await
        }
        ("GET", "/app.js") => {
            write_response(
                &mut stream,
                200,
                "OK",
                "application/javascript; charset=utf-8",
                APP_JS.as_bytes(),
                &[("Cache-Control", "no-cache")],
            )
            .await
        }
        ("GET", "/styles.css") => {
            write_response(
                &mut stream,
                200,
                "OK",
                "text/css; charset=utf-8",
                STYLES_CSS.as_bytes(),
                &[("Cache-Control", "no-cache")],
            )
            .await
        }
        ("GET", "/api/status") => {
            let st = backend.lock().await.get_state();
            write_json(
                &mut stream,
                200,
                &json!({
                    "ok": true,
                    "node_name": config.node_name,
                    "esphome_port": config.esphome_port,
                    "model": config.model.slug,
                    "model_name": config.model.display_name,
                    "mode": st.mode,
                    "battery_pct": st.battery_pct,
                    "docked": st.docked,
                }),
            )
            .await
        }
        ("GET", "/api/models") => {
            write_json(
                &mut stream,
                200,
                &json!({
                    "active_model": config.model.slug,
                    "models": all_mower_models(),
                }),
            )
            .await
        }
        ("GET", "/api/state") => {
            let st = backend.lock().await.get_state();
            let val = json!({
                "state": st,
                "node_name": config.node_name,
                "esphome_port": config.esphome_port,
            });
            write_json(&mut stream, 200, &val).await
        }
        ("GET", "/api/mammotion") => {
            if let Some(ctrl) = config.mammotion.as_ref() {
                write_json(&mut stream, 200, &json!(ctrl.snapshot())).await
            } else {
                write_json(
                    &mut stream,
                    200,
                    &json!({
                        "configured": false,
                        "creds_loaded": false,
                        "cloud_enabled": false,
                        "ble_enabled": false,
                        "cloud_connected": false,
                        "ble_advertising": false,
                        "ble_connected": false,
                        "ble_pairing_open": false,
                        "ble_pairing_remaining_sec": 0,
                        "device_name": "",
                        "product_key": "",
                        "broker_host": "",
                        "broker_port": 0,
                        "rx_messages": 0,
                        "tx_messages": 0,
                        "blocked_backdoor_attempts": 0,
                        "last_event": "disabled"
                    }),
                )
                .await
            }
        }
        ("POST", "/api/mammotion") | ("PUT", "/api/mammotion") => {
            let Some(ctrl) = config.mammotion.as_ref() else {
                return write_json(
                    &mut stream,
                    400,
                    &json!({"ok": false, "error": "mammotion compatibility bridge is disabled"}),
                )
                .await;
            };
            let v: Value = match serde_json::from_slice(&req.body) {
                Ok(v) => v,
                Err(e) => {
                    return write_json(&mut stream, 400, &json!({"ok": false, "error": e.to_string()})).await;
                }
            };
            if let Some(en) = v.get("cloud_enabled").and_then(Value::as_bool) {
                ctrl.set_cloud_enabled(en);
            }
            if let Some(en) = v.get("ble_enabled").and_then(Value::as_bool) {
                ctrl.set_ble_enabled(en);
            }
            if let Some(en) = v.get("ble_pairing_open").and_then(Value::as_bool) {
                ctrl.set_pairing_window(en, DEFAULT_PAIRING_WINDOW_SEC);
            }
            write_json(&mut stream, 200, &json!({"ok": true, "mammotion": ctrl.snapshot()})).await
        }
        ("GET", "/api/ai") => {
            if let Some(ai) = config.ai.as_ref() {
                write_json(&mut stream, 200, &json!(ai.snapshot())).await
            } else {
                write_json(
                    &mut stream,
                    200,
                    &json!({
                        "configured": false,
                        "key_loaded": false,
                        "base_url": "",
                        "triage_model": "",
                        "automap_model": "",
                        "triage_enabled": false,
                        "last_verdict": "disabled",
                        "last_error": "",
                        "events_count": 0,
                        "events": [],
                        "has_pending_automap": false,
                        "pending_automap": null
                    }),
                )
                .await
            }
        }
        ("POST", "/api/ai") | ("PUT", "/api/ai") => {
            let Some(ai) = config.ai.as_ref() else {
                return write_json(
                    &mut stream,
                    400,
                    &json!({"ok": false, "error": "AI integration is disabled"}),
                )
                .await;
            };
            let v: Value = match serde_json::from_slice(&req.body) {
                Ok(v) => v,
                Err(e) => {
                    return write_json(&mut stream, 400, &json!({"ok": false, "error": e.to_string()})).await;
                }
            };
            if let Some(en) = v.get("triage_enabled").and_then(Value::as_bool) {
                libremotion_esphome::AiBridgeHook::set_triage_enabled(ai.as_ref(), en);
            }
            if v.get("clear_events").and_then(Value::as_bool) == Some(true) {
                ai.clear_events();
            }
            ai.sync_backend_status(&backend).await;
            write_json(&mut stream, 200, &json!({"ok": true, "ai": ai.snapshot()})).await
        }
        ("POST", "/api/ai/triage-now") => {
            let Some(ai) = config.ai.as_ref() else {
                return write_json(
                    &mut stream,
                    400,
                    &json!({"ok": false, "error": "AI integration is disabled"}),
                )
                .await;
            };
            let apply = serde_json::from_slice::<Value>(&req.body)
                .ok()
                .and_then(|v| v.get("apply").and_then(Value::as_bool))
                .unwrap_or(false);
            match ai.triage_now(&backend, apply).await {
                Ok(evt) => write_json(&mut stream, 200, &json!({"ok": true, "event": evt})).await,
                Err(e) => write_json(&mut stream, 500, &json!({"ok": false, "error": e})).await,
            }
        }
        ("GET", "/api/ai/event.png") => {
            let Some(ai) = config.ai.as_ref() else {
                return write_json(&mut stream, 404, &json!({"error": "AI disabled"})).await;
            };
            let Some(id) = req.query.get("id") else {
                return write_json(&mut stream, 400, &json!({"error": "missing id query parameter"})).await;
            };
            match ai.read_event_png(id) {
                Ok(bytes) => {
                    write_response(
                        &mut stream,
                        200,
                        "OK",
                        "image/png",
                        &bytes,
                        &[("Cache-Control", "no-store")],
                    )
                    .await
                }
                Err(e) => write_json(&mut stream, 404, &json!({"error": e})).await,
            }
        }
        ("POST", "/api/ai/automap/propose") => {
            let Some(ai) = config.ai.as_ref() else {
                return write_json(
                    &mut stream,
                    400,
                    &json!({"ok": false, "error": "AI integration is disabled"}),
                )
                .await;
            };
            match ai.propose_automap(&backend).await {
                Ok(prop) => write_json(&mut stream, 200, &json!({"ok": true, "proposal": prop})).await,
                Err(e) => write_json(&mut stream, 500, &json!({"ok": false, "error": e})).await,
            }
        }
        ("GET", "/api/ai/automap/bev.png") => {
            let Some(ai) = config.ai.as_ref() else {
                return write_json(&mut stream, 404, &json!({"error": "AI disabled"})).await;
            };
            match ai.read_pending_bev_png() {
                Some(bytes) => {
                    write_response(
                        &mut stream,
                        200,
                        "OK",
                        "image/png",
                        &bytes,
                        &[("Cache-Control", "no-store")],
                    )
                    .await
                }
                None => write_json(&mut stream, 404, &json!({"error": "no pending BEV proposal"})).await,
            }
        }
        ("POST", "/api/ai/automap/apply") => {
            let Some(ai) = config.ai.as_ref() else {
                return write_json(
                    &mut stream,
                    400,
                    &json!({"ok": false, "error": "AI integration is disabled"}),
                )
                .await;
            };
            match ai.apply_automap(&backend).await {
                Ok(summary) => write_json(&mut stream, 200, &json!({"ok": true, "applied": summary})).await,
                Err(e) => write_json(&mut stream, 400, &json!({"ok": false, "error": e})).await,
            }
        }
        ("POST", "/api/ai/automap/discard") => {
            let Some(ai) = config.ai.as_ref() else {
                return write_json(
                    &mut stream,
                    400,
                    &json!({"ok": false, "error": "AI integration is disabled"}),
                )
                .await;
            };
            let discarded = ai.discard_automap();
            write_json(&mut stream, 200, &json!({"ok": true, "discarded": discarded})).await
        }
        ("GET", "/api/localization") => {
            let loc = backend.lock().await.localization_summary();
            write_json(&mut stream, 200, &loc).await
        }
        ("POST", "/api/relocalize") => {
            let res = backend.lock().await.relocalize();
            match res {
                Ok(val) => write_json(&mut stream, 200, &val).await,
                Err(e) => write_json(&mut stream, 400, &json!({"ok": false, "error": e.to_string()})).await,
            }
        }
        ("GET", "/api/events") => {
            let header = "HTTP/1.1 200 OK\r\n\
                          Content-Type: text/event-stream\r\n\
                          Cache-Control: no-cache\r\n\
                          Access-Control-Allow-Origin: *\r\n\
                          Connection: keep-alive\r\n\r\n";
            stream.write_all(header.as_bytes()).await?;
            stream.flush().await?;
            let mut ticker = tokio::time::interval(Duration::from_millis(250));
            ticker.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
            loop {
                ticker.tick().await;
                let st = backend.lock().await.get_state();
                let payload = serde_json::to_string(&st).unwrap_or_else(|_| "{}".to_string());
                let chunk = format!("event: state\ndata: {}\n\n", payload);
                if stream.write_all(chunk.as_bytes()).await.is_err() {
                    break;
                }
                if stream.flush().await.is_err() {
                    break;
                }
            }
            Ok(())
        }
        ("GET", "/api/map") => {
            let payload = {
                let guard = backend.lock().await;
                let g = guard.garden();
                let plan = guard.active_plan();
                let st = guard.get_state();
                json!({
                    "zones": g.zones,
                    "inner_boundary": g.inner_boundary,
                    "no_go_zones": g.no_go_zones,
                    "manual_no_go_zones": g.manual_no_go_zones,
                    "manual_virtual_walls": g.manual_virtual_walls,
                    "manual_visual_safe_zones": g.manual_visual_safe_zones,
                    "svg_polygon": g.svg_polygon,
                    "connect_road": g.connect_road,
                    "corridor": g.corridor,
                    "elements_hash_mapping": g.elements_hash_mapping,
                    "charger_pose": g.charger_pose,
                    "localization_pos": g.localization_pos,
                    "user_system_param": g.user_system_param,
                    "task_schedule": g.task_schedule,
                    "no_mower_period": g.no_mower_period,
                    "mask_info": g.mask_info,
                    "has_mask_png": g.mask_png_path.is_some(),
                    "extended_map_neg1": g.extended_map_neg1.as_ref().map(|m| &m.meta),
                    "extended_map_pos1": g.extended_map_pos1.as_ref().map(|m| &m.meta),
                    "map_data": g.map_data,
                    "latest_work_report": g.latest_work_report,
                    "active_plan": plan,
                    "meta": {
                        "total_lawn_area_m2": st.total_lawn_area_m2,
                        "lidar_points": st.lidar_map_points,
                        "zone_count": st.active_zone_count,
                        "ground_cloud_points": g.ground_cloud.as_ref().map(|c| c.points.len()).unwrap_or(0),
                    }
                })
            };
            write_json(&mut stream, 200, &payload).await
        }
        ("POST", "/api/map/optimize-edges") => {
            let apply = serde_json::from_slice::<Value>(&req.body)
                .ok()
                .and_then(|v| v.get("apply").and_then(Value::as_bool))
                .unwrap_or(false);
            let res: Result<Value, String> = {
                let mut guard = backend.lock().await;
                let st = guard.get_state();
                let opts = PlanOptions {
                    angle_deg: st.settings.mowing_angle_deg,
                    spacing_m: (st.settings.path_spacing_cm as f64 / 100.0).clamp(0.08, 0.50),
                    border_laps: st.settings.border_laps,
                    speed_mps: st.settings.mowing_speed_mps.clamp(0.10, 1.2),
                };
                (|| {
                    let (plan_before, holes, walls) = {
                        let g = guard.garden();
                        if let Some(z0) = g.zones.elements.first() {
                            let hs = g.zone_holes(z0.id);
                            let ws = g.virtual_wall_polylines();
                            let pb = libremotion_map::plan_coverage(
                                Some(z0.id),
                                &z0.polygon(),
                                &hs,
                                &ws,
                                &opts,
                            );
                            (Some(pb), hs, ws)
                        } else {
                            (None, Vec::new(), Vec::new())
                        }
                    };
                    let opt =
                        optimize_garden_boundaries(guard.garden()).map_err(|e| e.to_string())?;
                    let plan_after = opt.zones.elements.first().map(|z0| {
                        libremotion_map::plan_coverage(
                            Some(z0.id),
                            &z0.polygon(),
                            &holes,
                            &walls,
                            &opts,
                        )
                    });
                    let plan_summary = |p: &libremotion_map::CoveragePlan| {
                        let short_1m = p
                            .stripes
                            .iter()
                            .filter(|s| (s[1][0] - s[0][0]).hypot(s[1][1] - s[0][1]) < 1.0)
                            .count();
                        json!({
                            "stripes": p.stripes.len(),
                            "short_stripes_lt_1m": short_1m,
                            "total_length_m": (p.total_length_m * 10.0).round() / 10.0,
                            "estimated_minutes": (p.estimated_minutes * 10.0).round() / 10.0,
                            "area_m2": (p.area_m2 * 100.0).round() / 100.0,
                        })
                    };
                    if apply {
                        let prev = std::mem::replace(&mut guard.garden_mut().zones, opt.zones);
                        if let Err(e) = guard.garden().save_zones() {
                            guard.garden_mut().zones = prev;
                            return Err(e.to_string());
                        }
                        guard.on_garden_mutated();
                    }
                    Ok(json!({
                        "ok": true,
                        "applied": apply,
                        "solid_obstacle_cells": opt.solid_obstacle_cells,
                        "stats": opt.metrics,
                        "plan_before": plan_before.as_ref().map(plan_summary),
                        "plan_after": plan_after.as_ref().map(plan_summary),
                    }))
                })()
            };
            match res {
                Ok(val) => write_json(&mut stream, 200, &val).await,
                Err(e) => write_json(&mut stream, 500, &json!({"ok": false, "error": e})).await,
            }
        }
        ("GET", "/api/map/pcd") => {
            let max_points = req
                .query
                .get("max_points")
                .and_then(|s| s.parse::<usize>().ok())
                .unwrap_or(60_000)
                .clamp(1, 200_000);
            let want_bin = req
                .query
                .get("format")
                .map(|f| f == "bin" || f == "f32")
                .unwrap_or(false);

            let (flat, total, bounds) = {
                let guard = backend.lock().await;
                if let Some(cloud) = &guard.garden().global_map {
                    (cloud.decimated_flat(max_points), cloud.points.len(), cloud.bounds())
                } else {
                    (Vec::new(), 0, ([0.0, 0.0, 0.0], [0.0, 0.0, 0.0]))
                }
            };

            if want_bin {
                let mut bytes = Vec::with_capacity(flat.len() * 4);
                for f in &flat {
                    bytes.extend_from_slice(&f.to_le_bytes());
                }
                let total_s = total.to_string();
                let count_s = (flat.len() / 3).to_string();
                write_response(
                    &mut stream,
                    200,
                    "OK",
                    "application/octet-stream",
                    &bytes,
                    &[
                        ("X-Point-Count", &count_s),
                        ("X-Total-Points", &total_s),
                        ("Cache-Control", "max-age=60"),
                    ],
                )
                .await
            } else {
                let val = json!({
                    "total_points": total,
                    "count": flat.len() / 3,
                    "bounds": {
                        "min": bounds.0,
                        "max": bounds.1,
                    },
                    "points": flat,
                });
                write_json(&mut stream, 200, &val).await
            }
        }
        ("GET", "/api/map/mask.png") => {
            let png = {
                let guard = backend.lock().await;
                guard
                    .garden()
                    .mask_png_path
                    .as_ref()
                    .and_then(|p| fs::read(p).ok())
            };
            match png {
                Some(bytes) => {
                    write_response(&mut stream, 200, "OK", "image/png", &bytes, &[]).await
                }
                None => write_json(&mut stream, 404, &json!({"error": "mask.png not found"})).await,
            }
        }
        ("GET", "/api/map/extended.png") => {
            let layer = req.query.get("layer").map(|s| s.as_str()).unwrap_or("-1");
            let png = {
                let guard = backend.lock().await;
                let g = guard.garden();
                let m = if layer == "1" {
                    g.extended_map_pos1.as_ref()
                } else {
                    g.extended_map_neg1.as_ref().or(g.extended_map_pos1.as_ref())
                };
                m.and_then(|r| fs::read(&r.png_path).ok())
            };
            match png {
                Some(bytes) => {
                    write_response(&mut stream, 200, "OK", "image/png", &bytes, &[]).await
                }
                None => {
                    write_json(&mut stream, 404, &json!({"error": "extended map not found"})).await
                }
            }
        }
        ("GET", "/api/camera.png") => {
            let bytes = {
                let guard = backend.lock().await;
                let st = guard.get_state();
                let width = req
                    .query
                    .get("w")
                    .and_then(|s| s.parse::<u32>().ok())
                    .unwrap_or(800)
                    .clamp(256, 1600);
                let height = req
                    .query
                    .get("h")
                    .and_then(|s| s.parse::<u32>().ok())
                    .unwrap_or(800)
                    .clamp(256, 1600);
                let robot = RobotMarker {
                    x: st.pose.x,
                    y: st.pose.y,
                    yaw_rad: st.pose.yaw,
                    blades_on: st.blade_rpm > 100.0,
                };
                render_map_png(
                    guard.garden(),
                    guard.active_plan(),
                    guard.completed_trail(),
                    Some(robot),
                    &RenderOptions {
                        width,
                        height,
                        show_lidar: true,
                        show_history: true,
                        padding_m: 1.5,
                    },
                )
            };
            write_response(
                &mut stream,
                200,
                "OK",
                "image/png",
                &bytes,
                &[("Cache-Control", "no-store")],
            )
            .await
        }
        ("GET", "/api/cam0.png") => {
            let (bytes, source) = {
                let guard = backend.lock().await;
                if let Some((png, src)) = guard.latest_camera_png() {
                    (png, src)
                } else {
                    let ctx = guard.prepare_triage_capture();
                    libremotion_hw::render_triage_snapshot_png(
                        &ctx,
                        ctx.cached_gray
                            .as_ref()
                            .map(|(w, h, g)| (*w, *h, g.as_slice())),
                    )
                }
            };
            write_response(
                &mut stream,
                200,
                "OK",
                "image/png",
                &bytes,
                &[
                    ("Cache-Control", "no-store"),
                    ("X-Snapshot-Source", source.as_str()),
                ],
            )
            .await
        }
        ("GET", "/api/snapshot.png") => {
            let ctx = backend.lock().await.prepare_triage_capture();
            let (bytes, source) = libremotion_hw::render_triage_snapshot_png(
                &ctx,
                ctx.cached_gray
                    .as_ref()
                    .map(|(w, h, g)| (*w, *h, g.as_slice())),
            );
            write_response(
                &mut stream,
                200,
                "OK",
                "image/png",
                &bytes,
                &[
                    ("Cache-Control", "no-store"),
                    ("X-Snapshot-Source", source.as_str()),
                ],
            )
            .await
        }
        ("POST", "/api/plan") => {
            let v: Value = match serde_json::from_slice(&req.body) {
                Ok(v) => v,
                Err(e) => {
                    return write_json(&mut stream, 400, &json!({"error": e.to_string()})).await;
                }
            };
            let zone_id = v.get("zone_id").and_then(|x| x.as_i64());
            let opts = PlanOptions {
                angle_deg: v.get("angle_deg").and_then(|x| x.as_f64()).unwrap_or(90.0),
                spacing_m: v
                    .get("spacing_m")
                    .and_then(|x| x.as_f64())
                    .or_else(|| {
                        v.get("spacing_cm")
                            .and_then(|x| x.as_f64())
                            .map(|cm| cm / 100.0)
                    })
                    .unwrap_or(0.12),
                border_laps: v.get("border_laps").and_then(|x| x.as_u64()).unwrap_or(2) as u8,
                speed_mps: v.get("speed_mps").and_then(|x| x.as_f64()).unwrap_or(0.4),
            };
            let plan = backend.lock().await.compute_plan(zone_id, &opts);
            write_json(&mut stream, 200, &json!(plan)).await
        }
        ("PUT", "/api/elements/zones") => {
            let mut parsed: ElementsFile = match serde_json::from_slice(&req.body) {
                Ok(f) => f,
                Err(e) => {
                    return write_json(&mut stream, 400, &json!({"error": e.to_string()})).await;
                }
            };
            parsed.ensure_visual_hashes();
            let res = {
                let mut guard = backend.lock().await;
                let prev = std::mem::replace(&mut guard.garden_mut().zones, parsed);
                let r = guard.garden().save_zones();
                if r.is_ok() {
                    guard.on_garden_mutated();
                } else {
                    guard.garden_mut().zones = prev;
                }
                r
            };
            match res {
                Ok(()) => write_json(&mut stream, 200, &json!({"ok": true})).await,
                Err(e) => write_json(&mut stream, 500, &json!({"error": e.to_string()})).await,
            }
        }
        ("PUT", "/api/elements/inner_boundary") => {
            let mut parsed: ElementsFile = match serde_json::from_slice(&req.body) {
                Ok(f) => f,
                Err(e) => {
                    return write_json(&mut stream, 400, &json!({"error": e.to_string()})).await;
                }
            };
            parsed.ensure_visual_hashes();
            let res = {
                let mut guard = backend.lock().await;
                let prev = std::mem::replace(&mut guard.garden_mut().inner_boundary, parsed);
                let r = guard.garden().save_inner_boundary();
                if r.is_ok() {
                    guard.on_garden_mutated();
                } else {
                    guard.garden_mut().inner_boundary = prev;
                }
                r
            };
            match res {
                Ok(()) => write_json(&mut stream, 200, &json!({"ok": true})).await,
                Err(e) => write_json(&mut stream, 500, &json!({"error": e.to_string()})).await,
            }
        }
        ("PUT", "/api/elements/no_go_zones") => {
            let mut parsed: ElementsFile = match serde_json::from_slice(&req.body) {
                Ok(f) => f,
                Err(e) => {
                    return write_json(&mut stream, 400, &json!({"error": e.to_string()})).await;
                }
            };
            parsed.ensure_visual_hashes();
            let res = {
                let mut guard = backend.lock().await;
                let prev = std::mem::replace(&mut guard.garden_mut().manual_no_go_zones, parsed);
                let r = guard.garden().save_no_go_zones();
                if r.is_ok() {
                    guard.on_garden_mutated();
                } else {
                    guard.garden_mut().manual_no_go_zones = prev;
                }
                r
            };
            match res {
                Ok(()) => write_json(&mut stream, 200, &json!({"ok": true})).await,
                Err(e) => write_json(&mut stream, 500, &json!({"error": e.to_string()})).await,
            }
        }
        ("PUT", "/api/elements/virtual_walls") => {
            let mut parsed: ElementsFile = match serde_json::from_slice(&req.body) {
                Ok(f) => f,
                Err(e) => {
                    return write_json(&mut stream, 400, &json!({"error": e.to_string()})).await;
                }
            };
            parsed.ensure_visual_hashes();
            let res = {
                let mut guard = backend.lock().await;
                let prev = std::mem::replace(&mut guard.garden_mut().manual_virtual_walls, parsed);
                let r = guard.garden().save_virtual_walls();
                if r.is_ok() {
                    guard.on_garden_mutated();
                } else {
                    guard.garden_mut().manual_virtual_walls = prev;
                }
                r
            };
            match res {
                Ok(()) => write_json(&mut stream, 200, &json!({"ok": true})).await,
                Err(e) => write_json(&mut stream, 500, &json!({"error": e.to_string()})).await,
            }
        }
        ("PUT", "/api/elements/connect_road") => {
            let parsed: ConnectRoadFile = match serde_json::from_slice(&req.body) {
                Ok(f) => f,
                Err(e) => {
                    return write_json(&mut stream, 400, &json!({"error": e.to_string()})).await;
                }
            };
            let res = {
                let mut guard = backend.lock().await;
                let prev = std::mem::replace(&mut guard.garden_mut().connect_road, parsed);
                let r = guard.garden().save_connect_road();
                if r.is_ok() {
                    guard.on_garden_mutated();
                } else {
                    guard.garden_mut().connect_road = prev;
                }
                r
            };
            match res {
                Ok(()) => write_json(&mut stream, 200, &json!({"ok": true})).await,
                Err(e) => write_json(&mut stream, 500, &json!({"error": e.to_string()})).await,
            }
        }
        ("PUT", "/api/settings") => {
            let v: Value = match serde_json::from_slice(&req.body) {
                Ok(v) => v,
                Err(e) => {
                    return write_json(&mut stream, 400, &json!({"error": e.to_string()})).await;
                }
            };
            let st = {
                let mut guard = backend.lock().await;
                if let Some(x) = v.get("cutting_height_mm").and_then(|x| x.as_u64()) {
                    let _ = guard.set_param(ParamUpdate::CuttingHeightMm(x as u8));
                }
                if let Some(x) = v.get("mowing_speed_mps").and_then(|x| x.as_f64()) {
                    let _ = guard.set_param(ParamUpdate::MowingSpeedMps(x));
                }
                if let Some(x) = v.get("path_spacing_cm").and_then(|x| x.as_u64()) {
                    let _ = guard.set_param(ParamUpdate::PathSpacingCm(x as u8));
                }
                if let Some(x) = v.get("mowing_angle_deg").and_then(|x| x.as_f64()) {
                    let _ = guard.set_param(ParamUpdate::MowingAngleDeg(x));
                }
                if let Some(x) = v.get("border_laps").and_then(|x| x.as_u64()) {
                    let _ = guard.set_param(ParamUpdate::BorderLaps(x as u8));
                }
                if let Some(x) = v.get("animal_friendly_mode").and_then(|x| x.as_bool()) {
                    let _ = guard.set_param(ParamUpdate::AnimalFriendlyMode(x));
                }
                if let Some(x) = v.get("rain_protection").and_then(|x| x.as_bool()) {
                    let _ = guard.set_param(ParamUpdate::RainProtection(x));
                }
                if let Some(x) = v.get("rain_tactics").and_then(|x| x.as_str()) {
                    let _ = guard.set_param(ParamUpdate::RainTactics(RainTactics::from_label(x)));
                }
                if let Some(x) = v.get("headlights").and_then(|x| x.as_bool()) {
                    let _ = guard.set_param(ParamUpdate::Headlights(x));
                }
                if let Some(x) = v.get("auto_headlights").and_then(|x| x.as_bool()) {
                    let _ = guard.set_param(ParamUpdate::AutoHeadlights(x));
                }
                if let Some(x) = v.get("blades_armed").and_then(|x| x.as_bool()) {
                    let _ = guard.set_param(ParamUpdate::BladesArmed(x));
                }
                if let Some(x) = v.get("reverse_safety_mode").and_then(|x| x.as_bool()) {
                    let _ = guard.set_param(ParamUpdate::ReverseSafetyMode(x));
                }
                if let Some(x) = v.get("child_protection").and_then(|x| x.as_bool()) {
                    let _ = guard.set_param(ParamUpdate::ChildProtection(x));
                }
                if let Some(x) = v.get("target_zone").and_then(|x| x.as_str()) {
                    let _ = guard.set_param(ParamUpdate::TargetZone(x.to_string()));
                }
                guard.get_state()
            };
            write_json(&mut stream, 200, &json!({"ok": true, "state": st})).await
        }
        ("PUT", "/api/schedules") => {
            let v: Value = match serde_json::from_slice(&req.body) {
                Ok(v) => v,
                Err(e) => {
                    return write_json(&mut stream, 400, &json!({"error": e.to_string()})).await;
                }
            };
            let res: Result<(), libremotion_map::MapError> = {
                let mut guard = backend.lock().await;
                let mut out = Ok(());
                if let Some(ts) = v.get("task_schedule") {
                    if let Ok(parsed) = serde_json::from_value::<TaskScheduleFile>(ts.clone()) {
                        guard.garden_mut().task_schedule = parsed;
                        out = guard.garden().save_schedules();
                    }
                } else if let Ok(parsed) = serde_json::from_value::<TaskScheduleFile>(v.clone()) {
                    guard.garden_mut().task_schedule = parsed;
                    out = guard.garden().save_schedules();
                }
                if out.is_ok() {
                    if let Some(qh) = v.get("no_mower_period") {
                        if let Ok(parsed) = serde_json::from_value::<NoMowerPeriodFile>(qh.clone())
                        {
                            guard.garden_mut().no_mower_period = parsed;
                            out = guard.garden().save_quiet_hours();
                        }
                    }
                }
                out
            };
            match res {
                Ok(()) => write_json(&mut stream, 200, &json!({"ok": true})).await,
                Err(e) => write_json(&mut stream, 500, &json!({"error": e.to_string()})).await,
            }
        }
        ("POST", "/api/control") => {
            let v: Value = match serde_json::from_slice(&req.body) {
                Ok(v) => v,
                Err(e) => {
                    return write_json(&mut stream, 400, &json!({"error": e.to_string()})).await;
                }
            };
            let action = v
                .get("action")
                .and_then(|x| x.as_str())
                .unwrap_or("")
                .to_ascii_lowercase();
            let cmd = match action.as_str() {
                "start" | "start_mowing" => Some(MowerCommand::StartMowing),
                "mow_zone" => v
                    .get("zone_id")
                    .and_then(|x| x.as_i64())
                    .map(|zone_id| MowerCommand::MowZone { zone_id }),
                "pause" => Some(MowerCommand::Pause),
                "stop" => Some(MowerCommand::Stop),
                "dock" | "return_to_dock" => Some(MowerCommand::ReturnToDock),
                "resume" | "resume_interrupted" => Some(MowerCommand::ResumeInterrupted),
                "drive" | "manual_drive" => Some(MowerCommand::ManualDrive {
                    linear: v.get("linear").and_then(|x| x.as_f64()).unwrap_or(0.0),
                    angular: v.get("angular").and_then(|x| x.as_f64()).unwrap_or(0.0),
                    blades: v.get("blades").and_then(|x| x.as_bool()).unwrap_or(false),
                }),
                _ => None,
            };
            let Some(cmd) = cmd else {
                return write_json(&mut stream, 400, &json!({"error": "unknown action"})).await;
            };
            let (res, st) = {
                let mut guard = backend.lock().await;
                let r = guard.send_command(cmd);
                (r, guard.get_state())
            };
            match res {
                Ok(()) => write_json(&mut stream, 200, &json!({"ok": true, "state": st})).await,
                Err(e) => write_json(&mut stream, 500, &json!({"error": e.to_string()})).await,
            }
        }
        ("GET", "/api/backup/export") => {
            let bundle = backend.lock().await.garden().export_bundle();
            match bundle {
                Ok(b) => {
                    let bytes = serde_json::to_vec_pretty(&b).unwrap_or_else(|_| b"{}".to_vec());
                    write_response(
                        &mut stream,
                        200,
                        "OK",
                        "application/json; charset=utf-8",
                        &bytes,
                        &[(
                            "Content-Disposition",
                            "attachment; filename=\"libremotion-garden-backup.json\"",
                        )],
                    )
                    .await
                }
                Err(e) => write_json(&mut stream, 500, &json!({"error": e.to_string()})).await,
            }
        }
        ("POST", "/api/backup/import") => {
            let bundle: BackupBundle = match serde_json::from_slice(&req.body) {
                Ok(b) => b,
                Err(e) => {
                    return write_json(&mut stream, 400, &json!({"error": e.to_string()})).await;
                }
            };
            let res = {
                let mut guard = backend.lock().await;
                let r = guard.garden_mut().import_bundle(&bundle);
                if r.is_ok() {
                    guard.on_garden_mutated();
                }
                r
            };
            match res {
                Ok(count) => write_json(&mut stream, 200, &json!({"ok": true, "restored": count})).await,
                Err(e) => write_json(&mut stream, 400, &json!({"error": e.to_string()})).await,
            }
        }
        ("POST", "/api/reset-user-data") => {
            match perform_safe_user_reset(&backend, config.mammotion.as_deref()).await {
                Ok(backup_path) => {
                    write_json(
                        &mut stream,
                        200,
                        &json!({
                            "ok": true,
                            "backup_path": backup_path.to_string_lossy(),
                        }),
                    )
                    .await
                }
                Err(e) => write_json(&mut stream, 400, &json!({"ok": false, "error": e})).await,
            }
        }
        _ => write_json(&mut stream, 404, &json!({"error": "not found"})).await,
    }
}
