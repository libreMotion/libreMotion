use libremotion_esphome::SharedBackend;
use libremotion_hw::{default_mower_model, HardwareBackend, SimulationBackend};
use libremotion_map::GardenMap;
use libremotiond::{run_http_server, HttpConfig};
use serde_json::Value;
use std::net::SocketAddr;
use std::path::PathBuf;
use std::sync::Arc;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::Mutex;

fn backup_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../firmware/stock/2.3.30.39/garden-backup")
}

async fn http_req(addr: SocketAddr, method: &str, path: &str, body: &str) -> (u16, Vec<u8>) {
    let mut s = TcpStream::connect(addr).await.unwrap();
    let req = format!(
        "{} {} HTTP/1.1\r\nHost: localhost\r\nContent-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{}",
        method,
        path,
        body.len(),
        body
    );
    s.write_all(req.as_bytes()).await.unwrap();
    let mut buf = Vec::new();
    s.read_to_end(&mut buf).await.unwrap();
    let split = buf.windows(4).position(|w| w == b"\r\n\r\n").unwrap();
    let head = String::from_utf8_lossy(&buf[..split]);
    let status = head
        .lines()
        .next()
        .unwrap()
        .split_whitespace()
        .nth(1)
        .unwrap()
        .parse::<u16>()
        .unwrap();
    (status, buf[split + 4..].to_vec())
}

#[tokio::test]
async fn rest_api_smoke_test() {
    let garden = GardenMap::load_from_data_dir(backup_dir()).expect("load garden");
    let sim: Box<dyn HardwareBackend> = Box::new(SimulationBackend::new(garden));
    let shared: SharedBackend = Arc::new(Mutex::new(sim));

    let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
    let addr = listener.local_addr().unwrap();
    let task = tokio::spawn(run_http_server(
        listener,
        HttpConfig {
            node_name: "libremotion".to_string(),
            esphome_port: 6053,
            model: default_mower_model(),
            mammotion: None,
            ai: None,
        },
        shared,
    ));

    // Embedded web UI assets
    let (st, html) = http_req(addr, "GET", "/", "").await;
    assert_eq!(st, 200);
    let html_str = String::from_utf8_lossy(&html);
    assert!(html_str.contains("libreMotion"));
    assert!(html_str.contains("mobile-nav"));
    assert!(!html_str.contains('\u{2014}'));

    let (st, js) = http_req(addr, "GET", "/app.js", "").await;
    assert_eq!(st, 200);
    assert!(js.len() > 2_000);
    let js_str = String::from_utf8_lossy(&js);
    assert!(js_str.contains("setMobileView"));
    assert!(!js_str.contains('\u{2014}'));

    let (st, css) = http_req(addr, "GET", "/styles.css", "").await;
    assert_eq!(st, 200);
    assert!(css.len() > 1_000);
    let css_str = String::from_utf8_lossy(&css);
    assert!(css_str.contains("100dvh"));
    assert!(css_str.contains("touch-action: none"));
    assert!(!css_str.contains('\u{2014}'));

    // /api/status
    let (st, status_bytes) = http_req(addr, "GET", "/api/status", "").await;
    assert_eq!(st, 200);
    let status_val: Value = serde_json::from_slice(&status_bytes).unwrap();
    assert_eq!(status_val["ok"].as_bool(), Some(true));
    assert_eq!(status_val["model"].as_str(), Some("yuka-mini2-800-lidar"));

    // /api/models
    let (st, models_bytes) = http_req(addr, "GET", "/api/models", "").await;
    assert_eq!(st, 200);
    let models_val: Value = serde_json::from_slice(&models_bytes).unwrap();
    assert_eq!(
        models_val["active_model"].as_str(),
        Some("yuka-mini2-800-lidar")
    );
    assert_eq!(models_val["models"].as_array().unwrap().len(), 8);

    // /api/map
    let (st, map_bytes) = http_req(addr, "GET", "/api/map", "").await;
    assert_eq!(st, 200);
    let map_val: Value = serde_json::from_slice(&map_bytes).unwrap();
    assert_eq!(map_val["meta"]["lidar_points"].as_u64(), Some(54_922));
    assert_eq!(map_val["meta"]["zone_count"].as_u64(), Some(1));

    // /api/map/pcd binary Float32Array
    let (st, pcd_bin) = http_req(addr, "GET", "/api/map/pcd?max_points=60000&format=bin", "").await;
    assert_eq!(st, 200);
    assert_eq!(pcd_bin.len(), 54_922 * 12);

    // /api/camera.png
    let (st, png) = http_req(addr, "GET", "/api/camera.png", "").await;
    assert_eq!(st, 200);
    assert!(png.starts_with(b"\x89PNG\r\n\x1a\n"));

    // /api/snapshot.png
    let (st, snap_png) = http_req(addr, "GET", "/api/snapshot.png", "").await;
    assert_eq!(st, 200);
    assert!(snap_png.starts_with(b"\x89PNG\r\n\x1a\n"));

    // PUT /api/settings roundtrip for 2.3.35.18 flags and auto_headlights
    let (st, set_bytes) = http_req(
        addr,
        "PUT",
        "/api/settings",
        r#"{"reverse_safety_mode":false,"child_protection":true,"auto_headlights":false}"#,
    )
    .await;
    assert_eq!(st, 200);
    let set_val: Value = serde_json::from_slice(&set_bytes).unwrap();
    assert_eq!(
        set_val["state"]["settings"]["reverse_safety_mode"].as_bool(),
        Some(false)
    );
    assert_eq!(
        set_val["state"]["settings"]["child_protection"].as_bool(),
        Some(true)
    );
    assert_eq!(
        set_val["state"]["settings"]["auto_headlights"].as_bool(),
        Some(false)
    );

    // /api/plan
    let (st, plan_bytes) = http_req(
        addr,
        "POST",
        "/api/plan",
        r#"{"angle_deg":45,"spacing_cm":20,"border_laps":2,"speed_mps":0.4}"#,
    )
    .await;
    assert_eq!(st, 200);
    let plan: Value = serde_json::from_slice(&plan_bytes).unwrap();
    assert!(plan["stripes"].as_array().unwrap().len() > 10);
    assert!(plan["total_length_m"].as_f64().unwrap() > 100.0);

    // /api/control
    let (st, ctrl_bytes) = http_req(addr, "POST", "/api/control", r#"{"action":"start"}"#).await;
    assert_eq!(st, 200);
    let ctrl: Value = serde_json::from_slice(&ctrl_bytes).unwrap();
    assert_eq!(ctrl["state"]["mode"].as_str(), Some("mowing"));

    let (st, ctrl_bytes) = http_req(addr, "POST", "/api/control", r#"{"action":"pause"}"#).await;
    assert_eq!(st, 200);
    let ctrl: Value = serde_json::from_slice(&ctrl_bytes).unwrap();
    assert_eq!(ctrl["state"]["mode"].as_str(), Some("paused"));

    let (st, ctrl_bytes) = http_req(addr, "POST", "/api/control", r#"{"action":"dock"}"#).await;
    assert_eq!(st, 200);
    let ctrl: Value = serde_json::from_slice(&ctrl_bytes).unwrap();
    let mode = ctrl["state"]["mode"].as_str().unwrap();
    assert!(mode == "docked" || mode == "returning");

    // /api/backup/export
    let (st, bk) = http_req(addr, "GET", "/api/backup/export", "").await;
    assert_eq!(st, 200);
    let bk_val: Value = serde_json::from_slice(&bk).unwrap();
    assert!(bk_val["files"].get("elements/zones.json").is_some());

    task.abort();
}
