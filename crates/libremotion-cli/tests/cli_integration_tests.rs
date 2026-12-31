use libremotion_cli::diag::protocol::{
    encode_msgbus_request, encode_pdt_close, encode_pdt_info_response, encode_pdt_open,
    run_with_pdt_guard, MsgbusPkt, DEV_MAINCTL, DEV_MOBILEAPP, MSGBUS_TYPE_PDT_CMD,
};
use libremotion_cli::ota::{scramble, ATO_HEADER_LEN};
use libremotion_cli::recon::scrub_text;
use libremotion_cli::rtk::{crc16_modbus, crc24q, encode_msgbus_frame, CMD_GET_VERSION, DEV_BASE_STATION, DEV_USB_HOST};
use libremotion_cli::transport::MockTransport;
use serde_json::Value;
use std::fs;
use std::io::{Read, Write};
use std::net::TcpListener;
use std::path::PathBuf;
use std::process::Command;
use std::thread;
use std::time::{Duration, SystemTime, UNIX_EPOCH};

fn bin() -> &'static str {
    env!("CARGO_BIN_EXE_libremotionctl")
}

fn temp_dir(label: &str) -> PathBuf {
    let nanos = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .unwrap()
        .as_nanos();
    let dir = std::env::temp_dir().join(format!("lm-cli-it-{label}-{nanos}"));
    fs::create_dir_all(&dir).unwrap();
    dir
}

fn parse_json(stdout: &[u8]) -> Value {
    serde_json::from_slice(stdout)
        .unwrap_or_else(|e| panic!("invalid JSON stdout: {e}\nraw: {}", String::from_utf8_lossy(stdout)))
}

#[test]
fn capabilities_and_models_json_envelopes() {
    let out = Command::new(bin())
        .args(["capabilities", "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["ok"], true);
    assert_eq!(val["exit_code"], 0);
    assert_eq!(val["data"]["cli_name"], "libremotionctl");

    let out = Command::new(bin())
        .args(["models", "list", "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    let slugs: Vec<&str> = val["data"]["models"]
        .as_array()
        .unwrap()
        .iter()
        .filter_map(|m| m["slug"].as_str())
        .collect();
    assert!(slugs.contains(&"yuka-mini2-800-lidar"));
    assert!(slugs.contains(&"luba2-awd-x3"));
    assert!(slugs.contains(&"luba3-awd"));
    assert!(slugs.contains(&"luba4-awd"));

    let out = Command::new(bin())
        .args(["models", "show", "uY54W5rM8YH", "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["data"]["slug"], "luba3-awd");
    assert_eq!(val["data"]["soc"], "horizon_x5");

    let out = Command::new(bin())
        .args(["models", "--rtk", "show", "RTK0001", "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["data"]["slug"], "rtk0001-luba1");
    assert_eq!(val["data"]["usb_baud"], 230_400);
}

#[test]
fn errors_lookup_and_unknown_exit_code_2() {
    let out = Command::new(bin())
        .args(["errors", "lookup", "2800", "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["data"]["subsystem"], "safety");

    let out = Command::new(bin())
        .args(["does-not-exist", "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(2));
    let val = parse_json(&out.stdout);
    assert_eq!(val["ok"], false);
    assert_eq!(val["exit_code"], 2);
    assert_eq!(val["error"]["code"], "USAGE_ERROR");
}

#[test]
fn bench_and_diag_enforce_safety_gates_exit_3() {
    // Check diag list returns all 15 profiles cleanly as JSON
    let out = Command::new(bin())
        .args(["diag", "list", "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["data"]["profiles"].as_array().unwrap().len(), 15);

    // Check diag list lists HM432 and HM442
    let out = Command::new(bin())
        .args(["diag", "list", "--model", "HM432", "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    let tests = val["data"]["tests"].as_array().unwrap();
    let cutter_key = tests
        .iter()
        .find(|t| t["group"] == "cutting_motor" && t["risk"] == "actuator_hazard")
        .and_then(|t| t["key"].as_str())
        .expect("HM432 cutter actuator test");

    // Refused without --allow-actuators
    let out = Command::new(bin())
        .args(["bench", cutter_key, "--model", "HM432", "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(3));
    let val = parse_json(&out.stdout);
    assert_eq!(val["error"]["code"], "ACTUATOR_GATE");

    // Refused with --allow-actuators but missing --confirm-blades-removed
    let out = Command::new(bin())
        .args([
            "bench",
            cutter_key,
            "--model",
            "HM432",
            "--allow-actuators",
            "--json",
        ])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(3));
    let val = parse_json(&out.stdout);
    assert_eq!(val["error"]["code"], "BLADES_REMOVED_GATE");

    // PdtSessionGuard always sends close (83/3) even on inner error
    let mut mock = MockTransport::new("mock-pdt");
    mock.push_response(encode_msgbus_request(
        &MsgbusPkt::from_ascii_nul_payload(83, 1, 15, DEV_MOBILEAPP as i32, Some("ok"), 1),
        1,
        0,
        0,
    ));
    mock.push_response(encode_msgbus_request(
        &MsgbusPkt::from_ascii_nul_payload(83, 3, 15, DEV_MOBILEAPP as i32, Some("closed"), 2),
        2,
        0,
        0,
    ));
    let res: Result<(), String> = run_with_pdt_guard(
        &mut mock,
        Duration::from_secs(1),
        1,
        |_t, _seq| Err("simulated failure".to_string()),
    );
    assert!(res.is_err());
    let sent = &mock.sent_payloads;
    assert_eq!(sent.len(), 2);
    assert_eq!(sent[0], encode_pdt_open(1));
    assert_eq!(sent[1], encode_pdt_close(2));
}

#[test]
fn diag_bms_replay_and_ota_roundtrip() {
    let dir = temp_dir("bms-ota");

    // 1. Replay BMS PDT_MOD_BATTERY=53
    let tx_bms = libremotion_cli::diag::protocol::encode_pdt_info_request(
        "libremotionctl_bms",
        libremotion_cli::diag::protocol::PDT_MOD_BATTERY,
        1,
    );
    let rx_bms = encode_pdt_info_response(
        "libremotionctl_bms",
        &["soc:87", "voltage:24.12", "current:-0.35", "cycle_times:42"],
        0,
        1,
    );
    let replay_path = dir.join("bms.jsonl");
    let to_hex = |b: &[u8]| b.iter().map(|x| format!("{x:02x}")).collect::<String>();
    fs::write(
        &replay_path,
        format!("{{\"tx_hex\":\"{}\",\"rx_hex\":\"{}\"}}\n", to_hex(&tx_bms), to_hex(&rx_bms)),
    )
    .unwrap();
    let out = Command::new(bin())
        .args([
            "diag",
            "bms",
            "--replay",
            replay_path.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["data"]["soc_pct"], 87.0);
    assert_eq!(val["data"]["cycle_times"], 42);

    // 2. Synthetic ATO? Cortex-M OTA inspect + unpack
    let mut raw_ota = vec![0u8; ATO_HEADER_LEN + 4 + 64];
    raw_ota[0..4].copy_from_slice(b"ATO!");
    let sp: u32 = 0x2000_8000;
    let reset: u32 = 0x0800_2401;
    raw_ota[0x20..0x24].copy_from_slice(&sp.to_le_bytes());
    raw_ota[0x24..0x28].copy_from_slice(&reset.to_le_bytes());
    let scrambled = scramble(&raw_ota);
    let ota_path = dir.join("mcu_test.ota");
    fs::write(&ota_path, &scrambled).unwrap();

    let out = Command::new(bin())
        .args(["ota", "inspect", ota_path.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["data"]["modules"][0]["container"], "ato_cortex_m");

    let unpack_dir = dir.join("unpacked");
    let out = Command::new(bin())
        .args([
            "ota",
            "unpack",
            ota_path.to_str().unwrap(),
            "--out",
            unpack_dir.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    assert!(unpack_dir.exists());

    // 3. Ensure unused import kept valid in synthetic motor check
    let _ = encode_msgbus_request(
        &MsgbusPkt::from_ascii_nul_payload(MSGBUS_TYPE_PDT_CMD, 24, DEV_MAINCTL as i32, DEV_MOBILEAPP as i32, Some("wheelShow"), 1),
        1,
        0,
        0,
    );

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn rtk_probe_flash_gate_rtcm_and_lora() {
    let dir = temp_dir("rtk");

    // 1. Valid STM32G0 app image for dry-run + --yes safety gate
    let mut app = vec![0xAAu8; 2048];
    app[0..4].copy_from_slice(&0x2000_8C50u32.to_le_bytes());
    app[4..8].copy_from_slice(&0x0800_2275u32.to_le_bytes());
    let fw_path = dir.join("rtk_app.bin");
    fs::write(&fw_path, &app).unwrap();

    let out = Command::new(bin())
        .args(["rtk", "flash", fw_path.to_str().unwrap(), "--dry-run", "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["data"]["dry_run"], true);
    assert_eq!(val["data"]["total_chunks"], 2);

    let out = Command::new(bin())
        .args(["rtk", "flash", fw_path.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(3));
    let val = parse_json(&out.stdout);
    assert_eq!(val["error"]["code"], "RTK_FLASH_GATE");

    // 2. Reject bootloader-range image (0x08000000)
    let mut bad = app.clone();
    bad[4..8].copy_from_slice(&0x0800_0101u32.to_le_bytes());
    let bad_path = dir.join("rtk_bad.bin");
    fs::write(&bad_path, &bad).unwrap();
    let out = Command::new(bin())
        .args(["rtk", "flash", bad_path.to_str().unwrap(), "--dry-run", "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(5));

    // 3. Replay RTK 0xC5 probe
    let tx = encode_msgbus_frame(DEV_USB_HOST, DEV_BASE_STATION, CMD_GET_VERSION, 0, 0, &[0x00]);
    let rx = encode_msgbus_frame(DEV_BASE_STATION, DEV_USB_HOST, CMD_GET_VERSION, 0, 0, b"1.15.0\x00");
    let to_hex = |b: &[u8]| b.iter().map(|x| format!("{x:02x}")).collect::<String>();
    let rp = dir.join("rtk_probe.jsonl");
    fs::write(
        &rp,
        format!("{{\"tx_hex\":\"{}\",\"rx_hex\":\"{}\"}}\n", to_hex(&tx), to_hex(&rx)),
    )
    .unwrap();
    let out = Command::new(bin())
        .args(["rtk", "probe", "--replay", rp.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["data"]["version"], "1.15.0");

    // 4. RTCM3 scan with valid 1033 frame
    let body = [0x40, 0x90, 0x01, 0x00]; // msg_type 1033
    let mut rtcm = vec![0xD3, 0x00, body.len() as u8];
    rtcm.extend_from_slice(&body);
    let crc = crc24q(&rtcm);
    rtcm.push(((crc >> 16) & 0xFF) as u8);
    rtcm.push(((crc >> 8) & 0xFF) as u8);
    rtcm.push((crc & 0xFF) as u8);
    let rtcm_path = dir.join("rtcm.bin");
    fs::write(&rtcm_path, &rtcm).unwrap();
    let out = Command::new(bin())
        .args(["rtk", "rtcm-scan", rtcm_path.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["data"]["valid_frames"], 1);
    assert_eq!(val["data"]["crc_failures"], 0);

    // 5a. LoRa decode on a single beacon frame with explicit --addr
    let mut beacon = vec![0x00, 0x00, 0x34, 0x12, 0x55, 0x55, 0x00, 0x40];
    beacon.extend_from_slice(&1234u32.to_le_bytes());
    beacon.extend_from_slice(&[0x00, 0x00, 0x00, 0x00, 0x00, 0xAA, 0xAA]);
    let bcrc = crc16_modbus(&beacon);
    beacon.extend_from_slice(&bcrc.to_le_bytes());
    let lora_path = dir.join("lora.bin");
    fs::write(&lora_path, &beacon).unwrap();
    let out = Command::new(bin())
        .args([
            "rtk",
            "lora-decode",
            lora_path.to_str().unwrap(),
            "--addr",
            "0x1234",
            "--json",
        ])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["data"]["beacons"], 1);
    assert_eq!(val["data"]["station_addr"], 0x1234);

    // 5b. LoRa decode autodetection requires >= 2 matching frames
    let mut beacon2 = vec![0x00, 0x00, 0x34, 0x12, 0x55, 0x55, 0x00, 0x40];
    beacon2.extend_from_slice(&16_234u32.to_le_bytes());
    beacon2.extend_from_slice(&[0x00, 0x00, 0x00, 0x00, 0x00, 0xAA, 0xAA]);
    let bcrc2 = crc16_modbus(&beacon2);
    beacon2.extend_from_slice(&bcrc2.to_le_bytes());
    let mut two_beacons = beacon.clone();
    two_beacons.extend_from_slice(&beacon2);
    let lora2_path = dir.join("lora2.bin");
    fs::write(&lora2_path, &two_beacons).unwrap();
    let out = Command::new(bin())
        .args(["rtk", "lora-decode", lora2_path.to_str().unwrap(), "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["data"]["beacons"], 2);
    assert_eq!(val["data"]["station_addr"], 0x1234);

    let _ = fs::remove_dir_all(&dir);
}

#[test]
fn recon_scrubs_pii_and_preserves_model_prefix() {
    let sample = "serial=Luba-VA987654 fw=2.3.35.18 mac=AA:BB:CC:DD:EE:FF ip=198.51.100.10 imei=123456789012345";
    let scrubbed = scrub_text(sample);
    assert!(scrubbed.contains("Luba-VA<REDACTED>"));
    assert!(scrubbed.contains("2.3.35.18"));
    assert!(!scrubbed.contains("987654"));
    assert!(!scrubbed.contains("AA:BB:CC:DD:EE:FF"));
    assert!(!scrubbed.contains("198.51.100.10"));
    assert!(!scrubbed.contains("123456789012345"));

    let out = Command::new(bin())
        .args([
            "recon",
            "--model",
            "HM442",
            "--note",
            "seen Luba-VA987654 on AA:BB:CC:DD:EE:FF",
            "--json",
        ])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["data"]["detected_model_slug"], "luba3-awd");
    let rendered = serde_json::to_string(&val).unwrap();
    assert!(!rendered.contains("987654"));
    assert!(!rendered.contains("AA:BB:CC:DD:EE:FF"));
}

#[test]
fn api_client_against_ephemeral_server_and_blades_gate() {
    let listener = TcpListener::bind("127.0.0.1:0").unwrap();
    let addr = listener.local_addr().unwrap();

    let server = thread::spawn(move || {
        for _ in 0..2 {
            let (mut stream, _) = listener.accept().unwrap();
            let mut buf = [0u8; 4096];
            let n = stream.read(&mut buf).unwrap();
            let req = String::from_utf8_lossy(&buf[..n]);
            let (ctype, extra_hdr, body): (&str, &str, Vec<u8>) = if req.starts_with("GET /api/status ") {
                (
                    "application/json",
                    "",
                    br#"{"ok":true,"model":"yuka-mini2-800-lidar","mode":"docked","battery_pct":100,"boot_slot":"a"}"#.to_vec(),
                )
            } else if req.starts_with("GET /api/snapshot.png ") {
                (
                    "image/png",
                    "X-Snapshot-Source: cam0_v4l2_gray\r\n",
                    vec![0x89, 0x50, 0x4E, 0x47, 0x0D, 0x0A, 0x1A, 0x0A],
                )
            } else {
                ("application/json", "", br#"{"ok":false}"#.to_vec())
            };
            let hdr = format!(
                "HTTP/1.1 200 OK\r\nContent-Type: {ctype}\r\n{extra_hdr}Content-Length: {}\r\nConnection: close\r\n\r\n",
                body.len()
            );
            stream.write_all(hdr.as_bytes()).unwrap();
            stream.write_all(&body).unwrap();
        }
    });

    let out = Command::new(bin())
        .args(["--host", &addr.to_string(), "api", "status", "--json"])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["data"]["model"], "yuka-mini2-800-lidar");

    let dir = temp_dir("api");
    let snap = dir.join("snap.png");
    let out = Command::new(bin())
        .args([
            "--host",
            &addr.to_string(),
            "api",
            "snapshot",
            "--out",
            snap.to_str().unwrap(),
            "--json",
        ])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(0));
    let val = parse_json(&out.stdout);
    assert_eq!(val["data"]["snapshot_source"], "cam0_v4l2_gray");
    assert_eq!(fs::read(&snap).unwrap().len(), 8);

    // blades_armed=true without --confirm-arm-blades must fail with exit 3 before hitting server
    let out = Command::new(bin())
        .args([
            "--host",
            &addr.to_string(),
            "api",
            "settings",
            "--blades-armed",
            "true",
            "--json",
        ])
        .output()
        .unwrap();
    assert_eq!(out.status.code(), Some(3));
    let val = parse_json(&out.stdout);
    assert_eq!(val["error"]["code"], "BLADES_ARM_GATE");

    server.join().unwrap();
    let _ = fs::remove_dir_all(&dir);
}
