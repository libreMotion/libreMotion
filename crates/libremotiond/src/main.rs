use libremotion_esphome::{
    run_esphome_server, run_mdns_responder, run_mqtt_bridge, AiBridgeHook, CompatBridgeHook,
    EspHomeConfig, MdnsConfig, MqttConfig, SharedBackend,
};
use libremotion_hw::{
    all_mower_models, build_wpa_supplicant_conf_with_declarative, default_mower_model,
    detect_slot_from_cmdline, find_mower_model, is_slot_confirmed, mark_current_slot_good,
    read_misc, rollback_to_other_slot, run_linux_health_probe, set_active_slot,
    write_wpa_supplicant_conf, BootSlot, HardwareBackend, HealthProbeConfig, MowerCommand,
    MowerMode, MsgbusConfig, MsgbusSocketBackend, NativeHardwareBackend, NativeHardwareConfig,
    ParamUpdate, RainTactics, SimulationBackend, DEFAULT_MISC_DEVICE,
};
use libremotion_mammotion::config::{
    DEFAULT_BLE_RSA_KEY_PATH, DEFAULT_CREDS_PATH, DEFAULT_MQTT_CONFIG_PATH, DEFAULT_SOC_UID_PATH,
    DEFAULT_STATE_FILE,
};
use libremotion_mammotion::{
    perform_safe_user_reset, run_mammotion_ble_peripheral, run_mammotion_cloud_bridge,
    MammotionCompatController, MammotionDeviceCreds,
};
use libremotion_map::GardenMap;
use libremotiond::{run_ai_triage_worker, run_http_server, AiConfig, AiController, HttpConfig};
use std::env;
use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::Arc;
use std::time::Duration;
use tokio::net::TcpListener;
use tokio::sync::Mutex;

struct CliArgs {
    data_dir: Option<PathBuf>,
    map_dir: Option<PathBuf>,
    nav_dir: Option<PathBuf>,
    bind: SocketAddr,
    esphome_bind: SocketAddr,
    node_name: String,
    model: String,
    backend: String,
    disable_mdns: bool,
    mqtt_url: Option<String>,
    mammotion_compat: bool,
    mammotion_state: PathBuf,
    mammotion_creds: PathBuf,
    mammotion_mqtt_cfg: PathBuf,
    mammotion_soc_uid: PathBuf,
    mammotion_ble_rsa_key: PathBuf,
    mammotion_default_cloud: bool,
    mammotion_default_ble: bool,
    ai_enable: bool,
    ai_base_url: String,
    ai_key_file: Option<PathBuf>,
    ai_triage_model: String,
    ai_automap_model: String,
    ai_state: PathBuf,
    ai_events_dir: PathBuf,
    ai_default_triage: bool,
}

fn handle_slot_subcommand(args: Vec<String>) -> Result<i32, String> {
    let action = args
        .first()
        .map(String::as_str)
        .ok_or("usage: libremotiond slot <status|is-confirmed|mark-good|set-active|rollback> [options]")?;

    let mut device = PathBuf::from(DEFAULT_MISC_DEVICE);
    let mut explicit_slot: Option<BootSlot> = None;
    let mut tries: u8 = 3;
    let mut target_slot: Option<BootSlot> = None;

    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--device" => {
                i += 1;
                device = PathBuf::from(args.get(i).ok_or("missing value for --device")?);
            }
            "--slot" => {
                i += 1;
                explicit_slot = Some(BootSlot::parse(
                    args.get(i).ok_or("missing value for --slot")?,
                )?);
            }
            "--tries" => {
                i += 1;
                tries = args
                    .get(i)
                    .ok_or("missing value for --tries")?
                    .parse::<u8>()
                    .map_err(|_| "invalid --tries integer")?;
            }
            other if action == "set-active" && target_slot.is_none() => {
                target_slot = Some(BootSlot::parse(other)?);
            }
            other => {
                return Err(format!("unknown slot argument: {}", other));
            }
        }
        i += 1;
    }

    match action {
        "status" => {
            let st = read_misc(&device)?;
            let active = st
                .bcb
                .active_slot()
                .map(BootSlot::as_str)
                .unwrap_or("unknown");
            let expected = st
                .hobot
                .as_ref()
                .and_then(|h| h.slot())
                .map(BootSlot::as_str)
                .unwrap_or("unknown");
            println!(
                "device={} active_slot={} expected_slot={}",
                device.display(),
                active,
                expected
            );
            for (idx, s) in [BootSlot::A, BootSlot::B].into_iter().enumerate() {
                let m = st.bcb.slots[idx];
                println!(
                    "slot_{}: priority={} tries_remaining={} successful_boot={} verity_corrupted={}",
                    s.as_str(),
                    m.priority,
                    m.tries_remaining,
                    m.successful_boot,
                    m.verity_corrupted
                );
            }
            Ok(0)
        }
        "is-confirmed" => {
            let slot = match explicit_slot {
                Some(s) => s,
                None => detect_slot_from_cmdline()?,
            };
            let (confirmed, meta) = is_slot_confirmed(&device, slot)?;
            println!(
                "slot_{} successful_boot={} tries_remaining={} priority={}",
                slot.as_str(),
                confirmed,
                meta.tries_remaining,
                meta.priority
            );
            Ok(if confirmed { 0 } else { 10 })
        }
        "mark-good" => {
            let slot = match explicit_slot {
                Some(s) => s,
                None => detect_slot_from_cmdline()?,
            };
            let st = mark_current_slot_good(&device, slot)?;
            println!(
                "marked slot {} successful on {} (crc32=0x{:08x})",
                slot.as_str(),
                device.display(),
                st.bcb.crc32_le
            );
            Ok(0)
        }
        "set-active" => {
            let slot = target_slot
                .or(explicit_slot)
                .ok_or("usage: libremotiond slot set-active <a|b> [--device PATH] [--tries N]")?;
            let st = set_active_slot(&device, slot, tries)?;
            println!(
                "scheduled slot {} next boot (tries={}) on {} (crc32=0x{:08x})",
                slot.as_str(),
                tries.clamp(1, 7),
                device.display(),
                st.bcb.crc32_le
            );
            Ok(0)
        }
        "rollback" => {
            let slot = match explicit_slot {
                Some(s) => s,
                None => detect_slot_from_cmdline()?,
            };
            let st = rollback_to_other_slot(&device, slot)?;
            println!(
                "rolled back from slot {} to slot {} on {} (crc32=0x{:08x})",
                slot.as_str(),
                slot.other().as_str(),
                device.display(),
                st.bcb.crc32_le
            );
            Ok(0)
        }
        other => Err(format!(
            "unknown slot subcommand '{}' (expected status, is-confirmed, mark-good, set-active, or rollback)",
            other
        )),
    }
}

fn handle_health_probe_subcommand(args: Vec<String>) -> Result<(), String> {
    let mut cfg = HealthProbeConfig::default();
    let mut explicit_tcp_ports = Vec::new();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--iface" => {
                i += 1;
                cfg.interface = args.get(i).ok_or("missing value for --iface")?.clone();
            }
            "--ssh-port" => {
                i += 1;
                let p = args
                    .get(i)
                    .ok_or("missing value for --ssh-port")?
                    .parse::<u16>()
                    .map_err(|_| "invalid --ssh-port integer")?;
                cfg.ssh_port = if p == 0 { None } else { Some(p) };
            }
            "--http-port" => {
                i += 1;
                let p = args
                    .get(i)
                    .ok_or("missing value for --http-port")?
                    .parse::<u16>()
                    .map_err(|_| "invalid --http-port integer")?;
                cfg.http_port = if p == 0 { None } else { Some(p) };
            }
            "--tcp-port" => {
                i += 1;
                let p = args
                    .get(i)
                    .ok_or("missing value for --tcp-port")?
                    .parse::<u16>()
                    .map_err(|_| "invalid --tcp-port integer")?;
                explicit_tcp_ports.push(p);
            }
            "--timeout-ms" => {
                i += 1;
                let ms = args
                    .get(i)
                    .ok_or("missing value for --timeout-ms")?
                    .parse::<u64>()
                    .map_err(|_| "invalid --timeout-ms integer")?;
                cfg.timeout = Duration::from_millis(ms.max(100));
            }
            "--local-only" => {
                cfg.local_only = true;
            }
            other => {
                return Err(format!("unknown health-probe argument: {}", other));
            }
        }
        i += 1;
    }

    if !explicit_tcp_ports.is_empty() {
        cfg.tcp_ports = explicit_tcp_ports;
    }

    let rep = run_linux_health_probe(&cfg)?;
    println!(
        "health-probe ok: iface={} ip={} gw={} proof={} ports={:?}",
        rep.interface, rep.local_ip, rep.gateway_ip, rep.gateway_proof, rep.verified_ports
    );
    Ok(())
}

fn handle_wifi_config_subcommand(args: Vec<String>) -> Result<(), String> {
    let mut declarative_json: Option<PathBuf> = None;
    let mut wpa_conf: Option<PathBuf> = None;
    let mut wifi_list: Option<PathBuf> = None;
    let mut country = "DE".to_string();
    let mut out_path: Option<PathBuf> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--declarative-json" => {
                i += 1;
                declarative_json = Some(PathBuf::from(
                    args.get(i).ok_or("missing value for --declarative-json")?,
                ));
            }
            "--wpa-conf" => {
                i += 1;
                wpa_conf = Some(PathBuf::from(
                    args.get(i).ok_or("missing value for --wpa-conf")?,
                ));
            }
            "--wifi-list" => {
                i += 1;
                wifi_list = Some(PathBuf::from(
                    args.get(i).ok_or("missing value for --wifi-list")?,
                ));
            }
            "--country" => {
                i += 1;
                country = args.get(i).ok_or("missing value for --country")?.clone();
            }
            "--out" => {
                i += 1;
                out_path = Some(PathBuf::from(args.get(i).ok_or("missing value for --out")?));
            }
            other => {
                return Err(format!("unknown wifi-config argument: {}", other));
            }
        }
        i += 1;
    }

    let out = out_path.ok_or(
        "usage: libremotiond wifi-config [--declarative-json PATH] [--wpa-conf PATH] [--wifi-list PATH] [--country CC] --out PATH",
    )?;
    let (content, source) = build_wpa_supplicant_conf_with_declarative(
        declarative_json.as_deref(),
        wpa_conf.as_deref(),
        wifi_list.as_deref(),
        &country,
    )?;
    write_wpa_supplicant_conf(&out, &content)?;
    // Print only redacted source metadata, never SSIDs or passwords.
    println!(
        "wifi-config: wrote {} from {} (country={})",
        out.display(),
        source,
        country.trim().to_ascii_uppercase()
    );
    Ok(())
}

fn parse_args() -> Result<CliArgs, String> {
    let mut data_dir = None;
    let mut map_dir = None;
    let mut nav_dir = None;
    let mut bind: SocketAddr = "0.0.0.0:8080".parse().unwrap();
    let mut esphome_bind: SocketAddr = "0.0.0.0:6053".parse().unwrap();
    let mut node_name = "libremotion".to_string();
    let mut model = default_mower_model().slug.to_string();
    let mut backend = "sim".to_string();
    let mut disable_mdns = false;
    let mut mqtt_url = None;
    let mut mammotion_compat = false;
    let mut mammotion_state = PathBuf::from(DEFAULT_STATE_FILE);
    let mut mammotion_creds = PathBuf::from(DEFAULT_CREDS_PATH);
    let mut mammotion_mqtt_cfg = PathBuf::from(DEFAULT_MQTT_CONFIG_PATH);
    let mut mammotion_soc_uid = PathBuf::from(DEFAULT_SOC_UID_PATH);
    let mut mammotion_ble_rsa_key = PathBuf::from(DEFAULT_BLE_RSA_KEY_PATH);
    let mut mammotion_default_cloud = true;
    let mut mammotion_default_ble = true;
    let mut ai_enable = false;
    let mut ai_base_url = "https://pwnry.ai/api/ai/v1".to_string();
    let mut ai_key_file: Option<PathBuf> = None;
    let mut ai_triage_model = "gemini-3.8-flash".to_string();
    let mut ai_automap_model = "claude-sonnet-5.5".to_string();
    let mut ai_state = PathBuf::from("/userdata/libremotion-ai.json");
    let mut ai_events_dir = PathBuf::from("/userdata/ai-events");
    let mut ai_default_triage = true;

    let mut args = env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--data-dir" => {
                data_dir = Some(PathBuf::from(args.next().ok_or("missing value for --data-dir")?));
            }
            "--map-dir" => {
                map_dir = Some(PathBuf::from(
                    args.next().ok_or("missing value for --map-dir")?,
                ));
            }
            "--nav-dir" => {
                nav_dir = Some(PathBuf::from(
                    args.next().ok_or("missing value for --nav-dir")?,
                ));
            }
            "--bind" => {
                let s = args.next().ok_or("missing value for --bind")?;
                bind = s.parse().map_err(|_| format!("invalid --bind: {}", s))?;
            }
            "--esphome-bind" => {
                let s = args.next().ok_or("missing value for --esphome-bind")?;
                esphome_bind = s
                    .parse()
                    .map_err(|_| format!("invalid --esphome-bind: {}", s))?;
            }
            "--node-name" => {
                node_name = args.next().ok_or("missing value for --node-name")?;
            }
            "--model" => {
                model = args.next().ok_or("missing value for --model")?;
            }
            "--backend" => {
                backend = args.next().ok_or("missing value for --backend")?;
            }
            "--disable-mdns" => {
                disable_mdns = true;
            }
            "--mqtt-url" => {
                mqtt_url = Some(args.next().ok_or("missing value for --mqtt-url")?);
            }
            "--mammotion-compat" => {
                mammotion_compat = true;
            }
            "--mammotion-state" => {
                mammotion_state =
                    PathBuf::from(args.next().ok_or("missing value for --mammotion-state")?);
            }
            "--mammotion-creds" => {
                mammotion_creds =
                    PathBuf::from(args.next().ok_or("missing value for --mammotion-creds")?);
            }
            "--mammotion-mqtt-cfg" => {
                mammotion_mqtt_cfg =
                    PathBuf::from(args.next().ok_or("missing value for --mammotion-mqtt-cfg")?);
            }
            "--mammotion-soc-uid" => {
                mammotion_soc_uid =
                    PathBuf::from(args.next().ok_or("missing value for --mammotion-soc-uid")?);
            }
            "--mammotion-ble-rsa-key" => {
                mammotion_ble_rsa_key =
                    PathBuf::from(args.next().ok_or("missing value for --mammotion-ble-rsa-key")?);
            }
            "--mammotion-default-cloud" => {
                let s = args
                    .next()
                    .ok_or("missing value for --mammotion-default-cloud")?;
                mammotion_default_cloud = matches!(s.as_str(), "true" | "1" | "yes");
            }
            "--mammotion-default-ble" => {
                let s = args
                    .next()
                    .ok_or("missing value for --mammotion-default-ble")?;
                mammotion_default_ble = matches!(s.as_str(), "true" | "1" | "yes");
            }
            "--ai-enable" => {
                ai_enable = true;
            }
            "--ai-base-url" => {
                ai_base_url = args.next().ok_or("missing value for --ai-base-url")?;
            }
            "--ai-key-file" => {
                ai_key_file = Some(PathBuf::from(
                    args.next().ok_or("missing value for --ai-key-file")?,
                ));
            }
            "--ai-triage-model" => {
                ai_triage_model = args.next().ok_or("missing value for --ai-triage-model")?;
            }
            "--ai-automap-model" => {
                ai_automap_model = args.next().ok_or("missing value for --ai-automap-model")?;
            }
            "--ai-state" => {
                ai_state = PathBuf::from(args.next().ok_or("missing value for --ai-state")?);
            }
            "--ai-events-dir" => {
                ai_events_dir =
                    PathBuf::from(args.next().ok_or("missing value for --ai-events-dir")?);
            }
            "--ai-default-triage" => {
                let s = args
                    .next()
                    .ok_or("missing value for --ai-default-triage")?;
                ai_default_triage = matches!(s.as_str(), "true" | "1" | "yes");
            }
            "-h" | "--help" => {
                println!(
                    "libremotiond\n\
                     Subcommands:\n\
                       slot status [--device PATH]\n\
                       slot is-confirmed [--device PATH] [--slot a|b]\n\
                       slot mark-good [--device PATH] [--slot a|b]\n\
                       slot set-active <a|b> [--device PATH] [--tries N]\n\
                       slot rollback [--device PATH] [--slot a|b]\n\
                       health-probe [--iface NAME] [--ssh-port P] [--http-port P] [--tcp-port P]... [--timeout-ms MS]\n\
                       wifi-config [--declarative-json PATH] [--wpa-conf PATH] [--wifi-list PATH] [--country CC] --out PATH\n\
                       models\n\
                     Daemon Options:\n\
                       --data-dir <path>             Root containing usr/colmap_data/host/map and usr/config/nav\n\
                       --map-dir <path>              Override map directory\n\
                       --nav-dir <path>              Override nav directory\n\
                       --bind <addr:port>            HTTP studio bind address (default 0.0.0.0:8080)\n\
                       --esphome-bind <addr>         ESPHome Native API address (default 0.0.0.0:6053)\n\
                       --node-name <name>            ESPHome / mDNS node name (default libremotion)\n\
                       --model <slug|code>           Mower profile slug or code (default yuka-mini2-800-lidar)\n\
                       --backend <sim|native|msgbus> Hardware backend (default sim)\n\
                       --disable-mdns                Disable mDNS responder on UDP 5353\n\
                       --mqtt-url <url>              Optional mqtt://[user:pass@]host[:port]\n\
                       --mammotion-compat            Enable backdoor-free Mammotion Cloud/BLE bridge\n\
                       --mammotion-state <path>      Persist bridge switches JSON\n\
                       --mammotion-creds <path>      Device identity file (devname)\n\
                       --mammotion-mqtt-cfg <path>   MIOT MQTT config JSON\n\
                       --mammotion-soc-uid <path>    SoC UID sysfs path\n\
                       --mammotion-ble-rsa-key <p>   BLE RSA private key PEM path\n\
                       --mammotion-default-cloud <b> Initial cloud toggle (default true)\n\
                       --mammotion-default-ble <b>   Initial BLE toggle (default true)\n\
                       --ai-enable                   Enable Vision Obstacle Triage and BEV Auto-Mapper\n\
                       --ai-base-url <url>           OpenAI-compatible HTTPS base URL\n\
                       --ai-key-file <path>          File containing API bearer token\n\
                       --ai-triage-model <model>     Vision model for obstacle triage\n\
                       --ai-automap-model <model>    Vision model for BEV auto-mapping\n\
                       --ai-state <path>             Persist AI toggle and event history JSON\n\
                       --ai-events-dir <path>        Directory for triage PNG snapshots\n\
                       --ai-default-triage <b>       Initial obstacle triage toggle (default true)"
                );
                std::process::exit(0);
            }
            other => {
                return Err(format!("unknown argument: {}", other));
            }
        }
    }

    Ok(CliArgs {
        data_dir,
        map_dir,
        nav_dir,
        bind,
        esphome_bind,
        node_name,
        model,
        backend,
        disable_mdns,
        mqtt_url,
        mammotion_compat,
        mammotion_state,
        mammotion_creds,
        mammotion_mqtt_cfg,
        mammotion_soc_uid,
        mammotion_ble_rsa_key,
        mammotion_default_cloud,
        mammotion_default_ble,
        ai_enable,
        ai_base_url,
        ai_key_file,
        ai_triage_model,
        ai_automap_model,
        ai_state,
        ai_events_dir,
        ai_default_triage,
    })
}

#[tokio::main]
async fn main() {
    let raw_args: Vec<String> = env::args().skip(1).collect();
    if raw_args.first().map(String::as_str) == Some("slot") {
        match handle_slot_subcommand(raw_args[1..].to_vec()) {
            Ok(code) => std::process::exit(code),
            Err(e) => {
                eprintln!("error: {}", e);
                std::process::exit(1);
            }
        }
    }
    if raw_args.first().map(String::as_str) == Some("health-probe") {
        if let Err(e) = handle_health_probe_subcommand(raw_args[1..].to_vec()) {
            eprintln!("health-probe failed: {}", e);
            std::process::exit(1);
        }
        return;
    }
    if raw_args.first().map(String::as_str) == Some("wifi-config") {
        if let Err(e) = handle_wifi_config_subcommand(raw_args[1..].to_vec()) {
            eprintln!("wifi-config failed: {}", e);
            std::process::exit(1);
        }
        return;
    }

    if raw_args.first().map(String::as_str) == Some("models") {
        println!(
            "{:<24} {:<18} {:<24} {}",
            "SLUG", "SOC", "TIER", "DISPLAY NAME"
        );
        for m in all_mower_models() {
            println!(
                "{:<24} {:<18} {:<24} {}",
                m.slug,
                m.soc.as_str(),
                m.tier.as_str(),
                m.display_name
            );
        }
        return;
    }

    let args = match parse_args() {
        Ok(a) => a,
        Err(e) => {
            eprintln!("error: {}", e);
            std::process::exit(1);
        }
    };

    let base_dir = args.data_dir.as_deref().unwrap_or_else(|| Path::new("."));
    let map_dir = args
        .map_dir
        .unwrap_or_else(|| base_dir.join("usr/colmap_data/host/map"));
    let nav_dir = args
        .nav_dir
        .unwrap_or_else(|| base_dir.join("usr/config/nav"));
    let data_dir = args.data_dir.unwrap_or_else(|| nav_dir.clone());

    let garden = match GardenMap::load_with_dirs(&data_dir, &map_dir, &nav_dir) {
        Ok(g) => g,
        Err(e) => {
            eprintln!(
                "warning: failed to load garden data ({}); starting with empty map",
                e
            );
            GardenMap::empty_with_dirs(&data_dir, &map_dir, &nav_dir)
        }
    };

    println!(
        "Loaded garden: {} zones, {} inner boundaries, {} LiDAR points, {:.1} m2 lawn",
        garden.zones.elements.len(),
        garden.inner_boundary.elements.len(),
        garden.lidar_point_count(),
        garden.total_lawn_area_m2(),
    );

    let model = match find_mower_model(&args.model) {
        Some(m) => m,
        None => {
            eprintln!(
                "unknown model '{}' (run 'libremotiond models' to list supported slugs/codes)",
                args.model
            );
            std::process::exit(1);
        }
    };
    println!(
        "Selected mower profile: {} ({}, soc={}, tier={})",
        model.display_name,
        model.slug,
        model.soc.as_str(),
        model.tier.as_str()
    );

    let hw: Box<dyn HardwareBackend> = match args.backend.as_str() {
        "sim" => Box::new(SimulationBackend::new(garden)),
        "native" => Box::new(NativeHardwareBackend::new(
            garden,
            NativeHardwareConfig {
                model,
                ..NativeHardwareConfig::default()
            },
        )),
        "msgbus" => Box::new(MsgbusSocketBackend::new(garden, MsgbusConfig::default())),
        other => {
            eprintln!(
                "unknown backend '{}' (expected sim, native, or msgbus)",
                other
            );
            std::process::exit(1);
        }
    };
    let shared: SharedBackend = Arc::new(Mutex::new(hw));

    // 10 Hz simulation / telemetry tick loop.
    let tick_backend = Arc::clone(&shared);
    tokio::spawn(async move {
        let mut interval = tokio::time::interval(Duration::from_millis(100));
        interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        loop {
            interval.tick().await;
            tick_backend.lock().await.tick(0.1);
        }
    });

    // Optional clean-room Mammotion Cloud MQTT + local BLE BluFi compatibility bridge.
    let mammotion_ctrl: Option<Arc<MammotionCompatController>> = if args.mammotion_compat {
        let creds = match MammotionDeviceCreds::load_with_key(
            &args.mammotion_creds,
            &args.mammotion_mqtt_cfg,
            &args.mammotion_soc_uid,
            &args.mammotion_ble_rsa_key,
        ) {
            Ok(c) => {
                println!(
                    "Mammotion compatibility bridge loaded identity {} -> {}:{}",
                    c.device_name, c.broker_host, c.broker_port
                );
                Some(c)
            }
            Err(e) => {
                eprintln!("warning: mammotion compat credentials unavailable: {}", e);
                None
            }
        };
        let ctrl = Arc::new(MammotionCompatController::new(
            args.mammotion_state.clone(),
            creds.as_ref(),
            args.mammotion_default_cloud,
            args.mammotion_default_ble,
        ));
        if let Some(c) = creds {
            let cloud_ctrl = Arc::clone(&ctrl);
            let cloud_backend = Arc::clone(&shared);
            let cloud_creds = c.clone();
            tokio::spawn(async move {
                run_mammotion_cloud_bridge(cloud_creds, cloud_ctrl, cloud_backend).await;
            });

            let ble_ctrl = Arc::clone(&ctrl);
            let ble_backend = Arc::clone(&shared);
            tokio::spawn(async move {
                run_mammotion_ble_peripheral(c, ble_ctrl, ble_backend).await;
            });
        }
        Some(ctrl)
    } else {
        None
    };

    // Optional Vision AI obstacle triage + BEV semantic auto-mapper.
    let ai_ctrl: Option<Arc<AiController>> = if args.ai_enable {
        let ctrl = Arc::new(AiController::new(AiConfig {
            enabled: true,
            base_url: args.ai_base_url.clone(),
            api_key_file: args.ai_key_file.clone(),
            triage_model: args.ai_triage_model.clone(),
            automap_model: args.ai_automap_model.clone(),
            state_file: args.ai_state.clone(),
            events_dir: args.ai_events_dir.clone(),
            default_triage_enabled: args.ai_default_triage,
        }));
        ctrl.sync_backend_status(&shared).await;
        println!(
            "AI bridge enabled -> {} (triage={}, automap={}, key_file={})",
            args.ai_base_url,
            args.ai_triage_model,
            args.ai_automap_model,
            args.ai_key_file.is_some(),
        );
        let worker_ai = Arc::clone(&ctrl);
        let worker_backend = Arc::clone(&shared);
        tokio::spawn(async move {
            run_ai_triage_worker(worker_ai, worker_backend).await;
        });
        Some(ctrl)
    } else {
        None
    };

    // 30s offline schedule runner + hardware reset button poller.
    let sched_backend = Arc::clone(&shared);
    let sched_ctrl = mammotion_ctrl.clone();
    tokio::spawn(async move {
        let mut interval = tokio::time::interval(Duration::from_secs(30));
        interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
        let mut last_fired_minute: Option<String> = None;
        loop {
            interval.tick().await;
            let hw_reset = sched_backend.lock().await.take_hardware_reset_request();
            if hw_reset {
                match perform_safe_user_reset(&sched_backend, sched_ctrl.as_deref()).await {
                    Ok(p) => println!("hardware reset completed; backup saved to {}", p.display()),
                    Err(e) => eprintln!("hardware reset ignored: {}", e),
                }
                continue;
            }
            maybe_trigger_scheduled_task(&sched_backend, &mut last_fired_minute).await;
        }
    });

    // ESPHome Native API server.
    let esphome_listener = TcpListener::bind(args.esphome_bind)
        .await
        .expect("bind ESPHome Native API port");
    let esp_cfg = EspHomeConfig {
        bind_addr: args.esphome_bind,
        node_name: args.node_name.clone(),
        friendly_name: "libreMotion".to_string(),
        mac_address: "02:4C:4D:00:00:01".to_string(),
        version: "2026.12.0".to_string(),
        webserver_port: args.bind.port() as u32,
        compat_hook: mammotion_ctrl
            .as_ref()
            .map(|c| Arc::clone(c) as Arc<dyn CompatBridgeHook>),
        ai_hook: ai_ctrl
            .as_ref()
            .map(|c| Arc::clone(c) as Arc<dyn AiBridgeHook>),
    };
    println!(
        "ESPHome Native API listening on {} (node: {})",
        args.esphome_bind, args.node_name
    );
    let esp_backend = Arc::clone(&shared);
    let esp_cfg_clone = esp_cfg.clone();
    tokio::spawn(async move {
        if let Err(e) = run_esphome_server(esphome_listener, esp_cfg_clone, esp_backend).await {
            eprintln!("esphome server error: {}", e);
        }
    });

    // Optional mDNS responder.
    if !args.disable_mdns {
        let mdns_cfg = MdnsConfig {
            node_name: args.node_name.clone(),
            esphome_port: args.esphome_bind.port(),
            mac_address: esp_cfg.mac_address.clone(),
            version: esp_cfg.version.clone(),
        };
        tokio::spawn(async move {
            run_mdns_responder(mdns_cfg).await;
        });
    }

    // Optional MQTT Discovery bridge.
    if let Some(url) = args.mqtt_url.as_deref() {
        match MqttConfig::parse_url(url, &args.node_name) {
            Ok(cfg) => {
                println!("MQTT Discovery bridge enabled -> {}:{}", cfg.host, cfg.port);
                let mqtt_backend = Arc::clone(&shared);
                tokio::spawn(async move {
                    run_mqtt_bridge(cfg, mqtt_backend).await;
                });
            }
            Err(e) => {
                eprintln!("invalid --mqtt-url: {}", e);
            }
        }
    }

    // HTTP Studio & REST/SSE server.
    let http_listener = TcpListener::bind(args.bind)
        .await
        .expect("bind HTTP Studio port");
    println!("libreMotion Web Studio listening on http://{}", args.bind);

    let http_cfg = HttpConfig {
        node_name: args.node_name,
        esphome_port: args.esphome_bind.port(),
        model,
        mammotion: mammotion_ctrl,
        ai: ai_ctrl,
    };
    tokio::select! {
        res = run_http_server(http_listener, http_cfg, shared) => {
            if let Err(e) = res {
                eprintln!("http server error: {}", e);
            }
        }
        _ = tokio::signal::ctrl_c() => {
            println!("Shutting down libremotiond.");
        }
    }
}

/// Convert Unix epoch seconds to `(year, month, day, hour, minute, iso_weekday 1=Mon..=7=Sun)` in UTC.
fn utc_ymdhms_weekday(epoch_secs: u64) -> (i32, u32, u32, u32, u32, i64) {
    let days = (epoch_secs / 86_400) as i64;
    let sod = epoch_secs % 86_400;
    let hour = (sod / 3_600) as u32;
    let minute = ((sod % 3_600) / 60) as u32;
    // 1970-01-01 was Thursday (ISO weekday 4).
    let iso_weekday = ((days + 3).rem_euclid(7)) + 1;

    // Howard Hinnant civil_from_days algorithm.
    let z = days + 719_468;
    let era = if z >= 0 { z } else { z - 146_096 } / 146_097;
    let doe = (z - era * 146_097) as u64;
    let yoe = (doe - doe / 1_460 + doe / 36_524 - doe / 146_096) / 365;
    let mut y = yoe as i64 + era * 400;
    let doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
    let mp = (5 * doy + 2) / 153;
    let d = (doy - (153 * mp + 2) / 5 + 1) as u32;
    let m = if mp < 10 { mp + 3 } else { mp - 9 } as u32;
    if m <= 2 {
        y += 1;
    }
    (y as i32, m, d, hour, minute, iso_weekday)
}

fn parse_hhmm(s: &str) -> Option<u32> {
    let (h, m) = s.trim().split_once(':')?;
    let hh = h.parse::<u32>().ok()?;
    let mm = m.parse::<u32>().ok()?;
    if hh < 24 && mm < 60 {
        Some(hh * 60 + mm)
    } else {
        None
    }
}

fn in_quiet_hours(now_min: u32, quiet: &libremotion_map::NoMowerPeriodFile) -> bool {
    for val in quiet.extra.values() {
        let enabled = val
            .get("enabled")
            .and_then(|v| v.as_bool())
            .unwrap_or(true);
        if !enabled {
            continue;
        }
        let Some(start) = val.get("start").and_then(|v| v.as_str()).and_then(parse_hhmm) else {
            continue;
        };
        let Some(end) = val.get("end").and_then(|v| v.as_str()).and_then(parse_hhmm) else {
            continue;
        };
        if start == end {
            continue;
        }
        let active = if start < end {
            now_min >= start && now_min < end
        } else {
            // Overnight window (e.g. 22:00..07:00).
            now_min >= start || now_min < end
        };
        if active {
            return true;
        }
    }
    false
}

async fn maybe_trigger_scheduled_task(
    backend: &SharedBackend,
    last_fired_minute: &mut Option<String>,
) {
    let now_sec = std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0);
    if now_sec < 1_700_000_000 {
        return; // Clock not yet synced.
    }
    let (y, m, d, hour, minute, weekday) = utc_ymdhms_weekday(now_sec);
    let minute_key = format!("{:04}-{:02}-{:02} {:02}:{:02}", y, m, d, hour, minute);
    if last_fired_minute.as_deref() == Some(minute_key.as_str()) {
        return;
    }
    let now_hhmm = format!("{:02}:{:02}", hour, minute);
    let now_min = hour * 60 + minute;

    let mut guard = backend.lock().await;
    let st = guard.get_state();
    if st.mode != MowerMode::Docked {
        return;
    }
    if st.rain_protection_active && st.settings.rain_tactics != RainTactics::Continue {
        return;
    }
    if in_quiet_hours(now_min, &guard.garden().no_mower_period) {
        return;
    }

    let matched = guard
        .garden()
        .task_schedule
        .subtasks
        .iter()
        .find_map(|(k, val)| {
            if !k.starts_with("subtask") {
                return None;
            }
            let valid = val
                .get("validFlag")
                .map(|v| v.as_bool().unwrap_or_else(|| v.as_i64().unwrap_or(0) != 0))
                .unwrap_or(false);
            if !valid {
                return None;
            }
            let trig = val.get("triggerTime").and_then(|v| v.as_str())?.trim();
            if trig != now_hhmm {
                return None;
            }
            let week_ok = match val.get("weekArray").and_then(|v| v.as_array()) {
                Some(arr) if !arr.is_empty() => arr.iter().any(|x| {
                    let v = x.as_i64().unwrap_or(-1);
                    v == weekday || (weekday == 7 && v == 0)
                }),
                _ => true,
            };
            if !week_ok {
                return None;
            }
            let cov = val.get("requestCoverageParam");
            let kh = cov
                .and_then(|c| c.get("knifeHeight"))
                .and_then(|x| x.as_i64());
            let spd = cov.and_then(|c| c.get("speed")).and_then(|x| x.as_f64());
            Some((k.clone(), kh, spd))
        });

    if let Some((key, kh, spd)) = matched {
        if let Some(h) = kh {
            if (20..=70).contains(&h) {
                let _ = guard.set_param(ParamUpdate::CuttingHeightMm(h as u8));
            }
        }
        if let Some(s) = spd {
            if (0.2..=0.6).contains(&s) {
                let _ = guard.set_param(ParamUpdate::MowingSpeedMps(s));
            }
        }
        if guard.send_command(MowerCommand::StartMowing).is_ok() {
            println!("offline scheduler started {} at {} UTC", key, now_hhmm);
            *last_fired_minute = Some(minute_key);
        }
    }
}
