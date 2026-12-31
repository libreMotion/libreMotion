use libremotion_cli::api_client::{resolve_host, MowerApiClient};
use libremotion_cli::catalog::{
    all_errors, lookup_error, search_errors, severity_counts, subsystem_counts,
};
use libremotion_cli::diag::profiles::{all_profiles, find_profile, find_test, DiagRisk};
use libremotion_cli::diag::{
    run_bench_test, run_bms, run_motors, run_probe, run_rtk_diag, run_self_check, run_sensors,
    BenchTestOptions,
};
use libremotion_cli::ota::{diff_paths, inspect_path, unpack_path};
use libremotion_cli::output::{
    format_badge, render_err, render_kv_table, render_ok_human, render_table, CliError, ExitCode,
    OutputOptions,
};
use libremotion_cli::recon::{
    build_recon_report, render_recon_markdown, scrub_text, scrub_value,
};
use libremotion_cli::rtk::{
    check_rtk_serial_env, decode_rtk3_lora_with_addr, rtk_flash, rtk_probe, scan_rtcm3,
    SERIAL_BAUD_PRIMARY,
};
use libremotion_cli::schema::{agent_guide_markdown, capabilities_json};
use libremotion_cli::transport::{
    DiagTransport, ReplayTransport, SerialTransport, UdpBridgeTransport,
};
use libremotion_hw::{
    all_mower_models, all_rtk_models, find_mower_model, find_rtk_model,
};
use serde_json::{json, Map, Value};
use std::env;
use std::fs;
use std::path::Path;
use std::process;
use std::time::Duration;

const DEFAULT_MOWER_BAUD: u32 = 1_152_000;
const DEFAULT_HTTP_TIMEOUT_MS: u64 = 10_000;

struct GlobalArgs {
    opts: OutputOptions,
    host: Option<String>,
    help: bool,
    version: bool,
    rest: Vec<String>,
}

fn parse_global_args(raw: Vec<String>) -> Result<GlobalArgs, CliError> {
    let mut opts = OutputOptions::default();
    let mut host = None;
    let mut help = false;
    let mut version = false;
    let mut rest = Vec::with_capacity(raw.len());

    let mut i = 0;
    let mut passthrough = false;
    while i < raw.len() {
        let arg = &raw[i];
        if passthrough {
            rest.push(arg.clone());
            i += 1;
            continue;
        }
        match arg.as_str() {
            "--" => passthrough = true,
            "--json" => opts.json = true,
            "--no-color" => opts.no_color = true,
            "-h" | "--help" => help = true,
            "-V" | "--version" => version = true,
            "--host" => {
                i += 1;
                let val = raw.get(i).ok_or_else(|| {
                    CliError::new(ExitCode::UsageError, "missing value for --host")
                        .with_hint("Example: --host 198.51.100.10:8080")
                })?;
                host = Some(val.clone());
            }
            s if s.starts_with("--host=") => {
                host = Some(s["--host=".len()..].to_string());
            }
            _ => rest.push(arg.clone()),
        }
        i += 1;
    }

    Ok(GlobalArgs {
        opts,
        host,
        help,
        version,
        rest,
    })
}

fn root_help() -> String {
    format!(
        "libremotionctl {}\n\
         Cross-platform human and AI-agent CLI for Mammotion mowers and RTK stations.\n\n\
         USAGE:\n\
         \x20 libremotionctl [GLOBAL FLAGS] <SUBCOMMAND> [ARGS]\n\n\
         GLOBAL FLAGS:\n\
         \x20 --json                 Emit deterministic JSON envelope output\n\
         \x20 --no-color             Disable ANSI color escapes\n\
         \x20 --host <host:port>     Override libreMotion HTTP API host (env: LIBREMOTION_HOST)\n\
         \x20 -h, --help             Print help text\n\
         \x20 -V, --version          Print version\n\n\
         SUBCOMMANDS:\n\
         \x20 capabilities           Machine-readable CLI contract (flags, exit codes, gates)\n\
         \x20 agent-guide            Concise operational guide for AI coding agents\n\
         \x20 doctor                 Check serial ports, OS blockers, and API reachability\n\
         \x20 models                 List or inspect mower and RTK base-station profiles\n\
         \x20 errors                 Look up or search numeric Mammotion error codes\n\
         \x20 ota                    Inspect, unpack, and diff Mammotion .ota/.zip bundles\n\
         \x20 probe                  Read-only bus probe over serial, UDP bridge, or replay\n\
         \x20 diag                   Model-scoped read-only diagnostics (bms/motors/sensors/rtk/self-check)\n\
         \x20 bench                  Gated bench tests (--allow-actuators / --confirm-blades-removed)\n\
         \x20 rtk                    RTK station probe, flash (--dry-run/--yes), RTCM3 scan, LoRa decode\n\
         \x20 recon                  Build PII-scrubbed hardware recon report (JSON or Markdown)\n\
         \x20 api                    Query and send gated commands to libremotiond REST API\n\n\
         EXIT CODES:\n\
         \x20 0 OK  |  2 USAGE_ERROR  |  3 SAFETY_GATE_BLOCKED  |  4 TRANSPORT_ERROR  |  5 PROTOCOL_ERROR",
        env!("CARGO_PKG_VERSION")
    )
}

fn require_value(args: &[String], idx: &mut usize, flag: &str) -> Result<String, CliError> {
    *idx += 1;
    args.get(*idx)
        .cloned()
        .ok_or_else(|| CliError::new(ExitCode::UsageError, format!("missing value for {flag}")))
}

fn to_json_value<T: serde::Serialize>(value: &T) -> Result<Value, CliError> {
    serde_json::to_value(value).map_err(|e| {
        CliError::new(
            ExitCode::ProtocolError,
            format!("failed to serialize JSON output: {e}"),
        )
    })
}

fn parse_u32_flag(val: &str, flag: &str) -> Result<u32, CliError> {
    val.parse::<u32>()
        .map_err(|_| CliError::new(ExitCode::UsageError, format!("invalid integer for {flag}: {val}")))
}

fn parse_u64_flag(val: &str, flag: &str) -> Result<u64, CliError> {
    val.parse::<u64>()
        .map_err(|_| CliError::new(ExitCode::UsageError, format!("invalid integer for {flag}: {val}")))
}

fn parse_i32_arg(val: &str, label: &str) -> Result<i32, CliError> {
    val.parse::<i32>()
        .map_err(|_| CliError::new(ExitCode::UsageError, format!("invalid integer {label}: {val}")))
}

fn parse_hex_u16(val: &str, flag: &str) -> Result<u16, CliError> {
    let trimmed = val.trim();
    if let Some(hex) = trimmed.strip_prefix("0x").or_else(|| trimmed.strip_prefix("0X")) {
        u16::from_str_radix(hex, 16)
            .map_err(|_| CliError::new(ExitCode::UsageError, format!("invalid hex u16 for {flag}: {val}")))
    } else {
        trimmed
            .parse::<u16>()
            .map_err(|_| CliError::new(ExitCode::UsageError, format!("invalid u16 for {flag}: {val}")))
    }
}

fn open_transport(
    port: Option<&str>,
    baud: u32,
    udp: Option<&str>,
    replay: Option<&str>,
) -> Result<Box<dyn DiagTransport>, CliError> {
    let count = usize::from(port.is_some()) + usize::from(udp.is_some()) + usize::from(replay.is_some());
    if count == 0 {
        return Err(CliError::new(
            ExitCode::UsageError,
            "no transport specified (choose one of --port/--serial, --udp, or --replay)",
        )
        .with_hint("Use --replay <capture.jsonl> for offline runs or --port /dev/ttyUSB0 for serial."));
    }
    if count > 1 {
        return Err(CliError::new(
            ExitCode::UsageError,
            "specify exactly one transport (--port/--serial, --udp, or --replay)",
        ));
    }
    if let Some(p) = replay {
        let t = ReplayTransport::from_jsonl_file(p)
            .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
        return Ok(Box::new(t));
    }
    if let Some(addr) = udp {
        let t = UdpBridgeTransport::connect(addr)
            .map_err(|e| CliError::new(ExitCode::TransportError, e))?;
        return Ok(Box::new(t));
    }
    let tty = port.expect("checked count == 1");
    let t = SerialTransport::open(tty, baud)
        .map_err(|e| CliError::new(ExitCode::TransportError, e))?;
    Ok(Box::new(t))
}

fn cmd_capabilities(opts: OutputOptions) -> Result<String, CliError> {
    let caps = capabilities_json();
    let human = format!(
        "{} libremotionctl {} (schema {})\nSubcommands: capabilities, agent-guide, doctor, models, errors, ota, probe, diag, bench, rtk, recon, api\nRun with --json for full machine-readable contract.",
        format_badge("INFO", opts),
        env!("CARGO_PKG_VERSION"),
        caps["schema_version"].as_str().unwrap_or("1.0")
    );
    Ok(render_ok_human("capabilities", caps, &human, &[], &[], opts))
}

fn cmd_agent_guide(opts: OutputOptions) -> Result<String, CliError> {
    let guide = agent_guide_markdown();
    let data = json!({ "format": "markdown", "guide": guide });
    Ok(render_ok_human("agent-guide", data, &guide, &[], &[], opts))
}

fn cmd_doctor(args: &[String], global_host: Option<&str>, opts: OutputOptions) -> Result<String, CliError> {
    let mut port: Option<String> = None;
    let mut host_override: Option<String> = global_host.map(str::to_string);
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--port" | "--serial" => port = Some(require_value(args, &mut i, "--port")?),
            "--host" => host_override = Some(require_value(args, &mut i, "--host")?),
            other => {
                return Err(CliError::new(
                    ExitCode::UsageError,
                    format!("unknown doctor argument: {other}"),
                ));
            }
        }
        i += 1;
    }

    let serial_env = check_rtk_serial_env(port.as_deref().map(Path::new));
    let mut warnings = serial_env.warnings.clone();
    let host = resolve_host(host_override.as_deref());
    let api_check = match MowerApiClient::new(&host, Duration::from_millis(1500)) {
        Ok(client) => match client.get_status() {
            Ok(status) => json!({ "host": client.host(), "reachable": true, "status": status }),
            Err(err) => {
                warnings.push(format!("API {} unreachable: {}", client.host(), err.message));
                json!({ "host": client.host(), "reachable": false, "error": err.message })
            }
        },
        Err(err) => json!({ "host": host, "reachable": false, "error": err.message }),
    };

    let data = json!({
        "cli_version": env!("CARGO_PKG_VERSION"),
        "serial": serial_env,
        "api": api_check,
    });

    let mut kv = vec![
        ("CLI version", env!("CARGO_PKG_VERSION").to_string()),
        ("Platform", serial_env.platform.clone()),
        ("Serial ports", serial_env.detected_ports.len().to_string()),
        ("brltty active", serial_env.brltty_active.to_string()),
        ("ModemManager active", serial_env.modem_manager_active.to_string()),
        (
            "API reachable",
            format!(
                "{} ({})",
                api_check["reachable"].as_bool().unwrap_or(false),
                api_check["host"].as_str().unwrap_or("")
            ),
        ),
    ];
    if let Some(p) = &serial_env.requested_port {
        kv.push(("Requested port", p.clone()));
    }
    let human = render_kv_table("libreMotion doctor", &kv, opts);
    Ok(render_ok_human("doctor", data, &human, &warnings, &serial_env.guidance, opts))
}

fn cmd_models(args: &[String], opts: OutputOptions) -> Result<String, CliError> {
    let mut show_rtk = false;
    let mut action = "list";
    let mut query: Option<String> = None;

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--rtk" => show_rtk = true,
            "list" if query.is_none() => action = "list",
            "show" if query.is_none() => {
                action = "show";
                i += 1;
                query = Some(args.get(i).cloned().ok_or_else(|| {
                    CliError::new(ExitCode::UsageError, "missing model slug or code for 'models show'")
                })?);
            }
            other if action == "list" && query.is_none() && !other.starts_with('-') => {
                action = "show";
                query = Some(other.to_string());
            }
            other => {
                return Err(CliError::new(
                    ExitCode::UsageError,
                    format!("unknown models argument: {other}"),
                ));
            }
        }
        i += 1;
    }

    if action == "show" {
        let q = query.expect("query set");
        if show_rtk {
            let rtk = find_rtk_model(&q).ok_or_else(|| {
                CliError::new(ExitCode::UsageError, format!("unknown RTK model '{q}'"))
                    .with_hint("Run 'libremotionctl models --rtk list' to see supported RTK stations.")
            })?;
            let data = to_json_value(rtk)?;
            let human = render_kv_table(
                rtk.display_name,
                &[
                    ("Slug", rtk.slug.to_string()),
                    ("MCU / SoC", rtk.mcu_or_soc.to_string()),
                    ("GNSS", rtk.gnss_chip.to_string()),
                    ("Radio", rtk.radio_link.to_string()),
                    (
                        "USB Baud",
                        rtk.usb_baud
                            .map(|b| b.to_string())
                            .unwrap_or_else(|| "unconfirmed".to_string()),
                    ),
                    ("Codes", rtk.model_codes.join(", ")),
                    ("Product keys", rtk.product_keys.join(", ")),
                    ("Notes", rtk.notes.to_string()),
                ],
                opts,
            );
            return Ok(render_ok_human("models show", data, &human, &[], &[], opts));
        }

        if let Some(m) = find_mower_model(&q) {
            let data = to_json_value(m)?;
            let human = render_kv_table(
                m.display_name,
                &[
                    ("Slug", m.slug.to_string()),
                    ("Tier", m.tier.as_str().to_string()),
                    ("SoC", m.soc.as_str().to_string()),
                    ("Sensors", m.sensors.as_str().to_string()),
                    ("Middleware", m.middleware_id.to_string()),
                    ("BSP", m.bsp_id.unwrap_or("unconfirmed").to_string()),
                    ("Chassis MCU", m.chassis_mcu.to_string()),
                    (
                        "Dimensions (m)",
                        format!("{:.3} x {:.3} x {:.3}", m.robot_length_m, m.robot_width_m, m.robot_height_m),
                    ),
                    (
                        "Cutting (mm)",
                        format!("{}..{}", m.cutting_height_min_mm, m.cutting_height_max_mm),
                    ),
                    ("Max mow speed", format!("{:.2} m/s", m.max_mow_speed_mps)),
                    ("Product keys", m.product_keys.join(", ")),
                ],
                opts,
            );
            return Ok(render_ok_human("models show", data, &human, &[], &[], opts));
        }

        if let Some(rtk) = find_rtk_model(&q) {
            let data = to_json_value(rtk)?;
            let human = render_kv_table(
                rtk.display_name,
                &[
                    ("Slug", rtk.slug.to_string()),
                    ("MCU / SoC", rtk.mcu_or_soc.to_string()),
                    ("GNSS", rtk.gnss_chip.to_string()),
                    ("Radio", rtk.radio_link.to_string()),
                    ("Notes", rtk.notes.to_string()),
                ],
                opts,
            );
            return Ok(render_ok_human("models show", data, &human, &[], &[], opts));
        }

        return Err(CliError::new(
            ExitCode::UsageError,
            format!("unknown mower or RTK model '{q}'"),
        )
        .with_hint("Run 'libremotionctl models list' to see all slugs, codes, and product keys."));
    }

    if show_rtk {
        let rtks = all_rtk_models();
        let data = json!({ "rtk_models": rtks });
        let rows: Vec<Vec<String>> = rtks
            .iter()
            .map(|r| {
                vec![
                    r.slug.to_string(),
                    r.mcu_or_soc.to_string(),
                    r.gnss_chip.to_string(),
                    r.usb_baud
                        .map(|b| b.to_string())
                        .unwrap_or_else(|| "-".to_string()),
                    r.model_codes.join(", "),
                ]
            })
            .collect();
        let human = render_table(&["SLUG", "MCU/SOC", "GNSS", "USB BAUD", "CODES"], &rows, opts);
        return Ok(render_ok_human("models list", data, &human, &[], &[], opts));
    }

    let mowers = all_mower_models();
    let rtks = all_rtk_models();
    let data = json!({ "models": mowers, "rtk_models": rtks });
    let rows: Vec<Vec<String>> = mowers
        .iter()
        .map(|m| {
            vec![
                m.slug.to_string(),
                m.soc.as_str().to_string(),
                m.sensors.as_str().to_string(),
                m.tier.as_str().to_string(),
                m.middleware_id.to_string(),
            ]
        })
        .collect();
    let human = render_table(&["SLUG", "SOC", "SENSORS", "TIER", "MIDDLEWARE"], &rows, opts);
    Ok(render_ok_human("models list", data, &human, &[], &[], opts))
}

fn cmd_errors(args: &[String], opts: OutputOptions) -> Result<String, CliError> {
    let sub = args.first().map(String::as_str).unwrap_or("list");
    match sub {
        "list" => {
            let entries = all_errors();
            let data = json!({
                "total": entries.len(),
                "by_subsystem": subsystem_counts(),
                "by_severity": severity_counts(),
                "errors": entries,
            });
            let rows: Vec<Vec<String>> = entries
                .iter()
                .map(|e| {
                    vec![
                        e.code.to_string(),
                        e.subsystem.to_string(),
                        e.severity.to_string(),
                        e.title.to_string(),
                    ]
                })
                .collect();
            let human = render_table(&["CODE", "SUBSYSTEM", "SEVERITY", "TITLE"], &rows, opts);
            Ok(render_ok_human("errors list", data, &human, &[], &[], opts))
        }
        "lookup" => {
            let raw_code = args.get(1).ok_or_else(|| {
                CliError::new(ExitCode::UsageError, "usage: libremotionctl errors lookup <code>")
            })?;
            let code = parse_i32_arg(raw_code, "error code")?;
            let entry = lookup_error(code).ok_or_else(|| {
                CliError::new(
                    ExitCode::UsageError,
                    format!("error code {code} is not in the catalog"),
                )
                .with_hint("Try 'libremotionctl errors search <keyword>' or 'errors list'.")
            })?;
            let data = to_json_value(entry)?;
            let human = render_kv_table(
                &format!("Error {}", entry.code),
                &[
                    ("Code", entry.code.to_string()),
                    ("Subsystem", entry.subsystem.to_string()),
                    ("Severity", entry.severity.to_string()),
                    ("Title", entry.title.to_string()),
                    ("Description", entry.description.to_string()),
                    ("Owner check", entry.owner_check.to_string()),
                ],
                opts,
            );
            Ok(render_ok_human("errors lookup", data, &human, &[], &[], opts))
        }
        "search" => {
            let query = args[1..].join(" ");
            let hits = search_errors(&query);
            let data = json!({ "query": query, "count": hits.len(), "errors": hits });
            let rows: Vec<Vec<String>> = hits
                .iter()
                .map(|e| {
                    vec![
                        e.code.to_string(),
                        e.subsystem.to_string(),
                        e.severity.to_string(),
                        e.title.to_string(),
                    ]
                })
                .collect();
            let human = render_table(&["CODE", "SUBSYSTEM", "SEVERITY", "TITLE"], &rows, opts);
            Ok(render_ok_human("errors search", data, &human, &[], &[], opts))
        }
        other => Err(CliError::new(
            ExitCode::UsageError,
            format!("unknown errors subcommand '{other}' (expected list, lookup, or search)"),
        )),
    }
}

fn cmd_ota(args: &[String], opts: OutputOptions) -> Result<String, CliError> {
    let sub = args.first().map(String::as_str).ok_or_else(|| {
        CliError::new(
            ExitCode::UsageError,
            "usage: libremotionctl ota <inspect <path>|unpack <path> --out <dir> [--raw-zst]|diff <old> <new>>",
        )
    })?;
    match sub {
        "inspect" => {
            let path = args.get(1).ok_or_else(|| {
                CliError::new(ExitCode::UsageError, "usage: libremotionctl ota inspect <path>")
            })?;
            let report = inspect_path(Path::new(path))
                .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
            let data = to_json_value(&report)?;
            let rows: Vec<Vec<String>> = report
                .modules
                .iter()
                .map(|m| {
                    vec![
                        m.file.clone(),
                        format!("{:?}", m.container),
                        m.header_version
                            .clone()
                            .or_else(|| m.manifest_version.clone())
                            .unwrap_or_else(|| "-".to_string()),
                        m.size.to_string(),
                        m.sha256.chars().take(12).collect(),
                    ]
                })
                .collect();
            let mut header = format!(
                "{} {} ({} module(s)",
                format_badge("OK", opts),
                report.input,
                report.modules.len()
            );
            if let Some(rv) = &report.release_version {
                header.push_str(&format!(", release {rv}"));
            }
            header.push(')');
            let table = render_table(&["FILE", "CONTAINER", "VERSION", "BYTES", "SHA256"], &rows, opts);
            let human = format!("{header}\n{table}");
            Ok(render_ok_human("ota inspect", data, &human, &[], &[], opts))
        }
        "unpack" => {
            let path = args.get(1).ok_or_else(|| {
                CliError::new(
                    ExitCode::UsageError,
                    "usage: libremotionctl ota unpack <path> --out <dir> [--raw-zst]",
                )
            })?;
            let mut out_dir: Option<String> = None;
            let mut raw_zst = false;
            let mut i = 2;
            while i < args.len() {
                match args[i].as_str() {
                    "--out" => out_dir = Some(require_value(args, &mut i, "--out")?),
                    "--raw-zst" => raw_zst = true,
                    other => {
                        return Err(CliError::new(
                            ExitCode::UsageError,
                            format!("unknown ota unpack argument: {other}"),
                        ));
                    }
                }
                i += 1;
            }
            let out = out_dir.ok_or_else(|| {
                CliError::new(ExitCode::UsageError, "missing required --out <dir> for 'ota unpack'")
            })?;
            let report = unpack_path(Path::new(path), Path::new(&out), raw_zst)
                .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
            let warnings: Vec<String> = report
                .modules
                .iter()
                .flat_map(|m| m.warnings.iter().cloned())
                .collect();
            let data = to_json_value(&report)?;
            let human = format!(
                "{} Unpacked {} module(s) from {} to {}",
                format_badge("OK", opts),
                report.modules.len(),
                report.input,
                report.out_dir
            );
            Ok(render_ok_human("ota unpack", data, &human, &warnings, &[], opts))
        }
        "diff" => {
            let old_p = args.get(1).ok_or_else(|| {
                CliError::new(ExitCode::UsageError, "usage: libremotionctl ota diff <old> <new>")
            })?;
            let new_p = args.get(2).ok_or_else(|| {
                CliError::new(ExitCode::UsageError, "usage: libremotionctl ota diff <old> <new>")
            })?;
            let report = diff_paths(Path::new(old_p), Path::new(new_p))
                .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
            let data = to_json_value(&report)?;
            let rows: Vec<Vec<String>> = report
                .modules
                .iter()
                .map(|m| {
                    vec![
                        m.key.clone(),
                        m.status.clone(),
                        m.old_version.clone().unwrap_or_else(|| "-".to_string()),
                        m.new_version.clone().unwrap_or_else(|| "-".to_string()),
                        if m.is_rollback {
                            "ROLLBACK".to_string()
                        } else {
                            "-".to_string()
                        },
                    ]
                })
                .collect();
            let summary = format!(
                "{} Diff: {} added, {} removed, {} changed, {} unchanged, {} rollback(s)",
                format_badge("OK", opts),
                report.added,
                report.removed,
                report.changed,
                report.unchanged,
                report.rollbacks
            );
            let table = render_table(&["MODULE", "STATUS", "OLD", "NEW", "ROLLBACK"], &rows, opts);
            let human = format!("{summary}\n{table}");
            Ok(render_ok_human("ota diff", data, &human, &[], &[], opts))
        }
        other => Err(CliError::new(
            ExitCode::UsageError,
            format!("unknown ota subcommand '{other}' (expected inspect, unpack, or diff)"),
        )),
    }
}

struct TransportFlags {
    port: Option<String>,
    baud: u32,
    udp: Option<String>,
    replay: Option<String>,
    model: Option<String>,
}

fn parse_common_transport_flags(args: &[String], default_baud: u32) -> Result<(TransportFlags, Vec<String>), CliError> {
    let mut tf = TransportFlags {
        port: None,
        baud: default_baud,
        udp: None,
        replay: None,
        model: None,
    };
    let mut extras = Vec::new();
    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--port" | "--serial" => tf.port = Some(require_value(args, &mut i, "--port")?),
            "--baud" => {
                let raw = require_value(args, &mut i, "--baud")?;
                tf.baud = parse_u32_flag(&raw, "--baud")?;
            }
            "--udp" => tf.udp = Some(require_value(args, &mut i, "--udp")?),
            "--replay" => tf.replay = Some(require_value(args, &mut i, "--replay")?),
            "--model" => tf.model = Some(require_value(args, &mut i, "--model")?),
            "--timeout-ms" => {
                let raw = require_value(args, &mut i, "--timeout-ms")?;
                let _ = parse_u64_flag(&raw, "--timeout-ms")?;
            }
            other => extras.push(other.to_string()),
        }
        i += 1;
    }
    Ok((tf, extras))
}

fn render_diag_report_human(report: &libremotion_cli::diag::DiagReport, opts: OutputOptions) -> String {
    let rows: Vec<Vec<String>> = report
        .steps
        .iter()
        .map(|s| {
            vec![
                s.key.clone(),
                s.group.clone(),
                format!("{:?}", s.risk),
                s.status.clone(),
                s.error
                    .clone()
                    .unwrap_or_else(|| s.raw_reply.chars().take(60).collect()),
            ]
        })
        .collect();
    let header = format!(
        "{} diag {} (model={}, transport={}, {} step(s))",
        format_badge("READ-ONLY", opts),
        report.operation,
        report.model,
        report.transport,
        report.steps.len()
    );
    format!("{header}\n{}", render_table(&["KEY", "GROUP", "RISK", "STATUS", "DETAIL"], &rows, opts))
}

fn cmd_probe(args: &[String], opts: OutputOptions) -> Result<String, CliError> {
    let (tf, extras) = parse_common_transport_flags(args, DEFAULT_MOWER_BAUD)?;
    if !extras.is_empty() {
        return Err(CliError::new(
            ExitCode::UsageError,
            format!("unexpected probe argument: {}", extras[0]),
        ));
    }
    let model = tf.model.as_deref().unwrap_or("yuka-mini2-800-lidar");
    let mut transport = open_transport(tf.port.as_deref(), tf.baud, tf.udp.as_deref(), tf.replay.as_deref())?;
    let report = run_probe(transport.as_mut(), model)
        .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
    let data = to_json_value(&report)?;
    let human = render_diag_report_human(&report, opts);
    Ok(render_ok_human("probe", data, &human, &[], &[], opts))
}

fn cmd_diag(args: &[String], opts: OutputOptions) -> Result<String, CliError> {
    let sub = args.first().map(String::as_str).unwrap_or("list");
    if sub == "list" {
        let mut model: Option<String> = None;
        let mut i = 1;
        while i < args.len() {
            match args[i].as_str() {
                "--model" => model = Some(require_value(args, &mut i, "--model")?),
                other => {
                    return Err(CliError::new(
                        ExitCode::UsageError,
                        format!("unknown diag list argument: {other}"),
                    ));
                }
            }
            i += 1;
        }
        if let Some(m) = model {
            let p = find_profile(&m).ok_or_else(|| {
                CliError::new(ExitCode::UsageError, format!("unknown diagnostic profile '{m}'"))
            })?;
            let data = to_json_value(p)?;
            let rows: Vec<Vec<String>> = p
                .tests
                .iter()
                .map(|t| {
                    vec![
                        t.key.to_string(),
                        t.group.to_string(),
                        format!("{:?}", t.risk),
                        t.label.to_string(),
                    ]
                })
                .collect();
            let header = format!(
                "{} Diagnostic profile {} ({} tests, {:?})",
                format_badge("INFO", opts),
                p.code,
                p.tests.len(),
                p.provenance
            );
            let human = format!("{header}\n{}", render_table(&["KEY", "GROUP", "RISK", "LABEL"], &rows, opts));
            return Ok(render_ok_human("diag list", data, &human, &[], &[], opts));
        }

        let profiles = all_profiles();
        let data = json!({ "profiles": to_json_value(&profiles)? });
        let rows: Vec<Vec<String>> = profiles
            .iter()
            .map(|p| {
                vec![
                    p.code.to_string(),
                    p.display_name.to_string(),
                    p.tests.len().to_string(),
                    format!("{:?}", p.provenance),
                ]
            })
            .collect();
        let human = render_table(&["CODE", "NAME", "TESTS", "PROVENANCE"], &rows, opts);
        return Ok(render_ok_human("diag list", data, &human, &[], &[], opts));
    }

    let mut use_pdt = false;
    let mut include_manual = false;
    let mut filtered = Vec::new();
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--use-pdt" => use_pdt = true,
            "--include-manual" => include_manual = true,
            other => filtered.push(other.to_string()),
        }
        i += 1;
    }

    let (tf, extras) = parse_common_transport_flags(&filtered, DEFAULT_MOWER_BAUD)?;
    let model = tf.model.as_deref().unwrap_or("yuka-mini2-800-lidar");

    match sub {
        "bms" => {
            if !extras.is_empty() {
                return Err(CliError::new(ExitCode::UsageError, format!("unexpected argument: {}", extras[0])));
            }
            let mut transport = open_transport(tf.port.as_deref(), tf.baud, tf.udp.as_deref(), tf.replay.as_deref())?;
            let report = run_bms(transport.as_mut(), use_pdt, "libremotionctl_bms")
                .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
            let data = to_json_value(&report)?;
            let human = render_kv_table(
                "BMS diagnostics",
                &[
                    (
                        "SOC",
                        report
                            .soc_pct
                            .map(|v| format!("{v:.1}%"))
                            .unwrap_or_else(|| "-".to_string()),
                    ),
                    (
                        "Pack voltage",
                        report
                            .voltage_v
                            .map(|v| format!("{v:.2} V"))
                            .unwrap_or_else(|| "-".to_string()),
                    ),
                    (
                        "Pack current",
                        report
                            .current_a
                            .map(|v| format!("{v:.2} A"))
                            .unwrap_or_else(|| "-".to_string()),
                    ),
                    (
                        "Cycles",
                        report
                            .cycle_times
                            .map(|v| v.to_string())
                            .unwrap_or_else(|| "-".to_string()),
                    ),
                    ("Raw fields", report.raw_kv.len().to_string()),
                ],
                opts,
            );
            Ok(render_ok_human("diag bms", data, &human, &[], &[], opts))
        }
        "motors" => {
            if !extras.is_empty() {
                return Err(CliError::new(ExitCode::UsageError, format!("unexpected argument: {}", extras[0])));
            }
            let mut transport = open_transport(tf.port.as_deref(), tf.baud, tf.udp.as_deref(), tf.replay.as_deref())?;
            let reports = run_motors(transport.as_mut())
                .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
            let data = json!({ "motors": reports });
            let rows: Vec<Vec<String>> = reports
                .iter()
                .map(|r| {
                    let summary = r
                        .raw_kv
                        .iter()
                        .take(5)
                        .map(|(k, v)| format!("{k}={v}"))
                        .collect::<Vec<_>>()
                        .join(", ");
                    vec![format!("{:?}", r.kind), summary]
                })
                .collect();
            let human = render_table(&["MOTOR", "FIELDS"], &rows, opts);
            Ok(render_ok_human("diag motors", data, &human, &[], &[], opts))
        }
        "sensors" => {
            if !extras.is_empty() {
                return Err(CliError::new(ExitCode::UsageError, format!("unexpected argument: {}", extras[0])));
            }
            let mut transport = open_transport(tf.port.as_deref(), tf.baud, tf.udp.as_deref(), tf.replay.as_deref())?;
            let report = run_sensors(transport.as_mut(), model)
                .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
            let data = to_json_value(&report)?;
            let human = render_diag_report_human(&report, opts);
            Ok(render_ok_human("diag sensors", data, &human, &[], &[], opts))
        }
        "rtk" => {
            if !extras.is_empty() {
                return Err(CliError::new(ExitCode::UsageError, format!("unexpected argument: {}", extras[0])));
            }
            let mut transport = open_transport(tf.port.as_deref(), tf.baud, tf.udp.as_deref(), tf.replay.as_deref())?;
            let report = run_rtk_diag(transport.as_mut(), model)
                .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
            let data = to_json_value(&report)?;
            let human = render_diag_report_human(&report, opts);
            Ok(render_ok_human("diag rtk", data, &human, &[], &[], opts))
        }
        "self-check" | "run" => {
            if let Some(key) = extras.first() {
                let (profile, desc) = find_test(model, key).ok_or_else(|| {
                    CliError::new(
                        ExitCode::UsageError,
                        format!("test '{key}' is not registered for model '{model}'"),
                    )
                })?;
                if desc.risk != DiagRisk::ReadOnly {
                    return Err(CliError::new(
                        ExitCode::SafetyGateBlocked,
                        format!(
                            "test '{}/{}' has risk {:?} and cannot run via read-only 'diag run'",
                            profile.code, desc.key, desc.risk
                        ),
                    )
                    .with_hint("Use 'libremotionctl bench' with the required safety flags."));
                }
                let mut transport =
                    open_transport(tf.port.as_deref(), tf.baud, tf.udp.as_deref(), tf.replay.as_deref())?;
                let res = run_bench_test(
                    transport.as_mut(),
                    model,
                    key,
                    BenchTestOptions {
                        allow_actuators: false,
                        blades_removed: false,
                        use_pdt,
                    },
                )
                .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
                let data = to_json_value(&res)?;
                let human = format!(
                    "{} {}/{} -> {} ({})",
                    format_badge("READ-ONLY", opts),
                    profile.code,
                    res.key,
                    res.status,
                    res.raw_reply
                );
                return Ok(render_ok_human("diag run", data, &human, &[], &[], opts));
            }
            let mut transport = open_transport(tf.port.as_deref(), tf.baud, tf.udp.as_deref(), tf.replay.as_deref())?;
            let report = run_self_check(transport.as_mut(), model, include_manual)
                .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
            let data = to_json_value(&report)?;
            let human = render_diag_report_human(&report, opts);
            Ok(render_ok_human("diag self-check", data, &human, &[], &[], opts))
        }
        other => Err(CliError::new(
            ExitCode::UsageError,
            format!(
                "unknown diag subcommand '{other}' (expected list, bms, motors, sensors, rtk, self-check, or run)"
            ),
        )),
    }
}

fn cmd_bench(args: &[String], opts: OutputOptions) -> Result<String, CliError> {
    let key = args.first().ok_or_else(|| {
        CliError::new(
            ExitCode::UsageError,
            "usage: libremotionctl bench <test-key> --model <slug> (--port <tty>|--udp <addr>|--replay <file>) [--allow-actuators] [--confirm-blades-removed] [--use-pdt]",
        )
    })?;
    let mut allow_actuators = false;
    let mut blades_removed = false;
    let mut use_pdt = false;
    let mut filtered = Vec::new();
    let mut i = 1;
    while i < args.len() {
        match args[i].as_str() {
            "--allow-actuators" => allow_actuators = true,
            "--confirm-blades-removed" | "--blades-removed" => blades_removed = true,
            "--use-pdt" => use_pdt = true,
            other => filtered.push(other.to_string()),
        }
        i += 1;
    }

    let (tf, extras) = parse_common_transport_flags(&filtered, DEFAULT_MOWER_BAUD)?;
    if !extras.is_empty() {
        return Err(CliError::new(
            ExitCode::UsageError,
            format!("unexpected bench argument: {}", extras[0]),
        ));
    }
    let model = tf.model.as_deref().ok_or_else(|| {
        CliError::new(
            ExitCode::UsageError,
            "bench requires explicit --model <slug-or-code> to enforce model-scoped commands",
        )
    })?;

    // Check safety gates before touching any transport.
    let (profile, desc) = find_test(model, key).ok_or_else(|| {
        CliError::new(
            ExitCode::UsageError,
            format!("test '{key}' is not registered for model profile '{model}'"),
        )
        .with_hint("Run 'libremotionctl diag list --model <slug>' to list valid keys.")
    })?;

    if desc.risk == DiagRisk::ActuatorHazard && !allow_actuators {
        return Err(CliError::new(
            ExitCode::SafetyGateBlocked,
            format!(
                "refusing actuator-hazard bench test '{}/{}' without --allow-actuators",
                profile.code, desc.key
            ),
        )
        .with_code("ACTUATOR_GATE")
        .with_hint("Lift wheels or clear the area and pass --allow-actuators explicitly."));
    }
    let is_cutter = desc.group == "cutting_motor" && desc.risk == DiagRisk::ActuatorHazard;
    if is_cutter && !blades_removed {
        return Err(CliError::new(
            ExitCode::SafetyGateBlocked,
            format!(
                "refusing cutter bench test '{}/{}' without --confirm-blades-removed",
                profile.code, desc.key
            ),
        )
        .with_code("BLADES_REMOVED_GATE")
        .with_hint("Physically remove cutting blades before passing --confirm-blades-removed."));
    }

    let mut transport = open_transport(tf.port.as_deref(), tf.baud, tf.udp.as_deref(), tf.replay.as_deref())?;
    let res = run_bench_test(
        transport.as_mut(),
        model,
        key,
        BenchTestOptions {
            allow_actuators,
            blades_removed,
            use_pdt,
        },
    )
    .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
    let data = to_json_value(&res)?;
    let badge = if desc.risk == DiagRisk::ActuatorHazard {
        "ACTUATOR"
    } else {
        "OK"
    };
    let human = format!(
        "{} {}/{} -> {} ({})",
        format_badge(badge, opts),
        profile.code,
        res.key,
        res.status,
        res.raw_reply
    );
    Ok(render_ok_human("bench", data, &human, &[], &[], opts))
}

fn cmd_rtk(args: &[String], opts: OutputOptions) -> Result<String, CliError> {
    let sub = args.first().map(String::as_str).ok_or_else(|| {
        CliError::new(
            ExitCode::UsageError,
            "usage: libremotionctl rtk <probe|flash|rtcm-scan|lora-decode> [ARGS]",
        )
    })?;
    match sub {
        "probe" => {
            let mut port: Option<String> = None;
            let mut baud = SERIAL_BAUD_PRIMARY;
            let mut udp: Option<String> = None;
            let mut replay: Option<String> = None;
            let mut timeout_ms: u64 = 3000;
            let mut i = 1;
            while i < args.len() {
                match args[i].as_str() {
                    "--port" | "--serial" => port = Some(require_value(args, &mut i, "--port")?),
                    "--baud" => baud = parse_u32_flag(&require_value(args, &mut i, "--baud")?, "--baud")?,
                    "--udp" => udp = Some(require_value(args, &mut i, "--udp")?),
                    "--replay" => replay = Some(require_value(args, &mut i, "--replay")?),
                    "--timeout-ms" => {
                        timeout_ms = parse_u64_flag(&require_value(args, &mut i, "--timeout-ms")?, "--timeout-ms")?;
                    }
                    other => {
                        return Err(CliError::new(ExitCode::UsageError, format!("unknown rtk probe arg: {other}")));
                    }
                }
                i += 1;
            }
            let mut transport = open_transport(port.as_deref(), baud, udp.as_deref(), replay.as_deref())?;
            let report = rtk_probe(transport.as_mut(), Duration::from_millis(timeout_ms))
                .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
            let data = to_json_value(&report)?;
            let human = render_kv_table(
                "RTK base station probe",
                &[
                    ("Transport", report.transport.clone()),
                    ("Version", report.version.clone()),
                    ("Raw hex", report.raw_reply_hex.clone()),
                ],
                opts,
            );
            Ok(render_ok_human("rtk probe", data, &human, &[], &[], opts))
        }
        "flash" => {
            let mut fw_path: Option<String> = None;
            let mut port: Option<String> = None;
            let mut baud = SERIAL_BAUD_PRIMARY;
            let mut replay: Option<String> = None;
            let mut dry_run = false;
            let mut confirmed_yes = false;
            let mut i = 1;
            while i < args.len() {
                match args[i].as_str() {
                    "--firmware" => fw_path = Some(require_value(args, &mut i, "--firmware")?),
                    "--port" | "--serial" => port = Some(require_value(args, &mut i, "--port")?),
                    "--baud" => baud = parse_u32_flag(&require_value(args, &mut i, "--baud")?, "--baud")?,
                    "--replay" => replay = Some(require_value(args, &mut i, "--replay")?),
                    "--dry-run" => dry_run = true,
                    "--yes" => confirmed_yes = true,
                    other if fw_path.is_none() && !other.starts_with('-') => fw_path = Some(other.to_string()),
                    other => {
                        return Err(CliError::new(ExitCode::UsageError, format!("unknown rtk flash arg: {other}")));
                    }
                }
                i += 1;
            }
            let path = fw_path.ok_or_else(|| {
                CliError::new(
                    ExitCode::UsageError,
                    "usage: libremotionctl rtk flash <image.bin|.ota> [--port <tty>] [--dry-run] [--yes]",
                )
            })?;
            let bytes = fs::read(&path).map_err(|e| {
                CliError::new(ExitCode::UsageError, format!("read firmware {path}: {e}"))
            })?;

            if dry_run {
                let mut dummy = libremotion_cli::transport::MockTransport::new("dry-run");
                let report = rtk_flash(&mut dummy, &bytes, true, false)
                    .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
                let data = to_json_value(&report)?;
                let human = render_kv_table(
                    "RTK flash dry-run",
                    &[
                        ("Image bytes", report.image_size.to_string()),
                        ("Descrambled", report.was_descrambled.to_string()),
                        ("Initial SP", format!("0x{:08x}", report.initial_sp)),
                        ("Reset handler", format!("0x{:08x}", report.reset_handler)),
                        ("XMODEM chunks", report.total_chunks.to_string()),
                        ("SHA-256", report.sha256.clone()),
                    ],
                    opts,
                );
                return Ok(render_ok_human("rtk flash", data, &human, &[], &[], opts));
            }

            if !confirmed_yes {
                // Validate image first, then return structured SAFETY_GATE_BLOCKED.
                let mut dummy = libremotion_cli::transport::MockTransport::new("dry-run");
                rtk_flash(&mut dummy, &bytes, true, false)
                    .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
                return Err(CliError::new(
                    ExitCode::SafetyGateBlocked,
                    "refusing live RTK flash without explicit confirmation (--yes)",
                )
                .with_code("RTK_FLASH_GATE")
                .with_hint("Run with --dry-run first to inspect the image vector table and SHA-256, then pass --yes."));
            }

            let mut transport = open_transport(port.as_deref(), baud, None, replay.as_deref())?;
            let report = rtk_flash(transport.as_mut(), &bytes, false, true)
                .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
            let data = to_json_value(&report)?;
            let human = format!(
                "{} RTK flashed {} chunk(s), retries={}, eot_acked={}",
                format_badge("OK", opts),
                report.chunks_sent,
                report.retries,
                report.eot_acked
            );
            Ok(render_ok_human("rtk flash", data, &human, &[], &[], opts))
        }
        "rtcm-scan" => {
            let path = args.get(1).ok_or_else(|| {
                CliError::new(ExitCode::UsageError, "usage: libremotionctl rtk rtcm-scan <file>")
            })?;
            let bytes = fs::read(path)
                .map_err(|e| CliError::new(ExitCode::UsageError, format!("read {path}: {e}")))?;
            let report = scan_rtcm3(&bytes);
            let data = to_json_value(&report)?;
            let human = render_kv_table(
                "RTCM3 scan",
                &[
                    ("Input bytes", report.input_bytes.to_string()),
                    ("Valid frames", report.valid_frames.to_string()),
                    ("CRC failures", report.crc_failures.to_string()),
                    ("Discarded bytes", report.discarded_bytes.to_string()),
                    ("MSM3 count", report.msm3_count.to_string()),
                    ("MSM4 count", report.msm4_count.to_string()),
                    (
                        "Station IDs",
                        report
                            .station_ids
                            .iter()
                            .map(|s| s.to_string())
                            .collect::<Vec<_>>()
                            .join(", "),
                    ),
                ],
                opts,
            );
            Ok(render_ok_human("rtk rtcm-scan", data, &human, &[], &[], opts))
        }
        "lora-decode" => {
            let path = args.get(1).ok_or_else(|| {
                CliError::new(
                    ExitCode::UsageError,
                    "usage: libremotionctl rtk lora-decode <file> [--out-rtcm <path>] [--addr <hex>]",
                )
            })?;
            let mut out_rtcm: Option<String> = None;
            let mut explicit_addr: Option<u16> = None;
            let mut i = 2;
            while i < args.len() {
                match args[i].as_str() {
                    "--out-rtcm" => out_rtcm = Some(require_value(args, &mut i, "--out-rtcm")?),
                    "--addr" => {
                        let raw = require_value(args, &mut i, "--addr")?;
                        explicit_addr = Some(parse_hex_u16(&raw, "--addr")?);
                    }
                    other => {
                        return Err(CliError::new(
                            ExitCode::UsageError,
                            format!("unknown rtk lora-decode arg: {other}"),
                        ));
                    }
                }
                i += 1;
            }
            let bytes = fs::read(path)
                .map_err(|e| CliError::new(ExitCode::UsageError, format!("read {path}: {e}")))?;
            let report = decode_rtk3_lora_with_addr(&bytes, explicit_addr);
            if let Some(out) = &out_rtcm {
                fs::write(out, &report.rtcm_bytes).map_err(|e| {
                    CliError::new(ExitCode::TransportError, format!("write {out}: {e}"))
                })?;
            }
            let data = to_json_value(&report)?;
            let human = render_kv_table(
                "RTK3 LoRa decode",
                &[
                    (
                        "Station addr",
                        report
                            .station_addr
                            .map(|a| format!("0x{a:04x}"))
                            .unwrap_or_else(|| "-".to_string()),
                    ),
                    ("Valid frames", format!("{}/{}", report.frames_valid_crc, report.frames_total)),
                    ("Beacons", report.beacons.to_string()),
                    ("Containers", report.containers.len().to_string()),
                    ("Valid RTCM3 frames", report.rtcm.valid_frames.to_string()),
                    ("Extracted RTCM3 bytes", report.rtcm_bytes.len().to_string()),
                ],
                opts,
            );
            Ok(render_ok_human("rtk lora-decode", data, &human, &[], &[], opts))
        }
        other => Err(CliError::new(
            ExitCode::UsageError,
            format!("unknown rtk subcommand '{other}' (expected probe, flash, rtcm-scan, or lora-decode)"),
        )),
    }
}

fn load_json_or_inspect_ota(path: &str) -> Result<Value, CliError> {
    let p = Path::new(path);
    if p.extension().and_then(|s| s.to_str()).is_some_and(|ext| ext.eq_ignore_ascii_case("json")) {
        let text = fs::read_to_string(p)
            .map_err(|e| CliError::new(ExitCode::UsageError, format!("read {path}: {e}")))?;
        let val: Value = serde_json::from_str(&text)
            .map_err(|e| CliError::new(ExitCode::ProtocolError, format!("parse JSON {path}: {e}")))?;
        return Ok(scrub_value(&val));
    }
    let rep = inspect_path(p).map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
    Ok(scrub_value(&to_json_value(&rep)?))
}

fn cmd_recon(args: &[String], opts: OutputOptions) -> Result<String, CliError> {
    let mut model: Option<String> = None;
    let mut ota_path: Option<String> = None;
    let mut probe_path: Option<String> = None;
    let mut port: Option<String> = None;
    let mut baud = DEFAULT_MOWER_BAUD;
    let mut udp: Option<String> = None;
    let mut replay: Option<String> = None;
    let mut format = "json".to_string();
    let mut out_path: Option<String> = None;
    let mut notes = Vec::new();

    let mut i = 0;
    while i < args.len() {
        match args[i].as_str() {
            "--model" => model = Some(require_value(args, &mut i, "--model")?),
            "--ota" => ota_path = Some(require_value(args, &mut i, "--ota")?),
            "--probe" => probe_path = Some(require_value(args, &mut i, "--probe")?),
            "--port" | "--serial" => port = Some(require_value(args, &mut i, "--port")?),
            "--baud" => baud = parse_u32_flag(&require_value(args, &mut i, "--baud")?, "--baud")?,
            "--udp" => udp = Some(require_value(args, &mut i, "--udp")?),
            "--replay" => replay = Some(require_value(args, &mut i, "--replay")?),
            "--format" => format = require_value(args, &mut i, "--format")?,
            "--out" => out_path = Some(require_value(args, &mut i, "--out")?),
            "--note" => notes.push(scrub_text(&require_value(args, &mut i, "--note")?)),
            other => {
                return Err(CliError::new(
                    ExitCode::UsageError,
                    format!("unknown recon argument: {other}"),
                ));
            }
        }
        i += 1;
    }

    let ota_summary = match ota_path.as_deref() {
        Some(p) => Some(load_json_or_inspect_ota(p)?),
        None => None,
    };

    let probe_summary = if let Some(p) = probe_path.as_deref() {
        let text = fs::read_to_string(p)
            .map_err(|e| CliError::new(ExitCode::UsageError, format!("read {p}: {e}")))?;
        let val: Value = serde_json::from_str(&text)
            .map_err(|e| CliError::new(ExitCode::ProtocolError, format!("parse JSON {p}: {e}")))?;
        Some(scrub_value(&val))
    } else if port.is_some() || udp.is_some() || replay.is_some() {
        let m = model.as_deref().unwrap_or("yuka-mini2-800-lidar");
        let mut transport = open_transport(port.as_deref(), baud, udp.as_deref(), replay.as_deref())?;
        let rep = run_probe(transport.as_mut(), m)
            .map_err(|e| CliError::new(ExitCode::ProtocolError, e))?;
        Some(scrub_value(&to_json_value(&rep)?))
    } else {
        None
    };

    let report = build_recon_report(model.as_deref(), ota_summary, probe_summary, notes);
    let md = render_recon_markdown(&report);
    if let Some(out) = &out_path {
        let content = if out.ends_with(".json") {
            serde_json::to_string_pretty(&report).unwrap_or_else(|_| "{}".to_string())
        } else {
            md.clone()
        };
        fs::write(out, content)
            .map_err(|e| CliError::new(ExitCode::TransportError, format!("write {out}: {e}")))?;
    }

    let data = to_json_value(&report)?;
    if format.eq_ignore_ascii_case("md") || format.eq_ignore_ascii_case("markdown") {
        if opts.json {
            let mut obj = data.as_object().cloned().unwrap_or_default();
            obj.insert("markdown".to_string(), Value::String(md.clone()));
            return Ok(render_ok_human("recon", Value::Object(obj), &md, &[], &[], opts));
        }
        return Ok(md);
    }
    Ok(render_ok_human("recon", data, &md, &[], &[], opts))
}

fn cmd_api(args: &[String], global_host: Option<&str>, opts: OutputOptions) -> Result<String, CliError> {
    let sub = args.first().map(String::as_str).ok_or_else(|| {
        CliError::new(
            ExitCode::UsageError,
            "usage: libremotionctl [--host <host:port>] api <status|state|localization|models|relocalize|control|settings|snapshot|map> [ARGS]",
        )
    })?;
    let host = resolve_host(global_host);
    let client = MowerApiClient::new(&host, Duration::from_millis(DEFAULT_HTTP_TIMEOUT_MS))?;

    match sub {
        "status" => {
            let data = client.get_status()?;
            let human = render_kv_table(
                &format!("API status ({})", client.host()),
                &[
                    ("ok", data["ok"].to_string()),
                    ("model", data["model"].as_str().unwrap_or("-").to_string()),
                    ("mode", data["mode"].as_str().unwrap_or("-").to_string()),
                    ("battery_pct", data["battery_pct"].to_string()),
                    ("boot_slot", data["boot_slot"].as_str().unwrap_or("-").to_string()),
                ],
                opts,
            );
            Ok(render_ok_human("api status", data, &human, &[], &[], opts))
        }
        "state" => {
            let data = client.get_state()?;
            let pretty = serde_json::to_string_pretty(&data).unwrap_or_else(|_| "{}".to_string());
            Ok(render_ok_human("api state", data, &pretty, &[], &[], opts))
        }
        "localization" => {
            let data = client.get_localization()?;
            let pretty = serde_json::to_string_pretty(&data).unwrap_or_else(|_| "{}".to_string());
            Ok(render_ok_human("api localization", data, &pretty, &[], &[], opts))
        }
        "models" => {
            let data = client.get_models()?;
            let pretty = serde_json::to_string_pretty(&data).unwrap_or_else(|_| "{}".to_string());
            Ok(render_ok_human("api models", data, &pretty, &[], &[], opts))
        }
        "relocalize" => {
            let data = client.post_relocalize()?;
            let pretty = serde_json::to_string_pretty(&data).unwrap_or_else(|_| "{}".to_string());
            Ok(render_ok_human("api relocalize", data, &pretty, &[], &[], opts))
        }
        "control" => {
            let action = args.get(1).ok_or_else(|| {
                CliError::new(
                    ExitCode::UsageError,
                    "usage: libremotionctl api control <action> [--json-extra <json-object>]",
                )
            })?;
            let mut extra: Option<Value> = None;
            let mut i = 2;
            while i < args.len() {
                match args[i].as_str() {
                    "--json-extra" => {
                        let raw = require_value(args, &mut i, "--json-extra")?;
                        let val: Value = serde_json::from_str(&raw).map_err(|e| {
                            CliError::new(ExitCode::UsageError, format!("invalid --json-extra JSON: {e}"))
                        })?;
                        extra = Some(val);
                    }
                    other => {
                        return Err(CliError::new(
                            ExitCode::UsageError,
                            format!("unknown api control arg: {other}"),
                        ));
                    }
                }
                i += 1;
            }
            let data = client.post_control(action, extra)?;
            let pretty = serde_json::to_string_pretty(&data).unwrap_or_else(|_| "{}".to_string());
            Ok(render_ok_human("api control", data, &pretty, &[], &[], opts))
        }
        "settings" => {
            let mut raw_json: Option<String> = None;
            let mut confirm_arm_blades = false;
            let mut kv_obj = Map::new();
            let mut i = 1;
            while i < args.len() {
                match args[i].as_str() {
                    "--confirm-arm-blades" => confirm_arm_blades = true,
                    "--blades-armed" => {
                        let v = require_value(args, &mut i, "--blades-armed")?;
                        let b = v.parse::<bool>().map_err(|_| {
                            CliError::new(ExitCode::UsageError, format!("expected true/false for --blades-armed: {v}"))
                        })?;
                        kv_obj.insert("blades_armed".to_string(), Value::Bool(b));
                    }
                    "--headlights" => {
                        let v = require_value(args, &mut i, "--headlights")?;
                        let b = v.parse::<bool>().map_err(|_| {
                            CliError::new(ExitCode::UsageError, format!("expected true/false for --headlights: {v}"))
                        })?;
                        kv_obj.insert("headlights".to_string(), Value::Bool(b));
                    }
                    "--auto-headlights" => {
                        let v = require_value(args, &mut i, "--auto-headlights")?;
                        let b = v.parse::<bool>().map_err(|_| {
                            CliError::new(ExitCode::UsageError, format!("expected true/false for --auto-headlights: {v}"))
                        })?;
                        kv_obj.insert("auto_headlights".to_string(), Value::Bool(b));
                    }
                    "--reverse-safety-mode" => {
                        let v = require_value(args, &mut i, "--reverse-safety-mode")?;
                        let b = v.parse::<bool>().map_err(|_| {
                            CliError::new(
                                ExitCode::UsageError,
                                format!("expected true/false for --reverse-safety-mode: {v}"),
                            )
                        })?;
                        kv_obj.insert("reverse_safety_mode".to_string(), Value::Bool(b));
                    }
                    "--child-protection" => {
                        let v = require_value(args, &mut i, "--child-protection")?;
                        let b = v.parse::<bool>().map_err(|_| {
                            CliError::new(
                                ExitCode::UsageError,
                                format!("expected true/false for --child-protection: {v}"),
                            )
                        })?;
                        kv_obj.insert("child_protection".to_string(), Value::Bool(b));
                    }
                    "--cutting-height-mm" => {
                        let v = require_value(args, &mut i, "--cutting-height-mm")?;
                        kv_obj.insert(
                            "cutting_height_mm".to_string(),
                            Value::Number(parse_u32_flag(&v, "--cutting-height-mm")?.into()),
                        );
                    }
                    other if raw_json.is_none() && !other.starts_with('-') => {
                        raw_json = Some(other.to_string());
                    }
                    other => {
                        return Err(CliError::new(
                            ExitCode::UsageError,
                            format!("unknown api settings arg: {other}"),
                        ));
                    }
                }
                i += 1;
            }
            let payload = if let Some(s) = raw_json {
                serde_json::from_str::<Value>(&s).map_err(|e| {
                    CliError::new(ExitCode::UsageError, format!("invalid settings JSON: {e}"))
                })?
            } else if !kv_obj.is_empty() {
                Value::Object(kv_obj)
            } else {
                return Err(CliError::new(
                    ExitCode::UsageError,
                    "provide a JSON object or at least one setting flag (e.g. --headlights true)",
                ));
            };
            let data = client.put_settings(payload, confirm_arm_blades)?;
            let pretty = serde_json::to_string_pretty(&data).unwrap_or_else(|_| "{}".to_string());
            Ok(render_ok_human("api settings", data, &pretty, &[], &[], opts))
        }
        "snapshot" => {
            let mut out: Option<String> = None;
            let mut i = 1;
            while i < args.len() {
                match args[i].as_str() {
                    "--out" => out = Some(require_value(args, &mut i, "--out")?),
                    other => {
                        return Err(CliError::new(
                            ExitCode::UsageError,
                            format!("unknown api snapshot arg: {other}"),
                        ));
                    }
                }
                i += 1;
            }
            let out_p = out.ok_or_else(|| {
                CliError::new(ExitCode::UsageError, "missing required --out <file.png> for 'api snapshot'")
            })?;
            let dl = client.download_snapshot_png(Path::new(&out_p))?;
            let data = to_json_value(&dl)?;
            let human = format!(
                "{} Saved snapshot {} ({} bytes, source={})",
                format_badge("OK", opts),
                dl.path.display(),
                dl.bytes,
                dl.snapshot_source.as_deref().unwrap_or("unknown")
            );
            Ok(render_ok_human("api snapshot", data, &human, &[], &[], opts))
        }
        "map" => {
            let mut out: Option<String> = None;
            let mut width = 1000u32;
            let mut height = 1000u32;
            let mut i = 1;
            while i < args.len() {
                match args[i].as_str() {
                    "--out" => out = Some(require_value(args, &mut i, "--out")?),
                    "--width" => width = parse_u32_flag(&require_value(args, &mut i, "--width")?, "--width")?,
                    "--height" => height = parse_u32_flag(&require_value(args, &mut i, "--height")?, "--height")?,
                    other => {
                        return Err(CliError::new(
                            ExitCode::UsageError,
                            format!("unknown api map arg: {other}"),
                        ));
                    }
                }
                i += 1;
            }
            let out_p = out.ok_or_else(|| {
                CliError::new(ExitCode::UsageError, "missing required --out <file.png> for 'api map'")
            })?;
            let dl = client.download_map_png(width, height, Path::new(&out_p))?;
            let data = to_json_value(&dl)?;
            let human = format!(
                "{} Saved map {} ({}x{}, {} bytes)",
                format_badge("OK", opts),
                dl.path.display(),
                width,
                height,
                dl.bytes
            );
            Ok(render_ok_human("api map", data, &human, &[], &[], opts))
        }
        other => Err(CliError::new(
            ExitCode::UsageError,
            format!("unknown api subcommand '{other}'"),
        )),
    }
}

fn dispatch(global: &GlobalArgs) -> (String, Result<String, CliError>) {
    if global.version {
        let ver = env!("CARGO_PKG_VERSION");
        let data = json!({ "name": "libremotionctl", "version": ver });
        return (
            "version".to_string(),
            Ok(render_ok_human(
                "version",
                data,
                &format!("libremotionctl {ver}"),
                &[],
                &[],
                global.opts,
            )),
        );
    }
    if global.help || global.rest.is_empty() {
        let text = root_help();
        if global.opts.json {
            let data = json!({ "help": text, "capabilities": capabilities_json() });
            return (
                "help".to_string(),
                Ok(render_ok_human("help", data, &text, &[], &[], global.opts)),
            );
        }
        return ("help".to_string(), Ok(text));
    }

    let cmd = global.rest[0].as_str();
    let sub_args = &global.rest[1..];
    let res = match cmd {
        "capabilities" => cmd_capabilities(global.opts),
        "agent-guide" => cmd_agent_guide(global.opts),
        "doctor" => cmd_doctor(sub_args, global.host.as_deref(), global.opts),
        "models" => cmd_models(sub_args, global.opts),
        "errors" => cmd_errors(sub_args, global.opts),
        "ota" => cmd_ota(sub_args, global.opts),
        "probe" => cmd_probe(sub_args, global.opts),
        "diag" => cmd_diag(sub_args, global.opts),
        "bench" => cmd_bench(sub_args, global.opts),
        "rtk" => cmd_rtk(sub_args, global.opts),
        "recon" => cmd_recon(sub_args, global.opts),
        "api" => cmd_api(sub_args, global.host.as_deref(), global.opts),
        other => Err(CliError::new(
            ExitCode::UsageError,
            format!("unknown subcommand '{other}'"),
        )
        .with_hint("Run 'libremotionctl --help' or 'libremotionctl capabilities --json'.")),
    };
    (cmd.to_string(), res)
}

fn main() {
    let raw: Vec<String> = env::args().skip(1).collect();
    let global = match parse_global_args(raw) {
        Ok(g) => g,
        Err(err) => {
            let opts = OutputOptions::default();
            eprintln!("{}", render_err("parse", &err, opts));
            process::exit(err.exit_code.as_i32());
        }
    };

    let (cmd_name, res) = dispatch(&global);
    match res {
        Ok(out) => {
            println!("{out}");
            process::exit(ExitCode::Ok.as_i32());
        }
        Err(err) => {
            let rendered = render_err(&cmd_name, &err, global.opts);
            if global.opts.json {
                println!("{rendered}");
            } else {
                eprintln!("{rendered}");
            }
            process::exit(err.exit_code.as_i32());
        }
    }
}
