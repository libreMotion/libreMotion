use crate::output::{ExitCode, SCHEMA_VERSION};
use serde_json::{json, Value};

/// Machine-readable capability contract for `libremotionctl`.
pub fn capabilities_json() -> Value {
    json!({
        "schema_version": SCHEMA_VERSION,
        "cli_name": "libremotionctl",
        "version": env!("CARGO_PKG_VERSION"),
        "exit_codes": [
            { "code": ExitCode::Ok.as_i32(), "name": ExitCode::Ok.error_code_str(), "meaning": "Command completed successfully." },
            { "code": ExitCode::UsageError.as_i32(), "name": ExitCode::UsageError.error_code_str(), "meaning": "Invalid arguments, missing file, or unsupported flag." },
            { "code": ExitCode::SafetyGateBlocked.as_i32(), "name": ExitCode::SafetyGateBlocked.error_code_str(), "meaning": "Mutating or actuator action refused without explicit confirmation flag." },
            { "code": ExitCode::TransportError.as_i32(), "name": ExitCode::TransportError.error_code_str(), "meaning": "Serial, UDP, TCP, or timeout failure while talking to a target." },
            { "code": ExitCode::ProtocolError.as_i32(), "name": ExitCode::ProtocolError.error_code_str(), "meaning": "Unexpected HTTP status, malformed frame, CRC error, or parse failure." }
        ],
        "global_flags": [
            { "flag": "--json", "description": "Emit structured JSON envelope output suitable for scripts and AI agents." },
            { "flag": "--no-color", "description": "Disable ANSI color escapes even on an interactive terminal." },
            { "flag": "--host <host:port>", "description": "Override target libreMotion HTTP API endpoint (env: LIBREMOTION_HOST, default: 127.0.0.1:8080)." },
            { "flag": "-h, --help", "description": "Print help text." },
            { "flag": "-V, --version", "description": "Print CLI version." }
        ],
        "subcommands": [
            {
                "name": "capabilities",
                "summary": "Print machine-readable CLI schema, exit codes, flags, and safety gates.",
                "read_only": true,
                "mutating": false,
                "safety_gates": [],
                "args": [],
                "examples": ["libremotionctl capabilities --json"]
            },
            {
                "name": "agent-guide",
                "summary": "Print concise operational guide for AI coding agents.",
                "read_only": true,
                "mutating": false,
                "safety_gates": [],
                "args": [],
                "examples": ["libremotionctl agent-guide"]
            },
            {
                "name": "doctor",
                "summary": "Check local environment, serial devices, permissions, and target reachability.",
                "read_only": true,
                "mutating": false,
                "safety_gates": [],
                "args": ["--port <path>", "--host <host:port>"],
                "examples": ["libremotionctl doctor --json"]
            },
            {
                "name": "models",
                "summary": "List and inspect known Mammotion mower hardware profiles.",
                "read_only": true,
                "mutating": false,
                "safety_gates": [],
                "args": ["list", "show <slug-or-code>"],
                "examples": [
                    "libremotionctl models list --json",
                    "libremotionctl models show yuka-mini2-800-lidar"
                ]
            },
            {
                "name": "errors",
                "summary": "List and decode known mower and firmware error codes.",
                "read_only": true,
                "mutating": false,
                "safety_gates": [],
                "args": ["list", "lookup <code>"],
                "examples": [
                    "libremotionctl errors list --json",
                    "libremotionctl errors lookup 1001"
                ]
            },
            {
                "name": "ota",
                "summary": "Inspect, unpack, and diff local Mammotion .ota firmware bundles offline.",
                "read_only": true,
                "mutating": false,
                "safety_gates": [],
                "args": [
                    "inspect <bundle.ota>",
                    "unpack <bundle.ota> --out <dir>",
                    "diff <old.ota> <new.ota>"
                ],
                "examples": [
                    "libremotionctl ota inspect firmware.ota --json",
                    "libremotionctl ota unpack firmware.ota --out ./unpacked",
                    "libremotionctl ota diff old.ota new.ota --json"
                ]
            },
            {
                "name": "probe",
                "summary": "Run read-only bus, UART, UDP bridge, or replay capture discovery.",
                "read_only": true,
                "mutating": false,
                "safety_gates": [],
                "args": ["--port <path>", "--baud <rate>", "--udp <addr>", "--replay <file.jsonl>", "--timeout-ms <ms>"],
                "examples": [
                    "libremotionctl probe --replay capture.jsonl --json",
                    "libremotionctl probe --port /dev/ttyUSB0 --baud 1152000 --json"
                ]
            },
            {
                "name": "diag",
                "summary": "Run structured hardware diagnostics over serial, UDP bridge, or offline replay.",
                "read_only": true,
                "mutating": false,
                "safety_gates": ["Active actuator checks require explicit operator confirmation."],
                "args": ["--port <path>", "--baud <rate>", "--udp <addr>", "--replay <file.jsonl>"],
                "examples": [
                    "libremotionctl diag --replay capture.jsonl --json",
                    "libremotionctl diag --port /dev/ttyUSB0 --baud 1152000"
                ]
            },
            {
                "name": "bench",
                "summary": "Run bench checks for chassis, sensors, or gated actuators.",
                "read_only": false,
                "mutating": true,
                "safety_gates": ["Actuator tests require wheels lifted or clear area plus explicit confirmation flag."],
                "args": ["--port <path>", "--baud <rate>", "--replay <file.jsonl>", "--allow-actuators"],
                "examples": [
                    "libremotionctl bench --replay capture.jsonl --json",
                    "libremotionctl bench --port /dev/ttyUSB0 --baud 1152000 --allow-actuators"
                ]
            },
            {
                "name": "rtk",
                "summary": "Probe RTK base stations, dry-run or flash firmware, scan RTCM frames, and decode LoRa packets.",
                "read_only": false,
                "mutating": true,
                "safety_gates": ["rtk flash defaults to dry-run and requires explicit confirmation before writing flash."],
                "args": [
                    "probe --port <path>",
                    "flash <image.bin> --port <path> --dry-run",
                    "rtcm-scan <capture.bin>",
                    "lora-decode <capture.bin>"
                ],
                "examples": [
                    "libremotionctl rtk probe --port /dev/ttyUSB0 --json",
                    "libremotionctl rtk flash rtk.bin --port /dev/ttyUSB0 --dry-run",
                    "libremotionctl rtk rtcm-scan stream.bin --json",
                    "libremotionctl rtk lora-decode capture.bin --json"
                ]
            },
            {
                "name": "recon",
                "summary": "Assemble a scrubbed hardware recon report (JSON or PR-ready Markdown) with PII redacted.",
                "read_only": true,
                "mutating": false,
                "safety_gates": ["Redacts serial suffixes, MACs, private/contextual IPs, chip UIDs, modem IDs, SSIDs, and secrets."],
                "args": ["--model <hint>", "--ota <summary.json>", "--probe <probe.json>", "--format <json|md>"],
                "examples": [
                    "libremotionctl recon --model MN260 --json",
                    "libremotionctl recon --model MN260 --format md"
                ]
            },
            {
                "name": "api",
                "summary": "Query and send gated commands to a running libreMotion HTTP API.",
                "read_only": false,
                "mutating": true,
                "safety_gates": ["PUT /api/settings with blades_armed=true requires --confirm-arm-blades."],
                "args": [
                    "status",
                    "state",
                    "localization",
                    "models",
                    "snapshot --out <file.png>",
                    "map --width <px> --height <px> --out <file.png>",
                    "relocalize",
                    "control <action> [--json-extra <obj>]",
                    "settings <json-object> | [--blades-armed <bool>] [--headlights <bool>] [--auto-headlights <bool>] [--reverse-safety-mode <bool>] [--child-protection <bool>] [--cutting-height-mm <mm>] [--confirm-arm-blades]"
                ],
                "examples": [
                    "libremotionctl --host 198.51.100.10:8080 api status --json",
                    "libremotionctl --host 198.51.100.10:8080 api snapshot --out snapshot.png",
                    "libremotionctl --host 198.51.100.10:8080 api control pause"
                ]
            }
        ]
    })
}

/// Concise operational guide for AI coding agents working with `libremotionctl`.
pub fn agent_guide_markdown() -> String {
    r#"# libreMotion CLI Agent Guide

Use `libremotionctl` with `--json` for deterministic machine parsing. Check `libremotionctl capabilities --json` before invoking unfamiliar flags.

Exit codes:
- `0`: `OK`
- `2`: `USAGE_ERROR`
- `3`: `SAFETY_GATE_BLOCKED`
- `4`: `TRANSPORT_ERROR`
- `5`: `PROTOCOL_ERROR`

## 1. Zero-Root Stock Mower Recon

Start with read-only inspection. Never issue mutating commands or touch actuators during initial discovery.

```sh
libremotionctl probe --port /dev/ttyUSB0 --baud 1152000 --json
libremotionctl diag --replay capture.jsonl --json
libremotionctl ota inspect firmware.ota --json
libremotionctl recon --json
libremotionctl recon --model <model-hint> --json
```

Use `--replay capture.jsonl` to reproduce issues offline without attached hardware.

## 2. `.ota` Firmware Unpacking and Diffing Workflow

Inspect bundle metadata first, unpack into a clean workspace directory, then diff versions to track config, sensor, or message-type changes.

```sh
libremotionctl ota inspect old.ota --json
libremotionctl ota unpack old.ota --out ./fw-old
libremotionctl ota unpack new.ota --out ./fw-new
libremotionctl ota diff old.ota new.ota --json
```

Record changed model codes, message IDs, and calibration files. Keep proprietary firmware binaries outside git.

## 3. Live `libreMotion` Mower Telemetry and Gated Control

Default to read-only endpoints against `--host <mower-host>:8080` (or `LIBREMOTION_HOST`).

```sh
libremotionctl --host 198.51.100.10:8080 api status --json
libremotionctl --host 198.51.100.10:8080 api state --json
libremotionctl --host 198.51.100.10:8080 api localization --json
libremotionctl --host 198.51.100.10:8080 api models --json
libremotionctl --host 198.51.100.10:8080 api snapshot --out snapshot.png
libremotionctl --host 198.51.100.10:8080 api map --width 800 --height 800 --out map.png
```

Mutating actions (`api relocalize`, `api control <action>`, `api settings <json>`) require explicit user intent. Setting `blades_armed: true` fails with exit code `3` (`SAFETY_GATE_BLOCKED`) unless `--confirm-arm-blades` is passed explicitly.

## 4. RTK Base Station Recovery

Always probe and dry-run before writing flash.

```sh
libremotionctl rtk probe --port /dev/ttyUSB0 --json
libremotionctl rtk flash rtk_recovery.bin --port /dev/ttyUSB0 --dry-run
libremotionctl rtk rtcm-scan capture.bin --json
libremotionctl rtk lora-decode capture.bin --json
```

Only proceed past `--dry-run` when the target port, image checksum, and operator approval are confirmed.

## 5. PR Submission Checklist and OPSEC Redaction

Before posting recon output, logs, or pull requests:

1. Generate the report with `libremotionctl recon --format md` so scrubbers run automatically.
2. Confirm no real serial suffixes remain (keep only model prefixes such as `Luba-VA<REDACTED>`).
3. Confirm no MAC addresses, private or site-specific IPv4/IPv6 addresses, Wi-Fi SSIDs, PSKs, emails, or account IDs remain.
4. Confirm no `chip_uid`, `mcu_uid`, IMEI, IMSI, ICCID, `device_secret`, `product_secret`, `iot_id`, `decryption_key`, or API tokens remain.
5. Verify firmware versions (for example `2.3.35.18`) and public model slugs remain intact.
6. Attach test results (`cargo test`) and state clearly whether checks ran against hardware or offline replay data.
"#
    .to_string()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn capabilities_lists_required_contract_fields_and_subcommands() {
        let caps = capabilities_json();
        assert_eq!(caps["schema_version"], SCHEMA_VERSION);
        assert_eq!(caps["cli_name"], "libremotionctl");
        assert!(caps["version"].as_str().is_some());

        let exit_codes: Vec<i64> = caps["exit_codes"]
            .as_array()
            .expect("exit_codes array")
            .iter()
            .filter_map(|e| e["code"].as_i64())
            .collect();
        assert_eq!(exit_codes, vec![0, 2, 3, 4, 5]);

        let flags: Vec<&str> = caps["global_flags"]
            .as_array()
            .expect("global_flags array")
            .iter()
            .filter_map(|f| f["flag"].as_str())
            .collect();
        for expected in ["--json", "--no-color", "--host <host:port>", "-h, --help", "-V, --version"] {
            assert!(flags.contains(&expected), "missing global flag {expected}");
        }

        let cmds: Vec<&str> = caps["subcommands"]
            .as_array()
            .expect("subcommands array")
            .iter()
            .filter_map(|c| c["name"].as_str())
            .collect();
        for expected in [
            "capabilities",
            "agent-guide",
            "doctor",
            "models",
            "errors",
            "ota",
            "probe",
            "diag",
            "bench",
            "rtk",
            "recon",
            "api",
        ] {
            assert!(cmds.contains(&expected), "missing subcommand {expected}");
        }

        let rendered = serde_json::to_string(&caps).expect("serialize caps");
        assert!(!rendered.contains('\u{2014}'));
    }

    #[test]
    fn agent_guide_covers_all_workflows_cleanly() {
        let guide = agent_guide_markdown();
        for heading in [
            "## 1. Zero-Root Stock Mower Recon",
            "## 2. `.ota` Firmware Unpacking and Diffing Workflow",
            "## 3. Live `libreMotion` Mower Telemetry and Gated Control",
            "## 4. RTK Base Station Recovery",
            "## 5. PR Submission Checklist and OPSEC Redaction",
        ] {
            assert!(guide.contains(heading), "missing heading: {heading}");
        }
        assert!(guide.contains("rtk flash"));
        assert!(guide.contains("rtcm-scan"));
        assert!(guide.contains("lora-decode"));
        assert!(guide.contains("ota inspect"));
        assert!(guide.contains("recon --json"));
        assert!(guide.contains("--confirm-arm-blades"));
        assert!(!guide.contains('\u{2014}'));
    }
}
