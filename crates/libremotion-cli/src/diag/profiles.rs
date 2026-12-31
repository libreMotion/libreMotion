//! Clean-room, model-scoped factory diagnostic and bench-test profiles.
//!
//! Synthesized from Mammotion Kit 4.14.3.2 (`self_check/*/2026.07.27.json` and
//! `res/aging/*.json`) and MamoSuite 2.13.1.0 (`funtion_test_config.json`).
//! Every command carries its explicit `(msg_type, cmd, cmd_sub, target)` tuple
//! and risk level so unscoped commands cannot be sent to the wrong model.

use crate::diag::protocol::{
    DEV_MAINCTL, DEV_SOC_PDT, LUBA_MSG_TYPE_EMBED_SYS, MSGBUS_TYPE_IMU_DIAG, MSGBUS_TYPE_PDT_CMD,
};
use serde::Serialize;
use std::collections::BTreeMap;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum DiagRisk {
    /// Non-mutating read-only query.
    ReadOnly,
    /// Requires physical operator action or changes non-hazardous mode/output (LED, PPS, heater, rain, buzzer).
    ManualInteraction,
    /// Moves wheels, blades, lift deck, collector, or drop-grass mechanism.
    ActuatorHazard,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
pub struct DiagCommandStep {
    pub msg_type: u32,
    pub cmd: i32,
    pub cmd_sub: i32,
    pub target: i32,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub data: Option<&'static str>,
    pub timeout_secs: u64,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
#[serde(tag = "op", content = "value", rename_all = "snake_case")]
pub enum DiagRule {
    Contains(&'static str),
    Exact(&'static str),
    FieldEquals {
        field: &'static str,
        expected: &'static str,
    },
    Range {
        field: &'static str,
        min: f64,
        max: f64,
    },
    Gte {
        field: &'static str,
        value: f64,
    },
    Lte {
        field: &'static str,
        value: f64,
    },
    Gt {
        field: &'static str,
        value: f64,
    },
    Lt {
        field: &'static str,
        value: f64,
    },
    NotEqual {
        field: &'static str,
        forbidden: &'static str,
    },
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum RuleOutcome {
    Pass,
    Fail,
    NoData,
}

fn extract_fields(raw: &str) -> BTreeMap<String, String> {
    let mut map = BTreeMap::new();
    for seg in raw.split(|c: char| c == '\n' || c == '\r' || c == ',' || c == ';') {
        let trimmed = seg.trim();
        if trimmed.is_empty() {
            continue;
        }
        if trimmed.matches(':').count() > 1 && !trimmed.contains(": ") {
            for tok in trimmed.split_whitespace() {
                if let Some((k, v)) = tok.split_once(':') {
                    map.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
                }
            }
        } else if let Some((k, v)) = trimmed.split_once(':') {
            map.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
        } else if let Some((k, v)) = trimmed.split_once('=') {
            map.insert(k.trim().to_ascii_lowercase(), v.trim().to_string());
        }
    }
    map
}

fn parse_numeric_value(val: &str) -> Option<f64> {
    val.trim()
        .trim_end_matches(|c: char| matches!(c, 'V' | 'v' | 'A' | 'a' | '%' | 'C' | 'c' | '°'))
        .split_whitespace()
        .next()?
        .parse::<f64>()
        .ok()
}

impl DiagRule {
    pub fn evaluate(&self, raw: &str) -> RuleOutcome {
        let trimmed = raw.trim();
        if trimmed.is_empty() {
            return RuleOutcome::NoData;
        }
        match *self {
            DiagRule::Contains(needle) => {
                if trimmed
                    .to_ascii_lowercase()
                    .contains(&needle.to_ascii_lowercase())
                {
                    RuleOutcome::Pass
                } else {
                    RuleOutcome::Fail
                }
            }
            DiagRule::Exact(expected) => {
                if trimmed.eq_ignore_ascii_case(expected) {
                    RuleOutcome::Pass
                } else {
                    RuleOutcome::Fail
                }
            }
            DiagRule::FieldEquals { field, expected } => {
                let fields = extract_fields(trimmed);
                match fields.get(&field.to_ascii_lowercase()) {
                    Some(v) if v.eq_ignore_ascii_case(expected) => RuleOutcome::Pass,
                    Some(_) => RuleOutcome::Fail,
                    None => RuleOutcome::NoData,
                }
            }
            DiagRule::NotEqual { field, forbidden } => {
                let fields = extract_fields(trimmed);
                match fields.get(&field.to_ascii_lowercase()) {
                    Some(v) if !v.eq_ignore_ascii_case(forbidden) => RuleOutcome::Pass,
                    Some(_) => RuleOutcome::Fail,
                    None => RuleOutcome::NoData,
                }
            }
            DiagRule::Range { field, min, max } => {
                let fields = extract_fields(trimmed);
                match fields
                    .get(&field.to_ascii_lowercase())
                    .and_then(|v| parse_numeric_value(v))
                {
                    Some(n) if n >= min && n <= max => RuleOutcome::Pass,
                    Some(_) => RuleOutcome::Fail,
                    None => RuleOutcome::NoData,
                }
            }
            DiagRule::Gte { field, value } => {
                let fields = extract_fields(trimmed);
                match fields
                    .get(&field.to_ascii_lowercase())
                    .and_then(|v| parse_numeric_value(v))
                {
                    Some(n) if n >= value => RuleOutcome::Pass,
                    Some(_) => RuleOutcome::Fail,
                    None => RuleOutcome::NoData,
                }
            }
            DiagRule::Lte { field, value } => {
                let fields = extract_fields(trimmed);
                match fields
                    .get(&field.to_ascii_lowercase())
                    .and_then(|v| parse_numeric_value(v))
                {
                    Some(n) if n <= value => RuleOutcome::Pass,
                    Some(_) => RuleOutcome::Fail,
                    None => RuleOutcome::NoData,
                }
            }
            DiagRule::Gt { field, value } => {
                let fields = extract_fields(trimmed);
                match fields
                    .get(&field.to_ascii_lowercase())
                    .and_then(|v| parse_numeric_value(v))
                {
                    Some(n) if n > value => RuleOutcome::Pass,
                    Some(_) => RuleOutcome::Fail,
                    None => RuleOutcome::NoData,
                }
            }
            DiagRule::Lt { field, value } => {
                let fields = extract_fields(trimmed);
                match fields
                    .get(&field.to_ascii_lowercase())
                    .and_then(|v| parse_numeric_value(v))
                {
                    Some(n) if n < value => RuleOutcome::Pass,
                    Some(_) => RuleOutcome::Fail,
                    None => RuleOutcome::NoData,
                }
            }
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct DiagTestDescriptor {
    pub key: &'static str,
    pub group: &'static str,
    pub label: &'static str,
    pub description: &'static str,
    pub risk: DiagRisk,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub get: Option<DiagCommandStep>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub set: Option<DiagCommandStep>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub done: Option<DiagCommandStep>,
    pub rules: &'static [DiagRule],
    pub hint: &'static str,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum DiagProfileProvenance {
    OemSelfCheck20260727,
    OemAgingOnly,
    DerivedFromRelatedModel,
}

#[derive(Debug, Clone, Copy, Serialize)]
pub struct DiagModelProfile {
    pub code: &'static str,
    pub display_name: &'static str,
    pub aliases: &'static [&'static str],
    pub has_lidar: bool,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub lift_range_mm: Option<(u8, u8)>,
    pub provenance: DiagProfileProvenance,
    pub provenance_note: &'static str,
    pub tests: &'static [DiagTestDescriptor],
}

const fn step(
    cmd: i32,
    cmd_sub: i32,
    target: u32,
    data: Option<&'static str>,
    timeout_secs: u64,
) -> DiagCommandStep {
    DiagCommandStep {
        msg_type: LUBA_MSG_TYPE_EMBED_SYS,
        cmd,
        cmd_sub,
        target: target as i32,
        data,
        timeout_secs,
    }
}

// Reusable descriptor definitions (command + target + risk stay explicit).
const TEST_MCU_LOG: DiagTestDescriptor = DiagTestDescriptor {
    key: "mcu_log_ping",
    group: "communication",
    label: "MCU log channel ping",
    description: "Verifies SoC-to-MCU log UART ping-pong.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 5, DEV_SOC_PDT, None, 7)),
    set: None,
    done: None,
    rules: &[DiagRule::Contains("PING_PONG_TEST OK")],
    hint: "Check MCU log UART harness and embed service.",
};

const TEST_MCU_DATA: DiagTestDescriptor = DiagTestDescriptor {
    key: "mcu_data_ping",
    group: "communication",
    label: "MCU data channel ping",
    description: "Verifies SoC-to-MCU data UART ping-pong.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 6, DEV_SOC_PDT, None, 7)),
    set: None,
    done: None,
    rules: &[DiagRule::Contains("PING_PONG_TEST OK")],
    hint: "Check MCU data UART cable and mcu-proxy.",
};

const TEST_SOC_CHECK: DiagTestDescriptor = DiagTestDescriptor {
    key: "soc_peripheral_mask",
    group: "communication",
    label: "SoC peripheral check",
    description: "Reads SoC self-check bitmask.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 7, DEV_SOC_PDT, None, 7)),
    set: None,
    done: None,
    rules: &[DiagRule::Contains("3ffff")],
    hint: "Compare returned hex mask against healthy SoC peripherals.",
};

const TEST_SOC_TEMP: DiagTestDescriptor = DiagTestDescriptor {
    key: "soc_temp",
    group: "communication",
    label: "SoC temperature",
    description: "Reads SoC temperature via PDT bridge.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 10, DEV_SOC_PDT, None, 5)),
    set: None,
    done: None,
    rules: &[],
    hint: "Report raw reading; OEM self-check uses < 80 C (50 C on HM430).",
};

const TEST_IMU_STATUS: DiagTestDescriptor = DiagTestDescriptor {
    key: "imu_status",
    group: "imu",
    label: "IMU status",
    description: "Reads SoC IMU health status via 128/4 target 13.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_IMU_DIAG, 4, DEV_SOC_PDT, None, 5)),
    set: None,
    done: None,
    rules: &[DiagRule::FieldEquals {
        field: "status",
        expected: "OK",
    }],
    hint: "Keep chassis stationary and inspect IMU errors (1419/2501/5502).",
};

const TEST_IMU_MCU_CHECK: DiagTestDescriptor = DiagTestDescriptor {
    key: "imu_mcu_check",
    group: "imu",
    label: "MCU IMU self-check",
    description: "Runs read-only MCU IMU check on Yuka family.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 5, DEV_MAINCTL, None, 5)),
    set: None,
    done: None,
    rules: &[DiagRule::Contains("IMU_test:pass")],
    hint: "Check IMU wiring on MCU board.",
};

const TEST_ROVER_AGC: DiagTestDescriptor = DiagTestDescriptor {
    key: "rover_agc",
    group: "gnss",
    label: "GNSS rover AGC",
    description: "Reads L1/L2/L5 rover antenna AGC averages.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 60, DEV_MAINCTL, Some("agc 1 5"), 7)),
    set: None,
    done: None,
    rules: &[
        DiagRule::Range {
            field: "l1_avg",
            min: 0.0,
            max: 70.0,
        },
        DiagRule::Range {
            field: "l2_avg",
            min: 0.0,
            max: 70.0,
        },
        DiagRule::Range {
            field: "l5_avg",
            min: 0.0,
            max: 70.0,
        },
    ],
    hint: "Check GNSS antenna coax if AGC saturates or reads zero.",
};

const TEST_SAT_CNO: DiagTestDescriptor = DiagTestDescriptor {
    key: "sat_cno",
    group: "gnss",
    label: "GNSS satellite C/N0",
    description: "Reads satellite count and average C/N0.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 10, DEV_MAINCTL, None, 13)),
    set: None,
    done: None,
    rules: &[
        DiagRule::Gte {
            field: "cno avg",
            value: 43.0,
        },
        DiagRule::Gte {
            field: "car satelites",
            value: 15.0,
        },
    ],
    hint: "Test outdoors with clear sky view.",
};

const TEST_LORA_CFG: DiagTestDescriptor = DiagTestDescriptor {
    key: "lora_cfg",
    group: "gnss",
    label: "LoRa RTK configuration",
    description: "Reads rover LoRa channel, power, and link settings.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 4, DEV_MAINCTL, None, 5)),
    set: None,
    done: None,
    rules: &[DiagRule::Gt {
        field: "scan",
        value: 0.0,
    }],
    hint: "Confirm channel and netid match the RTK reference station.",
};

const TEST_UM960_COM: DiagTestDescriptor = DiagTestDescriptor {
    key: "um960_com",
    group: "gnss",
    label: "UM960 GNSS UART",
    description: "Checks communication with the UM960 RTK receiver.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 11, DEV_MAINCTL, None, 5)),
    set: None,
    done: None,
    rules: &[DiagRule::Contains("ok")],
    hint: "Inspect GNSS receiver UART harness.",
};

const TEST_PPS_MANUAL: DiagTestDescriptor = DiagTestDescriptor {
    key: "pps_exti",
    group: "communication",
    label: "PPS pulse test",
    description: "Enables PPS output and reads interrupt counter, then disables PPS.",
    risk: DiagRisk::ManualInteraction,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 12, DEV_MAINCTL, Some("ppsSet 1"), 5)),
    set: None,
    done: Some(step(MSGBUS_TYPE_PDT_CMD, 12, DEV_MAINCTL, Some("ppsSet 0"), 5)),
    rules: &[DiagRule::Gt {
        field: "exti_cnt",
        value: 0.0,
    }],
    hint: "Excluded from read-only batches because ppsSet mutates PPS state.",
};

const TEST_BAT_INFO_LIGHT: DiagTestDescriptor = DiagTestDescriptor {
    key: "bat_info_light",
    group: "charging",
    label: "Battery summary (130/46)",
    description: "Reads lightweight battery voltage and level summary.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 46, DEV_MAINCTL, None, 5)),
    set: None,
    done: None,
    rules: &[
        DiagRule::Range {
            field: "bat_level",
            min: 0.0,
            max: 101.0,
        },
        DiagRule::Range {
            field: "bat_voltage",
            min: 18.0,
            max: 25.5,
        },
    ],
    hint: "Use PDT_MOD_BATTERY (53) for temperatures and individual cell voltages.",
};

const TEST_CHARGE_INFO: DiagTestDescriptor = DiagTestDescriptor {
    key: "charge_info",
    group: "charging",
    label: "Charger voltage and current",
    description: "Reads charger-to-IC and IC-to-battery telemetry.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 9, DEV_MAINCTL, None, 5)),
    set: None,
    done: None,
    rules: &[],
    hint: "Compare against dock adapter specs; meaningful only while docked.",
};

const TEST_CHARGE_CURRENT: DiagTestDescriptor = DiagTestDescriptor {
    key: "charge_current",
    group: "charging",
    label: "Charging current check",
    description: "Checks active charge current detection flag.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 40, DEV_MAINCTL, None, 5)),
    set: None,
    done: None,
    rules: &[DiagRule::FieldEquals {
        field: "success",
        expected: "1",
    }],
    hint: "Clean dock contacts and confirm positive BMS current.",
};

const TEST_IR_TEST: DiagTestDescriptor = DiagTestDescriptor {
    key: "dock_ir",
    group: "charging",
    label: "Dock IR receivers",
    description: "Reads left/right dock infrared receiver check.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 6, DEV_MAINCTL, Some("ir_test"), 5)),
    set: None,
    done: None,
    rules: &[DiagRule::Contains("pass")],
    hint: "Align mower front toward the charging station IR emitter.",
};

const TEST_STATION_TEMP_130_69: DiagTestDescriptor = DiagTestDescriptor {
    key: "charge_station_temp",
    group: "charging",
    label: "Charging station temp (130/69)",
    description: "Reads charging station temperature (HM432 scoped 130/69, not 130/68).",
    risk: DiagRisk::ReadOnly,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        69,
        DEV_MAINCTL,
        Some("getChargeStationTempture"),
        5,
    )),
    set: None,
    done: None,
    rules: &[],
    hint: "Report raw value; OEM self-check window is 20..50 C at factory ambient.",
};

const TEST_STATION_TEMP_130_68: DiagTestDescriptor = DiagTestDescriptor {
    key: "charge_station_temp",
    group: "charging",
    label: "Charging station temp (130/68)",
    description: "Reads charging station temperature (MN232/MN260 scoped 130/68, not 130/69).",
    risk: DiagRisk::ReadOnly,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        68,
        DEV_MAINCTL,
        Some("getChargeStationTempture"),
        5,
    )),
    set: None,
    done: None,
    rules: &[],
    hint: "Report raw value; OEM self-check window is 20..50 C at factory ambient.",
};

const TEST_LIDAR_TEMP: DiagTestDescriptor = DiagTestDescriptor {
    key: "lidar_temp",
    group: "lidar",
    label: "LiDAR temperature (130/110 -> 13)",
    description: "Reads LiDAR internal temperature from SoC PDT target 13.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        110,
        DEV_SOC_PDT,
        Some("temp: %f"),
        5,
    )),
    set: None,
    done: None,
    rules: &[DiagRule::Contains("temp")],
    hint: "Target MUST be 13 (SoC PDT); target 1 on HM432 is sub-cutter actuator.",
};

const TEST_LIDAR_PPS: DiagTestDescriptor = DiagTestDescriptor {
    key: "lidar_pps",
    group: "lidar",
    label: "LiDAR PPS sync (130/110 -> 13)",
    description: "Reads LiDAR PPS synchronization status from SoC PDT target 13.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        110,
        DEV_SOC_PDT,
        Some("sync_status: %d"),
        5,
    )),
    set: None,
    done: None,
    rules: &[DiagRule::Contains("1")],
    hint: "Check PPS line and GNSS/MCU clock synchronization if 0.",
};

const TEST_LIDAR_GAP_ANGLE: DiagTestDescriptor = DiagTestDescriptor {
    key: "lidar_gap_angle",
    group: "lidar",
    label: "LiDAR gap angle (130/110 -> 13)",
    description: "Reads LiDAR blind-zone reference angle (HM432 factory value 225).",
    risk: DiagRisk::ReadOnly,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        110,
        DEV_SOC_PDT,
        Some("gap_angle: %d"),
        5,
    )),
    set: None,
    done: None,
    rules: &[],
    hint: "Report raw angle; factory reference 225 may vary across revisions.",
};

const TEST_LIDAR_UART: DiagTestDescriptor = DiagTestDescriptor {
    key: "lidar_uart",
    group: "lidar",
    label: "LiDAR UART check (130/109 -> 13)",
    description: "Checks ttyS1 rx link on LiDAR-equipped HM432 chassis.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        109,
        DEV_SOC_PDT,
        Some("ttyS1 rx"),
        5,
    )),
    set: None,
    done: None,
    rules: &[DiagRule::Contains("ok")],
    hint: "Also inspect ttyS7 rx and ttyS4 tx on full harness check.",
};

const TEST_LIDAR_FW_VERSION: DiagTestDescriptor = DiagTestDescriptor {
    key: "lidar_fw_version",
    group: "lidar",
    label: "LiDAR firmware version",
    description: "Reads LiDAR module SwVersion via 130/32 target 13.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 32, DEV_SOC_PDT, None, 5)),
    set: None,
    done: None,
    rules: &[DiagRule::Contains("SwVersion:")],
    hint: "Verify LiDAR power and Ethernet/UART link if no reply.",
};

const TEST_LIDAR_EEPROM: DiagTestDescriptor = DiagTestDescriptor {
    key: "lidar_eeprom",
    group: "lidar",
    label: "LiDAR EEPROM check",
    description: "Checks LiDAR calibration EEPROM status via 130/51 target 13.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 51, DEV_SOC_PDT, None, 5)),
    set: None,
    done: None,
    rules: &[DiagRule::Exact("0")],
    hint: "Non-zero indicates calibration EEPROM read failure.",
};

const TEST_LIDAR_SLEEP_MANUAL: DiagTestDescriptor = DiagTestDescriptor {
    key: "lidar_sleep",
    group: "lidar",
    label: "LiDAR sleep/wake (130/37 -> 13)",
    description: "Changes LiDAR power/sleep mode; isolated from read-only batches.",
    risk: DiagRisk::ManualInteraction,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 37, DEV_SOC_PDT, Some("15"), 5)),
    set: None,
    done: None,
    rules: &[DiagRule::Contains("ok")],
    hint: "Do not run during active mowing or navigation.",
};

const TEST_LIDAR_DATA_LINK: DiagTestDescriptor = DiagTestDescriptor {
    key: "lidar_data_link",
    group: "lidar",
    label: "LiDAR data link (130/34 -> 13)",
    description: "Checks HM431 LiDAR data link.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 34, DEV_SOC_PDT, None, 5)),
    set: None,
    done: None,
    rules: &[DiagRule::Contains("ok")],
    hint: "Check LiDAR harness on HM431.",
};

const TEST_WHEEL_MOTOR_TEMP: DiagTestDescriptor = DiagTestDescriptor {
    key: "wheel_motor_temp",
    group: "wheel_motor",
    label: "Wheel motor temps (130/114)",
    description: "Reads LF/LB/RF/RB wheel motor temperatures on HM432.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 114, DEV_MAINCTL, None, 5)),
    set: None,
    done: None,
    rules: &[],
    hint: "Factory ambient corridor is 20..44 C; report raw values in field.",
};

const TEST_WHEEL_MOS_TEMP: DiagTestDescriptor = DiagTestDescriptor {
    key: "wheel_mos_temp",
    group: "wheel_motor",
    label: "Wheel MOS temps (130/93)",
    description: "Reads LF/LB/RF/RB drive MOSFET temperatures on HM432.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 93, DEV_MAINCTL, None, 5)),
    set: None,
    done: None,
    rules: &[],
    hint: "Factory ambient corridor is 20..44 C; report raw values in field.",
};

const TEST_CUTTER_MOTOR_TEMP: DiagTestDescriptor = DiagTestDescriptor {
    key: "cutter_motor_temp",
    group: "cutting_motor",
    label: "Main cutter motor temp (130/115)",
    description: "Reads main cutting motor temperature on HM432.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 115, DEV_MAINCTL, None, 5)),
    set: None,
    done: None,
    rules: &[],
    hint: "Factory ambient corridor is 20..44 C.",
};

const TEST_CUTTER_MOS_TEMP: DiagTestDescriptor = DiagTestDescriptor {
    key: "cutter_mos_temp",
    group: "cutting_motor",
    label: "Main cutter MOS temp (130/112)",
    description: "Reads main cutting driver MOS temperature on HM432.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 112, DEV_MAINCTL, None, 5)),
    set: None,
    done: None,
    rules: &[],
    hint: "Factory ambient corridor is 20..44 C.",
};

const TEST_SUB_CUTTER_MOTOR_TEMP: DiagTestDescriptor = DiagTestDescriptor {
    key: "sub_cutter_motor_temp",
    group: "cutting_motor",
    label: "Sub-cutter motor temp (130/116)",
    description: "Reads side/sub cutter motor temperature on HM432.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 116, DEV_MAINCTL, None, 5)),
    set: None,
    done: None,
    rules: &[],
    hint: "Factory ambient corridor is 20..44 C.",
};

const TEST_SUB_CUTTER_MOS_TEMP: DiagTestDescriptor = DiagTestDescriptor {
    key: "sub_cutter_mos_temp",
    group: "cutting_motor",
    label: "Sub-cutter MOS temp (130/95)",
    description: "Reads side/sub cutter driver MOS temperature on HM432.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 95, DEV_MAINCTL, None, 5)),
    set: None,
    done: None,
    rules: &[],
    hint: "Factory ambient corridor is 20..44 C.",
};

const TEST_AGING_SUMMARY: DiagTestDescriptor = DiagTestDescriptor {
    key: "aging_state",
    group: "aging",
    label: "Aging check summary (130/25 -> 13)",
    description: "Reads factory aging summary from SoC PDT target 13.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 25, DEV_SOC_PDT, None, 5)),
    set: None,
    done: None,
    rules: &[DiagRule::FieldEquals {
        field: "finished",
        expected: "1",
    }],
    hint: "Target 13 returns aging JSON/text; target 1 controls cutter motor.",
};

const TEST_BAT_HEAT_MANUAL: DiagTestDescriptor = DiagTestDescriptor {
    key: "bat_heat_start",
    group: "charging",
    label: "Battery heater start (130/97)",
    description: "Energizes battery heating pad; mutating operation excluded from read-only.",
    risk: DiagRisk::ManualInteraction,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 97, DEV_MAINCTL, Some("heatStart"), 5)),
    set: None,
    done: Some(step(MSGBUS_TYPE_PDT_CMD, 97, DEV_MAINCTL, Some("heatStop"), 5)),
    rules: &[DiagRule::Contains("ok")],
    hint: "Always stop heater with heatStop after check.",
};

const TEST_BUTTONS_MANUAL: DiagTestDescriptor = DiagTestDescriptor {
    key: "buttons_and_safety",
    group: "button",
    label: "Buttons, bumper, lift, and safety key",
    description: "Enters key test mode (130/80 keySet) and polls 130/0 until released.",
    risk: DiagRisk::ManualInteraction,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 0, DEV_MAINCTL, None, 15)),
    set: Some(step(MSGBUS_TYPE_PDT_CMD, 80, DEV_MAINCTL, Some("keySet"), 5)),
    done: Some(step(MSGBUS_TYPE_PDT_CMD, 80, DEV_MAINCTL, Some("keyClr"), 5)),
    rules: &[DiagRule::Contains("stop:")],
    hint: "Press STOP, HOME, UNLOCK, START and restore keyClr on completion.",
};

const TEST_RAIN_MANUAL: DiagTestDescriptor = DiagTestDescriptor {
    key: "rain_sensor",
    group: "rain",
    label: "Rain sensor test (130/47)",
    description: "Enables rain measurement (rainSet 1) and restores rainSet 0.",
    risk: DiagRisk::ManualInteraction,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 47, DEV_MAINCTL, Some("rainSet 1"), 10)),
    set: None,
    done: Some(step(MSGBUS_TYPE_PDT_CMD, 47, DEV_MAINCTL, Some("rainSet 0"), 5)),
    rules: &[DiagRule::Range {
        field: "rain",
        min: 0.0,
        max: 0.8,
    }],
    hint: "Excluded from read-only batches because rainSet changes sensor state.",
};

const TEST_WHEEL_FORWARD: DiagTestDescriptor = DiagTestDescriptor {
    key: "wheel_forward",
    group: "wheel_motor",
    label: "Wheel drive forward bench test",
    description: "Drives wheels forward at 1.0 m/s setpoint and reads wheelShow.",
    risk: DiagRisk::ActuatorHazard,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 24, DEV_MAINCTL, Some("wheelShow"), 5)),
    set: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        24,
        DEV_MAINCTL,
        Some("wheelSet 1 0"),
        5,
    )),
    done: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        24,
        DEV_MAINCTL,
        Some("wheelSet 0 0"),
        5,
    )),
    rules: &[
        DiagRule::Range {
            field: "WLine",
            min: 0.8,
            max: 1.2,
        },
        DiagRule::Range {
            field: "WAng",
            min: -0.2,
            max: 0.2,
        },
    ],
    hint: "Elevate chassis on bench stand before enabling actuators.",
};

const TEST_WHEEL_BACK: DiagTestDescriptor = DiagTestDescriptor {
    key: "wheel_back",
    group: "wheel_motor",
    label: "Wheel drive reverse bench test",
    description: "Drives wheels in reverse at -1.0 m/s setpoint (OEM typo -1.2..0.8 normalized to -1.2..-0.8).",
    risk: DiagRisk::ActuatorHazard,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 24, DEV_MAINCTL, Some("wheelShow"), 5)),
    set: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        24,
        DEV_MAINCTL,
        Some("wheelSet -1 0"),
        5,
    )),
    done: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        24,
        DEV_MAINCTL,
        Some("wheelSet 0 0"),
        5,
    )),
    rules: &[
        DiagRule::Range {
            field: "WLine",
            min: -1.2,
            max: -0.8,
        },
        DiagRule::Range {
            field: "WAng",
            min: -0.2,
            max: 0.2,
        },
    ],
    hint: "Elevate chassis on bench stand before enabling actuators.",
};

const TEST_CUTTER_3000: DiagTestDescriptor = DiagTestDescriptor {
    key: "cutter_spin",
    group: "cutting_motor",
    label: "Cutter spin bench test (3000 rpm)",
    description: "Spins cutting disk motor at 3000 rpm (blades MUST be removed).",
    risk: DiagRisk::ActuatorHazard,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 25, DEV_MAINCTL, Some("knifeShow"), 5)),
    set: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        25,
        DEV_MAINCTL,
        Some("knifeSet 1 3000"),
        5,
    )),
    done: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        25,
        DEV_MAINCTL,
        Some("knifeSet 0"),
        5,
    )),
    rules: &[DiagRule::Range {
        field: "KMSpe",
        min: 2700.0,
        max: 3200.0,
    }],
    hint: "Remove blades completely and require PDT open before running knifeSet.",
};

const TEST_CUTTER_DUAL_3000: DiagTestDescriptor = DiagTestDescriptor {
    key: "cutter_spin",
    group: "cutting_motor",
    label: "Dual cutter spin bench test (3000 rpm)",
    description: "Spins left/right cutting disk motors at 3000 rpm (blades MUST be removed).",
    risk: DiagRisk::ActuatorHazard,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 25, DEV_MAINCTL, Some("knifeShow"), 5)),
    set: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        25,
        DEV_MAINCTL,
        Some("knifeSet 1 3000"),
        5,
    )),
    done: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        25,
        DEV_MAINCTL,
        Some("knifeSet 0"),
        5,
    )),
    rules: &[
        DiagRule::Range {
            field: "lKMSpe",
            min: 2700.0,
            max: 3200.0,
        },
        DiagRule::Range {
            field: "rKMSpe",
            min: -3200.0,
            max: -2700.0,
        },
    ],
    hint: "Remove both blades completely and keep PDT open for spin-up.",
};

const TEST_CUTTER_HM432_REV: DiagTestDescriptor = DiagTestDescriptor {
    key: "cutter_spin",
    group: "cutting_motor",
    label: "Main cutter spin bench test (-2800 rpm)",
    description: "HM432 main cutter test at -2800 rpm (blades MUST be removed).",
    risk: DiagRisk::ActuatorHazard,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 25, DEV_MAINCTL, Some("knifeShow"), 5)),
    set: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        25,
        DEV_MAINCTL,
        Some("knifeSet 1 -2800"),
        5,
    )),
    done: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        25,
        DEV_MAINCTL,
        Some("knifeSet 0"),
        5,
    )),
    rules: &[
        DiagRule::Range {
            field: "KMSpe",
            min: -2900.0,
            max: -2700.0,
        },
        DiagRule::Range {
            field: "KMCur",
            min: 0.0,
            max: 2.5,
        },
    ],
    hint: "Remove blades completely before running HM432 cutter bench test.",
};

const TEST_SUB_CUTTER_HM432: DiagTestDescriptor = DiagTestDescriptor {
    key: "sub_cutter_spin",
    group: "cutting_motor",
    label: "Sub-cutter spin bench test (130/110 -> 1)",
    description: "HM432 sub-cutter actuator test on MCU target 1 (blades MUST be removed).",
    risk: DiagRisk::ActuatorHazard,
    get: Some(step(MSGBUS_TYPE_PDT_CMD, 110, DEV_MAINCTL, Some("knifeShow"), 5)),
    set: Some(step(MSGBUS_TYPE_PDT_CMD, 110, DEV_MAINCTL, Some("knifeSet 1"), 5)),
    done: Some(step(MSGBUS_TYPE_PDT_CMD, 110, DEV_MAINCTL, Some("knifeSet 0"), 5)),
    rules: &[DiagRule::Range {
        field: "lKMSpe",
        min: -3000.0,
        max: -2000.0,
    }],
    hint: "Target 1 is sub-cutter actuator; do not confuse with 130/110 target 13 (LiDAR).",
};

const TEST_LIFT_DOWN_20: DiagTestDescriptor = DiagTestDescriptor {
    key: "lift_down",
    group: "lifting_motor",
    label: "Lift deck down (20 mm)",
    description: "Moves cutting deck lift actuator to 20 mm.",
    risk: DiagRisk::ActuatorHazard,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorShowEnable"),
        5,
    )),
    set: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorSet 20"),
        10,
    )),
    done: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorShowDisable"),
        5,
    )),
    rules: &[DiagRule::FieldEquals {
        field: "height",
        expected: "20",
    }],
    hint: "Keep hands clear beneath the cutting deck.",
};

const TEST_LIFT_UP_65: DiagTestDescriptor = DiagTestDescriptor {
    key: "lift_up",
    group: "lifting_motor",
    label: "Lift deck up (65 mm)",
    description: "Moves cutting deck lift actuator to 65 mm.",
    risk: DiagRisk::ActuatorHazard,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorShowEnable"),
        5,
    )),
    set: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorSet 65"),
        10,
    )),
    done: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorShowDisable"),
        5,
    )),
    rules: &[DiagRule::FieldEquals {
        field: "height",
        expected: "65",
    }],
    hint: "Keep hands clear beneath the cutting deck.",
};

const TEST_LIFT_DOWN_25: DiagTestDescriptor = DiagTestDescriptor {
    key: "lift_down",
    group: "lifting_motor",
    label: "Lift deck down (25 mm)",
    description: "Moves cutting deck lift actuator to 25 mm.",
    risk: DiagRisk::ActuatorHazard,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorShowEnable"),
        5,
    )),
    set: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorSet 25"),
        10,
    )),
    done: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorShowDisable"),
        5,
    )),
    rules: &[DiagRule::FieldEquals {
        field: "height",
        expected: "25",
    }],
    hint: "Keep hands clear beneath the cutting deck.",
};

const TEST_LIFT_UP_70: DiagTestDescriptor = DiagTestDescriptor {
    key: "lift_up",
    group: "lifting_motor",
    label: "Lift deck up (70 mm)",
    description: "Moves cutting deck lift actuator to 70 mm.",
    risk: DiagRisk::ActuatorHazard,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorShowEnable"),
        5,
    )),
    set: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorSet 70"),
        10,
    )),
    done: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorShowDisable"),
        5,
    )),
    rules: &[DiagRule::FieldEquals {
        field: "height",
        expected: "70",
    }],
    hint: "Keep hands clear beneath the cutting deck.",
};

const TEST_LIFT_DOWN_30: DiagTestDescriptor = DiagTestDescriptor {
    key: "lift_down",
    group: "lifting_motor",
    label: "Lift deck down (30 mm)",
    description: "Moves cutting deck lift actuator to 30 mm.",
    risk: DiagRisk::ActuatorHazard,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorShowEnable"),
        5,
    )),
    set: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorSet 30"),
        10,
    )),
    done: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorShowDisable"),
        5,
    )),
    rules: &[DiagRule::FieldEquals {
        field: "height",
        expected: "30",
    }],
    hint: "Keep hands clear beneath the cutting deck.",
};

const TEST_LIFT_DOWN_55: DiagTestDescriptor = DiagTestDescriptor {
    key: "lift_down",
    group: "lifting_motor",
    label: "Lift deck down (55 mm)",
    description: "Moves HM442 cutting deck lift actuator to 55 mm.",
    risk: DiagRisk::ActuatorHazard,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorShowEnable"),
        5,
    )),
    set: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorSet 55"),
        10,
    )),
    done: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        43,
        DEV_MAINCTL,
        Some("liftMotorShowDisable"),
        5,
    )),
    rules: &[DiagRule::FieldEquals {
        field: "height",
        expected: "55",
    }],
    hint: "Keep hands clear beneath the cutting deck.",
};

const TEST_COLLECTOR_MOTOR: DiagTestDescriptor = DiagTestDescriptor {
    key: "collector_spin",
    group: "collector",
    label: "Grass collector motor test",
    description: "Runs Yuka sweeper/collector motor (130/22).",
    risk: DiagRisk::ActuatorHazard,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        22,
        DEV_MAINCTL,
        Some("collectGrassShow"),
        5,
    )),
    set: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        22,
        DEV_MAINCTL,
        Some("collectGrassSet 1"),
        5,
    )),
    done: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        22,
        DEV_MAINCTL,
        Some("collectGrassSet 0"),
        5,
    )),
    rules: &[DiagRule::Range {
        field: "CMSpe",
        min: 2200.0,
        max: 3900.0,
    }],
    hint: "Ensure collector chute is empty and guards are closed.",
};

const TEST_DROP_GRASS_RISE: DiagTestDescriptor = DiagTestDescriptor {
    key: "drop_grass_rise",
    group: "collector",
    label: "Drop-grass actuator rise",
    description: "Raises Yuka sweeper hopper (130/21).",
    risk: DiagRisk::ActuatorHazard,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        21,
        DEV_MAINCTL,
        Some("dropGrassShow"),
        5,
    )),
    set: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        21,
        DEV_MAINCTL,
        Some("dropGrassRise"),
        8,
    )),
    done: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        21,
        DEV_MAINCTL,
        Some("dropGrassSet 0"),
        5,
    )),
    rules: &[DiagRule::FieldEquals {
        field: "state",
        expected: "0",
    }],
    hint: "Clear behind the hopper before actuating.",
};

const TEST_ULTRASONIC_1: DiagTestDescriptor = DiagTestDescriptor {
    key: "ultrasonic_port_1",
    group: "ultrasonic",
    label: "Ultrasonic sensor port 1",
    description: "Runs factory ultrasonic transducer check on port 0.",
    risk: DiagRisk::ReadOnly,
    get: Some(step(
        MSGBUS_TYPE_PDT_CMD,
        41,
        DEV_MAINCTL,
        Some("0 100 10 80 63 77"),
        5,
    )),
    set: None,
    done: None,
    rules: &[DiagRule::Contains("ULTRA_RESULT:PASS")],
    hint: "Keep sensor face unobstructed or match factory jig distance.",
};

// Profile test lists.
static HM232_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_IMU_STATUS,
    TEST_AGING_SUMMARY,
    TEST_LIDAR_TEMP,
    TEST_CHARGE_INFO,
    TEST_CHARGE_CURRENT,
    TEST_IR_TEST,
    TEST_BAT_INFO_LIGHT,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
    TEST_CUTTER_3000,
];

static HM430_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_ROVER_AGC,
    TEST_CHARGE_INFO,
    TEST_CHARGE_CURRENT,
    TEST_IR_TEST,
    TEST_BUTTONS_MANUAL,
    TEST_RAIN_MANUAL,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
    TEST_CUTTER_3000,
    TEST_LIFT_DOWN_20,
    TEST_LIFT_UP_65,
];

static HM431_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_ROVER_AGC,
    TEST_LIDAR_DATA_LINK,
    TEST_LIDAR_SLEEP_MANUAL,
    TEST_CHARGE_INFO,
    TEST_CHARGE_CURRENT,
    TEST_IR_TEST,
    TEST_BUTTONS_MANUAL,
    TEST_RAIN_MANUAL,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
    TEST_CUTTER_3000,
    TEST_LIFT_DOWN_20,
    TEST_LIFT_UP_65,
];

static HM432_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_IMU_STATUS,
    TEST_LIDAR_TEMP,
    TEST_LIDAR_PPS,
    TEST_LIDAR_GAP_ANGLE,
    TEST_LIDAR_UART,
    TEST_PPS_MANUAL,
    TEST_WHEEL_MOTOR_TEMP,
    TEST_WHEEL_MOS_TEMP,
    TEST_CUTTER_MOTOR_TEMP,
    TEST_CUTTER_MOS_TEMP,
    TEST_SUB_CUTTER_MOTOR_TEMP,
    TEST_SUB_CUTTER_MOS_TEMP,
    TEST_STATION_TEMP_130_69,
    TEST_CHARGE_INFO,
    TEST_CHARGE_CURRENT,
    TEST_IR_TEST,
    TEST_BAT_INFO_LIGHT,
    TEST_BAT_HEAT_MANUAL,
    TEST_BUTTONS_MANUAL,
    TEST_RAIN_MANUAL,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
    TEST_CUTTER_HM432_REV,
    TEST_SUB_CUTTER_HM432,
    TEST_LIFT_DOWN_25,
    TEST_LIFT_UP_65,
];

static HM434_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_ROVER_AGC,
    TEST_CHARGE_INFO,
    TEST_CHARGE_CURRENT,
    TEST_IR_TEST,
    TEST_BUTTONS_MANUAL,
    TEST_RAIN_MANUAL,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
    TEST_CUTTER_3000,
    TEST_LIFT_DOWN_20,
    TEST_LIFT_UP_65,
];

static HM441_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_IMU_STATUS,
    TEST_ROVER_AGC,
    TEST_SAT_CNO,
    TEST_PPS_MANUAL,
    TEST_ULTRASONIC_1,
    TEST_CHARGE_INFO,
    TEST_CHARGE_CURRENT,
    TEST_IR_TEST,
    TEST_BAT_INFO_LIGHT,
    TEST_BUTTONS_MANUAL,
    TEST_RAIN_MANUAL,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
    TEST_CUTTER_DUAL_3000,
    TEST_LIFT_DOWN_25,
    TEST_LIFT_UP_70,
];

static HM442_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_IMU_STATUS,
    TEST_AGING_SUMMARY,
    TEST_LIDAR_TEMP,
    TEST_LIDAR_PPS,
    TEST_LIDAR_GAP_ANGLE,
    TEST_LIDAR_SLEEP_MANUAL,
    TEST_RAIN_MANUAL,
    TEST_CHARGE_INFO,
    TEST_CHARGE_CURRENT,
    TEST_IR_TEST,
    TEST_BAT_INFO_LIGHT,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
    TEST_CUTTER_DUAL_3000,
    TEST_LIFT_DOWN_55,
    TEST_LIFT_UP_70,
];

static LUBA_2_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_IMU_STATUS,
    TEST_ROVER_AGC,
    TEST_ULTRASONIC_1,
    TEST_CHARGE_CURRENT,
    TEST_IR_TEST,
    TEST_BAT_INFO_LIGHT,
    TEST_BUTTONS_MANUAL,
    TEST_RAIN_MANUAL,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
    TEST_CUTTER_DUAL_3000,
    TEST_LIFT_DOWN_30,
    TEST_LIFT_UP_70,
];

static LUBA_PLUS_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_ROVER_AGC,
    TEST_CHARGE_INFO,
    TEST_CHARGE_CURRENT,
    TEST_IR_TEST,
    TEST_BUTTONS_MANUAL,
    TEST_RAIN_MANUAL,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
    TEST_CUTTER_DUAL_3000,
    TEST_LIFT_DOWN_25,
    TEST_LIFT_UP_70,
];

static MN231_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_IMU_STATUS,
    TEST_PPS_MANUAL,
    TEST_BUTTONS_MANUAL,
    TEST_RAIN_MANUAL,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
];

static MN232_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_IMU_STATUS,
    TEST_LIDAR_TEMP,
    TEST_LIDAR_PPS,
    TEST_LIDAR_FW_VERSION,
    TEST_LIDAR_EEPROM,
    TEST_PPS_MANUAL,
    TEST_STATION_TEMP_130_68,
    TEST_CHARGE_INFO,
    TEST_CHARGE_CURRENT,
    TEST_IR_TEST,
    TEST_BUTTONS_MANUAL,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
    TEST_CUTTER_3000,
];

static MN260_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_IMU_STATUS,
    TEST_LIDAR_TEMP,
    TEST_LIDAR_PPS,
    TEST_LIDAR_FW_VERSION,
    TEST_LIDAR_EEPROM,
    TEST_STATION_TEMP_130_68,
    TEST_CHARGE_INFO,
    TEST_CHARGE_CURRENT,
    TEST_IR_TEST,
    TEST_BAT_INFO_LIGHT,
    TEST_BUTTONS_MANUAL,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
    TEST_CUTTER_3000,
];

static YUKA_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_IMU_STATUS,
    TEST_IMU_MCU_CHECK,
    TEST_LORA_CFG,
    TEST_UM960_COM,
    TEST_CHARGE_INFO,
    TEST_CHARGE_CURRENT,
    TEST_IR_TEST,
    TEST_BUTTONS_MANUAL,
    TEST_RAIN_MANUAL,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
    TEST_CUTTER_DUAL_3000,
    TEST_COLLECTOR_MOTOR,
    TEST_DROP_GRASS_RISE,
];

static YUKA_MINI_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_ROVER_AGC,
    TEST_CHARGE_INFO,
    TEST_CHARGE_CURRENT,
    TEST_IR_TEST,
    TEST_BUTTONS_MANUAL,
    TEST_RAIN_MANUAL,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
    TEST_CUTTER_3000,
];

static YUKA_PLUS_TESTS: &[DiagTestDescriptor] = &[
    TEST_MCU_LOG,
    TEST_MCU_DATA,
    TEST_SOC_CHECK,
    TEST_SOC_TEMP,
    TEST_IMU_STATUS,
    TEST_ROVER_AGC,
    TEST_PPS_MANUAL,
    TEST_CHARGE_INFO,
    TEST_CHARGE_CURRENT,
    TEST_IR_TEST,
    TEST_BUTTONS_MANUAL,
    TEST_RAIN_MANUAL,
    TEST_WHEEL_FORWARD,
    TEST_WHEEL_BACK,
    TEST_CUTTER_DUAL_3000,
    TEST_COLLECTOR_MOTOR,
    TEST_DROP_GRASS_RISE,
];

static PROFILES: &[DiagModelProfile] = &[
    DiagModelProfile {
        code: "HM232",
        display_name: "HM232 (aging profile)",
        aliases: &["hm232"],
        has_lidar: true,
        lift_range_mm: None,
        provenance: DiagProfileProvenance::OemAgingOnly,
        provenance_note: "Present in Mammotion Kit 4.14.3.2 res/aging/HM232.json; no self_check JSON shipped.",
        tests: HM232_TESTS,
    },
    DiagModelProfile {
        code: "HM430",
        display_name: "LUBA mini (HM430)",
        aliases: &["hm430", "luba-mn"],
        has_lidar: false,
        lift_range_mm: Some((20, 65)),
        provenance: DiagProfileProvenance::OemSelfCheck20260727,
        provenance_note: "Mapped from self_check/HM430/2026.07.27.json (25 OEM cases).",
        tests: HM430_TESTS,
    },
    DiagModelProfile {
        code: "HM431",
        display_name: "LUBA mini LiDAR (HM431)",
        aliases: &["hm431", "luba-ld"],
        has_lidar: true,
        lift_range_mm: Some((20, 65)),
        provenance: DiagProfileProvenance::OemSelfCheck20260727,
        provenance_note: "Mapped from self_check/HM431/2026.07.27.json (28 OEM cases).",
        tests: HM431_TESTS,
    },
    DiagModelProfile {
        code: "HM432",
        display_name: "LUBA mini 2 AWD LiDAR (HM432)",
        aliases: &["hm432", "luba-mini2-awd-lidar", "lmnx5a"],
        has_lidar: true,
        lift_range_mm: Some((25, 65)),
        provenance: DiagProfileProvenance::OemSelfCheck20260727,
        provenance_note: "Mapped from self_check/HM432/2026.07.27.json (49 OEM cases; 130/69 station temp, 130/110 target 13 LiDAR vs target 1 sub-cutter).",
        tests: HM432_TESTS,
    },
    DiagModelProfile {
        code: "HM434",
        display_name: "HM434",
        aliases: &["hm434"],
        has_lidar: false,
        lift_range_mm: Some((20, 65)),
        provenance: DiagProfileProvenance::OemSelfCheck20260727,
        provenance_note: "Mapped from self_check/HM434/2026.07.27.json (25 OEM cases).",
        tests: HM434_TESTS,
    },
    DiagModelProfile {
        code: "HM441",
        display_name: "LUBA 2 AWD X (HM441)",
        aliases: &["hm441", "luba2-awd-x3"],
        has_lidar: false,
        lift_range_mm: Some((25, 70)),
        provenance: DiagProfileProvenance::OemSelfCheck20260727,
        provenance_note: "Mapped from self_check/HM441/2026.07.27.json (32 OEM cases).",
        tests: HM441_TESTS,
    },
    DiagModelProfile {
        code: "HM442",
        display_name: "LUBA 3 AWD (HM442)",
        aliases: &["hm442", "luba3-awd", "luba3", "hm435", "hm620"],
        has_lidar: true,
        lift_range_mm: Some((55, 70)),
        provenance: DiagProfileProvenance::OemAgingOnly,
        provenance_note: "self_check/HM442 directory is empty in Kit 4.14.3.2; derived from res/aging/HM442.json and verified HM442/LUBA 3 profile matrix.",
        tests: HM442_TESTS,
    },
    DiagModelProfile {
        code: "LUBA_2",
        display_name: "LUBA 2 AWD",
        aliases: &["luba_2", "luba2", "luba2-awd-lidar", "lb2plx5"],
        has_lidar: false,
        lift_range_mm: Some((30, 70)),
        provenance: DiagProfileProvenance::OemSelfCheck20260727,
        provenance_note: "Mapped from self_check/LUBA_2/2026.07.27.json (31 OEM cases).",
        tests: LUBA_2_TESTS,
    },
    DiagModelProfile {
        code: "LUBA_PLUS",
        display_name: "LUBA PLUS",
        aliases: &["luba_plus", "luba-plus"],
        has_lidar: false,
        lift_range_mm: Some((25, 70)),
        provenance: DiagProfileProvenance::OemSelfCheck20260727,
        provenance_note: "Mapped from self_check/LUBA_PLUS/2026.07.27.json (28 OEM cases).",
        tests: LUBA_PLUS_TESTS,
    },
    DiagModelProfile {
        code: "MN231",
        display_name: "YUKA mini Vision (MN231)",
        aliases: &["mn231", "yuka-mini-vision", "mn26001"],
        has_lidar: false,
        lift_range_mm: None,
        provenance: DiagProfileProvenance::OemSelfCheck20260727,
        provenance_note: "Mapped from self_check/MN231/2026.07.27.json (19 OEM cases).",
        tests: MN231_TESTS,
    },
    DiagModelProfile {
        code: "MN232",
        display_name: "YUKA LiDAR (MN232)",
        aliases: &["mn232", "yuka-lidar", "mn100", "mn101"],
        has_lidar: true,
        lift_range_mm: None,
        provenance: DiagProfileProvenance::OemSelfCheck20260727,
        provenance_note: "Mapped from self_check/MN232/2026.07.27.json (28 OEM cases; 130/68 station temp, 130/110 target 13 LiDAR).",
        tests: MN232_TESTS,
    },
    DiagModelProfile {
        code: "MN260",
        display_name: "YUKA mini 2 800/1000 LiDAR (MN260)",
        aliases: &["mn260", "mn26002", "mn26003", "ymnx5r", "yuka-mini2-800-lidar", "yuka-mini2"],
        has_lidar: true,
        lift_range_mm: None,
        provenance: DiagProfileProvenance::DerivedFromRelatedModel,
        provenance_note: "MN260 does not appear in Mammotion Kit 4.14.3.2 self_check or aging JSONs; conservatively derived from MN232 (LiDAR) and YUKA_MINI.",
        tests: MN260_TESTS,
    },
    DiagModelProfile {
        code: "YUKA",
        display_name: "YUKA",
        aliases: &["yuka"],
        has_lidar: false,
        lift_range_mm: None,
        provenance: DiagProfileProvenance::OemSelfCheck20260727,
        provenance_note: "Mapped from self_check/YUKA/2026.07.27.json (35 OEM cases).",
        tests: YUKA_TESTS,
    },
    DiagModelProfile {
        code: "YUKA_MINI",
        display_name: "YUKA MINI",
        aliases: &["yuka_mini", "yuka-mini"],
        has_lidar: false,
        lift_range_mm: None,
        provenance: DiagProfileProvenance::OemSelfCheck20260727,
        provenance_note: "Mapped from self_check/YUKA_MINI/2026.07.27.json (21 OEM cases).",
        tests: YUKA_MINI_TESTS,
    },
    DiagModelProfile {
        code: "YUKA_PLUS",
        display_name: "YUKA PLUS",
        aliases: &["yuka_plus", "yuka-plus"],
        has_lidar: false,
        lift_range_mm: None,
        provenance: DiagProfileProvenance::OemSelfCheck20260727,
        provenance_note: "Mapped from self_check/YUKA_PLUS/2026.07.27.json (31 OEM cases).",
        tests: YUKA_PLUS_TESTS,
    },
];

pub fn all_profiles() -> &'static [DiagModelProfile] {
    PROFILES
}

/// Resolve a diagnostic profile strictly by exact code or registered alias.
pub fn find_profile(model: &str) -> Option<&'static DiagModelProfile> {
    let q = model.trim();
    if q.is_empty() {
        return None;
    }
    PROFILES.iter().find(|p| {
        p.code.eq_ignore_ascii_case(q) || p.aliases.iter().any(|a| a.eq_ignore_ascii_case(q))
    })
}

/// Model-scoped test lookup so an unscoped `130/x` command is never dispatched blindly.
pub fn find_test(
    model: &str,
    key: &str,
) -> Option<(&'static DiagModelProfile, &'static DiagTestDescriptor)> {
    let profile = find_profile(model)?;
    let test = profile
        .tests
        .iter()
        .find(|t| t.key.eq_ignore_ascii_case(key.trim()))?;
    Some((profile, test))
}

pub fn read_only_tests(model: &str) -> Vec<&'static DiagTestDescriptor> {
    let Some(profile) = find_profile(model) else {
        return Vec::new();
    };
    profile
        .tests
        .iter()
        .filter(|t| t.risk == DiagRisk::ReadOnly && t.set.is_none() && t.done.is_none())
        .collect()
}

pub fn self_check_tests(model: &str, include_manual: bool) -> Vec<&'static DiagTestDescriptor> {
    let Some(profile) = find_profile(model) else {
        return Vec::new();
    };
    profile
        .tests
        .iter()
        .filter(|t| match t.risk {
            DiagRisk::ReadOnly => true,
            DiagRisk::ManualInteraction => include_manual,
            DiagRisk::ActuatorHazard => false,
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn model_scoping_distinguishes_station_temp_and_130_110_targets() {
        let (_, hm432_st) = find_test("HM432", "charge_station_temp").unwrap();
        let (_, mn232_st) = find_test("MN232", "charge_station_temp").unwrap();
        assert_eq!(hm432_st.get.unwrap().cmd_sub, 69);
        assert_eq!(mn232_st.get.unwrap().cmd_sub, 68);

        let (_, hm432_lidar) = find_test("HM432", "lidar_temp").unwrap();
        let (_, hm432_sub) = find_test("HM432", "sub_cutter_spin").unwrap();
        assert_eq!(hm432_lidar.get.unwrap().cmd_sub, 110);
        assert_eq!(hm432_lidar.get.unwrap().target, DEV_SOC_PDT as i32);
        assert_eq!(hm432_lidar.risk, DiagRisk::ReadOnly);

        assert_eq!(hm432_sub.get.unwrap().cmd_sub, 110);
        assert_eq!(hm432_sub.get.unwrap().target, DEV_MAINCTL as i32);
        assert_eq!(hm432_sub.risk, DiagRisk::ActuatorHazard);

        assert!(find_test("HM430", "lidar_temp").is_none());
        assert!(find_profile("unknown-mower").is_none());
    }

    #[test]
    fn read_only_filters_out_mutating_and_actuator_tests() {
        for profile in all_profiles() {
            for t in read_only_tests(profile.code) {
                assert_eq!(t.risk, DiagRisk::ReadOnly);
                assert!(t.set.is_none());
                assert!(t.done.is_none());
                assert_ne!(t.key, "lidar_sleep");
                assert_ne!(t.key, "pps_exti");
                assert_ne!(t.key, "bat_heat_start");
            }
            for t in self_check_tests(profile.code, true) {
                assert_ne!(t.risk, DiagRisk::ActuatorHazard);
            }
        }
        assert_eq!(find_profile("yuka-mini2-800-lidar").unwrap().code, "MN260");
        assert_eq!(
            find_profile("MN260").unwrap().provenance,
            DiagProfileProvenance::DerivedFromRelatedModel
        );
        assert_eq!(find_profile("luba3-awd").unwrap().code, "HM442");
        assert_eq!(find_profile("luba2-awd-x3").unwrap().code, "HM441");
    }

    #[test]
    fn rule_evaluator_handles_all_operators() {
        assert_eq!(DiagRule::Contains("OK").evaluate("mcu-log: OK"), RuleOutcome::Pass);
        assert_eq!(DiagRule::Exact("0").evaluate("0"), RuleOutcome::Pass);
        assert_eq!(
            DiagRule::FieldEquals {
                field: "status",
                expected: "OK"
            }
            .evaluate("status:OK"),
            RuleOutcome::Pass
        );
        assert_eq!(
            DiagRule::Range {
                field: "WLine",
                min: -1.2,
                max: -0.8
            }
            .evaluate("WLine:-1.0, WAng:0.0"),
            RuleOutcome::Pass
        );
        assert_eq!(
            DiagRule::Gte {
                field: "cno",
                value: 40.0
            }
            .evaluate("cno:39"),
            RuleOutcome::Fail
        );
        assert_eq!(
            DiagRule::Lte {
                field: "temp",
                value: 50.0
            }
            .evaluate("temp:44.5"),
            RuleOutcome::Pass
        );
        assert_eq!(
            DiagRule::Gt {
                field: "exti_cnt",
                value: 0.0
            }
            .evaluate("exti_cnt:4"),
            RuleOutcome::Pass
        );
        assert_eq!(
            DiagRule::Lt {
                field: "temp",
                value: 80.0
            }
            .evaluate("temp:61"),
            RuleOutcome::Pass
        );
        assert_eq!(
            DiagRule::NotEqual {
                field: "err",
                forbidden: "fail"
            }
            .evaluate("err:none"),
            RuleOutcome::Pass
        );
        assert_eq!(DiagRule::Contains("x").evaluate(""), RuleOutcome::NoData);
    }

    #[test]
    fn all_profiles_serialize_to_json() {
        let profiles = all_profiles();
        assert_eq!(profiles.len(), 15);
        let val = serde_json::to_value(profiles).expect("serialize all_profiles");
        let arr = val.as_array().expect("profiles JSON array");
        assert_eq!(arr.len(), 15);
        for p in arr {
            let tests = p["tests"].as_array().expect("tests JSON array");
            assert!(!tests.is_empty(), "profile {} has no tests", p["code"]);
        }
    }
}
