use crate::backend::HardwareBackend;
use crate::camera_v4l2::{StereoCameraCalibration, DEFAULT_DEV_CAM0};
use crate::camera_x5_vpf::{compute_ambient_luma_score, LiveCameraFrame};
#[cfg(target_os = "linux")]
use crate::camera_x5_vpf::{CameraOrientation, DEFAULT_CAM_ORIENT_PATH};
use crate::chassis::{
    encode_mcu_frame, ChassisCtrlCmd, ChassisState, DrvChargeDiag, MaintainData, Sc8815ChargerInfo,
    WheelOdomSample, CHASSIS_PARAM_27_MAX, CHASSIS_STATE_LEN, DRV_CHARGE_DIAG_LEN,
    MAINTAIN_DATA_LEN, MSG_TYPE_CHASSIS_CTRL_CMD, MSG_TYPE_CHASSIS_STATE,
    MSG_TYPE_DRV_CHARGE_DIAG, MSG_TYPE_MAINTAIN_DATA, MSG_TYPE_SC8815_CHARGER_INFO,
    MSG_TYPE_WHEEL_ODOM_DATA, SC8815_CHARGER_INFO_LEN, WHEEL_ODOM_LEN,
};
use crate::imu_icm42688::{ImuCalibration, ImuReading, DEFAULT_IMU_CALIB_PATH, DEFAULT_IMU_DEVICE};
use crate::lidar_ak1::{
    cmd_set_mode, deskew_body_scan, Ak1Packet, Ak1ScanAssembler, Ak1StreamParser,
    DEFAULT_LIDAR_BAUD, DEFAULT_LIDAR_PORT_PRIMARY, DEFAULT_LIDAR_PORT_SECONDARY,
};
use crate::lidar_calib::{LidarCalibration, Mat4};
use crate::mcu_uart::{
    build_dev_info_get_frame, build_mcu_pong_frame, build_mcu_poweroff_ack,
    build_msgbus_heartbeat_ack, open_raw_uart, parse_dev_info_response, McuFrameDecoder, ModuleId,
    DEFAULT_MCU_BAUD, DEFAULT_MCU_DATA_UART, DEV_INFO_CHIP_UID, DEV_INFO_IOT_DEVICE_NAME,
    DEV_INFO_IOT_DEVICE_SECRET, DEV_INFO_IOT_PRODUCT_KEY, DEV_INFO_IOT_PRODUCT_SECRET,
    MCU_PING_MAGIC_BYTE, MSG_TYPE_DEV_INFO_GET, MSG_TYPE_HEADLAMP_CTRL_MULTIMODE,
    MSG_TYPE_MCU_PING, MSG_TYPE_MCU_POWEROFF_INFORM, MSG_TYPE_MCU_RESET_NOTICE,
    MSG_TYPE_MSGBUS_HEARTBEAT, SUB_CMD_HEARTBEAT_REQ, SUB_CMD_MCU_PING, DEFAULT_MCU_LOG_UART,
};
use crate::models::{default_mower_model, MowerModelProfile};
use crate::sim::SimulationBackend;
use crate::types::{
    HardwareError, MowerCommand, MowerMode, MowerState, ParamUpdate, Pose2D, RainTactics,
    TriageCaptureContext, TriageDirective, TriageVerdictKind,
};
use libremotion_map::{point_in_polygon, CoveragePlan, GardenMap, PlanOptions, Point2};
use libremotion_nav::{
    relocalize_in_dock_ir_cone, relocalize_on_dock, relocalize_pinned_on_dock, AutonomousNavigator,
    DynamicAvoidZone, EkfPoseEstimator, MultiResNdtMap, NavPhase, NavigatorCheckpoint,
    NdtAlignOptions, ObstacleCluster, ObstacleShield, PassThroughCell, Pose3D, SafetyInputs,
    ScanContextDb,
};
use std::fs::{self, File};
use std::io::{Read, Write};
use std::path::{Path, PathBuf};
#[cfg(target_os = "linux")]
use std::sync::mpsc;
use std::sync::mpsc::{Receiver, TryRecvError};
use std::sync::{Arc, RwLock};
use std::time::{Duration, Instant, SystemTime, UNIX_EPOCH};

pub const DEFAULT_LIDAR_CALIB_PATH: &str = "/usr/factory/lidar_parameters.yaml";
pub const DEFAULT_CAM_CALIB_PATH: &str = "/usr/factory/cam_parameters.yaml";
pub const DEFAULT_MCU_UID_CACHE_PATH: &str = "/userdata/libremotion-mcu-uid";
pub const DEFAULT_DEVNAME_CREDS_PATH: &str = "/usr/config/systemio/devname";
pub const DEFAULT_FALLBACK_DEVNAME_PATH: &str = "/userdata/devname";

pub const MIN_DOCK_START_BATTERY_PCT: f32 = 30.0;
pub const LOW_BATTERY_RETURN_PCT: f32 = 25.0;

/// Convert Unix epoch seconds to local `(year, month, day, hour, minute, iso_weekday 1=Mon..=7=Sun)`.
pub fn local_ymdhms_weekday(epoch_secs: u64) -> (i32, u32, u32, u32, u32, i64) {
    #[cfg(unix)]
    unsafe {
        let t = epoch_secs as libc::time_t;
        let mut tm: libc::tm = std::mem::zeroed();
        if !libc::localtime_r(&t, &mut tm).is_null() {
            let iso_weekday = if tm.tm_wday == 0 {
                7
            } else {
                tm.tm_wday as i64
            };
            return (
                tm.tm_year + 1900,
                (tm.tm_mon + 1) as u32,
                tm.tm_mday as u32,
                tm.tm_hour as u32,
                tm.tm_min as u32,
                iso_weekday,
            );
        }
    }
    let days = (epoch_secs / 86_400) as i64;
    let sod = epoch_secs % 86_400;
    let hour = (sod / 3_600) as u32;
    let minute = ((sod % 3_600) / 60) as u32;
    let iso_weekday = ((days + 3).rem_euclid(7)) + 1;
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

#[derive(Debug, Clone)]
pub struct NativeHardwareConfig {
    pub model: &'static MowerModelProfile,
    pub mcu_uart: PathBuf,
    pub mcu_log_uart: PathBuf,
    pub mcu_baud: u32,
    pub lidar_primary: PathBuf,
    pub lidar_secondary: PathBuf,
    pub lidar_baud: u32,
    pub imu_device: PathBuf,
    pub imu_calib: PathBuf,
    pub lidar_calib: PathBuf,
    pub cam_calib: PathBuf,
    pub cam0_device: PathBuf,
    pub mcu_uid_cache_path: PathBuf,
    pub devname_creds_path: PathBuf,
}

impl Default for NativeHardwareConfig {
    fn default() -> Self {
        Self {
            model: default_mower_model(),
            mcu_uart: PathBuf::from(DEFAULT_MCU_DATA_UART),
            mcu_log_uart: PathBuf::from(DEFAULT_MCU_LOG_UART),
            mcu_baud: DEFAULT_MCU_BAUD,
            lidar_primary: PathBuf::from(DEFAULT_LIDAR_PORT_PRIMARY),
            lidar_secondary: PathBuf::from(DEFAULT_LIDAR_PORT_SECONDARY),
            lidar_baud: DEFAULT_LIDAR_BAUD,
            imu_device: PathBuf::from(DEFAULT_IMU_DEVICE),
            imu_calib: PathBuf::from(DEFAULT_IMU_CALIB_PATH),
            lidar_calib: PathBuf::from(DEFAULT_LIDAR_CALIB_PATH),
            cam_calib: PathBuf::from(DEFAULT_CAM_CALIB_PATH),
            cam0_device: PathBuf::from(DEFAULT_DEV_CAM0),
            mcu_uid_cache_path: PathBuf::from(DEFAULT_MCU_UID_CACHE_PATH),
            devname_creds_path: PathBuf::from(DEFAULT_DEVNAME_CREDS_PATH),
        }
    }
}

#[derive(Default)]
struct RecoveredDevCreds {
    product_key: Option<String>,
    product_secret: Option<String>,
    device_name: Option<String>,
    device_secret: Option<String>,
}

impl RecoveredDevCreds {
    fn is_complete(&self) -> bool {
        self.product_key.is_some()
            && self.product_secret.is_some()
            && self.device_name.is_some()
            && self.device_secret.is_some()
    }

    fn format_devname(&self) -> Option<String> {
        Some(format!(
            "product_key={}\nproduct_secret={}\ndev_name={}\ndev_secret={}\n",
            self.product_key.as_deref()?,
            self.product_secret.as_deref()?,
            self.device_name.as_deref()?,
            self.device_secret.as_deref()?,
        ))
    }
}

struct LidarPortChannel {
    file: File,
    parser: Ak1StreamParser,
    assembler: Ak1ScanAssembler,
}

#[cfg(target_os = "linux")]
use crate::mcu_uart::HEADLAMP_GPIO_NUM;

const DARK_ON_SCORE_MAX: f32 = 25.0;
const DARK_ON_HOLD_S: f64 = 1.0;
const BRIGHT_OFF_SCORE_MIN: f32 = 75.0;
const BRIGHT_OFF_HOLD_S: f64 = 10.0;
const HEADLAMP_MIN_ON_S: f64 = 15.0;
const MANUAL_DRIVE_HEADLAMP_HOLD_S: f64 = 3.0;
const HEADLAMP_REFRESH_INTERVAL: Duration = Duration::from_secs(5);

/// Stock `MN232/frontend.yaml` `preprocess.min_xy_distance = 0.3` m around the AK1 dome,
/// removing close-range chassis/hood/turret self-reflections before body projection.
const AK1_MIN_XY_DISTANCE_M: f32 = 0.30;

#[derive(Debug, Default)]
struct AutoHeadlampController {
    dark_accum_s: f64,
    bright_accum_s: f64,
    dark_ready: bool,
    auto_lit: bool,
    lit_elapsed_s: f64,
    manual_hold_rem_s: f64,
}

impl AutoHeadlampController {
    fn evaluate(
        &mut self,
        dt_secs: f64,
        manual_on: bool,
        auto_enabled: bool,
        auto_driving: bool,
        manual_driving: bool,
        force_stop: bool,
        ambient_score: Option<f32>,
    ) -> bool {
        let dt = dt_secs.max(0.0);
        if let Some(score) = ambient_score {
            if score < DARK_ON_SCORE_MAX {
                self.dark_accum_s += dt;
                self.bright_accum_s = 0.0;
                if self.dark_accum_s >= DARK_ON_HOLD_S {
                    self.dark_ready = true;
                }
            } else if score > BRIGHT_OFF_SCORE_MIN {
                self.bright_accum_s += dt;
                self.dark_accum_s = 0.0;
                if self.bright_accum_s >= BRIGHT_OFF_HOLD_S {
                    self.dark_ready = false;
                }
            } else {
                self.dark_accum_s = 0.0;
                self.bright_accum_s = 0.0;
            }
        }

        if manual_driving {
            self.manual_hold_rem_s = MANUAL_DRIVE_HEADLAMP_HOLD_S;
        } else if force_stop {
            self.manual_hold_rem_s = 0.0;
        } else {
            self.manual_hold_rem_s = (self.manual_hold_rem_s - dt).max(0.0);
        }

        let effective_driving =
            !force_stop && (auto_driving || manual_driving || self.manual_hold_rem_s > 0.0);

        if !auto_enabled || !effective_driving {
            self.auto_lit = false;
            self.lit_elapsed_s = 0.0;
            if ambient_score.is_none() {
                self.bright_accum_s = 0.0;
            }
        } else if !self.auto_lit {
            if self.dark_ready {
                self.auto_lit = true;
                self.lit_elapsed_s = 0.0;
                self.bright_accum_s = 0.0;
            }
        } else {
            self.lit_elapsed_s += dt;
            if self.lit_elapsed_s >= HEADLAMP_MIN_ON_S && self.bright_accum_s >= BRIGHT_OFF_HOLD_S {
                self.auto_lit = false;
                self.lit_elapsed_s = 0.0;
            }
        }

        manual_on || self.auto_lit
    }
}

/// Parsed BMS summary from `/dev/ttyS3` `blms_handler` log lines.
#[derive(Debug, Clone, PartialEq)]
pub struct BmsLogTelemetry {
    pub vol_v: f32,
    pub current_a: f32,
    pub raw_soc_pct: f32,
    pub temp_c: f32,
}

/// Parsed SC8815 summary from `/dev/ttyS3` `sc8815_charger_info_log` lines.
#[derive(Debug, Clone, PartialEq)]
pub struct Sc8815LogTelemetry {
    pub input_v: f32,
    pub input_a: f32,
    pub output_v: f32,
    pub output_a: f32,
    pub st0: u8,
    pub st1: u8,
    pub adin_v: f32,
}

fn parse_kv_f32(s: &str, key: &str) -> Option<f32> {
    let start = s.find(key)? + key.len();
    let rest = &s[start..];
    let end = rest.find(|c: char| c == ',' || c.is_whitespace()).unwrap_or(rest.len());
    rest[..end].trim().parse::<f32>().ok().filter(|v| v.is_finite())
}

fn parse_kv_hex_u8(s: &str, key: &str) -> Option<u8> {
    let start = s.find(key)? + key.len();
    let rest = &s[start..];
    let end = rest.find(|c: char| c == ',' || c.is_whitespace()).unwrap_or(rest.len());
    let tok = rest[..end].trim().trim_start_matches("0x").trim_start_matches("0X");
    u8::from_str_radix(tok, 16).ok()
}

pub fn parse_bms_log_line(line: &str) -> Option<BmsLogTelemetry> {
    let idx = line.find("BATTERY vol:")?;
    let body = &line[idx..];
    let vol_v = parse_kv_f32(body, "vol:")?;
    let current_a = parse_kv_f32(body, "cur:")?;
    let raw_soc_pct = parse_kv_f32(body, "soc:")?;
    let raw_t = parse_kv_f32(body, "temperature:")?;
    // STM32H5/BMS logs divide degrees C by 100 (`0.03` = 3.0 C, `0.11` = 11.0 C).
    let temp_c = if raw_t.abs() < 1.5 { raw_t * 100.0 } else { raw_t };
    Some(BmsLogTelemetry {
        vol_v,
        current_a,
        raw_soc_pct,
        temp_c,
    })
}

pub fn parse_sc8815_log_line(line: &str) -> Option<Sc8815LogTelemetry> {
    if !line.contains("sc8815_charger_info_log") {
        return None;
    }
    let idx = line.find("IV = ")?;
    let body = &line[idx..];
    Some(Sc8815LogTelemetry {
        input_v: parse_kv_f32(body, "IV = ")?,
        input_a: parse_kv_f32(body, "IC = ")?,
        output_v: parse_kv_f32(body, "OV = ")?,
        output_a: parse_kv_f32(body, "OC = ")?,
        st0: parse_kv_hex_u8(body, "st0 = ")?,
        st1: parse_kv_hex_u8(body, "st1 = ")?,
        adin_v: parse_kv_f32(body, "adin = ")?,
    })
}

pub fn parse_chg_event_line(line: &str) -> Option<String> {
    let idx = line.find("CHG:[sc8815_charge_controller_on_off_switch")?;
    let rest = &line[idx..];
    let after = rest.find("] ")? + 2;
    let msg: String = rest[after..]
        .chars()
        .take_while(|c| c.is_ascii_graphic() || *c == ' ')
        .take(120)
        .collect();
    let msg = msg.trim();
    if msg.is_empty() {
        None
    } else {
        Some(msg.to_string())
    }
}

/// Pure-source hardware backend speaking directly to STM32H5 UART (`/dev/ttyS2`),
/// RoboSense AiryLite AK1 (`/dev/ttyS1`, `/dev/ttyS7`), ICM-42688 (`/dev/imu_icm42688`),
/// and Horizon X5 V4L2 (`/dev/vin0_cap`) with zero reliance on vendor binaries.
pub struct NativeHardwareBackend {
    model: &'static MowerModelProfile,
    shadow: SimulationBackend,
    mcu_port: Option<File>,
    mcu_log_port: Option<File>,
    lidar_channels: Vec<LidarPortChannel>,
    imu_present: bool,
    imu_rx: Option<Receiver<ImuReading>>,
    imu_samples_rx: u64,
    last_imu_stamp_s: Option<f64>,
    camera_ready: bool,
    cam_cache: Arc<RwLock<Option<LiveCameraFrame>>>,
    wifi_rssi_dbm: i32,
    last_rssi_poll_at: Option<Instant>,
    imu_calib: Option<ImuCalibration>,
    lidar_calib: Option<LidarCalibration>,
    cam_calib: Option<StereoCameraCalibration>,
    body_t_lidar: Option<Mat4>,
    mcu_decoder: McuFrameDecoder,
    last_chassis_state: ChassisState,
    last_valid_battery_pct: Option<f32>,
    mcu_poweroff_pending: bool,
    mcu_poweroff_reason: Option<String>,
    last_chassis_rx_at: Option<Instant>,
    last_lidar_scan_at: Option<Instant>,
    sensor_stale_reason: Option<&'static str>,
    lift_stuck_elapsed_s: f64,
    lift_motor_stuck: bool,
    last_wheel_odom: Option<WheelOdomSample>,
    last_wheel_odom_at: Option<Instant>,
    last_wheel_odom_stamp_s: Option<f64>,
    wheel_odom_rx: u64,
    last_maintain: Option<MaintainData>,
    last_sc8815_info: Option<Sc8815ChargerInfo>,
    last_charge_diag: Option<DrvChargeDiag>,
    mcu_log_decoder: McuFrameDecoder,
    mcu_log_line_buf: String,
    mcu_log_frames_rx: u64,
    last_bms_log: Option<BmsLogTelemetry>,
    last_sc8815_log: Option<Sc8815LogTelemetry>,
    last_chg_event: Option<String>,
    ekf: EkfPoseEstimator,
    shield: ObstacleShield,
    navigator: AutonomousNavigator,
    ndt_map: Option<MultiResNdtMap>,
    sc_db: Option<ScanContextDb>,
    initial_reloc_done: bool,
    ndt_reject_streak: u32,
    stationary_ndt_settled: bool,
    last_body_scan: Vec<[f32; 3]>,
    last_nearest_obstacle_m: f32,
    last_obstacle_sectors_m: [f32; 4],
    last_cte_m: f32,
    last_nav_phase: NavPhase,
    mcu_frames_rx: u64,
    mcu_frames_tx: u64,
    chassis_states_rx: u64,
    mcu_pongs_tx: u64,
    last_rx_msg_type: u8,
    mcu_seq: u16,
    mcu_uid: Option<String>,
    mcu_uid_cache_path: PathBuf,
    recovered_creds: RecoveredDevCreds,
    creds_heal_needed: bool,
    dev_info_attempts: u8,
    last_dev_info_probe: Option<Instant>,
    mcu_reset_requested: bool,
    boot_instant: Instant,
    diagnostic: String,
    cam0_device: PathBuf,
    front_hold_since: Option<Instant>,
    held_min_front_m: f32,
    held_front_cluster: Option<ObstacleCluster>,
    last_local_bypass_at: Option<Instant>,
    last_triage_spot: Option<(Point2, Instant)>,
    checkpoint_path: PathBuf,
    active_checkpoint: Option<NavigatorCheckpoint>,
    low_battery_elapsed_s: f64,
    mow_started_at_unix: Option<u64>,
    pass_cells: Vec<PassThroughCell>,
    avoid_zones: Vec<DynamicAvoidZone>,
    live_trail: Vec<Point2>,
    manual_drive_cmd: Option<(f64, f64, bool, f64)>,
    auto_headlamp: AutoHeadlampController,
    headlamp_hw_active: Option<bool>,
    last_headlamp_tx_at: Option<Instant>,
    last_idle_chassis_tx_at: Option<Instant>,
    last_mcu_log_pong_at: Option<Instant>,
}

impl NativeHardwareBackend {
    pub fn new(garden: GardenMap, cfg: NativeHardwareConfig) -> Self {
        let mut missing = Vec::new();

        let mcu_port = if cfg.mcu_uart.exists() {
            match open_raw_uart(&cfg.mcu_uart, cfg.mcu_baud) {
                Ok(f) => Some(f),
                Err(e) => {
                    missing.push(format!("MCU UART {}: {}", cfg.mcu_uart.display(), e));
                    None
                }
            }
        } else {
            missing.push(format!("MCU UART {} absent", cfg.mcu_uart.display()));
            None
        };

        // Optional mcu-log UART (`/dev/ttyS3`) carries BMS and SC8815 diagnostic log frames.
        // Send the initial `[0x23]` handshake matching `mcuproxy` `0x4038d4..0x4039e8` so
        // STM32H5 begins streaming `sub_cmd == 0` (`mcu_system`) after a cold boot.
        let mut last_mcu_log_pong_at = None;
        let mcu_log_port = if cfg.mcu_log_uart.exists() {
            open_raw_uart(&cfg.mcu_log_uart, cfg.mcu_baud).ok().map(|mut f| {
                if let Ok(wire) = build_mcu_pong_frame(0).encode() {
                    let _ = f.write_all(&wire);
                    last_mcu_log_pong_at = Some(Instant::now());
                }
                f
            })
        } else {
            None
        };

        let mut lidar_channels = Vec::new();
        for p in [&cfg.lidar_primary, &cfg.lidar_secondary] {
            if p.exists() {
                match open_raw_uart(p, cfg.lidar_baud) {
                    Ok(mut f) => {
                        let _ = f.write_all(&cmd_set_mode(true));
                        lidar_channels.push(LidarPortChannel {
                            file: f,
                            parser: Ak1StreamParser::default(),
                            assembler: Ak1ScanAssembler::default(),
                        });
                    }
                    Err(e) => missing.push(format!("LiDAR {}: {}", p.display(), e)),
                }
            } else {
                missing.push(format!("LiDAR {} absent", p.display()));
            }
        }

        let imu_calib = ImuCalibration::load_yaml(&cfg.imu_calib).ok();
        let imu_present = cfg.imu_device.exists();
        let imu_rx = if imu_present {
            spawn_imu_reader(&cfg.imu_device, imu_calib.clone())
        } else {
            missing.push(format!("IMU {} absent", cfg.imu_device.display()));
            None
        };
        let cam_cache: Arc<RwLock<Option<LiveCameraFrame>>> = Arc::new(RwLock::new(None));
        let camera_ready = cfg.cam0_device.exists()
            || Path::new("/dev/mipi_host0").exists()
            || Path::new("/dev/mipi_host2").exists();
        if camera_ready {
            spawn_x5_camera_worker(Arc::clone(&cam_cache));
        }
        let wifi_rssi_dbm = read_wifi_rssi_dbm("wlan0").unwrap_or(-70);

        let lidar_calib = LidarCalibration::from_file(&cfg.lidar_calib).ok();
        let cam_calib = StereoCameraCalibration::from_file(&cfg.cam_calib).ok();
        // Convert VINS RFU extrinsic chain into ROS FLU (+X forward, +Y left, +Z up).
        let body_t_lidar = match (&cam_calib, &lidar_calib) {
            (Some(c), Some(l)) => Some(l.flu_body_t_lidar(&c.body_t_cam0)),
            _ => None,
        };

        let mcu_uid = read_cached_mcu_uid(&cfg.mcu_uid_cache_path);
        let creds_heal_needed =
            !cfg.devname_creds_path.exists() && !Path::new(DEFAULT_FALLBACK_DEVNAME_PATH).exists();

        let ch = &garden.charger_pose.charge_pos_0;
        let init_pose = Pose3D::from_xyz_rpy(ch.x, ch.y, 0.0, 0.0, 0.0, ch.yaw);
        let checkpoint_path = garden.data_dir.join("interrupt_checkpoint.json");
        let active_checkpoint = fs::read_to_string(&checkpoint_path)
            .ok()
            .and_then(|s| serde_json::from_str::<NavigatorCheckpoint>(&s).ok());

        let diagnostic = if missing.is_empty() {
            "native hardware attached".to_string()
        } else {
            format!("native standby: {}", missing.join("; "))
        };
        if !missing.is_empty() {
            eprintln!("libremotion-hw: {}", diagnostic);
        }

        let mut backend = Self {
            model: cfg.model,
            shadow: SimulationBackend::new(garden),
            mcu_port,
            mcu_log_port,
            lidar_channels,
            imu_present,
            imu_rx,
            imu_samples_rx: 0,
            last_imu_stamp_s: None,
            camera_ready,
            cam_cache,
            wifi_rssi_dbm,
            last_rssi_poll_at: Some(Instant::now()),
            imu_calib,
            lidar_calib,
            cam_calib,
            body_t_lidar,
            mcu_decoder: McuFrameDecoder::default(),
            last_chassis_state: ChassisState::default(),
            last_valid_battery_pct: None,
            mcu_poweroff_pending: false,
            mcu_poweroff_reason: None,
            last_chassis_rx_at: None,
            last_lidar_scan_at: None,
            sensor_stale_reason: None,
            lift_stuck_elapsed_s: 0.0,
            lift_motor_stuck: false,
            last_wheel_odom: None,
            last_wheel_odom_at: None,
            last_wheel_odom_stamp_s: None,
            wheel_odom_rx: 0,
            last_maintain: None,
            last_sc8815_info: None,
            last_charge_diag: None,
            mcu_log_decoder: McuFrameDecoder::default(),
            mcu_log_line_buf: String::new(),
            mcu_log_frames_rx: 0,
            last_bms_log: None,
            last_sc8815_log: None,
            last_chg_event: None,
            ekf: EkfPoseEstimator::new(init_pose),
            shield: ObstacleShield::new(cfg.model.to_obstacle_shield_config()),
            navigator: AutonomousNavigator::new(cfg.model.to_navigator_config()),
            ndt_map: None,
            sc_db: None,
            initial_reloc_done: false,
            ndt_reject_streak: 0,
            stationary_ndt_settled: false,
            last_body_scan: Vec::new(),
            last_nearest_obstacle_m: f32::INFINITY,
            last_obstacle_sectors_m: [f32::INFINITY; 4],
            last_cte_m: 0.0,
            last_nav_phase: NavPhase::Idle,
            mcu_frames_rx: 0,
            mcu_frames_tx: 0,
            chassis_states_rx: 0,
            mcu_pongs_tx: 0,
            last_rx_msg_type: 0,
            mcu_seq: 0,
            mcu_uid,
            mcu_uid_cache_path: cfg.mcu_uid_cache_path,
            recovered_creds: RecoveredDevCreds::default(),
            creds_heal_needed,
            dev_info_attempts: 0,
            last_dev_info_probe: None,
            mcu_reset_requested: false,
            boot_instant: Instant::now(),
            diagnostic,
            cam0_device: cfg.cam0_device,
            front_hold_since: None,
            held_min_front_m: f32::INFINITY,
            held_front_cluster: None,
            last_local_bypass_at: None,
            last_triage_spot: None,
            checkpoint_path,
            active_checkpoint,
            low_battery_elapsed_s: 0.0,
            mow_started_at_unix: None,
            pass_cells: Vec::new(),
            avoid_zones: Vec::new(),
            live_trail: Vec::new(),
            manual_drive_cmd: None,
            auto_headlamp: AutoHeadlampController::default(),
            headlamp_hw_active: None,
            last_headlamp_tx_at: None,
            last_idle_chassis_tx_at: None,
            last_mcu_log_pong_at,
        };
        if backend.devices_ready() {
            backend.ensure_ndt_ready();
        }
        backend.maybe_query_mcu_dev_info();
        backend
    }

    pub fn devices_ready(&self) -> bool {
        self.mcu_port.is_some() && !self.lidar_channels.is_empty() && self.imu_present
    }

    fn lidar_packets_ok(&self) -> u64 {
        self.lidar_channels.iter().map(|c| c.parser.packets_ok).sum()
    }

    fn lidar_difop_ok(&self) -> u64 {
        self.lidar_channels.iter().map(|c| c.parser.difop_ok).sum()
    }

    fn lidar_imu_ok(&self) -> u64 {
        self.lidar_channels.iter().map(|c| c.parser.imu_ok).sum()
    }

    fn next_seq(&mut self) -> u16 {
        self.mcu_seq = self.mcu_seq.wrapping_add(1);
        self.mcu_seq
    }

    fn ensure_ndt_ready(&mut self) {
        if self.ndt_map.is_none() {
            if let Some(cloud) = self.shadow.garden().global_map.as_ref() {
                self.ndt_map = Some(MultiResNdtMap::from_point_cloud(cloud));
                self.sc_db = Some(ScanContextDb::build_from_point_cloud(cloud, &[]));
            }
        }
    }

    fn current_wheel_vel(&self) -> Option<(f64, f64)> {
        if self
            .last_wheel_odom_at
            .map_or(false, |t| t.elapsed() < Duration::from_millis(600))
        {
            self.last_wheel_odom
                .as_ref()
                .map(|o| (o.linear_vel_mps(), o.angular_vel_radps()))
        } else {
            None
        }
    }

    fn is_stationary(&self) -> bool {
        let (v_lin, v_ang) = self
            .current_wheel_vel()
            .unwrap_or((self.last_chassis_state.rc_lin, self.last_chassis_state.rc_ang));
        let nav_active = matches!(
            self.shadow.get_state().mode,
            MowerMode::Mowing | MowerMode::Returning
        ) && !matches!(self.last_nav_phase, NavPhase::ObstacleHold);
        !nav_active
            && self.manual_drive_cmd.is_none()
            && v_lin.abs() < 0.02
            && v_ang.abs() < 0.03
    }

    fn save_checkpoint(&mut self, ckpt: Option<NavigatorCheckpoint>) {
        self.active_checkpoint = ckpt;
        match &self.active_checkpoint {
            Some(c) => {
                if let Ok(json) = serde_json::to_string_pretty(c) {
                    let _ = write_private_file(&self.checkpoint_path, &json);
                }
            }
            None => {
                let _ = fs::remove_file(&self.checkpoint_path);
            }
        }
    }

    fn garden_routing_context(
        &self,
        now_s: f64,
    ) -> (Option<Vec<Point2>>, Vec<Vec<Point2>>, Vec<([f64; 2], f64)>) {
        let garden = self.shadow.garden();
        let zone = garden.zones.elements.first();
        let outer = zone.map(|z| z.polygon());
        let holes = zone.map(|z| garden.zone_holes(z.id)).unwrap_or_default();
        let avoids = self
            .avoid_zones
            .iter()
            .filter(|z| now_s < z.expires_at_s)
            .map(|z| ([z.cx, z.cy], z.radius_m))
            .collect();
        (outer, holes, avoids)
    }

    fn start_routed_return_to_dock(&mut self) {
        let now_s = self.boot_instant.elapsed().as_secs_f64();
        let (outer, holes, avoids) = self.garden_routing_context(now_s);
        let charger = self.shadow.garden().charger_pose.charge_pos_0.clone();
        let roads = self.shadow.garden().connect_road.roads.clone();
        self.navigator.start_return_to_dock_routed(
            self.ekf.pose(),
            &charger,
            &roads,
            outer.as_deref(),
            &holes,
            &avoids,
        );
        self.last_nav_phase = self.navigator.phase();
    }

    fn persist_work_report(&mut self) {
        let now_unix = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        let start_unix = self.mow_started_at_unix.take().unwrap_or(now_unix);
        let id = format!("{}", now_unix);
        let st = self.shadow.get_state();
        let base_dir = self.shadow.garden().data_dir.join("work_reports").join(&id);
        let work_data = serde_json::json!({
            "version": 1,
            "work_id": id,
            "start_work_time": start_unix,
            "end_work_time": now_unix,
            "work_time_used": now_unix.saturating_sub(start_unix),
            "height_of_knife": st.settings.cutting_height_mm,
            "work_speed": format!("{:.2}", st.settings.mowing_speed_mps),
            "work_progress": format!("{:.2}", self.navigator.progress_pct()),
            "interrupt_flag": false,
        });
        let flat_pts: Vec<f64> = self
            .live_trail
            .iter()
            .flat_map(|p| [p[0], p[1]])
            .collect();
        let cover_path = serde_json::json!({
            "paths": [{"points": flat_pts}]
        });
        if let Ok(s) = serde_json::to_string_pretty(&work_data) {
            let _ = write_private_file(&base_dir.join("work_data.json"), &s);
        }
        if let Ok(s) = serde_json::to_string_pretty(&cover_path) {
            let _ = write_private_file(
                &base_dir.join(format!("{}_data", id)).join("cover_path_data.json"),
                &s,
            );
        }
    }

    fn is_valid_garden_pose(&self, x: f64, y: f64) -> bool {
        let garden = self.shadow.garden();
        for zone in &garden.zones.elements {
            for hole in garden.zone_holes(zone.id) {
                if point_in_polygon([x, y], &hole) && dist_to_polygon_edges([x, y], &hole) > 0.25 {
                    return false;
                }
            }
        }
        let ch = &garden.charger_pose.charge_pos_0;
        if (x - ch.x).hypot(y - ch.y) <= 2.20 {
            return true;
        }
        if !garden.zones.elements.is_empty() {
            garden.zones.elements.iter().any(|z| {
                let poly = z.polygon();
                point_in_polygon([x, y], &poly) || dist_to_polygon_edges([x, y], &poly) <= 0.45
            })
        } else {
            true
        }
    }

    fn recover_local_ndt(&mut self, body_scan: &[[f32; 3]]) {
        self.ndt_reject_streak = 0;
        self.stationary_ndt_settled = false;
        self.ensure_ndt_ready();
        let Some(ndt) = self.ndt_map.as_ref() else {
            return;
        };
        let guess = self.ekf.pose();
        let opts = NdtAlignOptions {
            max_translation_drift_m: Some(0.15),
            max_grid_resolution_m: Some(1.25),
            max_z_drift_m: Some(0.08),
            ..NdtAlignOptions::default()
        };
        let mut best: Option<libremotion_nav::NdtAlignmentResult> = None;
        for dyaw_deg in [0.0_f64, 6.0, -6.0] {
            let seed = Pose3D::from_xyz_rpy(
                guess.x,
                guess.y,
                guess.z,
                guess.roll,
                guess.pitch,
                guess.yaw + dyaw_deg.to_radians(),
            );
            let res = ndt.align_scan_with_options(body_scan, seed, &opts);
            let drift = (res.pose.x - guess.x).hypot(res.pose.y - guess.y);
            let dyaw = (res.pose.yaw - guess.yaw)
                .sin()
                .atan2((res.pose.yaw - guess.yaw).cos())
                .abs();
            if res.converged
                && res.correspondence_ratio >= 0.35
                && drift <= 0.18
                && dyaw <= 10.0_f64.to_radians()
                && self.is_valid_garden_pose(res.pose.x, res.pose.y)
            {
                let replace = best.as_ref().map_or(true, |b| res.score > b.score);
                if replace {
                    best = Some(res);
                }
            }
        }
        if let Some(winner) = best {
            let _ = self.ekf.update_ndt(&winner);
        }
    }

    fn sync_shadow_from_hw(&mut self) {
        if self.devices_ready() {
            if let Some(pct) = self.last_valid_battery_pct {
                self.shadow.sync_external_battery_pct(pct);
            }
            let on_dock = (self.chassis_states_rx > 0)
                .then_some(self.last_chassis_state.is_on_dock_power());
            self.shadow.sync_external_pose(self.snapshot_pose(), on_dock);
        }
    }

    fn run_best_relocalize(
        &mut self,
        body_scan: &[[f32; 3]],
    ) -> Option<(&'static str, libremotion_nav::NdtAlignmentResult)> {
        self.ensure_ndt_ready();
        let ndt = self.ndt_map.as_ref()?;
        let ch = &self.shadow.garden().charger_pose.charge_pos_0;
        let dock_pose = libremotion_nav::Pose2D::new(ch.x, ch.y, ch.yaw);

        let score_rank = |res: &libremotion_nav::NdtAlignmentResult| -> f64 {
            let (elev_score, elev_n) = ndt.score_elevated_structure(body_scan, res.pose, 0.28);
            if elev_n >= 20 {
                elev_score + 0.15 * res.score
            } else {
                res.score
            }
        };

        let charging_on_dock = self.last_chassis_state.charge_state != 0;
        let winner = if charging_on_dock {
            if let Some(d) = relocalize_pinned_on_dock(ndt, body_scan, dock_pose) {
                ("on_dock_pinned_ndt", d)
            } else {
                let anchor = Pose3D::from_xyz_rpy(ch.x, ch.y, 0.0, 0.0, 0.0, ch.yaw);
                let opts = NdtAlignOptions {
                    max_translation_drift_m: Some(0.20),
                    max_iterations_per_level: 3,
                    ..NdtAlignOptions::default()
                };
                let mut res = ndt.align_scan_with_options(body_scan, anchor, &opts);
                let dyaw = (res.pose.yaw - ch.yaw).sin().atan2((res.pose.yaw - ch.yaw).cos());
                if (res.pose.x - ch.x).hypot(res.pose.y - ch.y) > 0.40
                    || dyaw.abs() > 25.0_f64.to_radians()
                {
                    res.pose = anchor;
                }
                ("on_dock_anchor_ndt", res)
            }
        } else {
            let seeing_dock_ir = self.last_chassis_state.sensor_pair != [0, 0];
            let ir_cand = if seeing_dock_ir {
                relocalize_in_dock_ir_cone(ndt, body_scan, dock_pose)
                    .filter(|r| self.is_valid_garden_pose(r.pose.x, r.pose.y))
            } else {
                None
            };
            if let Some(ir_res) = ir_cand {
                ("dock_ir_cone_ndt", ir_res)
            } else {
                let global_cand = self.sc_db.as_ref().and_then(|sc| {
                    sc.relocalize_global_where(ndt, body_scan, |g| {
                        g.correspondence_ratio >= 0.35
                            && self.is_valid_garden_pose(g.pose.x, g.pose.y)
                    })
                });
                let dock_cand = if seeing_dock_ir || global_cand.is_none() {
                    relocalize_on_dock(ndt, body_scan, dock_pose).filter(|d| {
                        let (sy, cy) = ch.yaw.sin_cos();
                        let rx = d.pose.x - ch.x;
                        let ry = d.pose.y - ch.y;
                        let lat = (-rx * sy + ry * cy).abs();
                        lat <= 0.75 && self.is_valid_garden_pose(d.pose.x, d.pose.y)
                    })
                } else {
                    None
                };

                match (dock_cand, global_cand) {
                    (Some(d), Some(g)) => {
                        if d.correspondence_ratio >= g.correspondence_ratio + 0.05
                            || score_rank(&d) >= score_rank(&g)
                        {
                            ("on_dock_ndt_360", d)
                        } else {
                            ("live_ak1_scan_context_plus_ndt", g)
                        }
                    }
                    (Some(d), None) => ("on_dock_ndt_360", d),
                    (None, Some(g)) => ("live_ak1_scan_context_plus_ndt", g),
                    (None, None) => return None,
                }
            }
        };

        self.ekf.reset(winner.1.pose);
        let _ = self.ekf.update_ndt(&winner.1);
        self.ndt_reject_streak = 0;
        self.stationary_ndt_settled = false;
        self.initial_reloc_done = true;
        Some(winner)
    }

    fn maybe_query_mcu_dev_info(&mut self) {
        if self.mcu_port.is_none() || self.dev_info_attempts >= 5 {
            return;
        }
        if self.mcu_uid.is_some() && !self.creds_heal_needed {
            return;
        }
        if let Some(last) = self.last_dev_info_probe {
            if last.elapsed() < Duration::from_secs(2) {
                return;
            }
        }
        self.last_dev_info_probe = Some(Instant::now());
        self.dev_info_attempts += 1;

        let mut cmds = Vec::new();
        if self.mcu_uid.is_none() {
            cmds.push(DEV_INFO_CHIP_UID);
        }
        if self.creds_heal_needed {
            cmds.extend_from_slice(&[
                DEV_INFO_IOT_PRODUCT_KEY,
                DEV_INFO_IOT_PRODUCT_SECRET,
                DEV_INFO_IOT_DEVICE_NAME,
                DEV_INFO_IOT_DEVICE_SECRET,
            ]);
        }
        for sub_cmd in cmds {
            let seq = self.next_seq();
            if let Ok(wire) = build_dev_info_get_frame(sub_cmd, seq).encode() {
                if let Some(ref mut port) = self.mcu_port {
                    if port.write_all(&wire).is_ok() {
                        self.mcu_frames_tx += 1;
                    }
                }
            }
        }
    }

    fn process_mcu_bytes(&mut self, bytes: &[u8], _dt_secs: f64) {
        let frames = self.mcu_decoder.push(bytes);
        self.mcu_frames_rx += frames.len() as u64;
        for frame in frames {
            self.last_rx_msg_type = frame.msg_type;
            match frame.msg_type {
                MSG_TYPE_MCU_PING
                    if frame.sub_cmd == SUB_CMD_MCU_PING
                        && frame.payload.first() == Some(&MCU_PING_MAGIC_BYTE) =>
                {
                    let seq = self.next_seq();
                    if let Ok(wire) = build_mcu_pong_frame(seq).encode() {
                        if let Some(ref mut port) = self.mcu_port {
                            if port.write_all(&wire).is_ok() {
                                self.mcu_frames_tx += 1;
                                self.mcu_pongs_tx += 1;
                            }
                        }
                    }
                }
                MSG_TYPE_MSGBUS_HEARTBEAT if frame.sub_cmd == SUB_CMD_HEARTBEAT_REQ => {
                    if let Ok(wire) = build_msgbus_heartbeat_ack(&frame).encode() {
                        if let Some(ref mut port) = self.mcu_port {
                            if port.write_all(&wire).is_ok() {
                                self.mcu_frames_tx += 1;
                                self.mcu_pongs_tx += 1;
                            }
                        }
                    }
                }
                MSG_TYPE_DEV_INFO_GET => {
                    if let Some(val) = parse_dev_info_response(frame.sub_cmd, &frame.payload) {
                        match frame.sub_cmd {
                            DEV_INFO_CHIP_UID => {
                                self.mcu_uid = Some(val.clone());
                                let _ = write_private_file(&self.mcu_uid_cache_path, &val);
                            }
                            DEV_INFO_IOT_PRODUCT_KEY => self.recovered_creds.product_key = Some(val),
                            DEV_INFO_IOT_PRODUCT_SECRET => {
                                self.recovered_creds.product_secret = Some(val)
                            }
                            DEV_INFO_IOT_DEVICE_NAME => self.recovered_creds.device_name = Some(val),
                            DEV_INFO_IOT_DEVICE_SECRET => {
                                self.recovered_creds.device_secret = Some(val)
                            }
                            _ => {}
                        }
                        if self.creds_heal_needed && self.recovered_creds.is_complete() {
                            if let Some(body) = self.recovered_creds.format_devname() {
                                let _ = write_private_file(
                                    Path::new(DEFAULT_FALLBACK_DEVNAME_PATH),
                                    &body,
                                );
                                self.creds_heal_needed = false;
                            }
                        }
                    }
                }
                MSG_TYPE_MCU_POWEROFF_INFORM => {
                    if let Ok(wire) = build_mcu_poweroff_ack(&frame).encode() {
                        if let Some(ref mut port) = self.mcu_port {
                            if port.write_all(&wire).is_ok() {
                                self.mcu_frames_tx += 1;
                                self.mcu_pongs_tx += 1;
                            }
                        }
                    }
                    if !self.mcu_poweroff_pending {
                        self.mcu_poweroff_pending = true;
                        let reason = if self.last_valid_battery_pct.unwrap_or(100.0) <= 10.0 {
                            "STM32H5 power-off: low battery"
                        } else if self.last_chassis_state.charge_state == 0 {
                            "STM32H5 power-off: off-charger idle sleep or power button"
                        } else {
                            "STM32H5 power-off requested"
                        };
                        self.mcu_poweroff_reason = Some(reason.to_string());
                        let log_dir = Path::new("/userdata/libremotion-logs");
                        if log_dir.is_dir() {
                            let mut opts = fs::OpenOptions::new();
                            opts.create(true).append(true);
                            #[cfg(unix)]
                            {
                                use std::os::unix::fs::OpenOptionsExt;
                                opts.mode(0o600);
                            }
                            if let Ok(mut f) = opts.open(log_dir.join("power-events.log")) {
                                let bat = self.last_valid_battery_pct.unwrap_or(-1.0);
                                let _ = writeln!(
                                    f,
                                    "uptime_s={:.1} battery_pct={:.0} charge_state={} reason={}",
                                    self.boot_instant.elapsed().as_secs_f64(),
                                    bat,
                                    self.last_chassis_state.charge_state,
                                    reason
                                );
                            }
                        }
                        #[cfg(unix)]
                        unsafe {
                            libc::sync();
                        }
                    }
                }
                MSG_TYPE_MCU_RESET_NOTICE => {
                    self.mcu_reset_requested = true;
                }
                MSG_TYPE_CHASSIS_STATE if frame.payload.len() >= CHASSIS_STATE_LEN => {
                    if let Ok(st) = ChassisState::decode(&frame.payload[..CHASSIS_STATE_LEN]) {
                        if (1..=100).contains(&st.battery_val) {
                            self.last_valid_battery_pct = Some(st.battery_val as f32);
                        }
                        self.last_chassis_state = st;
                        self.last_chassis_rx_at = Some(Instant::now());
                        self.chassis_states_rx += 1;
                    }
                }
                MSG_TYPE_WHEEL_ODOM_DATA if frame.payload.len() >= WHEEL_ODOM_LEN => {
                    if let Ok(odom) = WheelOdomSample::decode(&frame.payload[..WHEEL_ODOM_LEN]) {
                        let hw_dt = self
                            .last_wheel_odom_stamp_s
                            .map(|p| odom.timestamp_s() - p)
                            .filter(|&d| d.is_finite() && (0.001..=0.25).contains(&d));
                        self.last_wheel_odom_stamp_s = Some(odom.timestamp_s());
                        let wall_dt = self
                            .last_wheel_odom_at
                            .map(|prev| prev.elapsed().as_secs_f64().clamp(0.002, 0.15))
                            .unwrap_or(0.02);
                        let odom_dt = hw_dt.unwrap_or(wall_dt);
                        self.last_wheel_odom_at = Some(Instant::now());

                        let raw_lin = odom.linear_vel_mps();
                        let raw_ang = odom.angular_vel_radps();
                        let lin = if raw_lin.is_finite() && raw_lin.abs() >= 0.005 {
                            raw_lin.clamp(-1.5, 1.5)
                        } else {
                            0.0
                        };
                        let ang = if raw_ang.is_finite() && raw_ang.abs() >= 0.01 {
                            raw_ang.clamp(-3.0, 3.0)
                        } else {
                            0.0
                        };
                        self.last_wheel_odom = Some(odom);
                        self.wheel_odom_rx += 1;
                        if !self.is_stationary() || lin != 0.0 || ang != 0.0 {
                            self.ekf.update_wheel_odom(odom_dt, lin, ang);
                        }
                    }
                }
                MSG_TYPE_MAINTAIN_DATA if frame.payload.len() >= MAINTAIN_DATA_LEN => {
                    if let Ok(m) = MaintainData::decode(&frame.payload[..MAINTAIN_DATA_LEN]) {
                        self.last_maintain = Some(m);
                    }
                }
                MSG_TYPE_SC8815_CHARGER_INFO if frame.payload.len() >= SC8815_CHARGER_INFO_LEN => {
                    if let Some(info) = Sc8815ChargerInfo::decode(&frame.payload) {
                        self.last_sc8815_info = Some(info);
                    }
                }
                MSG_TYPE_DRV_CHARGE_DIAG if frame.payload.len() >= DRV_CHARGE_DIAG_LEN => {
                    if let Some(diag) = DrvChargeDiag::decode(&frame.payload) {
                        self.last_charge_diag = Some(diag);
                    }
                }
                _ => {}
            }
        }
    }

    fn send_mcu_log_pong(&mut self) {
        let seq = self.next_seq();
        if let Ok(wire) = build_mcu_pong_frame(seq).encode() {
            if let Some(ref mut port) = self.mcu_log_port {
                if port.write_all(&wire).is_ok() {
                    self.mcu_pongs_tx += 1;
                    self.last_mcu_log_pong_at = Some(Instant::now());
                }
            }
        }
    }

    fn process_mcu_log_bytes(&mut self, bytes: &[u8]) {
        let frames = self.mcu_log_decoder.push(bytes);
        self.mcu_log_frames_rx += frames.len() as u64;
        for frame in frames {
            if frame.msg_type == MSG_TYPE_MCU_PING
                && frame.sub_cmd == SUB_CMD_MCU_PING
                && frame.payload.first() == Some(&MCU_PING_MAGIC_BYTE)
            {
                self.send_mcu_log_pong();
                continue;
            }
            // Only sub_cmd 0x00 carries `mcu_system` ASCII log text; 0x01 is `mcu_nav` raw binary and 0x02 is RTK NMEA.
            if frame.sub_cmd != 0 {
                continue;
            }
            let chunk = String::from_utf8_lossy(&frame.payload);
            self.mcu_log_line_buf.push_str(&chunk);
            while let Some(pos) = self.mcu_log_line_buf.find('\n') {
                let line = self.mcu_log_line_buf[..pos].trim_end_matches('\r').to_string();
                self.mcu_log_line_buf.drain(..=pos);
                if let Some(bms) = parse_bms_log_line(&line) {
                    self.last_bms_log = Some(bms);
                } else if let Some(sc) = parse_sc8815_log_line(&line) {
                    self.last_sc8815_log = Some(sc);
                } else if let Some(ev) = parse_chg_event_line(&line) {
                    self.last_chg_event = Some(ev);
                }
            }
            if self.mcu_log_line_buf.len() > 2048 {
                let mut keep = self.mcu_log_line_buf.len() - 1024;
                while keep < self.mcu_log_line_buf.len()
                    && !self.mcu_log_line_buf.is_char_boundary(keep)
                {
                    keep += 1;
                }
                self.mcu_log_line_buf.drain(..keep);
            }
        }
    }

    fn is_cold_charge_inhibit(&self, user_soc_pct: f32) -> Option<f32> {
        if self.chassis_states_rx == 0
            || self.last_chassis_state.charge_state != 5
            || user_soc_pct >= 90.0
        {
            return None;
        }
        self.last_bms_log
            .as_ref()
            .filter(|b| b.temp_c <= 5.5 && b.current_a < 0.25)
            .map(|b| b.temp_c)
    }

    fn drain_imu(&mut self) {
        let stationary = self.is_stationary();
        let Some(ref rx) = self.imu_rx else {
            return;
        };
        for _ in 0..128 {
            match rx.try_recv() {
                Ok(r) => {
                    let real_stamp = self
                        .lidar_calib
                        .as_ref()
                        .map_or(r.stamp_s, |c| c.corrected_imu_timestamp(r.stamp_s));
                    let imu_dt = match self.last_imu_stamp_s {
                        Some(prev) if real_stamp > prev && (real_stamp - prev) < 0.2 => {
                            real_stamp - prev
                        }
                        _ => 0.005,
                    };
                    self.last_imu_stamp_s = Some(real_stamp);
                    self.imu_samples_rx += 1;
                    let r_flu = r.flu_from_rfu();
                    if stationary {
                        self.ekf
                            .update_stationary_zupt(imu_dt, r_flu.accel_mps2, r_flu.gyro_rads);
                    } else {
                        self.ekf
                            .update_imu(imu_dt, r_flu.accel_mps2, r_flu.gyro_rads);
                    }
                }
                Err(TryRecvError::Empty) | Err(TryRecvError::Disconnected) => break,
            }
        }
    }

    fn poll_devices(&mut self, dt_secs: f64) {
        self.maybe_query_mcu_dev_info();
        self.drain_imu();
        if self
            .last_rssi_poll_at
            .map_or(true, |t| t.elapsed() >= Duration::from_secs(2))
        {
            self.last_rssi_poll_at = Some(Instant::now());
            if let Some(rssi) = read_wifi_rssi_dbm("wlan0") {
                self.wifi_rssi_dbm = rssi;
            }
        }

        let mut buf = [0u8; 2048];
        let mut rx_chunks: Vec<Vec<u8>> = Vec::new();
        if let Some(ref mut port) = self.mcu_port {
            for _ in 0..8 {
                match port.read(&mut buf) {
                    Ok(n) if n > 0 => rx_chunks.push(buf[..n].to_vec()),
                    _ => break,
                }
            }
        }
        for chunk in rx_chunks {
            self.process_mcu_bytes(&chunk, dt_secs);
        }

        let mut log_chunks: Vec<Vec<u8>> = Vec::new();
        if self.mcu_log_port.is_some()
            && self
                .last_mcu_log_pong_at
                .map_or(true, |t| t.elapsed() >= Duration::from_secs(20))
        {
            self.send_mcu_log_pong();
        }
        if let Some(ref mut port) = self.mcu_log_port {
            for _ in 0..8 {
                match port.read(&mut buf) {
                    Ok(n) if n > 0 => log_chunks.push(buf[..n].to_vec()),
                    _ => break,
                }
            }
        }
        for chunk in log_chunks {
            self.process_mcu_log_bytes(&chunk);
        }

        let mut completed_scans = Vec::new();
        let mut lidar_buf = [0u8; 4096];
        for ch in &mut self.lidar_channels {
            // Drain up to 256 KiB per port per tick so 4 Mbaud streams (~20.8 KiB / 100 ms)
            // never overflow the kernel TTY buffer.
            for _ in 0..64 {
                match ch.file.read(&mut lidar_buf) {
                    Ok(n) if n > 0 => {
                        for pkt in ch.parser.push_packets(&lidar_buf[..n]) {
                            match pkt {
                                Ak1Packet::Difop(angles) => ch.assembler.set_angles(angles),
                                Ak1Packet::Msop(msop) => {
                                    if let Some(scan) =
                                        ch.assembler.push_packet_with_rel_times(&msop)
                                    {
                                        completed_scans.push(scan);
                                    }
                                }
                                Ak1Packet::Imu(_) => {}
                            }
                        }
                    }
                    _ => break,
                }
            }
        }

        let (deskew_v_lin, _) = self
            .current_wheel_vel()
            .unwrap_or((self.last_chassis_state.rc_lin, self.last_chassis_state.rc_ang));
        let deskew_wz = self.ekf.last_imu_wz();
        for raw_scan in completed_scans {
            if !raw_scan.is_empty() {
                self.last_lidar_scan_at = Some(Instant::now());
            }
            let filtered_raw: Vec<([f32; 3], f32)> = raw_scan
                .into_iter()
                .filter(|(p, _)| p[0].hypot(p[1]) >= AK1_MIN_XY_DISTANCE_M)
                .collect();
            if filtered_raw.is_empty() {
                continue;
            }
            let timed_body: Vec<([f32; 3], f32)> = if let Some(ref t) = self.body_t_lidar {
                filtered_raw
                    .into_iter()
                    .map(|(p, dt)| (t.transform_point(p), dt))
                    .collect()
            } else {
                filtered_raw
            };
            let body_scan = deskew_body_scan(&timed_body, deskew_v_lin, deskew_wz);
            self.last_obstacle_sectors_m = self.shield.nearest_by_sector(&body_scan);
            let directive = self.shield.evaluate(&body_scan);
            self.last_nearest_obstacle_m = directive.nearest_obstacle_m;
            self.ensure_ndt_ready();
            if !self.initial_reloc_done
                && (body_scan.len() >= 1800
                    || (body_scan.len() >= 150
                        && self.boot_instant.elapsed() >= Duration::from_secs(3)))
            {
                if let Some((mode, res)) = self.run_best_relocalize(&body_scan) {
                    eprintln!(
                        "libremotion-hw: boot relocalize {mode} -> x={:.3} y={:.3} yaw={:.1}deg corr={:.3}",
                        res.pose.x,
                        res.pose.y,
                        res.pose.yaw.to_degrees(),
                        res.correspondence_ratio
                    );
                }
            } else if let Some(ndt) = self.ndt_map.as_ref() {
                if body_scan.len() >= 40 {
                    let guess = self.ekf.pose();
                    if self.last_chassis_state.charge_state != 0 && self.is_stationary() {
                        if !self.stationary_ndt_settled {
                            let ch = &self.shadow.garden().charger_pose.charge_pos_0;
                            let dyaw = (guess.yaw - ch.yaw)
                                .sin()
                                .atan2((guess.yaw - ch.yaw).cos());
                            let dock_yaw = if dyaw.abs() <= 12.0_f64.to_radians() {
                                guess.yaw
                            } else {
                                ch.yaw
                            };
                            let dock_seed = Pose3D::from_xyz_rpy(
                                ch.x,
                                ch.y,
                                guess.z,
                                guess.roll,
                                guess.pitch,
                                dock_yaw,
                            );
                            let opts = NdtAlignOptions {
                                max_grid_resolution_m: Some(1.25),
                                max_translation_drift_m: Some(0.12),
                                max_z_drift_m: Some(0.03),
                                ..NdtAlignOptions::default()
                            };
                            let aligned = ndt.align_scan_with_options(&body_scan, dock_seed, &opts);
                            let aligned_dyaw = (aligned.pose.yaw - ch.yaw)
                                .sin()
                                .atan2((aligned.pose.yaw - ch.yaw).cos());
                            if aligned_dyaw.abs() <= 12.0_f64.to_radians()
                                && self.ekf.update_ndt(&aligned)
                            {
                                self.ndt_reject_streak = 0;
                                if body_scan.len() >= 1200 {
                                    self.stationary_ndt_settled = true;
                                }
                            }
                        }
                    } else {
                        let stationary = self.is_stationary();
                        if !stationary {
                            self.stationary_ndt_settled = false;
                        }
                        if !(stationary && self.stationary_ndt_settled) {
                            let pure_spin = self
                                .current_wheel_vel()
                                .map_or(false, |(vl, va)| vl.abs() < 0.02 && va.abs() >= 0.06);
                            let aligned = if pure_spin {
                                let opts = NdtAlignOptions {
                                    max_grid_resolution_m: Some(1.25),
                                    max_iterations_per_level: 10,
                                    max_step_translation_m: 0.02,
                                    max_translation_drift_m: Some(0.03),
                                    max_z_drift_m: Some(0.02),
                                    ..NdtAlignOptions::default()
                                };
                                ndt.align_scan_with_options(&body_scan, guess, &opts)
                            } else {
                                ndt.align_scan_tracking(&body_scan, guess)
                            };
                            if self.is_valid_garden_pose(aligned.pose.x, aligned.pose.y)
                                && self.ekf.update_ndt(&aligned)
                            {
                                self.ndt_reject_streak = 0;
                                if stationary {
                                    self.stationary_ndt_settled = true;
                                }
                            } else {
                                self.ndt_reject_streak = self.ndt_reject_streak.saturating_add(1);
                                if stationary
                                    && self.ndt_reject_streak >= 15
                                    && body_scan.len() >= 1800
                                {
                                    self.recover_local_ndt(&body_scan);
                                }
                            }
                        }
                    }
                }
            }
            self.last_body_scan = body_scan;
        }
        if self.last_chassis_state.charge_state == 0 && self.last_chassis_state.sensor_pair == [6, 6]
        {
            let ch = &self.shadow.garden().charger_pose.charge_pos_0;
            let _ = self
                .ekf
                .update_dock_ir_centerline(ch.x, ch.y, ch.yaw, 0.14);
        }
        self.sync_shadow_from_hw();
    }

    fn build_chassis_ctrl_cmd(
        &self,
        linear: f64,
        angular: f64,
        want_blades: bool,
    ) -> ChassisCtrlCmd {
        let st = self.shadow.get_state();
        let blades_on = st.settings.blades_armed
            && want_blades
            && linear >= 0.0
            && !self.last_chassis_state.safety_interlock_active();
        let active_motion = linear.abs() > 1e-4 || angular.abs() > 1e-4 || blades_on;
        let remain_s = if self
            .active_checkpoint
            .as_ref()
            .is_some_and(|c| c.auto_resume_on_charge)
        {
            0
        } else {
            CHASSIS_PARAM_27_MAX
        };
        let ts_ms = self.boot_instant.elapsed().as_secs_f64() * 1000.0;
        let base = if active_motion {
            // Stock agilex_navigation (0x65116c): active velocity-control mode gates cmd_0a via
            // charge_mos_cmd (0x09), keeps flag_24 = 1 so charge MOS is not forced closed unless needed.
            ChassisCtrlCmd::new_drive(ts_ms, linear, angular)
                .with_cutter(blades_on, st.settings.cutting_height_mm, true)
        } else {
            // Stock idle packet (0x652090..0x652130): mode_0f = 0 allows STM32H5 0x0801cba8 to call
            // set_charge_mos_cmd(1) so PRE_OPEN -> OPEN enables SC8815 charging on dock contact.
            ChassisCtrlCmd::new_idle(ts_ms)
                .with_cutter(false, st.settings.cutting_height_mm, false)
        };
        base.with_charge_schedule(remain_s, true)
            .with_safety_interlock(&self.last_chassis_state)
    }

    fn build_headlamp_ctrl_frame(&mut self, on: bool) -> Result<Vec<u8>, String> {
        let seq = self.next_seq();
        let brightness: u8 = if on { 100 } else { 0 };
        encode_mcu_frame(
            ModuleId::SocProxyData,
            ModuleId::McMcu,
            MSG_TYPE_HEADLAMP_CTRL_MULTIMODE,
            0,
            seq,
            &[brightness],
        )
    }

    fn current_ambient_score(&self) -> Option<f32> {
        self.cam_cache.read().ok().and_then(|g| {
            g.as_ref()
                .filter(|f| f.captured_at.elapsed() < Duration::from_secs(3))
                .map(|f| compute_ambient_luma_score(f.mean_luma, f.ae_lines, f.ae_again))
        })
    }

    fn sync_headlamp_hw(&mut self, want_active: bool, force_tx: bool) {
        let changed = self.headlamp_hw_active != Some(want_active);
        let refresh_due = want_active
            && self
                .last_headlamp_tx_at
                .map_or(true, |t| t.elapsed() >= HEADLAMP_REFRESH_INTERVAL);
        if !changed && !force_tx && !refresh_due {
            return;
        }
        #[cfg(target_os = "linux")]
        set_headlamp_gpio(HEADLAMP_GPIO_NUM, want_active);
        if let Ok(wire) = self.build_headlamp_ctrl_frame(want_active) {
            if let Some(ref mut port) = self.mcu_port {
                if port.write_all(&wire).is_ok() {
                    self.mcu_frames_tx += 1;
                }
            }
        }
        self.headlamp_hw_active = Some(want_active);
        self.last_headlamp_tx_at = Some(Instant::now());
    }

    fn update_headlamp(&mut self, dt_secs: f64, force_stop_override: bool, force_tx: bool) {
        let st = self.shadow.get_state();
        let mode = st.mode;
        let auto_driving = matches!(mode, MowerMode::Mowing | MowerMode::Returning);
        let manual_driving = self.manual_drive_cmd.is_some();
        let force_stop = force_stop_override || matches!(mode, MowerMode::Docked | MowerMode::Error);
        let ambient_score = self.current_ambient_score();
        let want_active = self.auto_headlamp.evaluate(
            dt_secs,
            st.settings.headlights,
            st.settings.auto_headlights,
            auto_driving,
            manual_driving,
            force_stop,
            ambient_score,
        );
        self.sync_headlamp_hw(want_active, force_tx);
    }

    fn send_chassis_cmd(&mut self, linear: f64, angular: f64, want_blades: bool) {
        let cmd = self.build_chassis_ctrl_cmd(linear, angular, want_blades);
        let payload = cmd.encode();
        let seq = self.next_seq();
        if let Ok(wire) = encode_mcu_frame(
            ModuleId::SocProxyData,
            ModuleId::McMcu,
            MSG_TYPE_CHASSIS_CTRL_CMD,
            0,
            seq,
            &payload,
        ) {
            if let Some(ref mut port) = self.mcu_port {
                if port.write_all(&wire).is_ok() {
                    self.mcu_frames_tx += 1;
                }
            }
        }
    }
}

#[cfg(target_os = "linux")]
fn spawn_imu_reader(dev_path: &Path, calib: Option<ImuCalibration>) -> Option<Receiver<ImuReading>> {
    use std::os::unix::io::AsRawFd;
    let file = File::open(dev_path).ok()?;
    let (tx, rx) = mpsc::sync_channel::<ImuReading>(64);
    let spawn_res = std::thread::Builder::new()
        .name("lm-imu".to_string())
        .spawn(move || {
            let fd = file.as_raw_fd();
            loop {
                match crate::imu_icm42688::read_sample_ioctl(fd) {
                    Ok(sample) => {
                        let reading = sample.to_reading(calib.as_ref());
                        match tx.try_send(reading) {
                            Ok(()) | Err(mpsc::TrySendError::Full(_)) => {}
                            Err(mpsc::TrySendError::Disconnected(_)) => break,
                        }
                    }
                    Err(_) => {
                        std::thread::sleep(Duration::from_millis(5));
                    }
                }
            }
        });
    if spawn_res.is_ok() {
        Some(rx)
    } else {
        None
    }
}

#[cfg(not(target_os = "linux"))]
fn spawn_imu_reader(
    _dev_path: &Path,
    _calib: Option<ImuCalibration>,
) -> Option<Receiver<ImuReading>> {
    None
}

#[cfg(target_os = "linux")]
fn spawn_x5_camera_worker(cache: Arc<RwLock<Option<LiveCameraFrame>>>) {
    let _ = std::thread::Builder::new()
        .name("lm-cam0".to_string())
        .spawn(move || {
            let orient = CameraOrientation::load_override(Path::new(DEFAULT_CAM_ORIENT_PATH));
            let mut backoff_ms = 500u64;
            loop {
                match crate::camera_x5_vpf::linux_x5::X5VpfCapture::probe_and_open(orient) {
                    Ok(mut cap) => {
                        backoff_ms = 500;
                        let mut consecutive_err = 0u32;
                        loop {
                            match cap.capture_frame(1200) {
                                Ok(frame) => {
                                    consecutive_err = 0;
                                    if let Ok(mut guard) = cache.write() {
                                        *guard = Some(frame);
                                    }
                                    // ~6 Hz steady capture keeps CPU load minimal on X5 A55 cores.
                                    std::thread::sleep(Duration::from_millis(160));
                                }
                                Err(e) => {
                                    consecutive_err += 1;
                                    if consecutive_err == 1 || consecutive_err % 5 == 0 {
                                        eprintln!("x5-cam: capture error ({consecutive_err}): {e}");
                                    }
                                    if consecutive_err >= 5 {
                                        break;
                                    }
                                    std::thread::sleep(Duration::from_millis(150));
                                }
                            }
                        }
                    }
                    Err(e) => {
                        eprintln!("x5-cam: open standby ({e}), retry in {backoff_ms} ms");
                    }
                }
                std::thread::sleep(Duration::from_millis(backoff_ms));
                backoff_ms = (backoff_ms * 2).min(10_000);
            }
        });
}

#[cfg(not(target_os = "linux"))]
fn spawn_x5_camera_worker(_cache: Arc<RwLock<Option<LiveCameraFrame>>>) {}

#[cfg(target_os = "linux")]
fn set_headlamp_gpio(gpio_num: u32, on: bool) {
    let base = format!("/sys/class/gpio/gpio{gpio_num}");
    let val_path = format!("{base}/value");
    if !Path::new(&val_path).exists() && Path::new("/sys/class/gpio/export").exists() {
        let _ = fs::write("/sys/class/gpio/export", gpio_num.to_string());
    }
    let dir_path = format!("{base}/direction");
    if Path::new(&dir_path).exists() {
        let _ = fs::write(&dir_path, "out");
    }
    if Path::new(&val_path).exists() {
        let _ = fs::write(&val_path, if on { "1" } else { "0" });
    }
}

fn read_wifi_rssi_dbm(iface: &str) -> Option<i32> {
    let text = fs::read_to_string("/proc/net/wireless").ok()?;
    for line in text.lines().skip(2) {
        let trimmed = line.trim();
        let Some(rest) = trimmed.strip_prefix(&format!("{iface}:")) else {
            continue;
        };
        let cols: Vec<&str> = rest.split_whitespace().collect();
        // Format: status link level noise ...
        if let Some(level_raw) = cols.get(2) {
            let clean = level_raw.trim_end_matches('.');
            if let Ok(v) = clean.parse::<f32>() {
                return Some(v.round() as i32);
            }
        }
    }
    None
}

fn read_cached_mcu_uid(path: &Path) -> Option<String> {
    let text = fs::read_to_string(path).ok()?;
    let trimmed = text.trim();
    if trimmed.len() == 24 && trimmed.bytes().all(|b| b.is_ascii_hexdigit()) {
        Some(trimmed.to_ascii_lowercase())
    } else {
        None
    }
}

fn write_private_file(path: &Path, content: &str) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent).map_err(|e| e.to_string())?;
        }
    }
    let tmp = path.with_extension("tmp");
    let mut f = File::create(&tmp).map_err(|e| e.to_string())?;
    f.write_all(content.as_bytes()).map_err(|e| e.to_string())?;
    f.sync_all().map_err(|e| e.to_string())?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = fs::set_permissions(&tmp, fs::Permissions::from_mode(0o600));
    }
    fs::rename(&tmp, path).map_err(|e| e.to_string())?;
    Ok(())
}

impl HardwareBackend for NativeHardwareBackend {
    fn get_state(&self) -> MowerState {
        let mut st = self.shadow.get_state();
        st.backend_name = if self.devices_ready() {
            format!(
                "native (mcu_rx={}, mcu_tx={}, lidar_rx={}, imu_rx={})",
                self.mcu_frames_rx,
                self.mcu_frames_tx,
                self.lidar_packets_ok(),
                self.imu_samples_rx
            )
        } else {
            "native (standby)".to_string()
        };
        let cam_fresh = self
            .cam_cache
            .read()
            .ok()
            .and_then(|g| g.as_ref().map(|f| f.captured_at.elapsed() < Duration::from_secs(3)))
            .unwrap_or(false);
        st.camera_ready = cam_fresh;
        st.headlights_active = self.headlamp_hw_active.unwrap_or(st.settings.headlights);
        st.wifi_rssi_dbm = self.wifi_rssi_dbm;
        st.bumper_active = self.last_chassis_state.bumper_flags.any_triggered();
        st.lifted = self.last_chassis_state.lock_state.lifted();
        if self.devices_ready() {
            st.pose = self.snapshot_pose();
            let (lat, lon) = self.shadow.garden().wgs84_for_local(st.pose.x, st.pose.y);
            st.gps_lat = lat;
            st.gps_lon = lon;
            st.gps_anchor_heading_deg = self.shadow.garden().gps_anchor.heading_deg;
            st.progress_pct = (self.navigator.progress_pct() * 10.0).round() / 10.0;
            let trail_step = (self.live_trail.len() / 500).max(1);
            st.completed_trail_sample = self
                .live_trail
                .iter()
                .step_by(trail_step)
                .copied()
                .collect();
            if self.chassis_states_rx > 0 {
                st.docked = self.last_chassis_state.is_on_dock_power();
                st.charging = self.last_chassis_state.is_actively_charging();
                st.blade_rpm = if self.last_chassis_state.blade_motor_state != 0 {
                    2800.0
                } else {
                    0.0
                };
                let (v_lin, _) = self
                    .current_wheel_vel()
                    .unwrap_or((self.last_chassis_state.rc_lin, self.last_chassis_state.rc_ang));
                st.ground_speed_mps = (v_lin.abs() as f32 * 1000.0).round() / 1000.0;
            }
            st.localization_confidence = (self.ekf.confidence() * 1000.0).round() / 1000.0;
            st.cross_track_error_m = (self.last_cte_m * 1000.0).round() / 1000.0;
            if self.last_nearest_obstacle_m.is_finite() {
                st.nearest_obstacle_m = (self.last_nearest_obstacle_m * 100.0).round() / 100.0;
            }
            st.nav_phase = format!("{:?}", self.last_nav_phase);
            if st.error_code == 0 {
                if let Some(reason) = self.sensor_stale_reason {
                    st.error_message = format!("sensor hold: {}", reason);
                } else if self.lift_motor_stuck {
                    st.error_message = "cutter lift motor stuck".to_string();
                }
            }
        } else if st.error_code == 0 {
            st.error_message = self.diagnostic.clone();
        }
        if let Some(pct) = self.last_valid_battery_pct {
            st.battery_pct = pct;
        }
        if let Some(ref bms) = self.last_bms_log {
            if bms.vol_v.is_finite() && bms.vol_v > 12.0 && bms.vol_v < 30.0 {
                st.battery_voltage = (bms.vol_v * 100.0).round() / 100.0;
            }
        } else if let Some(ref sc) = self.last_sc8815_log {
            if sc.output_v.is_finite() && sc.output_v > 12.0 && sc.output_v < 30.0 {
                st.battery_voltage = (sc.output_v * 100.0).round() / 100.0;
            }
        } else if let Some(ref info) = self.last_sc8815_info {
            if info.output_v.is_finite() && info.output_v > 12.0 && info.output_v < 30.0 {
                st.battery_voltage = (info.output_v * 100.0).round() / 100.0;
            }
        }
        if st.error_code == 0 && st.error_message.is_empty() {
            if let Some(temp_c) = self.is_cold_charge_inhibit(st.battery_pct) {
                st.error_message = format!(
                    "BMS cold-pack charge inhibit ({:.1} C <= 5.5 C); auto-retries every 5 min",
                    temp_c
                );
            }
        }
        st.has_interrupted_task = st.has_interrupted_task || self.active_checkpoint.is_some();
        if let Some(ref reason) = self.mcu_poweroff_reason {
            st.error_message = reason.clone();
        }
        st
    }

    fn send_command(&mut self, cmd: MowerCommand) -> Result<(), HardwareError> {
        self.sync_shadow_from_hw();
        if self.devices_ready()
            && self.chassis_states_rx > 0
            && self.last_chassis_state.charge_state != 0
            && matches!(
                cmd,
                MowerCommand::StartMowing
                    | MowerCommand::MowZone { .. }
                    | MowerCommand::ResumeInterrupted
            )
        {
            let bat = self.last_valid_battery_pct.unwrap_or(0.0);
            if bat < MIN_DOCK_START_BATTERY_PCT {
                return Err(HardwareError(format!(
                    "battery too low to start mowing from dock ({:.0}% < {:.0}%)",
                    bat, MIN_DOCK_START_BATTERY_PCT
                )));
            }
            if let Some(temp_c) = self.is_cold_charge_inhibit(bat) {
                if bat < 50.0 {
                    return Err(HardwareError(format!(
                        "BMS cold-pack charge inhibit active ({:.1} C, {:.0}%)",
                        temp_c, bat
                    )));
                }
            }
        }
        let prev_mode = self.shadow.get_state().mode;
        self.shadow.send_command(cmd.clone())?;
        if self.devices_ready() {
            match cmd {
                MowerCommand::StartMowing | MowerCommand::MowZone { .. } => {
                    self.live_trail.clear();
                    self.avoid_zones.retain(|z| z.stop_blades);
                    self.manual_drive_cmd = None;
                    self.save_checkpoint(None);
                    self.low_battery_elapsed_s = 0.0;
                    self.mow_started_at_unix = SystemTime::now()
                        .duration_since(UNIX_EPOCH)
                        .ok()
                        .map(|d| d.as_secs());
                    let settings = self.shadow.get_state().settings;
                    let mut nav_cfg = self.navigator.config().clone();
                    nav_cfg.mowing_speed_mps = settings.mowing_speed_mps;
                    nav_cfg.cutting_height_mm = settings.cutting_height_mm;
                    self.navigator = AutonomousNavigator::new(nav_cfg);
                    if let Some(plan) = self.shadow.active_plan().cloned() {
                        let charger = self.shadow.garden().charger_pose.charge_pos_0.clone();
                        let roads = self.shadow.garden().connect_road.roads.clone();
                        self.navigator.start_plan(&plan, &roads, Some(&charger));
                        self.last_nav_phase = self.navigator.phase();
                    }
                }
                MowerCommand::Pause => {
                    if prev_mode == MowerMode::Mowing {
                        if let Some(ckpt) =
                            self.navigator
                                .capture_checkpoint(self.ekf.pose(), "paused", false)
                        {
                            self.save_checkpoint(Some(ckpt));
                        }
                    }
                    self.manual_drive_cmd = None;
                    self.navigator.pause();
                    self.last_nav_phase = self.navigator.phase();
                    self.send_chassis_cmd(0.0, 0.0, false);
                }
                MowerCommand::Stop => {
                    self.save_checkpoint(None);
                    self.avoid_zones.retain(|z| z.stop_blades);
                    self.low_battery_elapsed_s = 0.0;
                    self.mow_started_at_unix = None;
                    self.manual_drive_cmd = None;
                    self.navigator.stop();
                    self.navigator.clear_emergency();
                    self.last_nav_phase = self.navigator.phase();
                    self.send_chassis_cmd(0.0, 0.0, false);
                }
                MowerCommand::ReturnToDock => {
                    self.manual_drive_cmd = None;
                    if self.chassis_states_rx > 0 && self.last_chassis_state.charge_state == 0 {
                        self.shadow.force_returning_to_dock();
                    }
                    self.start_routed_return_to_dock();
                }
                MowerCommand::ResumeInterrupted => {
                    self.manual_drive_cmd = None;
                    if self.navigator.phase() == NavPhase::Idle {
                        if let Some(plan) = self.shadow.active_plan().cloned() {
                            let charger = self.shadow.garden().charger_pose.charge_pos_0.clone();
                            let roads = self.shadow.garden().connect_road.roads.clone();
                            if let Some(ckpt) = self.active_checkpoint.clone() {
                                let now_s = self.boot_instant.elapsed().as_secs_f64();
                                let (outer, holes, avoids) = self.garden_routing_context(now_s);
                                let docked = self.chassis_states_rx > 0
                                    && self.last_chassis_state.charge_state != 0;
                                self.navigator.start_plan_from_checkpoint(
                                    &plan,
                                    &roads,
                                    Some(&charger),
                                    self.ekf.pose(),
                                    docked,
                                    outer.as_deref(),
                                    &holes,
                                    &avoids,
                                    &ckpt,
                                );
                                self.save_checkpoint(None);
                            } else {
                                self.navigator.start_plan(&plan, &roads, Some(&charger));
                            }
                        }
                    } else {
                        self.navigator.resume();
                    }
                    self.last_nav_phase = self.navigator.phase();
                }
                MowerCommand::ManualDrive {
                    linear,
                    angular,
                    blades,
                } => {
                    let lin = linear.clamp(-0.6, 0.6);
                    let ang = angular.clamp(-1.8, 1.8);
                    let bl = blades && lin >= 0.0;
                    self.navigator.pause();
                    self.last_nav_phase = self.navigator.phase();
                    if lin.abs() < 1e-4 && ang.abs() < 1e-4 && !bl {
                        self.manual_drive_cmd = None;
                        self.send_chassis_cmd(0.0, 0.0, false);
                    } else {
                        self.manual_drive_cmd = Some((lin, ang, bl, 0.6));
                        self.send_chassis_cmd(lin, ang, bl);
                    }
                }
            }
        }
        let force_stop_cmd = matches!(cmd, MowerCommand::Stop | MowerCommand::Pause);
        self.update_headlamp(0.0, force_stop_cmd, false);
        Ok(())
    }

    fn set_param(&mut self, update: ParamUpdate) -> Result<(), HardwareError> {
        let is_headlamp_param = matches!(
            update,
            ParamUpdate::Headlights(_) | ParamUpdate::AutoHeadlights(_)
        );
        if matches!(update, ParamUpdate::CuttingHeightMm(_)) {
            self.lift_stuck_elapsed_s = 0.0;
            self.lift_motor_stuck = false;
        }
        self.shadow.set_param(update)?;
        if is_headlamp_param {
            self.update_headlamp(0.0, false, true);
        }
        Ok(())
    }

    fn tick(&mut self, dt_secs: f64) {
        if self.devices_ready() {
            self.ensure_ndt_ready();
        }
        self.poll_devices(dt_secs);

        if self.devices_ready() {
            let now_s = self.boot_instant.elapsed().as_secs_f64();
            self.pass_cells.retain(|c| now_s < c.expires_at_s);
            self.avoid_zones.retain(|z| now_s < z.expires_at_s);
            let p = self.ekf.pose();
            let st = self.shadow.get_state();
            let mode = st.mode;

            // 2.3.35.18 cutter lift-motor stuck detection (`CMotionLiftMotorStuck`).
            if mode == MowerMode::Mowing && self.last_chassis_state.cut_height > 0 {
                let err_mm = (self.last_chassis_state.cut_height as i32
                    - st.settings.cutting_height_mm as i32)
                    .abs();
                if err_mm > 5 {
                    self.lift_stuck_elapsed_s += dt_secs.max(0.0);
                    if self.lift_stuck_elapsed_s >= 8.0 {
                        self.lift_motor_stuck = true;
                    }
                } else {
                    self.lift_stuck_elapsed_s = 0.0;
                    self.lift_motor_stuck = false;
                }
            } else {
                self.lift_stuck_elapsed_s = 0.0;
            }

            let is_reversing = self.navigator.is_reversing()
                || self
                    .manual_drive_cmd
                    .map_or(false, |(lin, _, _, _)| lin < -1e-4);
            let use_boarding_zone = matches!(mode, MowerMode::Returning)
                || matches!(
                    self.navigator.phase(),
                    NavPhase::Undocking | NavPhase::ReturningToDock | NavPhase::DockingCreep
                );
            let active_pass_cells: Vec<PassThroughCell> = if use_boarding_zone {
                let ch = &self.shadow.garden().charger_pose.charge_pos_0;
                let road_entry = self
                    .shadow
                    .garden()
                    .connect_road
                    .roads
                    .first()
                    .and_then(|r| {
                        let pts = r.polyline();
                        pts.into_iter().max_by(|a, b| {
                            let da = (a[0] - ch.x).hypot(a[1] - ch.y);
                            let db = (b[0] - ch.x).hypot(b[1] - ch.y);
                            da.partial_cmp(&db).unwrap_or(std::cmp::Ordering::Equal)
                        })
                    });
                let mut cells = self.pass_cells.clone();
                cells.extend(PassThroughCell::dock_boarding_zone(
                    ch.x,
                    ch.y,
                    ch.yaw,
                    self.navigator.config().undock_distance_m,
                    road_entry,
                    now_s + 10.0,
                ));
                cells
            } else {
                self.pass_cells.clone()
            };
            let obstacle = self.shield.evaluate_directional_with_world_overrides(
                &self.last_body_scan,
                (p.x, p.y, p.yaw),
                now_s,
                &active_pass_cells,
                &self.avoid_zones,
                is_reversing,
                st.settings.reverse_safety_mode,
            );
            self.last_nearest_obstacle_m = obstacle.nearest_obstacle_m;
            if obstacle.emergency_stop
                && matches!(mode, MowerMode::Mowing | MowerMode::Returning)
            {
                if self.front_hold_since.is_none() {
                    self.front_hold_since = Some(Instant::now());
                }
                let fm = self.last_obstacle_sectors_m[0];
                if fm.is_finite() {
                    self.held_min_front_m = self.held_min_front_m.min(fm);
                }
                if let Some(c) = self.shield.extract_front_cluster(&self.last_body_scan) {
                    if self
                        .held_front_cluster
                        .map_or(true, |prev| c.edge_distance_m <= prev.edge_distance_m)
                    {
                        self.held_front_cluster = Some(c);
                    }
                }
            } else {
                self.front_hold_since = None;
                self.held_min_front_m = f32::INFINITY;
                self.held_front_cluster = None;
            }
            let safety = SafetyInputs {
                bumper_active: self.last_chassis_state.bumper_flags.any_triggered(),
                lifted: self.last_chassis_state.lock_state.lifted(),
                tilt_exceeded: self.last_chassis_state.lock_state.tilted()
                    || self.last_chassis_state.lock_state.rollover(),
                estop_active: self.last_chassis_state.lock_state.e_stop()
                    || self.last_chassis_state.lock_state.safe_key_missing()
                    || self.last_chassis_state.lock_state.safe_bracket_uninstalled(),
                obstacle,
                obstacle_sectors_m: self.last_obstacle_sectors_m,
                ir_sensor_pair: self.last_chassis_state.sensor_pair,
                charging: self.chassis_states_rx > 0 && self.last_chassis_state.charge_state != 0,
                roll_rad: p.roll,
                pitch_rad: p.pitch,
            };
            // Deterministic geometric obstacle backoff & A* bypass when held without AI triage.
            if let Some(held_since) = self.front_hold_since {
                let hold_limit = if mode == MowerMode::Returning {
                    Duration::from_millis(1600)
                } else {
                    Duration::from_millis(3200)
                };
                let in_dock_creep = matches!(self.navigator.phase(), NavPhase::DockingCreep);
                let cooldown_ok = self
                    .last_local_bypass_at
                    .map_or(true, |t| t.elapsed() >= Duration::from_secs(3));
                if !in_dock_creep
                    && cooldown_ok
                    && held_since.elapsed() >= hold_limit
                    && matches!(mode, MowerMode::Mowing | MowerMode::Returning)
                {
                    let rear_m = self.last_obstacle_sectors_m[3];
                    let latched_front_m = if self.held_min_front_m.is_finite() {
                        self.held_min_front_m
                    } else {
                        self.last_obstacle_sectors_m[0]
                    };
                    let (obs_world, obs_r) = if let Some(cluster) = self
                        .held_front_cluster
                        .or_else(|| self.shield.extract_front_cluster(&self.last_body_scan))
                    {
                        let (sy, cy) = p.yaw.sin_cos();
                        (
                            [
                                p.x + cluster.centroid_body[0] * cy - cluster.centroid_body[1] * sy,
                                p.y + cluster.centroid_body[0] * sy + cluster.centroid_body[1] * cy,
                            ],
                            cluster.approx_radius_m,
                        )
                    } else {
                        let d_est = if latched_front_m.is_finite() {
                            (latched_front_m as f64).clamp(0.05, 0.55)
                        } else {
                            0.30
                        };
                        let body_x = self.shield.config.robot_center_x_m
                            + self.shield.config.robot_length_m * 0.5
                            + d_est;
                        let (sy, cy) = p.yaw.sin_cos();
                        ([p.x + body_x * cy, p.y + body_x * sy], 0.25)
                    };
                    // Inflate avoid radius for the rear-axle planner while preserving corridor clearance.
                    let bypass_r = (obs_r + 0.44).clamp(0.62, 0.85);
                    if let Some(existing) = self.avoid_zones.iter_mut().find(|z| {
                        !z.stop_blades
                            && (z.cx - obs_world[0]).hypot(z.cy - obs_world[1]) <= 0.45
                    }) {
                        existing.cx = obs_world[0];
                        existing.cy = obs_world[1];
                        existing.radius_m = existing.radius_m.max(bypass_r);
                        existing.expires_at_s = now_s + 300.0;
                    } else {
                        self.avoid_zones.push(DynamicAvoidZone {
                            cx: obs_world[0],
                            cy: obs_world[1],
                            radius_m: bypass_r,
                            stop_blades: false,
                            expires_at_s: now_s + 300.0,
                        });
                    }
                    if mode == MowerMode::Returning {
                        self.start_routed_return_to_dock();
                    } else {
                        let (outer, holes, _) = self.garden_routing_context(now_s);
                        let _ = self.navigator.splice_local_bypass(
                            p,
                            obs_world,
                            bypass_r,
                            outer.as_deref(),
                            &holes,
                        );
                    }
                    if latched_front_m.is_finite() && latched_front_m < 0.36 && rear_m > 0.45 {
                        self.navigator.request_recovery_backoff(0.22);
                    }
                    self.front_hold_since = None;
                    self.held_min_front_m = f32::INFINITY;
                    self.held_front_cluster = None;
                    self.last_local_bypass_at = Some(Instant::now());
                }
            }
            if matches!(mode, MowerMode::Mowing | MowerMode::Returning)
                || self.manual_drive_cmd.is_some()
            {
                let xy = [p.x, p.y];
                let moved = self
                    .live_trail
                    .last()
                    .map_or(true, |last| (last[0] - xy[0]).hypot(last[1] - xy[1]) >= 0.08);
                if moved {
                    if self.live_trail.len() >= 4000 {
                        self.live_trail.drain(..500);
                    }
                    self.live_trail.push(xy);
                }
            }
            if matches!(mode, MowerMode::Mowing | MowerMode::Returning) {
                // Low-battery (<= 25% for 5.0 s) and rain auto-return with persistent breakpoint.
                if mode == MowerMode::Mowing {
                    let low_bat = self
                        .last_valid_battery_pct
                        .is_some_and(|b| b <= LOW_BATTERY_RETURN_PCT);
                    if low_bat {
                        self.low_battery_elapsed_s += dt_secs.max(0.0);
                    } else {
                        self.low_battery_elapsed_s = 0.0;
                    }
                    let rain_return = st.rain_protection_active
                        && st.settings.rain_tactics == RainTactics::ReturnAndPause;
                    if self.low_battery_elapsed_s >= 5.0 || rain_return {
                        let reason = if rain_return { "rain" } else { "low_battery" };
                        if let Some(ckpt) =
                            self.navigator.capture_checkpoint(p, reason, !rain_return)
                        {
                            self.save_checkpoint(Some(ckpt));
                        }
                        self.low_battery_elapsed_s = 0.0;
                        self.shadow.force_returning_to_dock();
                        self.start_routed_return_to_dock();
                        self.send_chassis_cmd(0.0, 0.0, false);
                        return;
                    }
                }
                // 2.3.35.18 sensor liveness watchdogs (`no_point_cloud` + MCU chassis timeout).
                let mcu_stale = self
                    .last_chassis_rx_at
                    .map_or(true, |t| t.elapsed() > Duration::from_millis(1000));
                let lidar_stale = self
                    .last_lidar_scan_at
                    .map_or(true, |t| t.elapsed() > Duration::from_millis(1500));
                if mcu_stale || lidar_stale {
                    self.sensor_stale_reason = Some(if mcu_stale {
                        "mcu_chassis_timeout"
                    } else {
                        "no_point_cloud"
                    });
                    self.send_chassis_cmd(0.0, 0.0, false);
                    return;
                }
                self.sensor_stale_reason = None;

                if matches!(self.navigator.phase(), NavPhase::DockingCreep)
                    && self.last_chassis_state.charge_state != 0
                {
                    let ch = &self.shadow.garden().charger_pose.charge_pos_0;
                    self.ekf
                        .reset(Pose3D::from_xyz_rpy(ch.x, ch.y, 0.0, 0.0, 0.0, ch.yaw));
                    self.stationary_ndt_settled = false;
                    self.navigator.stop();
                    self.last_nav_phase = NavPhase::Idle;
                    let _ = self.shadow.send_command(MowerCommand::Stop);
                    self.send_chassis_cmd(0.0, 0.0, false);
                } else {
                    let out = self.navigator.step(dt_secs, self.ekf.pose(), safety);
                    self.last_cte_m = out.cross_track_error_m as f32;
                    self.last_nav_phase = out.phase;
                    let want_blades = mode == MowerMode::Mowing && out.blade_rpm_cmd > 0;
                    self.send_chassis_cmd(out.linear_vel_mps, out.angular_vel_radps, want_blades);
                    if self.navigator.is_finished() {
                        if mode == MowerMode::Mowing {
                            self.persist_work_report();
                            self.save_checkpoint(None);
                            let _ = self.shadow.send_command(MowerCommand::ReturnToDock);
                            self.start_routed_return_to_dock();
                        } else {
                            let _ = self.shadow.send_command(MowerCommand::Stop);
                            self.sync_shadow_from_hw();
                            self.last_nav_phase = NavPhase::Idle;
                        }
                    }
                }
            } else {
                self.sensor_stale_reason = None;
                // Auto-recharge-resume at >= 80% when a low-battery checkpoint is active.
                if self.chassis_states_rx > 0
                    && self.last_chassis_state.charge_state != 0
                    && self
                        .active_checkpoint
                        .as_ref()
                        .is_some_and(|c| c.auto_resume_on_charge)
                    && self.last_valid_battery_pct.is_some_and(|b| b >= 80.0)
                    && !(st.rain_protection_active
                        && st.settings.rain_tactics != RainTactics::Continue)
                {
                    if let (Some(ckpt), Some(plan)) = (
                        self.active_checkpoint.clone(),
                        self.shadow.active_plan().cloned(),
                    ) {
                        let (outer, holes, avoids) = self.garden_routing_context(now_s);
                        let charger = self.shadow.garden().charger_pose.charge_pos_0.clone();
                        let roads = self.shadow.garden().connect_road.roads.clone();
                        let _ = self.shadow.send_command(MowerCommand::StartMowing);
                        self.navigator.start_plan_from_checkpoint(
                            &plan,
                            &roads,
                            Some(&charger),
                            p,
                            true,
                            outer.as_deref(),
                            &holes,
                            &avoids,
                            &ckpt,
                        );
                        self.last_nav_phase = self.navigator.phase();
                        self.save_checkpoint(None);
                        return;
                    }
                }
                if let Some((lin, ang, bl, mut rem)) = self.manual_drive_cmd.take() {
                    rem -= dt_secs.max(0.0);
                    let hard_fault = safety.lifted || safety.tilt_exceeded || safety.estop_active;
                    let rev_blocked = lin < 0.0
                        && st.settings.reverse_safety_mode
                        && safety.obstacle.emergency_stop;
                    if rem <= 0.0 || hard_fault || rev_blocked {
                        self.last_idle_chassis_tx_at = Some(Instant::now());
                        self.send_chassis_cmd(0.0, 0.0, false);
                    } else {
                        self.manual_drive_cmd = Some((lin, ang, bl, rem));
                        self.send_chassis_cmd(lin, ang, bl);
                    }
                } else if self
                    .last_idle_chassis_tx_at
                    .map_or(true, |t| t.elapsed() >= Duration::from_millis(200))
                {
                    self.last_idle_chassis_tx_at = Some(Instant::now());
                    self.send_chassis_cmd(0.0, 0.0, false);
                }
            }
        }

        if !self.devices_ready() {
            self.shadow.tick(dt_secs);
        }
        self.update_headlamp(dt_secs, false, false);
    }

    fn snapshot_pose(&self) -> Pose2D {
        if self.devices_ready() {
            let p = self.ekf.pose();
            Pose2D {
                x: p.x,
                y: p.y,
                yaw: p.yaw,
            }
        } else {
            self.shadow.snapshot_pose()
        }
    }

    fn garden(&self) -> &GardenMap {
        self.shadow.garden()
    }

    fn garden_mut(&mut self) -> &mut GardenMap {
        self.shadow.garden_mut()
    }

    fn active_plan(&self) -> Option<&CoveragePlan> {
        self.shadow.active_plan()
    }

    fn completed_trail(&self) -> &[Point2] {
        if self.devices_ready() {
            &self.live_trail
        } else {
            self.shadow.completed_trail()
        }
    }

    fn compute_plan(&self, zone_id: Option<i64>, options: &PlanOptions) -> CoveragePlan {
        self.shadow.compute_plan(zone_id, options)
    }

    fn on_garden_mutated(&mut self) {
        self.ndt_map = None;
        self.sc_db = None;
        self.shadow.on_garden_mutated();
    }

    fn localization_summary(&self) -> serde_json::Value {
        let mut base = self.shadow.localization_summary();
        if let Some(obj) = base.as_object_mut() {
            if self.devices_ready() {
                let ep = self.ekf.pose();
                let grid_stats: Vec<serde_json::Value> = self
                    .ndt_map
                    .as_ref()
                    .map(|m| {
                        m.grids()
                            .iter()
                            .map(|g| {
                                serde_json::json!({
                                    "resolution_m": g.resolution(),
                                    "voxels": g.len(),
                                    "points": g.total_points(),
                                })
                            })
                            .collect()
                    })
                    .unwrap_or_default();
                obj.insert("ndt_loaded".to_string(), serde_json::json!(self.ndt_map.is_some()));
                obj.insert("ndt_grids".to_string(), serde_json::json!(grid_stats));
                obj.insert(
                    "scan_context_entries".to_string(),
                    serde_json::json!(self.sc_db.as_ref().map(|d| d.len()).unwrap_or(0)),
                );
                obj.insert(
                    "live_scan_points".to_string(),
                    serde_json::json!(self.last_body_scan.len()),
                );
                obj.insert(
                    "nav_phase".to_string(),
                    serde_json::json!(format!("{:?}", self.last_nav_phase)),
                );
                obj.insert(
                    "cross_track_error_m".to_string(),
                    serde_json::json!(self.last_cte_m),
                );
                obj.insert(
                    "nearest_obstacle_m".to_string(),
                    serde_json::json!(if self.last_nearest_obstacle_m.is_finite() {
                        self.last_nearest_obstacle_m
                    } else {
                        99.9
                    }),
                );
                obj.insert(
                    "ekf".to_string(),
                    serde_json::json!({
                        "x": ep.x,
                        "y": ep.y,
                        "z": ep.z,
                        "roll_deg": ep.roll.to_degrees(),
                        "pitch_deg": ep.pitch.to_degrees(),
                        "yaw_deg": ep.yaw.to_degrees(),
                        "gyro_z_bias_radps": self.ekf.gyro_z_bias(),
                        "confidence": self.ekf.confidence(),
                    }),
                );
            }
            let cam_info = self.cam_cache.read().ok().and_then(|g| {
                g.as_ref().map(|f| {
                    let ambient = compute_ambient_luma_score(f.mean_luma, f.ae_lines, f.ae_again);
                    (
                        f.captured_at.elapsed() < Duration::from_secs(3),
                        f.sensor_name.clone(),
                        f.width,
                        f.height,
                        f.frame_id,
                        f.mean_luma,
                        f.ae_lines,
                        f.ae_again,
                        ambient,
                        f.captured_at.elapsed().as_millis() as u64,
                    )
                })
            });
            let (
                cam_live,
                cam_sensor,
                cam_w,
                cam_h,
                cam_fid,
                cam_luma,
                cam_ae_lines,
                cam_ae_again,
                cam_ambient_score,
                cam_age_ms,
            ) = cam_info.unwrap_or((false, String::new(), 0, 0, 0, 0, 0, 0, 0.0, 0));
            obj.insert("camera_ready".to_string(), serde_json::json!(cam_live));
            obj.insert(
                "camera".to_string(),
                serde_json::json!({
                    "ready": cam_live,
                    "sensor": cam_sensor,
                    "width": cam_w,
                    "height": cam_h,
                    "frame_id": cam_fid,
                    "mean_luma": cam_luma,
                    "ae_lines": cam_ae_lines,
                    "ae_again": cam_ae_again,
                    "ambient_score": cam_ambient_score,
                    "age_ms": cam_age_ms,
                }),
            );
            obj.insert(
                "wifi_rssi_dbm".to_string(),
                serde_json::json!(self.wifi_rssi_dbm),
            );
            obj.insert(
                "model".to_string(),
                serde_json::json!({
                    "slug": self.model.slug,
                    "display_name": self.model.display_name,
                    "soc": self.model.soc.as_str(),
                    "middleware_id": self.model.middleware_id,
                    "tier": self.model.tier.as_str(),
                }),
            );
            obj.insert(
                "calibration".to_string(),
                serde_json::json!({
                    "imu_loaded": self.imu_calib.is_some(),
                    "lidar_loaded": self.lidar_calib.is_some(),
                    "stereo_cam_loaded": self.cam_calib.is_some(),
                    "stereo_baseline_m": self.cam_calib.as_ref().map(|c| c.stereo_baseline_m()),
                    "lidar_imu_timelag_s": self.lidar_calib.as_ref().map(|l| l.lidar_t_imu_timelag),
                }),
            );
            let cold_charge_inhibit = self
                .is_cold_charge_inhibit(self.last_valid_battery_pct.unwrap_or(100.0))
                .is_some();
            let bms_json = self.last_bms_log.as_ref().map(|bms| {
                serde_json::json!({
                    "vol_v": bms.vol_v,
                    "current_a": bms.current_a,
                    "raw_soc_pct": bms.raw_soc_pct,
                    "temp_c": bms.temp_c,
                    "cold_charge_inhibit": cold_charge_inhibit,
                })
            });
            let sc8815_log_json = self.last_sc8815_log.as_ref().map(|sc| {
                serde_json::json!({
                    "input_v": sc.input_v,
                    "input_a": sc.input_a,
                    "output_v": sc.output_v,
                    "output_a": sc.output_a,
                    "st0": sc.st0,
                    "st1": sc.st1,
                    "adin_v": sc.adin_v,
                })
            });
            let sc8815_json = self.last_sc8815_info.as_ref().map(|info| {
                serde_json::json!({
                    "input_v": info.input_v,
                    "input_a": info.input_a,
                    "output_v": info.output_v,
                    "output_a": info.output_a,
                    "adin_v": info.adin_v,
                    "status_regs": info.status_regs,
                    "charge_state": info.charge_state,
                    "fsm_state": info.fsm_state,
                    "ic_enabled": info.ic_enabled,
                })
            });
            let charge_diag_json = self.last_charge_diag.as_ref().map(|diag| {
                serde_json::json!({
                    "stop_reason": diag.stop_reason,
                    "charge_state": diag.charge_state,
                    "bms_charge_state": diag.bms_charge_state,
                    "allow_flag": diag.allow_flag,
                    "smart_charge_switch": diag.smart_charge_switch,
                    "soc_threshold": diag.soc_threshold,
                    "force_charge_flag": diag.force_charge_flag,
                    "mos_state": diag.mos_state,
                    "peak_valley_switch": diag.peak_valley_switch,
                    "schedule_remain_s": diag.schedule_remain_s,
                    "soc_raw_bms": diag.soc_raw_bms,
                    "soc_user": diag.soc_user,
                    "input_v": diag.input_v,
                    "bms_current_raw": diag.bms_current_raw,
                })
            });
            obj.insert(
                "hardware".to_string(),
                serde_json::json!({
                    "devices_ready": self.devices_ready(),
                    "mcu_frames_rx": self.mcu_frames_rx,
                    "mcu_log_frames_rx": self.mcu_log_frames_rx,
                    "mcu_frames_tx": self.mcu_frames_tx,
                    "chassis_states_rx": self.chassis_states_rx,
                    "mcu_pongs_tx": self.mcu_pongs_tx,
                    "last_rx_msg_type": self.last_rx_msg_type,
                    "mcu_uid_ready": self.mcu_uid.is_some(),
                    "mcu_poweroff_pending": self.mcu_poweroff_pending,
                    "mcu_poweroff_reason": self.mcu_poweroff_reason,
                    "imu_samples_rx": self.imu_samples_rx,
                    "lidar_packets_ok": self.lidar_packets_ok(),
                    "lidar_difop_ok": self.lidar_difop_ok(),
                    "lidar_imu_ok": self.lidar_imu_ok(),
                    "sensor_stale_reason": self.sensor_stale_reason,
                    "lift_motor_stuck": self.lift_motor_stuck,
                    "bumper_active": self.last_chassis_state.bumper_flags.any_triggered(),
                    "lock_state_raw": self.last_chassis_state.lock_state.0,
                    "has_wheel_odom": self.last_wheel_odom.is_some(),
                    "wheel_odom_rx": self.wheel_odom_rx,
                    "wheel_lin_mps": self.last_wheel_odom.as_ref().map(|o| o.linear_vel_mps()),
                    "wheel_ang_radps": self.last_wheel_odom.as_ref().map(|o| o.angular_vel_radps()),
                    "charge_state": self.last_chassis_state.charge_state,
                    "charge_mos_state": self.last_chassis_state.charge_mos_state,
                    "chassis_battery_val": self.last_chassis_state.battery_val,
                    "cold_charge_inhibit": cold_charge_inhibit,
                    "battery_heat_flag": self.last_chassis_state.battery_heat_flag,
                    "bms": bms_json,
                    "charger": {
                        "sc8815": sc8815_json,
                        "sc8815_log": sc8815_log_json,
                        "last_event": self.last_chg_event,
                        "diag": charge_diag_json,
                    },
                    "ir_sensor_pair": self.last_chassis_state.sensor_pair,
                    "ir_raw_2f": self.last_chassis_state.raw_sensors_2f,
                    "obstacle_sectors_m": self.last_obstacle_sectors_m.map(|v| if v.is_finite() { v } else { 99.9 }),
                    "has_maintain": self.last_maintain.is_some(),
                    "headlights_active": self.headlamp_hw_active.unwrap_or(false),
                    "boot_slot": crate::ab_slot::detect_slot_from_cmdline().ok().map(|s| s.as_str()),
                }),
            );
        }
        base
    }

    fn relocalize(&mut self) -> Result<serde_json::Value, HardwareError> {
        self.stationary_ndt_settled = false;
        if self.devices_ready() && self.last_body_scan.len() >= 40 {
            self.ensure_ndt_ready();
            if self.ndt_map.is_none() {
                return Err(HardwareError("global_map.pcd missing".to_string()));
            }
            let scan = self.last_body_scan.clone();
            let (mode, res) = self
                .run_best_relocalize(&scan)
                .ok_or_else(|| HardwareError("Relocalization failed".to_string()))?;
            let conf = self.ekf.confidence().max(res.correspondence_ratio);
            return Ok(serde_json::json!({
                "ok": true,
                "mode": mode,
                "converged": res.converged,
                "ekf_accepted": true,
                "score": res.score,
                "correspondence_ratio": res.correspondence_ratio,
                "iterations": res.iterations,
                "confidence": conf,
                "pose": {
                    "x": res.pose.x,
                    "y": res.pose.y,
                    "yaw_deg": res.pose.yaw.to_degrees(),
                },
            }));
        }
        self.shadow.relocalize()
    }

    fn take_hardware_reset_request(&mut self) -> bool {
        std::mem::take(&mut self.mcu_reset_requested)
    }

    fn pending_obstacle_triage(&mut self) -> Option<TriageCaptureContext> {
        let held_since = self.front_hold_since?;
        if held_since.elapsed() < Duration::from_secs(2) {
            return None;
        }
        let cluster = self.shield.extract_front_cluster(&self.last_body_scan)?;
        let p = self.ekf.pose();
        let (sy, cy) = p.yaw.sin_cos();
        let world_xy = [
            p.x + cluster.centroid_body[0] * cy - cluster.centroid_body[1] * sy,
            p.y + cluster.centroid_body[0] * sy + cluster.centroid_body[1] * cy,
        ];
        if let Some((last_xy, last_at)) = self.last_triage_spot {
            if last_at.elapsed() < Duration::from_secs(15)
                && (last_xy[0] - world_xy[0]).hypot(last_xy[1] - world_xy[1]) < 0.45
            {
                return None;
            }
        }
        self.last_triage_spot = Some((world_xy, Instant::now()));
        let cached_gray = self.cam_cache.read().ok().and_then(|g| {
            g.as_ref()
                .filter(|f| f.captured_at.elapsed() < Duration::from_secs(3))
                .map(|f| (f.width, f.height, f.gray8.clone()))
        });
        Some(TriageCaptureContext {
            pose: Pose2D {
                x: p.x,
                y: p.y,
                yaw: p.yaw,
            },
            cluster,
            world_xy,
            body_scan: self.last_body_scan.clone(),
            cam_calib: self.cam_calib.clone(),
            cam0_device: self.camera_ready.then(|| self.cam0_device.clone()),
            nav_phase: format!("{:?}", self.last_nav_phase),
            cached_gray,
        })
    }

    fn prepare_triage_capture(&self) -> TriageCaptureContext {
        let cached_gray = self.cam_cache.read().ok().and_then(|g| {
            g.as_ref()
                .filter(|f| f.captured_at.elapsed() < Duration::from_secs(3))
                .map(|f| (f.width, f.height, f.gray8.clone()))
        });
        if self.devices_ready() {
            let p = self.ekf.pose();
            let cluster = self
                .shield
                .extract_front_cluster(&self.last_body_scan)
                .unwrap_or(ObstacleCluster {
                    min_xyz: [0.0; 3],
                    max_xyz: [0.0; 3],
                    centroid_body: [0.0; 3],
                    approx_radius_m: 0.0,
                    height_above_ground_m: 0.0,
                    edge_distance_m: if self.last_obstacle_sectors_m[0].is_finite() {
                        self.last_obstacle_sectors_m[0]
                    } else {
                        99.9
                    },
                    point_count: 0,
                });
            let (sy, cy) = p.yaw.sin_cos();
            let world_xy = [
                p.x + cluster.centroid_body[0] * cy - cluster.centroid_body[1] * sy,
                p.y + cluster.centroid_body[0] * sy + cluster.centroid_body[1] * cy,
            ];
            TriageCaptureContext {
                pose: Pose2D {
                    x: p.x,
                    y: p.y,
                    yaw: p.yaw,
                },
                cluster,
                world_xy,
                body_scan: self.last_body_scan.clone(),
                cam_calib: self.cam_calib.clone(),
                cam0_device: self.camera_ready.then(|| self.cam0_device.clone()),
                nav_phase: format!("{:?}", self.last_nav_phase),
                cached_gray,
            }
        } else {
            let mut ctx = self.shadow.prepare_triage_capture();
            ctx.cam_calib = self.cam_calib.clone();
            ctx.cam0_device = self.camera_ready.then(|| self.cam0_device.clone());
            ctx.cached_gray = cached_gray;
            ctx
        }
    }

    fn latest_camera_png(&self) -> Option<(Vec<u8>, String)> {
        self.cam_cache.read().ok().and_then(|g| {
            g.as_ref()
                .filter(|f| f.captured_at.elapsed() < Duration::from_secs(3))
                .map(|f| (f.png_bytes.clone(), format!("x5_{}", f.sensor_name)))
        })
    }

    fn apply_triage_directive(&mut self, directive: &TriageDirective) -> Result<String, HardwareError> {
        let now_s = self.boot_instant.elapsed().as_secs_f64();
        self.pass_cells.retain(|c| now_s < c.expires_at_s);
        self.avoid_zones.retain(|z| now_s < z.expires_at_s);
        if !self.devices_ready() {
            return self.shadow.apply_triage_directive(directive);
        }
        let action = match directive.verdict {
            TriageVerdictKind::TallWeedOrGrass => {
                let r = directive.approx_radius_m.clamp(0.30, 0.55);
                self.pass_cells.push(PassThroughCell {
                    cx: directive.world_xy[0],
                    cy: directive.world_xy[1],
                    radius_m: r,
                    max_clear_height_m: 0.45,
                    expires_at_s: now_s + 120.0,
                });
                self.front_hold_since = None;
                "pass_through_cell_120s".to_string()
            }
            TriageVerdictKind::AnimalOrPerson => {
                self.navigator.pause();
                self.send_chassis_cmd(0.0, 0.0, false);
                let r = (directive.approx_radius_m + 0.65).clamp(0.80, 2.00);
                self.avoid_zones.push(DynamicAvoidZone {
                    cx: directive.world_xy[0],
                    cy: directive.world_xy[1],
                    radius_m: r,
                    stop_blades: true,
                    expires_at_s: now_s + 7200.0,
                });
                "animal_avoid_zone_2h_blades_off".to_string()
            }
            TriageVerdictKind::BypassableClutter => {
                let r = directive.approx_radius_m + directive.safety_margin_m.clamp(0.15, 0.50);
                self.avoid_zones.push(DynamicAvoidZone {
                    cx: directive.world_xy[0],
                    cy: directive.world_xy[1],
                    radius_m: r,
                    stop_blades: false,
                    expires_at_s: now_s + 1800.0,
                });
                let pose3 = self.ekf.pose();
                let zone = self.shadow.garden().zones.elements.first();
                let outer = zone.map(|z| z.polygon());
                let holes = zone
                    .map(|z| self.shadow.garden().zone_holes(z.id))
                    .unwrap_or_default();
                let bypassed = self.navigator.splice_local_bypass(
                    pose3,
                    directive.world_xy,
                    r,
                    outer.as_deref(),
                    &holes,
                );
                if bypassed {
                    self.front_hold_since = None;
                    self.last_nav_phase = self.navigator.phase();
                    "bypass_arc_spliced".to_string()
                } else {
                    "avoid_zone_logged".to_string()
                }
            }
            TriageVerdictKind::EntanglementOrTrap => {
                self.navigator.pause();
                self.send_chassis_cmd(0.0, 0.0, false);
                let _ = self.shadow.send_command(MowerCommand::Pause);
                "hard_pause_hazard".to_string()
            }
        };
        Ok(action)
    }

    fn set_ai_status_summary(
        &mut self,
        enabled: bool,
        triage_enabled: bool,
        last_verdict: &str,
        events_count: usize,
    ) {
        self.shadow
            .set_ai_status_summary(enabled, triage_enabled, last_verdict, events_count);
    }
}

fn dist_to_polygon_edges(pt: [f64; 2], poly: &[[f64; 2]]) -> f64 {
    let n = poly.len();
    if n == 0 {
        return f64::INFINITY;
    }
    if n == 1 {
        return (pt[0] - poly[0][0]).hypot(pt[1] - poly[0][1]);
    }
    let mut best = f64::INFINITY;
    for i in 0..n {
        let a = poly[i];
        let b = poly[(i + 1) % n];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len_sq = dx * dx + dy * dy;
        let t = if len_sq > 1e-12 {
            (((pt[0] - a[0]) * dx + (pt[1] - a[1]) * dy) / len_sq).clamp(0.0, 1.0)
        } else {
            0.0
        };
        let px = a[0] + t * dx;
        let py = a[1] + t * dy;
        best = best.min((pt[0] - px).hypot(pt[1] - py));
    }
    best
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mcu_uart::McuFrame;

    #[test]
    fn blades_armed_safety_gate_and_dev_info_cache() {
        let dir = std::env::temp_dir().join(format!("lm-native-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();
        let uid_cache = dir.join("mcu-uid");

        let garden = GardenMap::empty_with_dirs(&dir, &dir, &dir);
        let cfg = NativeHardwareConfig {
            mcu_uart: dir.join("missing_mcu"),
            mcu_log_uart: dir.join("missing_mcu_log"),
            lidar_primary: dir.join("missing_l1"),
            lidar_secondary: dir.join("missing_l2"),
            imu_device: dir.join("missing_imu"),
            mcu_uid_cache_path: uid_cache.clone(),
            devname_creds_path: dir.join("devname"),
            ..NativeHardwareConfig::default()
        };
        let mut be = NativeHardwareBackend::new(garden, cfg);
        assert!(!be.get_state().settings.blades_armed);

        // Default disarmed forces cutter_work_cmd = 0 while carrying knife_height_mm.
        let disarmed = be.build_chassis_ctrl_cmd(0.4, 0.0, true);
        assert_eq!(disarmed.cutter_work_cmd(), 0);
        assert_eq!(disarmed.knife_height_mm(), 55);

        // Arming allows forward blades, but reversing still closes blades.
        be.set_param(ParamUpdate::BladesArmed(true)).unwrap();
        let armed_fwd = be.build_chassis_ctrl_cmd(0.4, 0.0, true);
        assert_eq!(armed_fwd.cutter_work_cmd(), 1);
        assert_eq!(armed_fwd.knife_height_mm(), 55);
        let armed_rev = be.build_chassis_ctrl_cmd(-0.2, 0.0, true);
        assert_eq!(armed_rev.cutter_work_cmd(), 0);

        // Simulated STM32H5 DEV_INFO_CHIP_UID response populates cache file.
        let uid_frame = McuFrame {
            src: ModuleId::McMcu as u8,
            dst: ModuleId::SocEmbedSys as u8,
            msg_type: MSG_TYPE_DEV_INFO_GET,
            sub_cmd: DEV_INFO_CHIP_UID,
            seq: 1,
            payload: b"AABBCCDDEEFF001122334455".to_vec(),
        };
        let wire = uid_frame.encode().unwrap();
        be.process_mcu_bytes(&wire, 0.1);
        assert_eq!(be.mcu_uid.as_deref(), Some("aabbccddeeff001122334455"));
        assert_eq!(
            fs::read_to_string(&uid_cache).unwrap(),
            "aabbccddeeff001122334455"
        );

        // Simulated STM32H5 reset notice raises flag once.
        let rst = McuFrame {
            src: ModuleId::McMcu as u8,
            dst: ModuleId::SocEmbedSys as u8,
            msg_type: MSG_TYPE_MCU_RESET_NOTICE,
            sub_cmd: 0,
            seq: 2,
            payload: vec![],
        };
        be.process_mcu_bytes(&rst.encode().unwrap(), 0.1);
        assert!(be.take_hardware_reset_request());
        assert!(!be.take_hardware_reset_request());

        // Verify 2.3.35.18 settings updates and localization_summary hardware keys.
        assert!(be.get_state().settings.reverse_safety_mode);
        assert!(!be.get_state().settings.child_protection);
        be.set_param(ParamUpdate::ReverseSafetyMode(false)).unwrap();
        be.set_param(ParamUpdate::ChildProtection(true)).unwrap();
        assert!(!be.get_state().settings.reverse_safety_mode);
        assert!(be.get_state().settings.child_protection);
        let loc = be.localization_summary();
        assert!(loc.get("hardware").is_some());
        assert_eq!(loc["hardware"]["devices_ready"].as_bool(), Some(false));
        assert!(loc["hardware"].get("lidar_difop_ok").is_some());
        assert!(loc["hardware"].get("lidar_imu_ok").is_some());
        assert_eq!(loc["hardware"]["mcu_poweroff_pending"].as_bool(), Some(false));

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn battery_latch_and_mcu_poweroff_inform() {
        let dir = std::env::temp_dir().join(format!("lm-native-poff-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let garden = GardenMap::empty_with_dirs(&dir, &dir, &dir);
        let cfg = NativeHardwareConfig {
            mcu_uart: dir.join("missing_mcu"),
            mcu_log_uart: dir.join("missing_mcu_log"),
            lidar_primary: dir.join("missing_l1"),
            lidar_secondary: dir.join("missing_l2"),
            imu_device: dir.join("missing_imu"),
            mcu_uid_cache_path: dir.join("mcu-uid"),
            devname_creds_path: dir.join("devname"),
            ..NativeHardwareConfig::default()
        };
        let mut be = NativeHardwareBackend::new(garden, cfg);

        let mut st_37 = ChassisState::default();
        st_37.battery_val = 37;
        st_37.charge_state = 0;
        let f1 = McuFrame {
            src: ModuleId::McMcu as u8,
            dst: ModuleId::SocProxyData as u8,
            msg_type: MSG_TYPE_CHASSIS_STATE,
            sub_cmd: 0,
            seq: 10,
            payload: st_37.encode().to_vec(),
        };
        be.process_mcu_bytes(&f1.encode().unwrap(), 0.1);
        assert_eq!(be.get_state().battery_pct, 37.0);

        // BMS zeroes battery_val during shutdown; latched value must remain 37%.
        let mut st_0 = ChassisState::default();
        st_0.battery_val = 0;
        st_0.charge_state = 0;
        let f2 = McuFrame {
            src: ModuleId::McMcu as u8,
            dst: ModuleId::SocProxyData as u8,
            msg_type: MSG_TYPE_CHASSIS_STATE,
            sub_cmd: 0,
            seq: 11,
            payload: st_0.encode().to_vec(),
        };
        be.process_mcu_bytes(&f2.encode().unwrap(), 0.1);
        assert_eq!(be.get_state().battery_pct, 37.0);

        let poff = McuFrame {
            src: ModuleId::McMcu as u8,
            dst: ModuleId::EmbedService as u8,
            msg_type: MSG_TYPE_MCU_POWEROFF_INFORM,
            sub_cmd: 0,
            seq: 12,
            payload: vec![],
        };
        be.process_mcu_bytes(&poff.encode().unwrap(), 0.1);
        assert!(be.mcu_poweroff_pending);
        let st = be.get_state();
        assert_eq!(
            st.error_message,
            "STM32H5 power-off: off-charger idle sleep or power button"
        );
        let loc = be.localization_summary();
        assert_eq!(loc["hardware"]["mcu_poweroff_pending"].as_bool(), Some(true));
        assert_eq!(
            loc["hardware"]["mcu_poweroff_reason"].as_str(),
            Some("STM32H5 power-off: off-charger idle sleep or power button")
        );

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn headlamp_mcu_frame_and_manual_override_state() {
        let dir = std::env::temp_dir().join(format!("lm-native-lamp-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let garden = GardenMap::empty_with_dirs(&dir, &dir, &dir);
        let cfg = NativeHardwareConfig {
            mcu_uart: dir.join("missing_mcu"),
            mcu_log_uart: dir.join("missing_mcu_log"),
            lidar_primary: dir.join("missing_l1"),
            lidar_secondary: dir.join("missing_l2"),
            imu_device: dir.join("missing_imu"),
            mcu_uid_cache_path: dir.join("mcu-uid"),
            devname_creds_path: dir.join("devname"),
            ..NativeHardwareConfig::default()
        };
        let mut be = NativeHardwareBackend::new(garden, cfg);

        let on_wire = be.build_headlamp_ctrl_frame(true).unwrap();
        let on_frame = crate::mcu_uart::McuFrame::decode(&on_wire).unwrap();
        assert_eq!(on_frame.src, ModuleId::SocProxyData as u8);
        assert_eq!(on_frame.dst, ModuleId::McMcu as u8);
        assert_eq!(on_frame.msg_type, MSG_TYPE_HEADLAMP_CTRL_MULTIMODE);
        assert_eq!(on_frame.sub_cmd, 0);
        assert_eq!(on_frame.payload, vec![100]);

        let off_wire = be.build_headlamp_ctrl_frame(false).unwrap();
        let off_frame = crate::mcu_uart::McuFrame::decode(&off_wire).unwrap();
        assert_eq!(off_frame.msg_type, MSG_TYPE_HEADLAMP_CTRL_MULTIMODE);
        assert_eq!(off_frame.payload, vec![0]);

        assert!(be.get_state().settings.auto_headlights);
        assert!(!be.get_state().headlights_active);
        be.set_param(ParamUpdate::Headlights(true)).unwrap();
        assert!(be.get_state().headlights_active);
        assert_eq!(
            be.localization_summary()["hardware"]["headlights_active"].as_bool(),
            Some(true)
        );
        be.set_param(ParamUpdate::Headlights(false)).unwrap();
        assert!(!be.get_state().headlights_active);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn auto_headlamp_controller_prevents_strobing_and_holds_manual_pulses() {
        let mut ctrl = AutoHeadlampController::default();

        // Sitting on dock in darkness arms dark_ready without lighting up on the dock.
        for _ in 0..4 {
            assert!(!ctrl.evaluate(0.25, false, true, false, false, true, Some(3.0)));
        }
        assert!(ctrl.dark_ready);

        // Driving starts -> turns ON immediately.
        assert!(ctrl.evaluate(0.25, false, true, true, false, false, Some(3.0)));

        // Headlamp reflecting off grass raises score to 30.0 (inside 25..=75 hysteresis) -> stays ON.
        for _ in 0..80 {
            assert!(ctrl.evaluate(0.25, false, true, true, false, false, Some(30.0)));
        }

        // Daylight (> 75.0) for 10s clears after min on-time.
        for _ in 0..39 {
            assert!(ctrl.evaluate(0.25, false, true, true, false, false, Some(120.0)));
        }
        assert!(!ctrl.evaluate(0.25, false, true, true, false, false, Some(120.0)));

        // Re-arm dark_ready and test 3.0s manual drive pulse hold + immediate Stop clear.
        for _ in 0..4 {
            assert!(!ctrl.evaluate(0.25, false, true, false, false, true, Some(4.0)));
        }
        assert!(ctrl.evaluate(0.25, false, true, false, true, false, Some(4.0)));
        // After pulse ends, hold keeps lamp ON for 2.75s, turns OFF at 3.0s.
        for _ in 0..11 {
            assert!(ctrl.evaluate(0.25, false, true, false, false, false, Some(4.0)));
        }
        assert!(!ctrl.evaluate(0.25, false, true, false, false, false, Some(4.0)));

        // Immediate turn-off on Docked/Stop even mid-hold.
        assert!(ctrl.evaluate(0.25, false, true, false, true, false, Some(4.0)));
        assert!(!ctrl.evaluate(0.0, false, true, false, false, true, Some(4.0)));
    }

    #[test]
    fn wheel_odom_sample_updates_ekf_and_charge_mos_follows_stock() {
        let dir = std::env::temp_dir().join(format!("lm-native-odom-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let garden = GardenMap::empty_with_dirs(&dir, &dir, &dir);
        let cfg = NativeHardwareConfig {
            mcu_uart: dir.join("missing_mcu"),
            mcu_log_uart: dir.join("missing_mcu_log"),
            lidar_primary: dir.join("missing_l1"),
            lidar_secondary: dir.join("missing_l2"),
            imu_device: dir.join("missing_imu"),
            mcu_uid_cache_path: dir.join("mcu-uid"),
            devname_creds_path: dir.join("devname"),
            ..NativeHardwareConfig::default()
        };
        let mut be = NativeHardwareBackend::new(garden, cfg);

        // Verify idle drops velocity-control mode (mode_0f = 0, flag_0b = 0, charge_mos_cmd = 0)
        // while active drive/blades enable velocity-control mode with flag_24 = 1 and flag_2b = 1.
        let idle_cmd = be.build_chassis_ctrl_cmd(0.0, 0.0, false);
        assert_eq!(idle_cmd.mode_0f, 0);
        assert_eq!(idle_cmd.flag_0b, 0);
        assert_eq!(idle_cmd.charge_mos_cmd, 0);
        assert_eq!(idle_cmd.flags_23, 2);
        assert_eq!(idle_cmd.flag_24, 1);
        assert_eq!(idle_cmd.param_27, CHASSIS_PARAM_27_MAX);
        assert_eq!(idle_cmd.flag_2b, 1);

        let rev_cmd = be.build_chassis_ctrl_cmd(-0.15, 0.0, false);
        assert_eq!(rev_cmd.mode_0f, 1);
        assert_eq!(rev_cmd.flag_0b, 1);
        assert_eq!(rev_cmd.charge_mos_cmd, 1);
        assert_eq!(rev_cmd.cmd_0a, 0);
        assert_eq!(rev_cmd.flag_24, 1);
        assert_eq!(rev_cmd.flag_2b, 1);

        let fwd_cmd = be.build_chassis_ctrl_cmd(0.18, 0.0, false);
        assert_eq!(fwd_cmd.mode_0f, 1);
        assert_eq!(fwd_cmd.flag_0b, 1);
        assert_eq!(fwd_cmd.charge_mos_cmd, 1);
        assert_eq!(fwd_cmd.cmd_0a, 0);
        assert_eq!(fwd_cmd.flag_24, 1);
        assert_eq!(fwd_cmd.flag_2b, 1);

        be.set_param(ParamUpdate::BladesArmed(true)).unwrap();
        let blade_cmd = be.build_chassis_ctrl_cmd(0.0, 0.0, true);
        assert_eq!(blade_cmd.mode_0f, 1);
        assert_eq!(blade_cmd.flag_0b, 1);
        assert_eq!(blade_cmd.charge_mos_cmd, 1);
        assert_eq!(blade_cmd.cmd_0a, 1);
        assert_eq!(blade_cmd.flag_24, 1);
        assert_eq!(blade_cmd.flag_2b, 1);

        // Feed ChassisState with rc_lin = 0.0, then WheelOdomSample moving forward at 0.25 m/s.
        let ch_frame = McuFrame {
            src: ModuleId::McMcu as u8,
            dst: ModuleId::SocProxyData as u8,
            msg_type: MSG_TYPE_CHASSIS_STATE,
            sub_cmd: 0,
            seq: 1,
            payload: ChassisState::default().encode().to_vec(),
        };
        be.process_mcu_bytes(&ch_frame.encode().unwrap(), 0.02);

        let x0 = be.ekf.pose().x;
        for i in 0..5u64 {
            let odom = WheelOdomSample {
                field_00: 10.0 + (i as f64) * 0.1,
                field_08: i + 1,
                values: [0.25, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            };
            let odom_frame = McuFrame {
                src: ModuleId::McMcu as u8,
                dst: ModuleId::SocProxyData as u8,
                msg_type: MSG_TYPE_WHEEL_ODOM_DATA,
                sub_cmd: 0,
                seq: 2 + i as u16,
                payload: odom.encode().to_vec(),
            };
            be.process_mcu_bytes(&odom_frame.encode().unwrap(), 0.02);
        }
        assert!(be.ekf.pose().x > x0 + 0.08, "ekf.x did not advance: {} -> {}", x0, be.ekf.pose().x);
        assert_eq!(be.wheel_odom_rx, 5);
        assert!((be.current_wheel_vel().unwrap().0 - 0.25).abs() < 1e-6);
        let loc = be.localization_summary();
        assert_eq!(loc["hardware"]["wheel_odom_rx"].as_u64(), Some(5));
        assert!(loc["hardware"].get("ir_sensor_pair").is_some());
        assert!(loc["hardware"].get("ir_raw_2f").is_some());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn docked_mode_requires_physical_charge_and_garden_pose_allows_edge_margin() {
        let dir = std::env::temp_dir().join(format!("lm-native-dockgate-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let mut garden = GardenMap::empty_with_dirs(&dir, &dir, &dir);
        garden.charger_pose.charge_pos_0.x = 0.0;
        garden.charger_pose.charge_pos_0.y = 0.0;
        garden.charger_pose.charge_pos_0.yaw = 0.0;
        let zone: libremotion_map::ElementEntry = serde_json::from_value(serde_json::json!({
            "id": 1,
            "points": [2.0, -2.0, 6.0, -2.0, 6.0, 2.0, 2.0, 2.0]
        }))
        .unwrap();
        garden.zones.elements.push(zone);
        let cfg = NativeHardwareConfig {
            mcu_uart: dir.join("missing_mcu"),
            mcu_log_uart: dir.join("missing_mcu_log"),
            lidar_primary: dir.join("missing_l1"),
            lidar_secondary: dir.join("missing_l2"),
            imu_device: dir.join("missing_imu"),
            mcu_uid_cache_path: dir.join("mcu-uid"),
            devname_creds_path: dir.join("devname"),
            ..NativeHardwareConfig::default()
        };
        let mut be = NativeHardwareBackend::new(garden, cfg);

        // Mode stays Docked only when charging; non-charging forces Paused even near charger.
        assert_eq!(be.shadow.get_state().mode, MowerMode::Docked);
        be.shadow
            .sync_external_pose(Pose2D { x: 0.02, y: 0.01, yaw: 0.0 }, Some(false));
        assert_eq!(be.shadow.get_state().mode, MowerMode::Paused);
        be.shadow
            .sync_external_pose(Pose2D { x: 0.02, y: 0.01, yaw: 0.0 }, Some(true));
        assert_eq!(be.shadow.get_state().mode, MowerMode::Docked);
        be.shadow
            .sync_external_pose(Pose2D { x: 0.02, y: 0.01, yaw: 0.0 }, None);
        assert_eq!(be.shadow.get_state().mode, MowerMode::Docked);

        // Charger apron radius is 2.20 m, zone edge margin is 0.45 m.
        assert!(be.is_valid_garden_pose(2.10, 0.0));
        assert!(be.is_valid_garden_pose(6.35, 0.0));
        assert!(!be.is_valid_garden_pose(6.80, 0.0));
        assert!(!be.is_valid_garden_pose(0.0, -3.5));

        // Real battery_pct syncs without synthetic drift; charge_state 5 is docked but not charging.
        be.shadow.sync_external_battery_pct(28.0);
        be.last_valid_battery_pct = Some(28.0);
        be.chassis_states_rx = 1;
        be.last_chassis_state.charge_state = 5;
        let s5 = be.shadow.get_state();
        assert!((s5.battery_pct - 28.0).abs() < 0.05);
        assert!(s5.battery_voltage < 20.0, "expected synced voltage, got {}", s5.battery_voltage);
        assert!(be.last_chassis_state.is_on_dock_power());
        assert!(!be.last_chassis_state.is_actively_charging());

        be.last_chassis_state.charge_state = 2;
        assert!(be.last_chassis_state.is_on_dock_power());
        assert!(be.last_chassis_state.is_actively_charging());

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn parses_ttys3_bms_sc8815_and_cold_charge_inhibit() {
        let dir = std::env::temp_dir().join(format!("lm-native-ttys3-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let garden = GardenMap::empty_with_dirs(&dir, &dir, &dir);
        let cfg = NativeHardwareConfig {
            mcu_uart: dir.join("missing_mcu"),
            mcu_log_uart: dir.join("missing_mcu_log"),
            lidar_primary: dir.join("missing_l1"),
            lidar_secondary: dir.join("missing_l2"),
            imu_device: dir.join("missing_imu"),
            mcu_uid_cache_path: dir.join("mcu-uid"),
            devname_creds_path: dir.join("devname"),
            ..NativeHardwareConfig::default()
        };
        let mut be = NativeHardwareBackend::new(garden, cfg);
        be.chassis_states_rx = 1;
        be.last_chassis_state.charge_state = 5;
        be.last_valid_battery_pct = Some(28.0);

        let nmea_frame = crate::mcu_uart::McuFrame {
            src: ModuleId::McMcu as u8,
            dst: ModuleId::SocProxyLog as u8,
            msg_type: MSG_TYPE_MCU_PING,
            sub_cmd: 0x02,
            seq: 1,
            payload: b"$GNGSA,A,3*00\r\n".to_vec(),
        };
        be.process_mcu_log_bytes(&nmea_frame.encode().unwrap());
        assert_eq!(be.mcu_log_frames_rx, 1);
        assert!(be.last_bms_log.is_none());

        let log_lines = [
            "[01-01 04:01:29:940][44199.902][low_freq_work]CHG:[sc8815_charger_info_log-597] IV = 25.60,IC = 0.03,OV = 20.90,OC = 0.08,st0 = 0x40,st1 = 0xc0,adin = 0.00,reg:0x0e = 0xc0\r\n",
            "[01-01 04:01:35:039][44205.001][low_freq_work]CHG:[sc8815_charge_controller_on_off_switch-1185] charge stop reason: battery full charge\r\n",
            "[01-01 04:01:39:637][44209.599][link_unpack_tas][INFO] I/BIF [44208.232 blms_handler] BATTERY vol:20.95,cur:-0.05,soc:22.97,temperature:0.03\r\n",
        ];
        for (idx, line) in log_lines.iter().enumerate() {
            let f = crate::mcu_uart::McuFrame {
                src: ModuleId::McMcu as u8,
                dst: ModuleId::SocProxyLog as u8,
                msg_type: MSG_TYPE_MCU_PING,
                sub_cmd: 0x00,
                seq: 2 + idx as u16,
                payload: line.as_bytes().to_vec(),
            };
            be.process_mcu_log_bytes(&f.encode().unwrap());
        }

        let bms = be.last_bms_log.as_ref().expect("parsed BMS");
        assert!((bms.vol_v - 20.95).abs() < 1e-4);
        assert!((bms.current_a - (-0.05)).abs() < 1e-4);
        assert!((bms.raw_soc_pct - 22.97).abs() < 1e-4);
        assert!((bms.temp_c - 3.0).abs() < 1e-4);

        let sc = be.last_sc8815_log.as_ref().expect("parsed SC8815");
        assert!((sc.input_v - 25.60).abs() < 1e-4);
        assert!((sc.output_v - 20.90).abs() < 1e-4);
        assert!((sc.output_a - 0.08).abs() < 1e-4);
        assert_eq!(sc.st0, 0x40);
        assert_eq!(sc.st1, 0xC0);

        assert_eq!(
            be.last_chg_event.as_deref(),
            Some("charge stop reason: battery full charge")
        );

        // Interleaved sub_cmd 0x01 binary `mcu_nav` frame must not corrupt a split sub_cmd 0x00 CHG line.
        let split_frames = [
            (
                0x00u8,
                b"[01-01 04:01:35:040][44205.002][low_freq_work]CHG:[sc8815_charge_controller_on_off_switch-1201] disable charger ic,st = ".to_vec(),
            ),
            (0x01u8, vec![0x04, 0xFF, 0x00, 0x02, 0xAA, 0x55]),
            (0x00u8, b"3\r\n".to_vec()),
        ];
        for (idx, (sub_cmd, payload)) in split_frames.into_iter().enumerate() {
            let f = crate::mcu_uart::McuFrame {
                src: ModuleId::McMcu as u8,
                dst: ModuleId::SocProxyLog as u8,
                msg_type: MSG_TYPE_MCU_PING,
                sub_cmd,
                seq: 10 + idx as u16,
                payload,
            };
            be.process_mcu_log_bytes(&f.encode().unwrap());
        }
        assert_eq!(
            be.last_chg_event.as_deref(),
            Some("disable charger ic,st = 3")
        );

        let loc = be.localization_summary();
        assert_eq!(loc["hardware"]["mcu_log_frames_rx"].as_u64(), Some(7));
        assert_eq!(loc["hardware"]["bms"]["cold_charge_inhibit"].as_bool(), Some(true));
        let st = be.get_state();
        assert!((st.battery_voltage - 20.95).abs() < 1e-2);
        assert!(be.is_cold_charge_inhibit(st.battery_pct).is_some());

        // Regression: overflowing mcu_log_line_buf with multi-byte UTF-8 and raw 0xFF must not panic.
        let mut binary_payload = vec![0xFFu8; 1500];
        binary_payload.extend_from_slice("主控板→".as_bytes());
        binary_payload.extend(std::iter::repeat_n(b'X', 1000));
        let bin_frame = crate::mcu_uart::McuFrame {
            src: ModuleId::McMcu as u8,
            dst: ModuleId::SocProxyLog as u8,
            msg_type: MSG_TYPE_MCU_PING,
            sub_cmd: 0x00,
            seq: 99,
            payload: binary_payload,
        };
        be.process_mcu_log_bytes(&bin_frame.encode().unwrap());
        assert!(be.mcu_log_line_buf.len() <= 1024);

        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn ttys3_cold_boot_handshake_dock_battery_gate_and_local_time() {
        use std::os::unix::io::OwnedFd;
        use std::os::unix::net::UnixStream;

        let dir = std::env::temp_dir().join(format!("lm-native-b7k-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);
        fs::create_dir_all(&dir).unwrap();

        let garden = GardenMap::empty_with_dirs(&dir, &dir, &dir);
        let cfg = NativeHardwareConfig {
            mcu_uart: dir.join("missing_mcu"),
            mcu_log_uart: dir.join("missing_mcu_log"),
            lidar_primary: dir.join("missing_l1"),
            lidar_secondary: dir.join("missing_l2"),
            imu_device: dir.join("missing_imu"),
            mcu_uid_cache_path: dir.join("mcu-uid"),
            devname_creds_path: dir.join("devname"),
            ..NativeHardwareConfig::default()
        };
        let mut be = NativeHardwareBackend::new(garden, cfg);

        // /dev/ttyS3 MSG_TYPE_MCU_PING (0x2B, sub_cmd=1, [0x23]) replies with build_mcu_pong_frame
        // and must not corrupt mcu_log_line_buf.
        let (tx_sock, mut rx_sock) = UnixStream::pair().unwrap();
        rx_sock.set_nonblocking(true).unwrap();
        be.mcu_log_port = Some(File::from(OwnedFd::from(tx_sock)));
        be.mcu_log_line_buf = "CHG:[sc8815_charge_controller_on_off_switch-1] enable ".to_string();
        let ping = crate::mcu_uart::McuFrame {
            src: ModuleId::McMcu as u8,
            dst: ModuleId::SocProxyLog as u8,
            msg_type: MSG_TYPE_MCU_PING,
            sub_cmd: SUB_CMD_MCU_PING,
            seq: 5,
            payload: vec![MCU_PING_MAGIC_BYTE],
        };
        be.process_mcu_log_bytes(&ping.encode().unwrap());
        let mut wire = [0u8; 64];
        let n = rx_sock.read(&mut wire).expect("pong written to ttyS3");
        let pong = crate::mcu_uart::McuFrame::decode(&wire[..n]).expect("valid pong frame");
        assert_eq!(pong.msg_type, MSG_TYPE_MCU_PING);
        assert_eq!(pong.sub_cmd, SUB_CMD_MCU_PING);
        assert_eq!(pong.payload, vec![MCU_PING_MAGIC_BYTE]);
        assert_eq!(be.mcu_pongs_tx, 1);
        assert_eq!(
            be.mcu_log_line_buf,
            "CHG:[sc8815_charge_controller_on_off_switch-1] enable "
        );

        // MIN_DOCK_START_BATTERY_PCT gates autonomous start from dock while allowing ManualDrive/Stop.
        let dev_null = std::fs::OpenOptions::new()
            .read(true)
            .write(true)
            .open("/dev/null")
            .unwrap();
        let dev_null_lidar = dev_null.try_clone().unwrap();
        be.mcu_port = Some(dev_null);
        be.lidar_channels.push(LidarPortChannel {
            file: dev_null_lidar,
            parser: Ak1StreamParser::default(),
            assembler: Ak1ScanAssembler::default(),
        });
        be.imu_present = true;
        be.chassis_states_rx = 1;
        be.last_chassis_state.charge_state = 5;
        be.last_chassis_state.battery_val = 20;
        be.last_valid_battery_pct = Some(20.0);

        let err = be.send_command(MowerCommand::StartMowing).unwrap_err();
        assert!(err.to_string().contains("battery too low"));
        assert!(be
            .send_command(MowerCommand::ManualDrive {
                linear: 0.0,
                angular: 0.0,
                blades: false
            })
            .is_ok());
        assert!(be.send_command(MowerCommand::Stop).is_ok());

        be.last_chassis_state.battery_val = 80;
        be.last_valid_battery_pct = Some(80.0);
        assert!(be.send_command(MowerCommand::StartMowing).is_ok());

        // Check local_ymdhms_weekday returns sane calendar values for 2027-01-01T08:00:00Z.
        let (y, m, d, hh, mm, wd) = local_ymdhms_weekday(1_798_790_400);
        assert_eq!(y, 2027);
        assert_eq!(m, 1);
        assert_eq!(d, 1);
        assert!(hh < 24);
        assert!(mm < 60);
        assert!((1..=7).contains(&wd));

        let _ = fs::remove_dir_all(&dir);
    }
}
