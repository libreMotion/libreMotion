//! Clean-room `LubaMsg` protobuf codec mapped onto libreMotion's `SharedBackend`.

use crate::config::{
    unix_timestamp_ms, unix_timestamp_sec, write_json_private, MammotionCompatController,
    MammotionDeviceCreds, DEFAULT_PAIRING_WINDOW_SEC,
};
use crate::crypto::base64_decode;
use crate::pb::{decode_packed_varints, PbReader, PbValue, PbWriter};
use crate::security_filter::TransportSource;
use crate::tls::openssl_rsa_pkcs1_private_decrypt;
use libremotion_esphome::SharedBackend;
use libremotion_hw::{MowerCommand, MowerMode, MowerState, ParamUpdate, RainTactics};
use libremotion_map::{
    atomic_write_json, ElementEntry, GardenMap, NoMowerPeriodFile, PlanOptions, TaskScheduleFile,
    UserSystemParamFile,
};
use serde_json::{json, Value};
use std::net::Ipv4Addr;
use std::path::{Path, PathBuf};
use std::sync::{Mutex, OnceLock};

pub const SYNTHETIC_FW_VERSION: &str = "2.3.35.18";
pub const PRODUCT_EXT_MODEL: &str = "YUKA mini 2 800 LiDAR";
pub const PRODUCT_INT_MODEL_ID: i32 = 136;
pub const PRODUCT_INT_MODEL_STR: &str = "136";
pub const PRODUCT_MAIN_TYPE: &str = "YUKA mini 2";
pub const PRODUCT_SUB_TYPE: &str = "800";

const SYS_UPDATE_BUF_3: [i64; 5] = [3, 0, 1, 1, 5];
const ZERO_ECODE_HASH: u64 = 7_147_999_635_018_995_643;
const HASHES_PER_FRAME: usize = 60;
const COMM_POINTS_PER_FRAME: usize = 200;

/// Exact 9-module firmware version table matching YUKA mini 2 stock `2.3.35.18`.
pub const FW_MODULES_2_3_35_18: &[(i32, &str, &str)] = &[
    (202, "202-MNWheelfG4BT", "1.2.0.475 (c498c268)"),
    (201, "201-MNWheelfG4", "1.2.0.479 (71f252a4)"),
    (204, "204-MNCutterfG4BT", "1.2.0.475 (c498c268)"),
    (203, "203-MNCutterfG4", "1.2.0.485 (e72b86af)"),
    (8, "8-MNGMcuH5BT", "5.1.2.1674 (fcd1f48ef)"),
    (1, "1-MNGMcuH5", "5.1.2.3056 (322b058ef)"),
    (11, "11-YMNX5RBsp", "1.0.0.442 (abe0c6340)"),
    (12, "12-YMNX5RMidware", "6.0.0.2687 (51a5cfac)"),
    (17, "17-LdAK1", "PS2601152aPL0c020aa0MO26011330"),
];

#[derive(Default)]
struct LiveMapRecorder {
    active: bool,
    border_type: i32,
    points: Vec<[f64; 2]>,
}

fn live_recorder() -> &'static Mutex<LiveMapRecorder> {
    static REC: OnceLock<Mutex<LiveMapRecorder>> = OnceLock::new();
    REC.get_or_init(|| Mutex::new(LiveMapRecorder::default()))
}

fn record_sample_if_moved(rec: &mut LiveMapRecorder, x: f64, y: f64) {
    let should_push = match rec.points.last() {
        None => true,
        Some(prev) => (x - prev[0]).hypot(y - prev[1]) >= 0.15,
    };
    if should_push {
        rec.points.push([x, y]);
    }
}

fn build_device_fw_info() -> PbWriter {
    let mut fw = PbWriter::new();
    fw.int32(1, 1);
    fw.string(2, SYNTHETIC_FW_VERSION);
    for &(mod_type, mod_id, mod_ver) in FW_MODULES_2_3_35_18 {
        let mut item = PbWriter::new();
        item.int32(1, mod_type);
        item.string(2, mod_id);
        item.string(3, mod_ver);
        fw.message(3, &item);
    }
    fw
}

fn zone_optional_custom_name(z: &ElementEntry) -> Option<String> {
    z.extra
        .get("name")
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(str::to_string)
}

fn is_idle_for_sensitive_op(mode: MowerMode) -> bool {
    matches!(mode, MowerMode::Docked | MowerMode::Paused | MowerMode::Error)
}

/// Safely back up user garden data and clear user-editable maps, schedules, quiet hours,
/// and user system params. Never touches factory calibrations, SSH keys, firmware, or Wi-Fi.
pub async fn perform_safe_user_reset(
    backend: &SharedBackend,
    controller: Option<&MammotionCompatController>,
) -> Result<PathBuf, String> {
    let backup_path = {
        let mut guard = backend.lock().await;
        let st = guard.get_state();
        if !is_idle_for_sensitive_op(st.mode) {
            return Err("cannot reset user data while mower is actively moving".to_string());
        }

        let ts = unix_timestamp_sec();
        let bundle = guard
            .garden()
            .export_bundle()
            .map_err(|e| format!("export backup before reset failed: {}", e))?;
        let backup_dir = if Path::new("/userdata").is_dir() {
            PathBuf::from("/userdata/libremotion-backups")
        } else {
            guard.garden().backup_root()
        };
        let backup_file = backup_dir.join(format!("pre-reset-{}.json", ts));
        write_json_private(&backup_file, &bundle)?;

        let g = guard.garden_mut();
        g.zones.elements.clear();
        g.inner_boundary.elements.clear();
        g.no_go_zones.elements.clear();
        g.manual_no_go_zones.elements.clear();
        g.manual_virtual_walls.elements.clear();
        g.manual_visual_safe_zones.elements.clear();
        g.connect_road.roads.clear();
        g.connect_road.origin_connect_roads_num = 0;
        g.task_schedule = TaskScheduleFile::default();
        g.no_mower_period = NoMowerPeriodFile::default();
        g.user_system_param = UserSystemParamFile::default();

        g.save_zones().map_err(|e| e.to_string())?;
        g.save_inner_boundary().map_err(|e| e.to_string())?;
        atomic_write_json(
            &g.backup_root(),
            &g.nav_dir,
            &g.elements_dir().join("no_go_zones.json"),
            &g.no_go_zones,
        )
        .map_err(|e| e.to_string())?;
        g.save_no_go_zones().map_err(|e| e.to_string())?;
        g.save_virtual_walls().map_err(|e| e.to_string())?;
        atomic_write_json(
            &g.backup_root(),
            &g.nav_dir,
            &g.elements_dir().join("manual_visual_safe_zones.json"),
            &g.manual_visual_safe_zones,
        )
        .map_err(|e| e.to_string())?;
        g.save_connect_road().map_err(|e| e.to_string())?;
        g.save_schedules().map_err(|e| e.to_string())?;
        g.save_quiet_hours().map_err(|e| e.to_string())?;
        g.save_user_params().map_err(|e| e.to_string())?;
        guard.on_garden_mutated();
        backup_file
    };

    if let Some(ctrl) = controller {
        ctrl.set_pairing_window(true, DEFAULT_PAIRING_WINDOW_SEC);
    }
    Ok(backup_path)
}

fn schedule_safe_reboot_if_allowed() {
    #[cfg(all(target_os = "linux", not(test)))]
    {
        if std::env::var("LIBREMOTION_ALLOW_SYSTEM_REBOOT").as_deref() == Ok("1") {
            std::thread::spawn(|| {
                std::thread::sleep(std::time::Duration::from_millis(500));
                let _ = std::process::Command::new("sync").status();
                let _ = std::process::Command::new("systemctl")
                    .args(["--force", "reboot"])
                    .status();
            });
        }
    }
}

// MsgCmdType values from luba_msg.proto.
pub const MSG_TYPE_NAV: u32 = 240;
pub const MSG_TYPE_EMBED_DRIVER: u32 = 243;
pub const MSG_TYPE_EMBED_SYS: u32 = 244;
pub const MSG_TYPE_EMBED_OTA: u32 = 246;
pub const MSG_TYPE_ESP: u32 = 248;

// MsgDevice values from luba_msg.proto.
pub const DEV_COMM_ESP: u32 = 0;
pub const DEV_MAINCTL: u32 = 1;
pub const DEV_MOBILEAPP: u32 = 7;
pub const DEV_NAVIGATION: u32 = 17;

// MsgAttr values from luba_msg.proto.
pub const MSG_ATTR_RESP: u32 = 2;
pub const MSG_ATTR_REPORT: u32 = 3;

const POINTS_PER_FRAME: usize = 80;

#[derive(Debug, Clone)]
pub struct LocalNetInfo {
    pub ssid: String,
    pub mac: String,
    pub ip: Ipv4Addr,
    pub mask: Ipv4Addr,
    pub gateway: Ipv4Addr,
    pub rssi: i32,
}

impl Default for LocalNetInfo {
    fn default() -> Self {
        Self {
            ssid: "WiFi".to_string(),
            mac: "02:4c:4d:00:00:01".to_string(),
            ip: Ipv4Addr::new(0, 0, 0, 0),
            mask: Ipv4Addr::new(255, 255, 255, 0),
            gateway: Ipv4Addr::new(0, 0, 0, 0),
            rssi: -55,
        }
    }
}

pub fn read_local_net_info(iface: &str) -> LocalNetInfo {
    let mut info = LocalNetInfo::default();
    if let Ok(mac) = std::fs::read_to_string(format!("/sys/class/net/{}/address", iface)) {
        let trimmed = mac.trim();
        if !trimmed.is_empty() {
            info.mac = trimmed.to_string();
        }
    }
    #[cfg(target_os = "linux")]
    {
        if let Ok(route) = std::fs::read_to_string("/proc/net/route") {
            for line in route.lines().skip(1) {
                let cols: Vec<&str> = line.split_whitespace().collect();
                if cols.len() >= 3 && cols[0] == iface && cols[1] == "00000000" {
                    if let Ok(v) = u32::from_str_radix(cols[2], 16) {
                        info.gateway = Ipv4Addr::from(v.to_le_bytes());
                        break;
                    }
                }
            }
        }
        if let Ok(out) = std::fs::read_to_string(format!("/run/wpa_supplicant-{}.conf", iface)) {
            for line in out.lines() {
                let t = line.trim();
                if let Some(rest) = t.strip_prefix("ssid=\"") {
                    if let Some(ssid) = rest.strip_suffix('"') {
                        info.ssid = ssid.to_string();
                        break;
                    }
                }
            }
        }
        if let Some((ip, mask)) = query_ipv4_ioctl(iface) {
            info.ip = ip;
            info.mask = mask;
        }
    }
    info
}

#[cfg(target_os = "linux")]
fn query_ipv4_ioctl(iface: &str) -> Option<(Ipv4Addr, Ipv4Addr)> {
    use std::ffi::{c_int, c_ulong, c_void};
    use std::os::unix::io::{AsRawFd, FromRawFd, OwnedFd};

    const AF_INET: c_int = 2;
    const SOCK_DGRAM: c_int = 2;
    const SIOCGIFADDR: c_ulong = 0x8915;
    const SIOCGIFNETMASK: c_ulong = 0x891b;

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct SockAddrIn {
        sin_family: u16,
        sin_port: u16,
        sin_addr: [u8; 4],
        sin_zero: [u8; 8],
    }

    #[repr(C)]
    struct IfReq {
        ifr_name: [u8; 16],
        ifr_addr: SockAddrIn,
        _pad: [u8; 8],
    }

    extern "C" {
        fn socket(domain: c_int, ty: c_int, protocol: c_int) -> c_int;
        fn ioctl(fd: c_int, request: c_ulong, ...) -> c_int;
    }

    let raw_fd = unsafe { socket(AF_INET, SOCK_DGRAM, 0) };
    if raw_fd < 0 {
        return None;
    }
    let fd = unsafe { OwnedFd::from_raw_fd(raw_fd) };
    let mut name = [0u8; 16];
    let bytes = iface.as_bytes();
    let copy_len = bytes.len().min(15);
    name[..copy_len].copy_from_slice(&bytes[..copy_len]);

    let call = |req: c_ulong| -> Option<Ipv4Addr> {
        let mut ifr = IfReq {
            ifr_name: name,
            ifr_addr: SockAddrIn {
                sin_family: 0,
                sin_port: 0,
                sin_addr: [0; 4],
                sin_zero: [0; 8],
            },
            _pad: [0; 8],
        };
        if unsafe { ioctl(fd.as_raw_fd(), req, &mut ifr as *mut _ as *mut c_void) } == 0 {
            Some(Ipv4Addr::from(ifr.ifr_addr.sin_addr))
        } else {
            None
        }
    };

    let ip = call(SIOCGIFADDR)?;
    let mask = call(SIOCGIFNETMASK).unwrap_or(Ipv4Addr::new(255, 255, 255, 0));
    Some((ip, mask))
}

pub fn mower_mode_to_device_state(mode: MowerMode) -> i32 {
    match mode {
        MowerMode::Docked => 11,
        MowerMode::Mowing => 1,
        MowerMode::Paused => 2,
        MowerMode::Returning => 5,
        MowerMode::Error => 4,
    }
}

fn fnv1a_64(s: &str) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for b in s.bytes() {
        h ^= b as u64;
        h = h.wrapping_mul(0x0100_0000_01b3);
    }
    if h == 0 { 1 } else { h }
}

fn zone_hash(el_hash: u64, id: i64) -> u64 {
    if el_hash != 0 {
        el_hash
    } else {
        fnv1a_64(&format!("zone:{}", id))
    }
}

fn obs_hash(el_hash: u64, idx: usize) -> u64 {
    if el_hash != 0 {
        el_hash
    } else {
        fnv1a_64(&format!("obs:{}", idx))
    }
}

fn road_hash(r_hash: u64, idx: usize) -> u64 {
    if r_hash != 0 {
        r_hash
    } else {
        fnv1a_64(&format!("road:{}", idx))
    }
}

fn wrap_luba_with_echo(
    msgtype: u32,
    sender: u32,
    rcver: u32,
    msgattr: u32,
    seqs: i32,
    sub_cmd_echo: i64,
    sub_field: u32,
    sub_msg: &PbWriter,
) -> Vec<u8> {
    let mut w = PbWriter::new();
    w.uint32(1, msgtype);
    w.uint32(2, sender);
    w.uint32(3, rcver);
    w.uint32(4, msgattr);
    w.int32(5, seqs);
    w.int32(6, 1);
    w.int64(7, sub_cmd_echo);
    w.message(sub_field, sub_msg);
    w.uint64(15, unix_timestamp_ms());
    w.into_bytes()
}

fn wrap_luba(
    msgtype: u32,
    sender: u32,
    rcver: u32,
    msgattr: u32,
    seqs: i32,
    sub_field: u32,
    sub_msg: &PbWriter,
) -> Vec<u8> {
    wrap_luba_with_echo(msgtype, sender, rcver, msgattr, seqs, 1, sub_field, sub_msg)
}

pub fn murmur64b_61(data: &[u8]) -> u64 {
    const M: u32 = 0x5bd1_e995;
    let len = data.len();
    let mut h1: u32 = (len as u32) ^ 0x61;
    let mut h2: u32 = 0;
    let mut i = 0;
    while len - i >= 8 {
        let mut k1 = u32::from_le_bytes([data[i], data[i + 1], data[i + 2], data[i + 3]]);
        k1 = k1.wrapping_mul(M);
        k1 ^= k1 >> 24;
        k1 = k1.wrapping_mul(M);
        h1 = h1.wrapping_mul(M) ^ k1;

        let mut k2 = u32::from_le_bytes([data[i + 4], data[i + 5], data[i + 6], data[i + 7]]);
        k2 = k2.wrapping_mul(M);
        k2 ^= k2 >> 24;
        k2 = k2.wrapping_mul(M);
        h2 = h2.wrapping_mul(M) ^ k2;
        i += 8;
    }
    let rem = len - i;
    if rem >= 4 {
        let mut k1 = u32::from_le_bytes([data[i], data[i + 1], data[i + 2], data[i + 3]]);
        k1 = k1.wrapping_mul(M);
        k1 ^= k1 >> 24;
        k1 = k1.wrapping_mul(M);
        h1 = h1.wrapping_mul(M) ^ k1;
        i += 4;
    }
    let rem = len - i;
    if rem == 3 {
        h2 ^= (data[i + 2] as u32) << 16;
    }
    if rem >= 2 {
        h2 ^= (data[i + 1] as u32) << 8;
    }
    if rem >= 1 {
        h2 ^= data[i] as u32;
        h2 = h2.wrapping_mul(M);
    }
    h1 = (h1 ^ (h2 >> 18)).wrapping_mul(M);
    h2 = (h2 ^ (h1 >> 22)).wrapping_mul(M);
    h1 = (h1 ^ (h2 >> 17)).wrapping_mul(M);
    h2 = (h2 ^ (h1 >> 19)).wrapping_mul(M);
    (((h1 as u64) << 32) | (h2 as u64)) & 0x7fff_ffff_ffff_ffff
}

pub fn murmur64b_u64_slice(vals: &[u64]) -> u64 {
    let mut buf = Vec::with_capacity(vals.len() * 8);
    for &v in vals {
        buf.extend_from_slice(&v.to_le_bytes());
    }
    murmur64b_61(&buf)
}

pub fn murmur64b_i64_slice(vals: &[i64]) -> u64 {
    let mut buf = Vec::with_capacity(vals.len() * 8);
    for &v in vals {
        buf.extend_from_slice(&v.to_le_bytes());
    }
    murmur64b_61(&buf)
}

fn zone_visual_hash(el: &ElementEntry) -> u64 {
    if el.hash_visual != 0 {
        el.hash_visual
    } else {
        zone_hash(el.hash, el.id)
    }
}

fn obs_visual_hash(el: &ElementEntry, idx: usize) -> u64 {
    if el.hash_visual != 0 {
        el.hash_visual
    } else {
        obs_hash(el.hash, idx)
    }
}

fn element_matches_hash(el: &ElementEntry, target: u64, fallback: u64) -> bool {
    target != 0
        && (fallback == target
            || (el.hash != 0 && el.hash == target)
            || (el.hash_visual != 0 && el.hash_visual == target))
}

/// Convert internal ENU yaw in radians (0 = +X Right, +pi/2 = +Y Up, CCW+)
/// to Mammotion App `real_toward` degrees (0 = +Y Up, +90 = +X Right, CW+, (-180, 180]).
pub fn enu_yaw_to_app_toward_deg(yaw_rad: f64) -> f64 {
    let d = std::f64::consts::FRAC_PI_2 - yaw_rad;
    d.sin().atan2(d.cos()).to_degrees()
}

fn build_sys_update_buf_1(garden: &GardenMap) -> [i64; 17] {
    let has_map = !garden.zones.elements.is_empty();
    let ch = &garden.charger_pose.charge_pos_0;
    let cx = (ch.x * 10000.0).round() as i64;
    let cy = (ch.y * 10000.0).round() as i64;
    let ctoward = enu_yaw_to_app_toward_deg(ch.yaw).trunc() as i64;
    [
        1,
        17,
        0,
        ctoward,
        0,
        0,
        0,
        cx,
        cy,
        if has_map { 1 } else { 0 },
        0,
        0,
        2,
        0,
        0,
        0,
        0,
    ]
}

#[derive(Debug, Clone)]
pub struct ReportMapContext {
    pub has_map: bool,
    pub bol_hash: u64,
    pub active_zone_hash: u64,
    pub ub_zone_hash: u64,
    pub init_cfg_hash: u64,
    pub ub_ecode_hash: u64,
    pub texture_hash: Option<String>,
}

impl ReportMapContext {
    pub fn from_garden(garden: &GardenMap, state: &MowerState) -> Self {
        let bol_hash = compute_bol_hash(garden);
        let has_map = bol_hash != 0;
        let active_zone_hash = if matches!(state.mode, MowerMode::Mowing | MowerMode::Paused) {
            garden
                .zones
                .elements
                .first()
                .map(zone_visual_hash)
                .unwrap_or(0)
        } else {
            0
        };
        let ub_zone_hash = murmur64b_i64_slice(&SYS_UPDATE_BUF_3);
        let init_cfg_hash = murmur64b_i64_slice(&build_sys_update_buf_1(garden));
        let texture_hash = if has_map {
            garden.upload_texture_hash.clone()
        } else {
            None
        };
        Self {
            has_map,
            bol_hash,
            active_zone_hash,
            ub_zone_hash,
            init_cfg_hash,
            ub_ecode_hash: ZERO_ECODE_HASH,
            texture_hash,
        }
    }
}

fn build_dock_boundary_points(garden: &GardenMap) -> [(f32, f32); 5] {
    let ch = &garden.charger_pose.charge_pos_0;
    let cos_y = ch.yaw.cos();
    let sin_y = ch.yaw.sin();
    let local = [
        (2.0025_f64, 1.1976_f64),
        (2.0025_f64, -1.1976_f64),
        (-0.7313_f64, -1.1976_f64),
        (-0.7313_f64, 1.1976_f64),
        (2.0025_f64, 1.1976_f64),
    ];
    local.map(|(lx, ly)| {
        let wx = ch.x + lx * cos_y - ly * sin_y;
        let wy = ch.y + lx * sin_y + ly * cos_y;
        (wx as f32, wy as f32)
    })
}

pub fn build_rapid_state_luba(state: &MowerState, ctx: &ReportMapContext, seqs: i32) -> Vec<u8> {
    let toward_deg = enu_yaw_to_app_toward_deg(state.pose.yaw);
    let raw: [i64; 17] = [
        4, // RTK/localization fix quality = FIX
        4, // pos_level
        24, // satellites_total
        0, // rtk_age
        100, // lat_std * 10000
        100, // lon_std * 10000
        20, // satellites_l2
        (state.pose.x * 10000.0).round() as i64,
        (state.pose.y * 10000.0).round() as i64,
        (toward_deg * 10000.0).round() as i64,
        11, // pos_type (LiDAR SLAM)
        ctx.active_zone_hash as i64,
        ctx.bol_hash as i64,
        0,
        0,
        (20i64 << 8) | 24,
        2i64 << 8, // fuse_status
    ];

    let mut vio = PbWriter::new();
    vio.double(1, state.pose.x);
    vio.double(2, state.pose.y);
    vio.double(3, toward_deg);
    vio.int32(4, 2);

    let mut rapid = PbWriter::new();
    rapid.packed_int64(1, &raw);
    rapid.message(3, &vio);

    let mut sys = PbWriter::new();
    sys.message(25, &rapid);

    wrap_luba(
        MSG_TYPE_EMBED_SYS,
        DEV_MAINCTL,
        DEV_MOBILEAPP,
        MSG_ATTR_REPORT,
        seqs,
        10,
        &sys,
    )
}

fn build_report_info_data(
    state: &MowerState,
    ctx: &ReportMapContext,
    net: &LocalNetInfo,
) -> PbWriter {
    let dev_state = mower_mode_to_device_state(state.mode);
    let charge_state = if state.docked && !state.charging {
        5
    } else if state.charging {
        2
    } else {
        0
    };

    let mut conn = PbWriter::new();
    conn.int32(1, 2); // Wi-Fi IoT mode
    conn.int32(3, net.rssi);
    conn.int32(6, 1); // IoT online
    conn.int32(7, 1);
    conn.int32(10, 1);
    conn.int32(11, 1);
    conn.int32(12, 1);
    conn.int32(13, 1);

    let mut dev_status = PbWriter::new();
    dev_status.int32(1, dev_state);
    dev_status.int32(2, charge_state);
    dev_status.int32(3, state.battery_pct.round().clamp(0.0, 100.0) as i32);
    dev_status.int64(6, unix_timestamp_sec() as i64);
    dev_status.int32(7, 1);

    let mut rtk = PbWriter::new();
    rtk.int32(1, 4);
    rtk.int32(2, 4);
    rtk.int32(3, 24);
    rtk.int32(10, 20);

    let toward_deg = enu_yaw_to_app_toward_deg(state.pose.yaw);
    let mut loc = PbWriter::new();
    loc.int32(1, (state.pose.x * 10000.0).round() as i32);
    loc.int32(2, (state.pose.y * 10000.0).round() as i32);
    loc.int32(3, (toward_deg * 10000.0).round() as i32);
    loc.int32(4, 11); // LiDAR SLAM
    if ctx.active_zone_hash != 0 {
        loc.int64(5, ctx.active_zone_hash as i64);
    }
    loc.int64(6, ctx.bol_hash as i64);

    let total_area = state.total_lawn_area_m2.round().clamp(0.0, 65000.0) as i32;
    let done_area = (state.total_lawn_area_m2 * (state.progress_pct as f64 / 100.0))
        .round()
        .clamp(0.0, 65000.0) as i32;
    let plan_active = if matches!(state.mode, MowerMode::Mowing | MowerMode::Paused) {
        1
    } else {
        0
    };
    let mut work = PbWriter::new();
    work.int32(1, plan_active);
    work.int64(2, if ctx.has_map { 1 } else { 0 });
    work.int32(
        3,
        ((total_area.max(1) * 90) << 16) | (state.progress_pct.round().clamp(0.0, 100.0) as i32),
    );
    work.int32(4, ((done_area & 0xFFFF) << 16) | (total_area & 0xFFFF));
    work.int64(9, if ctx.has_map { 1 } else { 0 });
    if plan_active != 0 {
        work.int32(10, (state.pose.x * 10000.0).round() as i32);
        work.int32(11, (state.pose.y * 10000.0).round() as i32);
    }
    work.int64(12, ctx.ub_zone_hash as i64);
    work.int64(14, ctx.init_cfg_hash as i64);
    work.int64(15, ctx.ub_ecode_hash as i64);
    work.int64(17, 1);
    work.int32(20, state.settings.cutting_height_mm as i32);
    work.message(21, &PbWriter::new());
    work.float_always(23, -1.0);
    if let Some(ref tex) = ctx.texture_hash {
        let mut tm = PbWriter::new();
        tm.string(1, tex);
        work.message(24, &tm);
    }

    let fw = build_device_fw_info();

    let mut cutter = PbWriter::new();
    cutter.int32(1, 0);
    cutter.int32(2, state.blade_rpm.round() as i32);

    let mut rep = PbWriter::new();
    rep.message(1, &conn);
    rep.message(2, &dev_status);
    rep.message(3, &rtk);
    rep.message(4, &loc);
    rep.message(5, &work);
    rep.message(6, &fw);
    rep.message(12, &cutter);
    rep
}

pub fn build_report_info_luba(
    state: &MowerState,
    ctx: &ReportMapContext,
    net: &LocalNetInfo,
    seqs: i32,
) -> Vec<u8> {
    let rep = build_report_info_data(state, ctx, net);
    let mut sys = PbWriter::new();
    sys.message(39, &rep);
    wrap_luba(
        MSG_TYPE_EMBED_SYS,
        DEV_MAINCTL,
        DEV_MOBILEAPP,
        MSG_ATTR_REPORT,
        seqs,
        10,
        &sys,
    )
}

fn collect_map_hashes(garden: &GardenMap) -> Vec<u64> {
    let mut hashes = Vec::new();
    for el in &garden.zones.elements {
        hashes.push(zone_visual_hash(el));
    }
    for (idx, el) in garden.inner_boundary.elements.iter().enumerate() {
        hashes.push(obs_visual_hash(el, idx));
    }
    let wall_base = garden.inner_boundary.elements.len();
    for (idx, el) in garden.manual_virtual_walls.elements.iter().enumerate() {
        hashes.push(obs_visual_hash(el, wall_base + idx));
    }
    let nogo_base = wall_base + garden.manual_virtual_walls.elements.len();
    for (idx, el) in garden.manual_no_go_zones.elements.iter().enumerate() {
        hashes.push(obs_visual_hash(el, nogo_base + idx));
    }
    let svg_base = nogo_base + garden.manual_no_go_zones.elements.len();
    for (idx, el) in garden.svg_polygon.elements.iter().enumerate() {
        hashes.push(obs_visual_hash(el, svg_base + idx));
    }
    for (idx, road) in garden.connect_road.roads.iter().enumerate() {
        hashes.push(road_hash(road.road_hash, idx));
    }
    hashes
}

pub fn compute_bol_hash(garden: &GardenMap) -> u64 {
    let hashes = collect_map_hashes(garden);
    if hashes.is_empty() {
        0
    } else {
        murmur64b_u64_slice(&hashes)
    }
}

fn parent_zone_visual_hash(garden: &GardenMap, belong_to: i64) -> u64 {
    garden
        .zones
        .elements
        .iter()
        .find(|z| z.id == belong_to)
        .map(zone_visual_hash)
        .unwrap_or(0)
}

fn lookup_map_object(
    garden: &GardenMap,
    target_hash: u64,
) -> Option<(i32, u64, u64, String, Vec<(f32, f32)>)> {
    for el in &garden.zones.elements {
        let vh = zone_visual_hash(el);
        if element_matches_hash(el, target_hash, vh) {
            let pts = el
                .visual_polygon()
                .into_iter()
                .map(|p| (p[0] as f32, p[1] as f32))
                .collect();
            return Some((0, vh, 0, zone_optional_custom_name(el).unwrap_or_default(), pts));
        }
    }
    for (idx, el) in garden.inner_boundary.elements.iter().enumerate() {
        let vh = obs_visual_hash(el, idx);
        if element_matches_hash(el, target_hash, vh) {
            let parent = parent_zone_visual_hash(garden, el.belong_to);
            let pts = el
                .visual_polygon()
                .into_iter()
                .map(|p| (p[0] as f32, p[1] as f32))
                .collect();
            return Some((1, vh, parent, String::new(), pts));
        }
    }
    let wall_base = garden.inner_boundary.elements.len();
    for (idx, el) in garden.manual_virtual_walls.elements.iter().enumerate() {
        let vh = obs_visual_hash(el, wall_base + idx);
        if element_matches_hash(el, target_hash, vh) {
            let parent = parent_zone_visual_hash(garden, el.belong_to);
            let pts = el
                .visual_polygon()
                .into_iter()
                .map(|p| (p[0] as f32, p[1] as f32))
                .collect();
            return Some((21, vh, parent, String::new(), pts));
        }
    }
    let nogo_base = wall_base + garden.manual_virtual_walls.elements.len();
    for (idx, el) in garden.manual_no_go_zones.elements.iter().enumerate() {
        let vh = obs_visual_hash(el, nogo_base + idx);
        if element_matches_hash(el, target_hash, vh) {
            let parent = parent_zone_visual_hash(garden, el.belong_to);
            let pts = el
                .visual_polygon()
                .into_iter()
                .map(|p| (p[0] as f32, p[1] as f32))
                .collect();
            return Some((22, vh, parent, String::new(), pts));
        }
    }
    let svg_base = nogo_base + garden.manual_no_go_zones.elements.len();
    for (idx, el) in garden.svg_polygon.elements.iter().enumerate() {
        let vh = obs_visual_hash(el, svg_base + idx);
        if element_matches_hash(el, target_hash, vh) {
            let parent = parent_zone_visual_hash(garden, el.belong_to);
            let pts = el
                .visual_polygon()
                .into_iter()
                .map(|p| (p[0] as f32, p[1] as f32))
                .collect();
            return Some((26, vh, parent, String::new(), pts));
        }
    }
    for (idx, road) in garden.connect_road.roads.iter().enumerate() {
        let rh = road_hash(road.road_hash, idx);
        if target_hash != 0 && (rh == target_hash || (road.road_hash != 0 && road.road_hash == target_hash)) {
            let pts = road
                .polyline()
                .into_iter()
                .map(|p| (p[0] as f32, p[1] as f32))
                .collect();
            return Some((13, rh, 0, String::new(), pts));
        }
    }
    None
}

pub async fn handle_inbound_luba(
    raw: &[u8],
    source: TransportSource,
    creds: &MammotionDeviceCreds,
    cloud_connected: bool,
    backend: &SharedBackend,
) -> Vec<Vec<u8>> {
    handle_inbound_luba_with_ctx(raw, source, creds, cloud_connected, backend, None, None).await
}

pub async fn handle_inbound_luba_with_ctx(
    raw: &[u8],
    source: TransportSource,
    creds: &MammotionDeviceCreds,
    cloud_connected: bool,
    backend: &SharedBackend,
    mut ble_sig_verified: Option<&mut bool>,
    controller: Option<&MammotionCompatController>,
) -> Vec<Vec<u8>> {
    let mut r = PbReader::new(raw);
    let mut sender = DEV_MOBILEAPP;
    let mut seqs = 0i32;
    let mut sub_cmd_echo = 1i64;
    let mut payload_field: Option<(u32, &[u8])> = None;

    while let Ok(Some((field, val))) = r.next_field() {
        match field {
            2 => {
                if let Some(v) = val.as_u32() {
                    sender = v;
                }
            }
            5 => {
                if let Some(v) = val.as_i32() {
                    seqs = v;
                }
            }
            7 => {
                if let Some(v) = val.as_i64() {
                    sub_cmd_echo = v;
                }
            }
            8 | 10 | 11 | 12 | 13 | 14 => {
                if let Some(b) = val.as_bytes() {
                    payload_field = Some((field, b));
                }
            }
            _ => {}
        }
    }

    let Some((top_tag, inner_bytes)) = payload_field else {
        return Vec::new();
    };
    let mut ir = PbReader::new(inner_bytes);
    let Ok(Some((sub_tag, sub_val))) = ir.next_field() else {
        return Vec::new();
    };
    let sub_bytes = sub_val.as_bytes().unwrap_or(&[]);

    let wrap_luba = |msgtype: u32,
                     msg_sender: u32,
                     rcver: u32,
                     msgattr: u32,
                     msg_seqs: i32,
                     sub_field: u32,
                     sub_msg: &PbWriter| {
        wrap_luba_with_echo(
            msgtype,
            msg_sender,
            rcver,
            msgattr,
            msg_seqs,
            sub_cmd_echo,
            sub_field,
            sub_msg,
        )
    };

    match (top_tag, sub_tag) {
        // MctlOta.getInfoReq (13, 1) -> read-only synthetic version reply.
        (13, 1) => {
            let mut req_type = 0u32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 1 {
                    req_type = v.as_u32().unwrap_or(0);
                }
            }
            let mut base = PbWriter::new();
            base.string(1, SYNTHETIC_FW_VERSION);
            let mut rsp = PbWriter::new();
            rsp.int32(1, 0);
            rsp.uint32(2, req_type);
            rsp.message(3, &base);
            let mut ota = PbWriter::new();
            ota.message(2, &rsp);
            vec![wrap_luba(
                MSG_TYPE_EMBED_OTA,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                13,
                &ota,
            )]
        }

        // MctlSys.device_fw_info query (10, 31) and report/reply (10, 32)
        (10, 31) | (10, 32) => {
            let fw = build_device_fw_info();
            let mut sys = PbWriter::new();
            sys.message(32, &fw);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                10,
                &sys,
            )]
        }

        // MctlSys.device_product_type_info_t (10, 36)
        (10, 36) => {
            let mut pt = PbWriter::new();
            pt.int32(1, PRODUCT_INT_MODEL_ID);
            pt.string(2, PRODUCT_EXT_MODEL);
            pt.string(3, PRODUCT_INT_MODEL_STR);
            let mut sys = PbWriter::new();
            sys.message(36, &pt);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                10,
                &sys,
            )]
        }

        // MctlSys.report_info_cfg (38), SysCommCmd (12), SysWorkState (2), SysMowInfo (11)
        (10, 38) | (10, 12) | (10, 2) | (10, 11) => {
            let net = read_local_net_info("wlan0");
            let (st, ctx, buf1) = {
                let guard = backend.lock().await;
                let s = guard.get_state();
                let c = ReportMapContext::from_garden(guard.garden(), &s);
                let b1 = build_sys_update_buf_1(guard.garden());
                (s, c, b1)
            };
            let rep = build_report_info_data(&st, &ctx, &net);
            let mut sys_rep = PbWriter::new();
            sys_rep.message(39, &rep);
            if sub_tag == 12 {
                let mut comm = PbWriter::new();
                let mut context = 0i32;
                let mut sr = PbReader::new(sub_bytes);
                while let Ok(Some((f, v))) = sr.next_field() {
                    if matches!(f, 1 | 2 | 3) {
                        if let Some(x) = v.as_i32() {
                            if f == 3 {
                                context = x;
                            }
                            comm.int32(f, x);
                        }
                    }
                }
                let mut sys_comm = PbWriter::new();
                sys_comm.message(12, &comm);

                let mut update_buf = PbWriter::new();
                if context == 3 {
                    update_buf.packed_int64(1, &buf1);
                } else if context == 2 {
                    update_buf.packed_int64(1, &[2, 0]);
                } else {
                    update_buf.packed_int64(1, &SYS_UPDATE_BUF_3);
                }
                let mut sys_upd = PbWriter::new();
                sys_upd.message(27, &update_buf);

                vec![
                    wrap_luba(
                        MSG_TYPE_EMBED_SYS,
                        DEV_MAINCTL,
                        sender,
                        MSG_ATTR_RESP,
                        seqs,
                        10,
                        &sys_comm,
                    ),
                    wrap_luba(
                        MSG_TYPE_EMBED_SYS,
                        DEV_MAINCTL,
                        sender,
                        MSG_ATTR_REPORT,
                        seqs.wrapping_add(1),
                        10,
                        &sys_upd,
                    ),
                    wrap_luba(
                        MSG_TYPE_EMBED_SYS,
                        DEV_MAINCTL,
                        sender,
                        MSG_ATTR_REPORT,
                        seqs.wrapping_add(2),
                        10,
                        &sys_rep,
                    ),
                ]
            } else {
                vec![
                    wrap_luba(
                        MSG_TYPE_EMBED_SYS,
                        DEV_MAINCTL,
                        sender,
                        MSG_ATTR_REPORT,
                        seqs,
                        10,
                        &sys_rep,
                    ),
                    build_rapid_state_luba(&st, &ctx, seqs.wrapping_add(1)),
                ]
            }
        }

        // MctlSys.SysBorder (10, 15): start/stop/pause live boundary recording.
        (10, 15) => {
            let cmd = sub_val.as_i32().unwrap_or(0);
            let pose = backend.lock().await.snapshot_pose();
            if let Ok(mut rec) = live_recorder().lock() {
                match cmd {
                    1 => {
                        rec.active = true;
                        rec.points.clear();
                        record_sample_if_moved(&mut rec, pose.x, pose.y);
                    }
                    0 | 2 | 3 => {
                        rec.active = false;
                    }
                    _ => {}
                }
            }
            let mut sys = PbWriter::new();
            sys.int32(15, cmd);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                10,
                &sys,
            )]
        }

        // MctlSys.SysDelJobPlan (10, 20)
        (10, 20) => {
            let mut device_id = String::new();
            let mut plan_id = String::new();
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => device_id = v.as_str().unwrap_or("").to_string(),
                    2 => plan_id = v.as_str().unwrap_or("").to_string(),
                    _ => {}
                }
            }
            {
                let mut guard = backend.lock().await;
                let g = guard.garden_mut();
                let before = g.task_schedule.subtasks.len();
                g.task_schedule.subtasks.retain(|k, val| {
                    if !k.starts_with("subtask") {
                        return true;
                    }
                    let id = val.get("taskId").and_then(Value::as_str).unwrap_or("");
                    plan_id.is_empty() || (id != plan_id && k != &plan_id)
                });
                if g.task_schedule.subtasks.len() != before {
                    let remaining = g
                        .task_schedule
                        .subtasks
                        .keys()
                        .filter(|k| k.starts_with("subtask"))
                        .count();
                    g.task_schedule.total_schedule_num = remaining;
                    let _ = g.save_schedules();
                }
            }
            let mut ack = PbWriter::new();
            ack.string(1, &device_id);
            ack.string(2, &plan_id);
            let mut sys = PbWriter::new();
            sys.message(20, &ack);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                10,
                &sys,
            )]
        }

        // MctlSys.SysResetSystemStatus / safe idle-gated soft reboot (10, 23)
        (10, 23) => {
            let mode = backend.lock().await.get_state().mode;
            let ok = is_idle_for_sensitive_op(mode);
            if ok {
                schedule_safe_reboot_if_allowed();
            }
            let mut rsp = PbWriter::new();
            rsp.int32(1, if ok { 0 } else { 1 });
            let mut sys = PbWriter::new();
            sys.message(24, &rsp);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                10,
                &sys,
            )]
        }

        // MctlSys.reset blade wear counter (10, 47 -> 48)
        (10, 47) => {
            let mut guard = backend.lock().await;
            guard
                .garden_mut()
                .user_system_param
                .set_i64("blade_used_time_sec", 0);
            let _ = guard.garden().save_user_params();
            let mut rsp = PbWriter::new();
            rsp.int32(1, 0);
            let mut sys = PbWriter::new();
            sys.message(48, &rsp);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                10,
                &sys,
            )]
        }

        // MctlSys.safe idle-gated user-data reset (10, 49)
        (10, 49) => {
            let status = match perform_safe_user_reset(backend, controller).await {
                Ok(_) => 0,
                Err(_) => 1,
            };
            let mut rsp = PbWriter::new();
            rsp.int32(1, status);
            let mut sys = PbWriter::new();
            sys.message(24, &rsp);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                10,
                &sys,
            )]
        }

        // MctlSys.user_set_blade_used_warn_time (10, 50)
        (10, 50) => {
            let mut warn_hours = 0i32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 1 {
                    warn_hours = v.as_i32().unwrap_or(0);
                }
            }
            {
                let mut guard = backend.lock().await;
                guard
                    .garden_mut()
                    .user_system_param
                    .set_i64("blade_used_warn_time", warn_hours as i64);
                let _ = guard.garden().save_user_params();
            }
            let mut rsp = PbWriter::new();
            rsp.int32(1, warn_hours);
            let mut sys = PbWriter::new();
            sys.message(50, &rsp);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                10,
                &sys,
            )]
        }

        // MctlSys.remote_reset_req_t (10, 65 -> 66): safe idle-gated soft reboot only.
        (10, 65) => {
            let mut req_type = 0i32;
            let mut req_id = 0i64;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => req_type = v.as_i32().unwrap_or(0),
                    2 => req_id = v.as_i64().unwrap_or(0),
                    _ => {}
                }
            }
            let mode = backend.lock().await.get_state().mode;
            let ok = is_idle_for_sensitive_op(mode);
            if ok {
                schedule_safe_reboot_if_allowed();
            }
            let mut rsp = PbWriter::new();
            rsp.int32(1, req_type);
            rsp.int64(2, req_id);
            rsp.uint32(3, if ok { 0 } else { 1 });
            let mut sys = PbWriter::new();
            sys.message(66, &rsp);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                10,
                &sys,
            )]
        }

        // MctlSys.self_check_info_req (10, 70 -> 71)
        (10, 70) => {
            let mut check_id = 0i32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 1 {
                    check_id = v.as_i32().unwrap_or(0);
                }
            }
            let mut item = PbWriter::new();
            item.int32(1, if check_id > 0 { check_id } else { 1 });
            item.uint32(2, 1); // PASS
            let mut rsp = PbWriter::new();
            rsp.uint32(1, 0);
            rsp.int32(2, 1);
            rsp.message(3, &item);
            let mut sys = PbWriter::new();
            sys.message(71, &rsp);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                10,
                &sys,
            )]
        }

        // MctlSys.app_batch_query_req (10, 83 -> 84)
        (10, 83) => {
            let mut req_ids: Vec<u32> = Vec::new();
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 2 {
                    match v {
                        PbValue::Varint(x) => req_ids.push(x as u32),
                        PbValue::Bytes(packed) => {
                            if let Ok(vals) = decode_packed_varints(packed) {
                                req_ids.extend(vals.into_iter().map(|x| x as u32));
                            }
                        }
                        _ => {}
                    }
                }
            }
            if req_ids.is_empty() {
                req_ids = (1..=11).collect();
            }
            let (st, params) = {
                let guard = backend.lock().await;
                (guard.get_state(), guard.garden().user_system_param.clone())
            };
            let mut rsp = PbWriter::new();
            rsp.int32(1, 0);
            for id in req_ids {
                let mut cfg = PbWriter::new();
                cfg.uint32(1, id);
                match id {
                    1 => {
                        let mut rain = PbWriter::new();
                        rain.int32(1, if st.settings.rain_protection { 1 } else { 0 });
                        rain.int32(2, st.settings.rain_tactics.to_code() as i32);
                        cfg.message(3, &rain);
                    }
                    2 => {
                        let mut led = PbWriter::new();
                        led.int32(1, params.get_i64("batch_side_led").unwrap_or(1) as i32);
                        cfg.message(4, &led);
                    }
                    3 => {
                        let mut voice = PbWriter::new();
                        voice.int32(1, params.get_i64("audio_volume").unwrap_or(70) as i32);
                        voice.int32(2, params.get_i64("audio_lang").unwrap_or(0) as i32);
                        cfg.message(5, &voice);
                    }
                    4 => {
                        let mut light = PbWriter::new();
                        let mode_val = if st.settings.headlights {
                            1
                        } else if st.settings.auto_headlights {
                            2
                        } else {
                            0
                        };
                        light.int32(1, mode_val);
                        light.bool_field(4, st.headlights_active || st.settings.headlights);
                        cfg.message(6, &light);
                    }
                    5 => {
                        let mut uturn = PbWriter::new();
                        uturn.int32(1, params.get_i64("batch_uturn_mode").unwrap_or(0) as i32);
                        cfg.message(7, &uturn);
                    }
                    6 => {
                        let mut ret = PbWriter::new();
                        ret.int32(1, params.get_i64("batch_return_mode").unwrap_or(0) as i32);
                        cfg.message(8, &ret);
                    }
                    7 => {
                        let mut spd = PbWriter::new();
                        spd.int32(1, params.get_i64("batch_speed_mode").unwrap_or(1) as i32);
                        cfg.message(9, &spd);
                    }
                    8 => {
                        let mut lora = PbWriter::new();
                        lora.int32(1, 0);
                        cfg.message(10, &lora);
                    }
                    9 => {
                        let mut rp = PbWriter::new();
                        rp.int32(1, if st.settings.rain_protection { 1 } else { 0 });
                        rp.int32(2, st.settings.rain_tactics.to_code() as i32);
                        rp.int32(
                            3,
                            params.get_i64("rain_delay_min").unwrap_or(60) as i32,
                        );
                        cfg.message(11, &rp);
                    }
                    10 => {
                        let mut cp = PbWriter::new();
                        cp.int32(1, i32::from(st.settings.child_protection));
                        cp.int32(2, params.get_i64("batch_child_pro_mode").unwrap_or(0) as i32);
                        cfg.message(12, &cp);
                    }
                    11 => {
                        let mut rm = PbWriter::new();
                        rm.int32(1, i32::from(st.settings.reverse_safety_mode));
                        rm.int32(2, params.get_i64("batch_reverse_mode_arg").unwrap_or(0) as i32);
                        cfg.message(13, &rm);
                    }
                    _ => continue,
                }
                rsp.message(2, &cfg);
            }
            let mut sys = PbWriter::new();
            sys.message(84, &rsp);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                10,
                &sys,
            )]
        }

        // MctlSys.app_batch_set_req (10, 85 -> 86)
        (10, 85) => {
            let mut results = Vec::new();
            let mut sr = PbReader::new(sub_bytes);
            let mut guard = backend.lock().await;
            let mut params_dirty = false;
            while let Ok(Some((f, v))) = sr.next_field() {
                if f != 2 {
                    continue;
                }
                let Some(cfg_bytes) = v.as_bytes() else {
                    continue;
                };
                let mut cr = PbReader::new(cfg_bytes);
                let mut cfg_id = 0u32;
                let mut inner_opt: Option<(u32, &[u8])> = None;
                while let Ok(Some((cf, cv))) = cr.next_field() {
                    if cf == 1 {
                        cfg_id = cv.as_u32().unwrap_or(0);
                    } else if (2..=13).contains(&cf) {
                        if let Some(b) = cv.as_bytes() {
                            inner_opt = Some((cf, b));
                        }
                    }
                }
                if let Some((ifield, ibytes)) = inner_opt {
                    let mut v1 = 0i32;
                    let mut v2 = 0i32;
                    let mut v3 = 0i32;
                    let mut ir = PbReader::new(ibytes);
                    while let Ok(Some((ff, fv))) = ir.next_field() {
                        match ff {
                            1 => v1 = fv.as_i32().unwrap_or(0),
                            2 => v2 = fv.as_i32().unwrap_or(0),
                            3 => v3 = fv.as_i32().unwrap_or(0),
                            _ => {}
                        }
                    }
                    match ifield {
                        3 | 11 => {
                            let _ = guard.set_param(ParamUpdate::RainProtection(v1 != 0));
                            let _ = guard.set_param(ParamUpdate::RainTactics(
                                RainTactics::from_code(v2 as i64),
                            ));
                            if ifield == 11 {
                                guard
                                    .garden_mut()
                                    .user_system_param
                                    .set_i64("rain_delay_min", v3 as i64);
                                params_dirty = true;
                            }
                        }
                        4 => {
                            guard
                                .garden_mut()
                                .user_system_param
                                .set_i64("batch_side_led", v1 as i64);
                            params_dirty = true;
                        }
                        5 => {
                            guard
                                .garden_mut()
                                .user_system_param
                                .set_i64("audio_volume", v1 as i64);
                            guard
                                .garden_mut()
                                .user_system_param
                                .set_i64("audio_lang", v2 as i64);
                            params_dirty = true;
                        }
                        6 => {
                            if v1 == 2 {
                                let _ = guard.set_param(ParamUpdate::AutoHeadlights(true));
                                let _ = guard.set_param(ParamUpdate::Headlights(false));
                            } else if v1 == 1 {
                                let _ = guard.set_param(ParamUpdate::Headlights(true));
                            } else {
                                let _ = guard.set_param(ParamUpdate::Headlights(false));
                                let _ = guard.set_param(ParamUpdate::AutoHeadlights(false));
                            }
                        }
                        7 => {
                            guard
                                .garden_mut()
                                .user_system_param
                                .set_i64("batch_uturn_mode", v1 as i64);
                            params_dirty = true;
                        }
                        8 => {
                            guard
                                .garden_mut()
                                .user_system_param
                                .set_i64("batch_return_mode", v1 as i64);
                            params_dirty = true;
                        }
                        9 => {
                            guard
                                .garden_mut()
                                .user_system_param
                                .set_i64("batch_speed_mode", v1 as i64);
                            params_dirty = true;
                        }
                        12 => {
                            let _ = guard.set_param(ParamUpdate::ChildProtection(v1 != 0));
                            guard
                                .garden_mut()
                                .user_system_param
                                .set_i64("child_safety", i64::from(v1 != 0));
                            guard
                                .garden_mut()
                                .user_system_param
                                .set_i64("batch_child_pro_mode", v2 as i64);
                            params_dirty = true;
                        }
                        13 => {
                            let _ = guard.set_param(ParamUpdate::ReverseSafetyMode(v1 != 0));
                            guard
                                .garden_mut()
                                .user_system_param
                                .set_i64("reverse_safety_mode", i64::from(v1 != 0));
                            guard
                                .garden_mut()
                                .user_system_param
                                .set_i64("batch_reverse_mode_arg", v2 as i64);
                            params_dirty = true;
                        }
                        _ => {}
                    }
                    results.push((cfg_id, 0u32));
                }
            }
            if params_dirty {
                let _ = guard.garden().save_user_params();
            }
            drop(guard);

            let mut rsp = PbWriter::new();
            rsp.int32(1, 0);
            for (id, code) in results {
                let mut item = PbWriter::new();
                item.uint32(1, id);
                item.uint32(2, code);
                rsp.message(2, &item);
            }
            let mut sys = PbWriter::new();
            sys.message(86, &rsp);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                10,
                &sys,
            )]
        }

        // MctlSys.SysKnifeControl (10, 22)
        (10, 22) => {
            let mut height = None;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 2 {
                    height = v.as_i32();
                }
            }
            if let Some(h) = height {
                let mut guard = backend.lock().await;
                let _ = guard.set_param(ParamUpdate::CuttingHeightMm(h.clamp(20, 70) as u8));
            }
            let mut ack = PbWriter::new();
            ack.int32(2, height.unwrap_or(55));
            let mut sys = PbWriter::new();
            sys.message(22, &ack);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                10,
                &sys,
            )]
        }

        // MctlSys.TimeCtrlLight (10, 28)
        (10, 28) => {
            let mut enable = None;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 2 {
                    enable = v.as_i32();
                }
            }
            if let Some(e) = enable {
                let mut guard = backend.lock().await;
                let _ = guard.set_param(ParamUpdate::Headlights(e != 0));
            }
            let mut ack = PbWriter::new();
            ack.int32(2, enable.unwrap_or(0));
            let mut sys = PbWriter::new();
            sys.message(28, &ack);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                10,
                &sys,
            )]
        }

        // Read-only ack for timezone/datetime sync without altering system clock.
        (10, 3) | (10, 4) => Vec::new(),

        // MctlNav.chargePileType (11, 12)
        (11, 12) => {
            let (cx, cy) = {
                let guard = backend.lock().await;
                let ch = &guard.garden().charger_pose.charge_pos_0;
                (ch.x as f32, ch.y as f32)
            };
            let mut cp = PbWriter::new();
            cp.int32(1, 0);
            cp.float_always(2, cx);
            cp.float_always(3, cy);
            let mut nav = PbWriter::new();
            nav.message(12, &cp);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.NavGetHashList (11, 30)
        (11, 30) => {
            let mut sub_cmd = 0i32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 2 {
                    sub_cmd = v.as_i32().unwrap_or(0);
                }
            }
            if sub_cmd == 2 {
                return Vec::new();
            }
            let hashes = if sub_cmd == 3 {
                Vec::new()
            } else {
                let guard = backend.lock().await;
                collect_map_hashes(guard.garden())
            };
            let data_hash = if hashes.is_empty() {
                0
            } else {
                murmur64b_u64_slice(&hashes)
            };
            let chunks: Vec<&[u64]> = if hashes.is_empty() {
                vec![&[]]
            } else {
                hashes.chunks(HASHES_PER_FRAME).collect()
            };
            let total_frames = chunks.len() as i32;
            let mut out = Vec::with_capacity(chunks.len());
            for (idx, chunk) in chunks.into_iter().enumerate() {
                let mut ack = PbWriter::new();
                ack.int32(1, 1);
                ack.int32(2, sub_cmd);
                ack.int32(3, total_frames);
                ack.int32(4, idx as i32 + 1);
                ack.fixed64(5, data_hash);
                ack.int32(6, (chunk.len() * 8) as i32);
                ack.int32(8, if hashes.is_empty() { 1 } else { 0 });
                for &h in chunk {
                    ack.int64_always(13, h as i64);
                }
                let mut nav = PbWriter::new();
                nav.message(31, &ack);
                out.push(wrap_luba(
                    MSG_TYPE_NAV,
                    DEV_MAINCTL,
                    sender,
                    MSG_ATTR_RESP,
                    seqs.wrapping_add(idx as i32),
                    11,
                    &nav,
                ));
            }
            out
        }

        // MctlNav.NavGetCommData (11, 32) - fetch or delete map element.
        (11, 32) => {
            let mut sub_cmd = 0i32;
            let mut action = 0i32;
            let mut req_type = 0i32;
            let mut target_hash = 0u64;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    2 => sub_cmd = v.as_i32().unwrap_or(0),
                    3 => action = v.as_i32().unwrap_or(0),
                    4 => req_type = v.as_i32().unwrap_or(0),
                    5 => target_hash = v.as_u64().unwrap_or(0),
                    _ => {}
                }
            }
            // sub_cmd == 2 is the App's frame receipt ACK; never delete on ACK.
            if sub_cmd == 2 {
                return Vec::new();
            }
            if sub_cmd == 1 && (action == 2 || action == 6) && target_hash != 0 {
                let mut guard = backend.lock().await;
                let mut removed = false;
                {
                    let g = guard.garden_mut();
                    let before_z = g.zones.elements.len();
                    g.zones
                        .elements
                        .retain(|el| !element_matches_hash(el, target_hash, zone_visual_hash(el)));
                    if g.zones.elements.len() != before_z {
                        let _ = g.save_zones();
                        removed = true;
                    }
                    let before_ib = g.inner_boundary.elements.len();
                    g.inner_boundary
                        .elements
                        .retain(|el| !element_matches_hash(el, target_hash, obs_visual_hash(el, 0)));
                    if g.inner_boundary.elements.len() != before_ib {
                        let _ = g.save_inner_boundary();
                        removed = true;
                    }
                    let before_n = g.manual_no_go_zones.elements.len();
                    g.manual_no_go_zones
                        .elements
                        .retain(|el| !element_matches_hash(el, target_hash, obs_visual_hash(el, 0)));
                    if g.manual_no_go_zones.elements.len() != before_n {
                        let _ = g.save_no_go_zones();
                        removed = true;
                    }
                    let before_w = g.manual_virtual_walls.elements.len();
                    g.manual_virtual_walls
                        .elements
                        .retain(|el| !element_matches_hash(el, target_hash, obs_visual_hash(el, 0)));
                    if g.manual_virtual_walls.elements.len() != before_w {
                        let _ = g.save_virtual_walls();
                        removed = true;
                    }
                    let before_r = g.connect_road.roads.len();
                    g.connect_road.roads.retain(|r| r.road_hash != target_hash);
                    if g.connect_road.roads.len() != before_r {
                        let _ = g.save_connect_road();
                        removed = true;
                    }
                }
                if removed {
                    guard.on_garden_mutated();
                }
                let mut ack = PbWriter::new();
                ack.int32(1, 1);
                ack.int32(2, sub_cmd);
                ack.int32(3, if removed { 0 } else { 1 });
                ack.int32(4, action);
                ack.int32(5, req_type);
                ack.fixed64(6, target_hash);
                let mut nav = PbWriter::new();
                nav.message(33, &ack);
                return vec![wrap_luba(
                    MSG_TYPE_NAV,
                    DEV_MAINCTL,
                    sender,
                    MSG_ATTR_RESP,
                    seqs,
                    11,
                    &nav,
                )];
            }
            if action == 8 && req_type == 3 && target_hash == 0 {
                let pts = {
                    let guard = backend.lock().await;
                    build_dock_boundary_points(guard.garden())
                };
                let mut ack = PbWriter::new();
                ack.int32(1, 1);
                ack.int32(4, 8);
                ack.int32(5, 3);
                ack.int32(9, 1);
                ack.int32(10, 1);
                ack.fixed64(11, 0x91);
                ack.int32(12, (pts.len() * 8) as i32);
                for (x, y) in pts {
                    let mut couple = PbWriter::new();
                    couple.float_always(1, x);
                    couple.float_always(2, y);
                    ack.message(13, &couple);
                }
                ack.message(15, &PbWriter::new());
                let mut nav = PbWriter::new();
                nav.message(33, &ack);
                return vec![wrap_luba(
                    MSG_TYPE_NAV,
                    DEV_MAINCTL,
                    sender,
                    MSG_ATTR_RESP,
                    seqs,
                    11,
                    &nav,
                )];
            }
            let obj = {
                let guard = backend.lock().await;
                lookup_map_object(guard.garden(), target_hash)
            };
            let Some((kind, actual_hash, parent_hash, name, pts)) = obj else {
                let mut ack = PbWriter::new();
                ack.int32(1, 1);
                ack.int32(2, sub_cmd);
                ack.int32(3, 1); // not found
                ack.int32(4, action);
                ack.int32(5, req_type);
                ack.fixed64(6, target_hash);
                let mut nav = PbWriter::new();
                nav.message(33, &ack);
                return vec![wrap_luba(
                    MSG_TYPE_NAV,
                    DEV_MAINCTL,
                    sender,
                    MSG_ATTR_RESP,
                    seqs,
                    11,
                    &nav,
                )];
            };

            let chunks: Vec<&[(f32, f32)]> = if pts.is_empty() {
                vec![&[]]
            } else {
                pts.chunks(COMM_POINTS_PER_FRAME).collect()
            };
            let total_frames = chunks.len() as i32;
            let mut out = Vec::with_capacity(chunks.len());
            for (idx, chunk) in chunks.into_iter().enumerate() {
                let mut ack = PbWriter::new();
                ack.int32(1, 1);
                ack.int32(2, sub_cmd);
                ack.int32(3, 0);
                ack.int32(4, action);
                ack.int32(5, kind);
                ack.fixed64(6, actual_hash);
                ack.fixed64(7, parent_hash);
                ack.int32(9, total_frames);
                ack.int32(10, idx as i32 + 1);
                ack.fixed64(11, actual_hash);
                ack.int32(12, (chunk.len() * 8) as i32);
                for &(x, y) in chunk {
                    let mut couple = PbWriter::new();
                    couple.float_always(1, x);
                    couple.float_always(2, y);
                    ack.message(13, &couple);
                }
                let mut nt = PbWriter::new();
                if !name.is_empty() {
                    nt.string(1, &name);
                }
                ack.message(15, &nt);

                let mut nav = PbWriter::new();
                nav.message(33, &ack);
                out.push(wrap_luba(
                    MSG_TYPE_NAV,
                    DEV_MAINCTL,
                    sender,
                    MSG_ATTR_RESP,
                    seqs.wrapping_add(idx as i32),
                    11,
                    &nav,
                ));
            }
            out
        }

        // MctlNav.NavBorderState / live map recording (11, 28)
        (11, 28) => {
            let mut state_cmd = 0i32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 1 {
                    state_cmd = v.as_i32().unwrap_or(0);
                }
            }
            let mut recorded_pts: Vec<[f64; 2]> = Vec::new();
            let pose = backend.lock().await.snapshot_pose();
            if let Ok(mut rec) = live_recorder().lock() {
                match state_cmd {
                    1 => {
                        rec.active = true;
                        rec.border_type = 1;
                        rec.points.clear();
                        record_sample_if_moved(&mut rec, pose.x, pose.y);
                    }
                    2 | 3 => {
                        rec.active = false;
                        recorded_pts = rec.points.clone();
                        rec.points.clear();
                    }
                    _ => {
                        if rec.active {
                            record_sample_if_moved(&mut rec, pose.x, pose.y);
                        }
                    }
                }
            }
            if recorded_pts.len() >= 3 {
                let mut guard = backend.lock().await;
                let next_id = guard
                    .garden()
                    .zones
                    .elements
                    .iter()
                    .map(|z| z.id)
                    .max()
                    .unwrap_or(0)
                    + 1;
                let mut flat = Vec::with_capacity(recorded_pts.len() * 2);
                for p in &recorded_pts {
                    flat.push(p[0]);
                    flat.push(p[1]);
                }
                let el_hash = fnv1a_64(&format!("recorded-zone:{}:{}", next_id, unix_timestamp_ms()))
                    & 0x7fff_ffff_ffff_ffff;
                let el = ElementEntry {
                    belong_to: -1,
                    element_id: next_id as u64,
                    gen_method: 1,
                    hash: el_hash,
                    hash_id: 0,
                    hash_visual: el_hash,
                    id: next_id,
                    modified: true,
                    points: flat,
                    points_num: Some(recorded_pts.len()),
                    points_visual: None,
                    extra: Default::default(),
                };
                guard.garden_mut().zones.elements.push(el);
                let _ = guard.garden().save_zones();
                guard.on_garden_mutated();
            }
            let mut rsp = PbWriter::new();
            rsp.int32(1, state_cmd);
            let mut nav = PbWriter::new();
            nav.message(28, &rsp);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.NavCHlLineData (3), NavOptLineUp (5), NavOptiBorderInfo (6), NavOptObsInfo (7)
        (11, 3) | (11, 5) | (11, 6) | (11, 7) => {
            let pose = backend.lock().await.snapshot_pose();
            if let Ok(mut rec) = live_recorder().lock() {
                if rec.active {
                    record_sample_if_moved(&mut rec, pose.x, pose.y);
                }
            }
            let mut ack = PbWriter::new();
            ack.int32(1, 0);
            ack.int32(2, sub_tag as i32);
            ack.int32(3, 0);
            let mut nav = PbWriter::new();
            nav.message(sub_tag, &ack);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.NavPlanJobSet (11, 40)
        // Stock `agilex_navigation` + `libagl_capi.so`: field 1 is `pver`, field 2 is `subCmd`
        // (1=add, 2=read, 3=delete, 4=edit/toggle), field 20 is `planSwitch` (0=enabled, !=0=deactivated).
        (11, 40) => {
            let mut sub_cmd = 0i32;
            let mut plan_id = String::new();
            let mut task_id = String::new();
            let mut task_name = String::new();
            let mut trigger_time = String::new();
            let mut week_str = String::new();
            let mut plan_switch_in: Option<i32> = None;
            let mut knife_h_in: Option<i32> = None;
            let mut speed_in: Option<f32> = None;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    2 => sub_cmd = v.as_i32().unwrap_or(0),
                    5 => plan_id = v.as_str().unwrap_or("").to_string(),
                    6 => task_name = v.as_str().unwrap_or("").to_string(),
                    7 => trigger_time = v.as_str().unwrap_or("").to_string(),
                    8 => week_str = v.as_str().unwrap_or("").to_string(),
                    9 => {
                        if let Some(s) = v.as_str() {
                            if !s.is_empty() {
                                plan_id = s.to_string();
                            }
                        }
                    }
                    10 => {
                        if let Some(s) = v.as_str() {
                            if !s.is_empty() {
                                task_id = s.to_string();
                            }
                        }
                    }
                    12 => {
                        if let Some(s) = v.as_str() {
                            if !s.is_empty() {
                                trigger_time = s.to_string();
                            }
                        }
                    }
                    14 | 15 => knife_h_in = v.as_i32(),
                    20 => plan_switch_in = v.as_i32(),
                    26 => speed_in = v.as_f32(),
                    27 => {
                        if let Some(s) = v.as_str() {
                            if !s.is_empty() {
                                task_name = s.to_string();
                            }
                        }
                    }
                    _ => {}
                }
            }
            if sub_cmd == 2 {
                let subtasks: Vec<Value> = {
                    let guard = backend.lock().await;
                    let mut entries: Vec<(&String, &Value)> = guard
                        .garden()
                        .task_schedule
                        .subtasks
                        .iter()
                        .filter(|(k, _)| k.starts_with("subtask"))
                        .collect();
                    entries.sort_by_key(|(k, _)| *k);
                    entries.into_iter().map(|(_, v)| v.clone()).collect()
                };
                if subtasks.is_empty() {
                    let mut rsp = PbWriter::new();
                    rsp.int32(1, 1);
                    rsp.int32(2, 2);
                    rsp.int32(3, 0);
                    let mut nav = PbWriter::new();
                    nav.message(40, &rsp);
                    return vec![wrap_luba(
                        MSG_TYPE_NAV,
                        DEV_MAINCTL,
                        sender,
                        MSG_ATTR_RESP,
                        seqs,
                        11,
                        &nav,
                    )];
                }
                let val_to_string = |v: Option<&Value>| -> String {
                    match v {
                        Some(Value::String(s)) => s.clone(),
                        Some(Value::Number(n)) => n.to_string(),
                        _ => String::new(),
                    }
                };
                let total = subtasks.len() as i32;
                let mut out = Vec::with_capacity(subtasks.len());
                for (idx, val) in subtasks.into_iter().enumerate() {
                    let rcp = val.get("requestCoverageParam");
                    let user_id = val_to_string(val.get("userId"));
                    let dev_id_raw = val_to_string(val.get("deviceId"));
                    let dev_id = if dev_id_raw.is_empty() {
                        creds.device_name.as_str()
                    } else {
                        dev_id_raw.as_str()
                    };
                    let p_id = val_to_string(val.get("planId"));
                    let t_id = val_to_string(val.get("taskId"));
                    let t_time = val_to_string(val.get("triggerTime"));
                    let t_name = val_to_string(val.get("taskName"));
                    let kh = rcp
                        .and_then(|p| p.get("knifeHeight"))
                        .and_then(Value::as_i64)
                        .unwrap_or(70) as i32;
                    let job_mode = rcp
                        .and_then(|p| p.get("jobMode"))
                        .and_then(Value::as_i64)
                        .unwrap_or(4) as i32;
                    let edge_mode = rcp
                        .and_then(|p| p.get("edgeMode"))
                        .and_then(Value::as_i64)
                        .unwrap_or(4) as i32;
                    let plan_switch = if libremotion_map::is_subtask_schedule_enabled(&val) {
                        0
                    } else {
                        1
                    };
                    let ch_width = rcp
                        .and_then(|p| p.get("channelWidth"))
                        .and_then(Value::as_i64)
                        .unwrap_or(12) as i32;
                    let ultra_wave = rcp
                        .and_then(|p| p.get("UltraWave"))
                        .and_then(Value::as_i64)
                        .unwrap_or(11) as i32;
                    let ch_mode = rcp
                        .and_then(|p| p.get("channelMode"))
                        .and_then(Value::as_i64)
                        .unwrap_or(1) as i32;
                    let speed = rcp
                        .and_then(|p| p.get("speed"))
                        .and_then(Value::as_f64)
                        .unwrap_or(0.4) as f32;
                    let mut zone_hash_bytes = Vec::new();
                    if let Some(arr) = rcp
                        .and_then(|p| p.get("zoneHashs"))
                        .and_then(Value::as_array)
                    {
                        for item in arr {
                            let h = item
                                .as_u64()
                                .or_else(|| item.as_str().and_then(|s| s.parse::<u64>().ok()));
                            if let Some(hv) = h {
                                zone_hash_bytes.extend_from_slice(&hv.to_le_bytes());
                            }
                        }
                    }

                    let mut rsp = PbWriter::new();
                    rsp.int32(1, 1);
                    rsp.int32(2, 2);
                    rsp.int32(3, total);
                    rsp.int32(4, idx as i32);
                    rsp.string(7, &user_id);
                    rsp.string(8, dev_id);
                    rsp.string(9, &p_id);
                    rsp.string(10, &t_id);
                    rsp.string(12, &t_time);
                    rsp.int32(15, kh);
                    rsp.int32(16, job_mode);
                    rsp.int32(17, edge_mode);
                    rsp.int32(20, plan_switch);
                    rsp.int32(21, ch_width);
                    rsp.int32(22, ultra_wave);
                    rsp.int32(23, ch_mode);
                    rsp.float_always(26, speed);
                    rsp.string(27, &t_name);
                    if !zone_hash_bytes.is_empty() {
                        rsp.bytes(29, &zone_hash_bytes);
                    }
                    let mut nav = PbWriter::new();
                    nav.message(40, &rsp);
                    out.push(wrap_luba(
                        MSG_TYPE_NAV,
                        DEV_MAINCTL,
                        sender,
                        MSG_ATTR_RESP,
                        seqs.wrapping_add(idx as i32),
                        11,
                        &nav,
                    ));
                }
                return out;
            }
            let effective_id = if !task_id.is_empty() {
                task_id.clone()
            } else {
                plan_id.clone()
            };
            if sub_cmd == 3 {
                let mut guard = backend.lock().await;
                let g = guard.garden_mut();
                g.task_schedule.subtasks.retain(|k, val| {
                    if !k.starts_with("subtask") {
                        return true;
                    }
                    let tid = val.get("taskId").and_then(Value::as_str).unwrap_or("");
                    let pid = val.get("planId").and_then(Value::as_str).unwrap_or("");
                    let match_tid = !effective_id.is_empty() && tid == effective_id;
                    let match_pid = !plan_id.is_empty() && pid == plan_id;
                    !(match_tid || match_pid)
                });
                let total = g
                    .task_schedule
                    .subtasks
                    .keys()
                    .filter(|k| k.starts_with("subtask"))
                    .count();
                g.task_schedule.total_schedule_num = total;
                for (i, occ) in g.task_schedule.schedule_occupy_array.iter_mut().enumerate() {
                    *occ = g.task_schedule.subtasks.contains_key(&format!("subtask{}", i));
                }
                let _ = g.save_schedules();
                let mut ack = PbWriter::new();
                ack.int32(1, 0);
                ack.int32(2, 40);
                ack.int32(3, 0);
                let mut nav = PbWriter::new();
                nav.message(57, &ack);
                return vec![wrap_luba(
                    MSG_TYPE_NAV,
                    DEV_MAINCTL,
                    sender,
                    MSG_ATTR_RESP,
                    seqs,
                    11,
                    &nav,
                )];
            }
            let week_arr: Vec<i64> = week_str
                .split([',', ' '])
                .filter_map(|s| s.trim().parse::<i64>().ok())
                .filter(|d| (0..=7).contains(d))
                .collect();
            let plan_switch_val = if plan_switch_in.unwrap_or(0) == 0 { 0 } else { 1 };
            {
                let mut guard = backend.lock().await;
                let g = guard.garden_mut();
                let next_idx = g
                    .task_schedule
                    .subtasks
                    .keys()
                    .filter(|k| k.starts_with("subtask"))
                    .count();
                let matched_key = g
                    .task_schedule
                    .subtasks
                    .iter()
                    .find(|(k, val)| {
                        if !k.starts_with("subtask") {
                            return false;
                        }
                        let tid_match = !task_id.is_empty()
                            && val.get("taskId").and_then(Value::as_str) == Some(task_id.as_str());
                        let pid_match = !plan_id.is_empty()
                            && val.get("planId").and_then(Value::as_str) == Some(plan_id.as_str());
                        let eff_match = !effective_id.is_empty()
                            && val.get("taskId").and_then(Value::as_str)
                                == Some(effective_id.as_str());
                        tid_match || pid_match || eff_match
                    })
                    .map(|(k, _)| k.clone());
                let key = matched_key
                    .clone()
                    .unwrap_or_else(|| format!("subtask{}", next_idx));
                let mut entry = g
                    .task_schedule
                    .subtasks
                    .get(&key)
                    .cloned()
                    .unwrap_or_else(|| {
                        let id = if effective_id.is_empty() {
                            (next_idx + 1).to_string()
                        } else {
                            effective_id.clone()
                        };
                        json!({
                            "taskId": id,
                            "taskName": if task_name.is_empty() { format!("Task {}", id) } else { task_name.clone() },
                            "triggerTime": if trigger_time.is_empty() { "08:00".to_string() } else { trigger_time.clone() },
                            "validFlag": true,
                            "weekArray": if week_arr.is_empty() { vec![1, 2, 3, 4, 5, 6, 7] } else { week_arr.clone() },
                            "requestCoverageParam": {
                                "knifeHeight": 55,
                                "speed": 0.4,
                                "planSwitch": plan_switch_val,
                            }
                        })
                    });
                if let Some(obj) = entry.as_object_mut() {
                    obj.insert("validFlag".to_string(), json!(true));
                    if sub_cmd != 0 {
                        obj.insert("subCmd".to_string(), json!(sub_cmd));
                    }
                    if !plan_id.is_empty() && matched_key.is_none() {
                        obj.insert("planId".to_string(), json!(plan_id));
                    }
                    if !task_id.is_empty() && matched_key.is_none() {
                        obj.insert("taskId".to_string(), json!(task_id));
                    }
                    if !task_name.is_empty() {
                        obj.insert("taskName".to_string(), json!(task_name));
                    }
                    if !trigger_time.is_empty() {
                        obj.insert("triggerTime".to_string(), json!(trigger_time));
                    }
                    if !week_arr.is_empty() {
                        obj.insert("weekArray".to_string(), json!(week_arr));
                    }
                    let rcp_val = obj
                        .entry("requestCoverageParam".to_string())
                        .or_insert_with(|| json!({}));
                    if let Some(rcp_obj) = rcp_val.as_object_mut() {
                        rcp_obj.insert("planSwitch".to_string(), json!(plan_switch_val));
                        if let Some(kh) = knife_h_in {
                            rcp_obj.insert("knifeHeight".to_string(), json!(kh.clamp(20, 70)));
                        }
                        if let Some(sp) = speed_in {
                            if sp.is_finite() && sp > 0.05 {
                                rcp_obj.insert("speed".to_string(), json!(sp.clamp(0.2, 0.6)));
                            }
                        }
                    }
                }
                g.task_schedule.subtasks.insert(key.clone(), entry);
                let total = g
                    .task_schedule
                    .subtasks
                    .keys()
                    .filter(|k| k.starts_with("subtask"))
                    .count();
                g.task_schedule.total_schedule_num = total;
                g.task_schedule.max_schedule_index =
                    g.task_schedule.max_schedule_index.max(total.saturating_sub(1));
                if let Some(slot_idx) = key
                    .strip_prefix("subtask")
                    .and_then(|s| s.parse::<usize>().ok())
                {
                    if g.task_schedule.schedule_occupy_array.len() <= slot_idx {
                        g.task_schedule
                            .schedule_occupy_array
                            .resize(slot_idx + 1, false);
                    }
                    g.task_schedule.schedule_occupy_array[slot_idx] = true;
                }
                let _ = g.save_schedules();
            }
            let mut ack = PbWriter::new();
            ack.int32(1, 0);
            ack.int32(2, 40);
            ack.int32(3, 0);
            let mut nav = PbWriter::new();
            nav.message(57, &ack);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.NavUnableTimeSet (11, 41)
        (11, 41) => {
            let mut sub_cmd = 0i32;
            let mut start_f2 = String::new();
            let mut end_f3 = String::new();
            let mut end_f4 = String::new();
            let mut flag_f7 = 0i32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => sub_cmd = v.as_i32().unwrap_or(0),
                    2 => start_f2 = v.as_str().unwrap_or("").to_string(),
                    3 => end_f3 = v.as_str().unwrap_or("").to_string(),
                    4 => end_f4 = v.as_str().unwrap_or("").to_string(),
                    7 => flag_f7 = v.as_i32().unwrap_or(0),
                    _ => {}
                }
            }
            if sub_cmd == 2 {
                let mut rsp = PbWriter::new();
                rsp.int32(1, 2);
                if flag_f7 == 99 {
                    rsp.string(3, "484");
                    rsp.string(4, "1001");
                    rsp.int32(7, 99);
                } else {
                    let (start_s, end_s) = {
                        let guard = backend.lock().await;
                        let nm = &guard.garden().no_mower_period;
                        if nm.total_no_task_time_num == 0 {
                            ("0".to_string(), "0".to_string())
                        } else {
                            let mut found = None;
                            for (k, v) in &nm.extra {
                                if k.starts_with("period_") {
                                    let en = v
                                        .get("enabled")
                                        .and_then(Value::as_bool)
                                        .unwrap_or(true);
                                    if en {
                                        let s = v
                                            .get("start")
                                            .and_then(Value::as_str)
                                            .unwrap_or("0")
                                            .to_string();
                                        let e = v
                                            .get("end")
                                            .and_then(Value::as_str)
                                            .unwrap_or("0")
                                            .to_string();
                                        found = Some((s, e));
                                        break;
                                    }
                                }
                            }
                            found.unwrap_or_else(|| ("0".to_string(), "0".to_string()))
                        }
                    };
                    rsp.string(3, &start_s);
                    rsp.string(4, &end_s);
                }
                let mut nav = PbWriter::new();
                nav.message(41, &rsp);
                return vec![wrap_luba(
                    MSG_TYPE_NAV,
                    DEV_MAINCTL,
                    sender,
                    MSG_ATTR_RESP,
                    seqs,
                    11,
                    &nav,
                )];
            }
            let (start, end) = if !start_f2.is_empty() && !end_f3.is_empty() {
                (start_f2, end_f3)
            } else {
                (end_f3, end_f4)
            };
            let enabled = sub_cmd != 0;
            if !start.is_empty() && !end.is_empty() {
                let mut guard = backend.lock().await;
                let g = guard.garden_mut();
                let idx = g.no_mower_period.total_no_task_time_num;
                g.no_mower_period.extra.insert(
                    format!("period_{}", idx),
                    json!({
                        "start": start,
                        "end": end,
                        "enabled": enabled,
                    }),
                );
                g.no_mower_period.total_no_task_time_num = idx + 1;
                let _ = g.save_quiet_hours();
            }
            let mut ack = PbWriter::new();
            ack.int32(1, 0);
            ack.int32(2, 41);
            ack.int32(3, 0);
            let mut nav = PbWriter::new();
            nav.message(57, &ack);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.WorkReportUpdateCmd (11, 43 -> 44)
        (11, 43) => {
            let has_report = backend.lock().await.garden().latest_work_report.is_some();
            let mut ack = PbWriter::new();
            ack.bool_field(1, has_report);
            ack.int32(2, if has_report { 1 } else { 0 });
            let mut nav = PbWriter::new();
            nav.message(44, &ack);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.WorkReportCmdData (11, 45 -> 46)
        (11, 45) => {
            let (area_m2, report) = {
                let guard = backend.lock().await;
                (
                    guard.garden().total_lawn_area_m2().round() as i32,
                    guard.garden().latest_work_report.clone(),
                )
            };
            let mut ack = PbWriter::new();
            if let Some(rep) = report {
                ack.bool_field(1, true);
                ack.int64(2, rep.start_work_time.unwrap_or(0) as i64);
                ack.int64(3, rep.end_work_time.unwrap_or(0) as i64);
                ack.int32(4, area_m2);
                ack.int32(6, rep.height_of_knife.unwrap_or(55) as i32);
            }
            let mut nav = PbWriter::new();
            nav.message(46, &ack);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.nav_sys_param_msg (11, 52)
        (11, 52) => {
            let mut rw = 0i32;
            let mut param_id = 0i32;
            let mut param_val = 0i32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => rw = v.as_i32().unwrap_or(0),
                    2 => param_id = v.as_i32().unwrap_or(0),
                    3 => param_val = v.as_i32().unwrap_or(0),
                    _ => {}
                }
            }
            let key = format!("nav_sys_param_{}", param_id);
            let current_val = {
                let mut guard = backend.lock().await;
                if rw == 1 {
                    guard
                        .garden_mut()
                        .user_system_param
                        .set_i64(&key, param_val as i64);
                    let _ = guard.garden().save_user_params();
                    match param_id {
                        3 => {
                            let _ = guard.set_param(ParamUpdate::RainProtection(param_val != 0));
                        }
                        6 => {
                            let _ =
                                guard.set_param(ParamUpdate::AnimalFriendlyMode(param_val != 0));
                        }
                        _ => {}
                    }
                    param_val
                } else {
                    guard
                        .garden()
                        .user_system_param
                        .get_i64(&key)
                        .unwrap_or(1) as i32
                }
            };
            let mut rsp = PbWriter::new();
            rsp.int32(1, rw);
            rsp.int32(2, param_id);
            rsp.int32(3, current_val);
            let mut nav = PbWriter::new();
            nav.message(52, &rsp);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.nav_plan_task_execute (11, 53)
        (11, 53) => {
            let mut action = 0i32;
            let mut task_id = String::new();
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => action = v.as_i32().unwrap_or(0),
                    2 => task_id = v.as_str().unwrap_or("").to_string(),
                    _ => {}
                }
            }
            let mut guard = backend.lock().await;
            if action == 1 {
                let _ = guard.send_command(MowerCommand::StartMowing);
            } else if action == 2 {
                let _ = guard.send_command(MowerCommand::Pause);
            } else if action == 3 {
                let _ = guard.send_command(MowerCommand::Stop);
            } else if action == 4 && !task_id.is_empty() {
                let g = guard.garden_mut();
                g.task_schedule.subtasks.retain(|k, val| {
                    if !k.starts_with("subtask") {
                        return true;
                    }
                    val.get("taskId").and_then(Value::as_str) != Some(task_id.as_str())
                });
                let total = g
                    .task_schedule
                    .subtasks
                    .keys()
                    .filter(|k| k.starts_with("subtask"))
                    .count();
                g.task_schedule.total_schedule_num = total;
                let _ = g.save_schedules();
            }
            let mut ack = PbWriter::new();
            ack.int32(1, action);
            ack.int32(2, 53);
            ack.int32(3, 0);
            let mut nav = PbWriter::new();
            nav.message(57, &ack);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.nav_get_all_plan_task (11, 56)
        (11, 56) => {
            let tasks: Vec<(String, String)> = {
                let guard = backend.lock().await;
                guard
                    .garden()
                    .task_schedule
                    .subtasks
                    .iter()
                    .filter(|(k, _)| k.starts_with("subtask"))
                    .map(|(k, val)| {
                        let id = val
                            .get("taskId")
                            .and_then(Value::as_str)
                            .unwrap_or(k)
                            .to_string();
                        let name = val
                            .get("taskName")
                            .and_then(Value::as_str)
                            .unwrap_or(k)
                            .to_string();
                        (id, name)
                    })
                    .collect()
            };
            let mut rsp = PbWriter::new();
            for (id, name) in tasks {
                let mut item = PbWriter::new();
                item.string(1, &id);
                item.string(2, &name);
                rsp.message(1, &item);
            }
            let mut nav = PbWriter::new();
            nav.message(56, &rsp);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.NavMapNameMsg (11, 58): rename zone and reply with AppGetAllAreaHashName (11, 61).
        (11, 58) => {
            let mut rw = 0i32;
            let mut target_hash = 0u64;
            let mut new_name = String::new();
            let mut device_id = String::new();
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => rw = v.as_i32().unwrap_or(0),
                    2 => target_hash = v.as_u64().unwrap_or(0),
                    3 => new_name = v.as_str().unwrap_or("").trim().to_string(),
                    5 => device_id = v.as_str().unwrap_or("").to_string(),
                    _ => {}
                }
            }
            let zones: Vec<(u64, String)> = {
                let mut guard = backend.lock().await;
                if rw == 1 && !new_name.is_empty() {
                    let mut updated = false;
                    for z in &mut guard.garden_mut().zones.elements {
                        if element_matches_hash(z, target_hash, zone_visual_hash(z)) {
                            z.extra.insert("name".to_string(), Value::String(new_name.clone()));
                            z.modified = true;
                            updated = true;
                            break;
                        }
                    }
                    if updated {
                        let _ = guard.garden().save_zones();
                        guard.on_garden_mutated();
                    }
                }
                guard
                    .garden()
                    .zones
                    .elements
                    .iter()
                    .filter_map(|z| {
                        zone_optional_custom_name(z).map(|name| (zone_visual_hash(z), name))
                    })
                    .collect()
            };
            let echo_dev = if device_id.is_empty() {
                creds.device_name.as_str()
            } else {
                device_id.as_str()
            };
            let mut rsp = PbWriter::new();
            rsp.string(1, echo_dev);
            for (h, name) in zones {
                let mut item = PbWriter::new();
                item.fixed64(1, h);
                item.string(2, &name);
                rsp.message(2, &item);
            }
            let mut nav = PbWriter::new();
            nav.message(61, &rsp);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.AppGetAllAreaHashName (11, 61)
        (11, 61) => {
            let zones: Vec<(u64, String)> = {
                let guard = backend.lock().await;
                guard
                    .garden()
                    .zones
                    .elements
                    .iter()
                    .filter_map(|z| {
                        zone_optional_custom_name(z).map(|name| (zone_visual_hash(z), name))
                    })
                    .collect()
            };
            let mut rsp = PbWriter::new();
            rsp.string(1, &creds.device_name);
            for (h, name) in zones {
                let mut item = PbWriter::new();
                item.fixed64(1, h);
                item.string(2, &name);
                rsp.message(2, &item);
            }
            let mut nav = PbWriter::new();
            nav.message(61, &rsp);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.NavEdgePoints (11, 62 -> 63)
        (11, 62) => {
            let mut f1 = 0i32;
            let mut f2 = 0i32;
            let mut f3 = 0i32;
            let mut hash = 0u64;
            let mut f5 = 0i32;
            let mut f6 = 0i32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => f1 = v.as_i32().unwrap_or(0),
                    2 => f2 = v.as_i32().unwrap_or(0),
                    3 => f3 = v.as_i32().unwrap_or(0),
                    4 => hash = v.as_u64().unwrap_or(0),
                    5 => f5 = v.as_i32().unwrap_or(0),
                    6 => f6 = v.as_i32().unwrap_or(0),
                    _ => {}
                }
            }
            let mut ack = PbWriter::new();
            ack.int32(1, f1);
            ack.int32(2, f2);
            ack.int32(3, f3);
            ack.fixed64(4, hash);
            ack.int32(5, f5);
            ack.int32(6, f6);
            let mut nav = PbWriter::new();
            nav.message(63, &ack);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.ManualElementMessage (11, 64): add/update/delete manual no-go zones or virtual walls.
        (11, 64) => {
            let mut op = 0i32;
            let mut elem_type = 0i32;
            let mut el_hash = 0u64;
            let mut pts = Vec::<f64>::new();
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => op = v.as_i32().unwrap_or(0),
                    2 => elem_type = v.as_i32().unwrap_or(0),
                    6 => el_hash = v.as_u64().unwrap_or(0),
                    15 => {
                        if let Some(cb) = v.as_bytes() {
                            let mut cr = PbReader::new(cb);
                            let mut x = 0.0f32;
                            let mut y = 0.0f32;
                            while let Ok(Some((cf, cv))) = cr.next_field() {
                                match cf {
                                    1 => x = cv.as_f32().unwrap_or(0.0),
                                    2 => y = cv.as_f32().unwrap_or(0.0),
                                    _ => {}
                                }
                            }
                            pts.push(x as f64);
                            pts.push(y as f64);
                        }
                    }
                    _ => {}
                }
            }
            {
                let mut guard = backend.lock().await;
                let g = guard.garden_mut();
                let is_wall = elem_type == 2;
                let target = if is_wall {
                    &mut g.manual_virtual_walls
                } else {
                    &mut g.manual_no_go_zones
                };
                if op == 2 {
                    target
                        .elements
                        .retain(|el| !element_matches_hash(el, el_hash, el.hash));
                } else if pts.len() >= if is_wall { 4 } else { 6 } {
                    let h = if el_hash != 0 {
                        el_hash
                    } else {
                        fnv1a_64(&format!("manual:{}:{}", elem_type, unix_timestamp_ms()))
                            & 0x7fff_ffff_ffff_ffff
                    };
                    if let Some(existing) = target
                        .elements
                        .iter_mut()
                        .find(|el| element_matches_hash(el, h, el.hash))
                    {
                        existing.points_num = Some(pts.len() / 2);
                        existing.points = pts;
                        existing.modified = true;
                    } else {
                        let next_id = target.elements.iter().map(|e| e.id).max().unwrap_or(0) + 1;
                        target.elements.push(ElementEntry {
                            belong_to: 1,
                            element_id: next_id as u64,
                            gen_method: 1,
                            hash: h,
                            hash_id: 0,
                            hash_visual: h,
                            id: next_id,
                            modified: true,
                            points_num: Some(pts.len() / 2),
                            points: pts,
                            points_visual: None,
                            extra: Default::default(),
                        });
                    }
                }
                let _ = if is_wall {
                    g.save_virtual_walls()
                } else {
                    g.save_no_go_zones()
                };
                guard.on_garden_mutated();
            }
            let mut ack = PbWriter::new();
            ack.int32(1, op);
            ack.int32(2, 64);
            ack.int32(3, 0);
            let mut nav = PbWriter::new();
            nav.message(57, &ack);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.NavReqCoverPath (11, 34) -> NavUploadZigZagResult (11, 35)
        (11, 34) => {
            let mut job_id = 0u64;
            let mut knife_h = 0i32;
            let mut channel_width = 0i32;
            let mut toward = 0i32;
            let mut speed = 0.0f32;
            let mut zone_hashes = Vec::new();
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    2 => job_id = v.as_u64().unwrap_or(0),
                    7 => knife_h = v.as_i32().unwrap_or(0),
                    8 => channel_width = v.as_i32().unwrap_or(0),
                    11 => toward = v.as_i32().unwrap_or(0),
                    12 => speed = v.as_f32().unwrap_or(0.0),
                    13 => {
                        if let Some(h) = v.as_u64() {
                            zone_hashes.push(h);
                        }
                    }
                    _ => {}
                }
            }
            let (plan, target_hash) = {
                let mut guard = backend.lock().await;
                if (20..=70).contains(&knife_h) {
                    let _ = guard.set_param(ParamUpdate::CuttingHeightMm(knife_h as u8));
                }
                if (0.2..=0.6).contains(&(speed as f64)) {
                    let _ = guard.set_param(ParamUpdate::MowingSpeedMps(speed as f64));
                }
                if (8..=25).contains(&channel_width) {
                    let _ = guard.set_param(ParamUpdate::PathSpacingCm(channel_width as u8));
                }
                let st = guard.get_state();
                let opts = PlanOptions {
                    angle_deg: if toward != 0 {
                        toward as f64
                    } else {
                        st.settings.mowing_angle_deg
                    },
                    spacing_m: st.settings.path_spacing_cm as f64 / 100.0,
                    border_laps: st.settings.border_laps,
                    speed_mps: st.settings.mowing_speed_mps,
                };
                let first_hash = zone_hashes.first().copied().unwrap_or(0);
                let zone_id = guard
                    .garden()
                    .zones
                    .elements
                    .iter()
                    .find(|z| element_matches_hash(z, first_hash, zone_visual_hash(z)))
                    .map(|z| z.id);
                (guard.compute_plan(zone_id, &opts), first_hash)
            };

            let mut flat_pts = Vec::with_capacity(plan.stripes.len() * 2);
            for s in &plan.stripes {
                flat_pts.push((s[0][0] as f32, s[0][1] as f32));
                flat_pts.push((s[1][0] as f32, s[1][1] as f32));
            }
            let chunks: Vec<&[(f32, f32)]> = if flat_pts.is_empty() {
                vec![&[]]
            } else {
                flat_pts.chunks(POINTS_PER_FRAME).collect()
            };
            let total_frames = chunks.len() as i32;
            let mut out = Vec::with_capacity(chunks.len());
            for (idx, chunk) in chunks.into_iter().enumerate() {
                let mut res = PbWriter::new();
                res.int32(1, 1);
                res.fixed64(2, job_id);
                res.int32(4, 0);
                res.int32(5, plan.area_m2.round() as i32);
                res.int32(6, (plan.estimated_minutes * 60.0).round() as i32);
                res.int32(7, 1);
                res.int32(8, total_frames);
                res.int32(9, idx as i32 + 1);
                res.int32(10, 0);
                res.fixed64(11, target_hash);
                res.int32(12, total_frames);
                res.int32(13, idx as i32 + 1);
                res.fixed64(16, target_hash);
                res.int32(17, chunk.len() as i32);
                for &(x, y) in chunk {
                    let mut c = PbWriter::new();
                    c.float_always(1, x);
                    c.float_always(2, y);
                    res.message(19, &c);
                }
                let mut nav = PbWriter::new();
                nav.message(35, &res);
                out.push(wrap_luba(
                    MSG_TYPE_NAV,
                    DEV_MAINCTL,
                    sender,
                    MSG_ATTR_REPORT,
                    seqs.wrapping_add(idx as i32),
                    11,
                    &nav,
                ));
            }
            out
        }

        // MctlNav.NavStartJob (11, 27)
        (11, 27) => {
            let mut knife_h = 0i32;
            let mut speed = 0.0f32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    5 => knife_h = v.as_i32().unwrap_or(0),
                    6 => speed = v.as_f32().unwrap_or(0.0),
                    _ => {}
                }
            }
            let mut guard = backend.lock().await;
            if (20..=70).contains(&knife_h) {
                let _ = guard.set_param(ParamUpdate::CuttingHeightMm(knife_h as u8));
            }
            if (0.2..=0.6).contains(&(speed as f64)) {
                let _ = guard.set_param(ParamUpdate::MowingSpeedMps(speed as f64));
            }
            let _ = guard.send_command(MowerCommand::StartMowing);
            let mut ack = PbWriter::new();
            ack.int32(2, 1);
            ack.int32(3, 0);
            let mut nav = PbWriter::new();
            nav.message(57, &ack);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlNav.NavTaskCtrl (11, 37)
        (11, 37) => {
            let mut task_type = 0i32;
            let mut action = 0i32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => task_type = v.as_i32().unwrap_or(0),
                    2 => action = v.as_i32().unwrap_or(0),
                    _ => {}
                }
            }
            let cmd = match action {
                1 => Some(MowerCommand::StartMowing),
                2 => Some(MowerCommand::Pause),
                3 | 4 => Some(MowerCommand::Stop),
                5 | 10 => Some(MowerCommand::ReturnToDock),
                _ => None,
            };
            if let Some(c) = cmd {
                let mut guard = backend.lock().await;
                let _ = guard.send_command(c);
            }
            let mut ack = PbWriter::new();
            ack.int32(1, task_type);
            ack.int32(2, action);
            ack.int32(3, 0);
            let mut nav = PbWriter::new();
            nav.message(57, &ack);
            vec![wrap_luba(
                MSG_TYPE_NAV,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                11,
                &nav,
            )]
        }

        // MctlDriver.DrvMotionCtrl (12, 1) / DrvMotionCtrlTest (12, 15)
        (12, 1) | (12, 15) => {
            let mut lin = 0i32;
            let mut ang = 0i32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => lin = v.as_i32().unwrap_or(0),
                    2 => ang = v.as_i32().unwrap_or(0),
                    _ => {}
                }
            }
            let linear = (lin as f64 / 1000.0).clamp(-0.8, 0.8);
            let angular = (ang as f64 / 1000.0).clamp(-1.5, 1.5);
            let mut guard = backend.lock().await;
            let _ = guard.send_command(MowerCommand::ManualDrive {
                linear,
                angular,
                blades: false,
            });
            let mut ack = PbWriter::new();
            ack.uint64(1, unix_timestamp_ms());
            ack.int32(2, 0);
            let mut drv = PbWriter::new();
            drv.message(16, &ack);
            vec![wrap_luba(
                MSG_TYPE_EMBED_DRIVER,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                12,
                &drv,
            )]
        }

        // MctlDriver.DrvSessionCtrlReq (12, 18) -> DrvSessionCtrlAck (12, 19)
        (12, 18) => {
            let mut ctrl_seq = 0u32;
            let mut lin = 0i32;
            let mut ang = 0i32;
            let mut ctrl_mode = 0u32;
            let mut app_ts = 0u64;
            let mut _session_ts = 0u64;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => ctrl_seq = v.as_u32().unwrap_or(0),
                    2 => lin = v.as_i32().unwrap_or(0),
                    3 => ang = v.as_i32().unwrap_or(0),
                    4 => ctrl_mode = v.as_u32().unwrap_or(0),
                    5 => app_ts = v.as_u64().unwrap_or(0),
                    6 => _session_ts = v.as_u64().unwrap_or(0),
                    _ => {}
                }
            }
            let linear = (lin as f64 / 1000.0).clamp(-0.8, 0.8);
            let angular = (ang as f64 / 1000.0).clamp(-1.5, 1.5);
            let mut guard = backend.lock().await;
            let _ = guard.send_command(MowerCommand::ManualDrive {
                linear,
                angular,
                blades: false,
            });
            let st = guard.get_state();
            drop(guard);
            let mut ack = PbWriter::new();
            ack.uint32(1, ctrl_seq);
            ack.uint64(2, app_ts);
            ack.uint64(3, unix_timestamp_ms());
            ack.uint32(4, 0); // DRV_SESSION_CTRL_OK
            ack.bool_field(5, true);
            ack.float_always(6, st.ground_speed_mps);
            ack.uint32(7, ctrl_mode);
            ack.int32(8, st.battery_pct.round().clamp(0.0, 100.0) as i32);
            let mut drv = PbWriter::new();
            drv.message(19, &ack);
            vec![wrap_luba(
                MSG_TYPE_EMBED_DRIVER,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                12,
                &drv,
            )]
        }

        // MctlDriver.DrvSessionExitAppNfty (12, 20) -> DrvSessionExitNfty (12, 21)
        (12, 20) => {
            let mut exit_seq = 0u32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 2 {
                    exit_seq = v.as_u32().unwrap_or(0);
                }
            }
            let mut guard = backend.lock().await;
            let _ = guard.send_command(MowerCommand::ManualDrive {
                linear: 0.0,
                angular: 0.0,
                blades: false,
            });
            drop(guard);
            let mut nfty = PbWriter::new();
            nfty.uint32(1, exit_seq);
            nfty.int32(2, 0);
            let mut drv = PbWriter::new();
            drv.message(21, &nfty);
            vec![wrap_luba(
                MSG_TYPE_EMBED_DRIVER,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                12,
                &drv,
            )]
        }

        // Inbound acks/notifications require no reply.
        (12, 19) | (12, 21) => Vec::new(),

        // MctlDriver.DrvKnifeHeight (12, 2 | 4)
        (12, 2) | (12, 4) => {
            let mut height = None;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 1 {
                    height = v.as_i32();
                }
            }
            let h = if let Some(hv) = height {
                let clamped = hv.clamp(20, 70) as u8;
                let mut guard = backend.lock().await;
                let _ = guard.set_param(ParamUpdate::CuttingHeightMm(clamped));
                clamped as i32
            } else {
                backend.lock().await.get_state().settings.cutting_height_mm as i32
            };
            let mut rsp = PbWriter::new();
            rsp.int32(1, h);
            let mut drv = PbWriter::new();
            drv.message(4, &rsp);
            vec![wrap_luba(
                MSG_TYPE_EMBED_DRIVER,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                12,
                &drv,
            )]
        }

        // MctlDriver.DrvSrSpeed (12, 3)
        (12, 3) => {
            let mut rw = 0i32;
            let mut speed = 0.0f32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => rw = v.as_i32().unwrap_or(0),
                    2 => speed = v.as_f32().unwrap_or(0.0),
                    _ => {}
                }
            }
            let current = {
                let mut guard = backend.lock().await;
                if rw == 1 && (0.2..=0.6).contains(&(speed as f64)) {
                    let _ = guard.set_param(ParamUpdate::MowingSpeedMps(speed as f64));
                }
                guard.get_state().settings.mowing_speed_mps as f32
            };
            let mut rsp = PbWriter::new();
            rsp.int32(1, rw);
            rsp.float_always(2, current);
            let mut drv = PbWriter::new();
            drv.message(3, &rsp);
            vec![wrap_luba(
                MSG_TYPE_EMBED_DRIVER,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                12,
                &drv,
            )]
        }

        // MctlDriver.AppSetCutterWorkMode (13) / AppGetCutterWorkMode (14)
        (12, 13) | (12, 14) => {
            let rpm = backend.lock().await.get_state().blade_rpm.round() as i32;
            let mut rsp = PbWriter::new();
            rsp.int32(1, 0);
            rsp.int32(2, rpm);
            rsp.int32(3, 0);
            let mut drv = PbWriter::new();
            drv.message(14, &rsp);
            vec![wrap_luba(
                MSG_TYPE_EMBED_DRIVER,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                12,
                &drv,
            )]
        }

        // SocMul.GetHeadlamp (14, 7) / SetHeadlamp (14, 8)
        (14, 7) | (14, 8) => {
            let on = if sub_tag == 8 {
                let mut enable = false;
                let mut sr = PbReader::new(sub_bytes);
                while let Ok(Some((f, v))) = sr.next_field() {
                    if f == 4 {
                        enable = v.as_u64().unwrap_or(0) != 0;
                    }
                }
                let mut guard = backend.lock().await;
                let _ = guard.set_param(ParamUpdate::Headlights(enable));
                enable
            } else {
                let st = backend.lock().await.get_state();
                st.headlights_active || st.settings.headlights
            };
            let mut rsp = PbWriter::new();
            rsp.int32(1, 0);
            rsp.int32(2, 0);
            rsp.uint32(3, if on { 1 } else { 0 });
            let mut mul = PbWriter::new();
            mul.message(if sub_tag == 8 { 9 } else { 10 }, &rsp);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                14,
                &mul,
            )]
        }

        // SocMul.MulSetAudio (14, 1) / MulAudioCfg (14, 2)
        (14, 1) | (14, 2) => {
            let (vol, lang, sw) = {
                let mut guard = backend.lock().await;
                if sub_tag == 1 {
                    let mut sr = PbReader::new(sub_bytes);
                    while let Ok(Some((f, v))) = sr.next_field() {
                        match f {
                            1 => guard
                                .garden_mut()
                                .user_system_param
                                .set_i64("audio_switch", v.as_i32().unwrap_or(1) as i64),
                            2 => guard
                                .garden_mut()
                                .user_system_param
                                .set_i64("audio_volume", v.as_u32().unwrap_or(70) as i64),
                            3 => guard
                                .garden_mut()
                                .user_system_param
                                .set_i64("audio_lang", v.as_u32().unwrap_or(0) as i64),
                            _ => {}
                        }
                    }
                    let _ = guard.garden().save_user_params();
                }
                let p = &guard.garden().user_system_param;
                (
                    p.get_i64("audio_volume").unwrap_or(70) as u32,
                    p.get_i64("audio_lang").unwrap_or(0) as u32,
                    p.get_i64("audio_switch").unwrap_or(1) as i32,
                )
            };
            let mut rsp = PbWriter::new();
            rsp.int32(1, sw);
            rsp.uint32(2, vol);
            rsp.uint32(3, lang);
            rsp.int32(4, 0);
            let mut mul = PbWriter::new();
            mul.message(2, &rsp);
            vec![wrap_luba(
                MSG_TYPE_EMBED_SYS,
                DEV_MAINCTL,
                sender,
                MSG_ATTR_RESP,
                seqs,
                14,
                &mul,
            )]
        }

        // DevNet.keepalive / ping echo (8, 1)
        (8, 1) => {
            let mut net = PbWriter::new();
            net.int32(1, 1);
            vec![wrap_luba(
                MSG_TYPE_ESP,
                DEV_COMM_ESP,
                sender,
                MSG_ATTR_RESP,
                seqs,
                8,
                &net,
            )]
        }

        // DevNet.DrvWifiUpload (8, 3) -> DrvWifiMsg (6) (never leaks PSK) + WifiIotStatusReport (14)
        (8, 3) => {
            let net_info = read_local_net_info("wlan0");
            let mut msg = PbWriter::new();
            msg.bool_field(1, true);
            msg.bool_field(2, cloud_connected);
            msg.string(3, &net_info.ip.to_string());
            msg.string(4, &net_info.ssid);
            msg.int32(6, net_info.rssi);
            msg.string(7, &creds.product_key);
            msg.string(8, &creds.device_name);
            msg.bool_field(9, true);
            let mut net1 = PbWriter::new();
            net1.message(6, &msg);

            let mut iot = PbWriter::new();
            iot.bool_field(1, true);
            iot.bool_field(2, cloud_connected);
            iot.string(3, &creds.product_key);
            iot.string(4, &creds.device_name);
            let mut net2 = PbWriter::new();
            net2.message(14, &iot);

            vec![
                wrap_luba(
                    MSG_TYPE_ESP,
                    DEV_COMM_ESP,
                    sender,
                    MSG_ATTR_RESP,
                    seqs,
                    8,
                    &net1,
                ),
                wrap_luba(
                    MSG_TYPE_ESP,
                    DEV_COMM_ESP,
                    sender,
                    MSG_ATTR_REPORT,
                    seqs.wrapping_add(1),
                    8,
                    &net2,
                ),
            ]
        }

        // DevNet.DrvDevInfoReq (8, 11)
        (8, 11) => {
            let mut ids = Vec::new();
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 1 {
                    if let PbValue::Bytes(b) = v {
                        let mut idr = PbReader::new(b);
                        let mut id = 0i32;
                        let mut ty = 0i32;
                        while let Ok(Some((ff, vv))) = idr.next_field() {
                            match ff {
                                1 => id = vv.as_i32().unwrap_or(0),
                                2 => ty = vv.as_i32().unwrap_or(0),
                                _ => {}
                            }
                        }
                        ids.push((id, ty));
                    }
                }
            }
            let mut resp = PbWriter::new();
            for (id, ty) in ids {
                let mut item = PbWriter::new();
                item.int32(1, id);
                item.int32(2, ty);
                item.int32(3, 1); // DRV_RESULT_SUC
                item.string(4, SYNTHETIC_FW_VERSION);
                resp.message(1, &item);
            }
            let mut net = PbWriter::new();
            net.message(12, &resp);
            vec![wrap_luba(
                MSG_TYPE_ESP,
                DEV_COMM_ESP,
                sender,
                MSG_ATTR_RESP,
                seqs,
                8,
                &net,
            )]
        }

        // DevNet.GetNetworkInfoReq (8, 17)
        (8, 17) => {
            let mut req_id = 0i32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 1 {
                    req_id = v.as_i32().unwrap_or(0);
                }
            }
            let ni = read_local_net_info("wlan0");
            let mut rsp = PbWriter::new();
            rsp.int32(1, req_id);
            rsp.string(2, &ni.ssid);
            rsp.string(3, &ni.mac);
            rsp.int32(4, ni.rssi);
            rsp.fixed32(5, u32::from_be_bytes(ni.ip.octets()));
            rsp.fixed32(6, u32::from_be_bytes(ni.mask.octets()));
            rsp.fixed32(7, u32::from_be_bytes(ni.gateway.octets()));
            let mut net = PbWriter::new();
            net.message(18, &rsp);
            vec![wrap_luba(
                MSG_TYPE_ESP,
                DEV_COMM_ESP,
                sender,
                MSG_ATTR_RESP,
                seqs,
                8,
                &net,
            )]
        }

        // DevNet.SetDrvBleMTU (8, 27)
        (8, 27) => Vec::new(),

        // DevNet.BleSignatureReq (8, 29): RSA PKCS#1 v1.5 proof of app identity.
        (8, 29) => {
            let mut b64_sig = String::new();
            let mut expected = String::new();
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => b64_sig = v.as_str().unwrap_or("").to_string(),
                    2 => expected = v.as_str().unwrap_or("").to_string(),
                    _ => {}
                }
            }
            let verified = (|| -> bool {
                if b64_sig.is_empty() || expected.is_empty() {
                    return false;
                }
                let Ok(pem) = std::fs::read(&creds.ble_rsa_key_path) else {
                    return false;
                };
                let Ok(ct) = base64_decode(&b64_sig) else {
                    return false;
                };
                let Ok(plain) = openssl_rsa_pkcs1_private_decrypt(&pem, &ct) else {
                    return false;
                };
                String::from_utf8_lossy(&plain).trim() == expected.trim()
            })();
            if let Some(flag) = ble_sig_verified.as_deref_mut() {
                *flag = verified;
            }
            let mut rsp = PbWriter::new();
            rsp.int32(1, if verified { 0 } else { 1 });
            rsp.string(2, &expected);
            let mut net = PbWriter::new();
            net.message(29, &rsp);
            vec![wrap_luba(
                MSG_TYPE_ESP,
                DEV_COMM_ESP,
                sender,
                MSG_ATTR_RESP,
                seqs,
                8,
                &net,
            )]
        }

        // DevNet.DrvWificonnectReq (8, 32): local BLE only (Cloud is blocked by security_filter).
        (8, 32) if source == TransportSource::LocalBle => {
            let mut bizid = 0i32;
            let mut req_ssid = String::new();
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    2 => bizid = v.as_i32().unwrap_or(0),
                    4 => req_ssid = v.as_str().unwrap_or("").to_string(),
                    _ => {}
                }
            }
            let cur = read_local_net_info("wlan0");
            // Declarative NixOS Wi-Fi is authoritative; report success when already on that SSID.
            let state_code = if !req_ssid.is_empty() && req_ssid == cur.ssid {
                0 // CONNECT_SUCCESS
            } else {
                7 // FAIL_CONNECT_FAIL (managed declaratively by NixOS sops-nix)
            };
            let mut rsp = PbWriter::new();
            rsp.int32(1, bizid);
            rsp.int32(2, state_code);
            let mut net = PbWriter::new();
            net.message(33, &rsp);
            vec![wrap_luba(
                MSG_TYPE_ESP,
                DEV_COMM_ESP,
                sender,
                MSG_ATTR_RESP,
                seqs,
                8,
                &net,
            )]
        }

        // DevNet.DrvWifiscanReq (8, 34) (Local BLE)
        (8, 34) if source == TransportSource::LocalBle => {
            let mut bizid = 0i32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 2 {
                    bizid = v.as_i32().unwrap_or(0);
                }
            }
            let cur = read_local_net_info("wlan0");
            let mut ap = PbWriter::new();
            ap.int32(1, 1);
            ap.int32(2, 3); // 2.4G + 5G
            ap.string(3, &cur.ssid);
            ap.int32(4, cur.rssi);
            let mut rsp = PbWriter::new();
            rsp.int32(1, bizid);
            rsp.message(2, &ap);
            let mut net = PbWriter::new();
            net.message(35, &rsp);
            vec![wrap_luba(
                MSG_TYPE_ESP,
                DEV_COMM_ESP,
                sender,
                MSG_ATTR_RESP,
                seqs,
                8,
                &net,
            )]
        }

        // DevNet.GetIotStateReq (8, 38)
        (8, 38) => {
            let mut req_id = 0i32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 1 {
                    req_id = v.as_i32().unwrap_or(0);
                }
            }
            let mut rsp = PbWriter::new();
            rsp.int32(1, req_id);
            rsp.int32(2, if cloud_connected { 1 } else { 0 });
            rsp.bool_field(3, true);
            let mut net = PbWriter::new();
            net.message(39, &rsp);
            vec![wrap_luba(
                MSG_TYPE_ESP,
                DEV_COMM_ESP,
                sender,
                MSG_ATTR_RESP,
                seqs,
                8,
                &net,
            )]
        }

        // DevNet.BlePairReq (8, 40) with anti-hijack gate:
        // Allow unbind (pair_flag == 0), verified RSA BleSignatureReq, or explicit pairing window.
        (8, 40) => {
            let mut req_id = 0i32;
            let mut pair_flag = 0u32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => req_id = v.as_i32().unwrap_or(0),
                    2 => pair_flag = v.as_u32().unwrap_or(1),
                    _ => {}
                }
            }
            let sig_ok = ble_sig_verified.as_deref().copied().unwrap_or(false);
            let window_open = controller
                .map(|c| c.snapshot().ble_pairing_open)
                .unwrap_or(true);
            let status = if pair_flag == 0 || sig_ok || window_open {
                if cloud_connected { 9 } else { 5 }
            } else {
                2 // unauthorized: open pairing window or present valid BleSignatureReq
            };
            let mut rsp = PbWriter::new();
            rsp.int32(1, req_id);
            rsp.uint32(2, status);
            rsp.string(3, &creds.device_name);
            let mut net = PbWriter::new();
            net.message(41, &rsp);
            vec![wrap_luba(
                MSG_TYPE_ESP,
                DEV_COMM_ESP,
                sender,
                MSG_ATTR_RESP,
                seqs,
                8,
                &net,
            )]
        }

        // DevNet.BleLINKtest (8, 42)
        (8, 42) => {
            let mut f1 = 0i32;
            let mut f2 = 0i64;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                match f {
                    1 => f1 = v.as_i32().unwrap_or(0),
                    2 => f2 = v.as_i64().unwrap_or(0),
                    _ => {}
                }
            }
            let mut rsp = PbWriter::new();
            rsp.int32(1, f1);
            rsp.int64(2, f2);
            rsp.int64(3, unix_timestamp_ms() as i64);
            let mut net = PbWriter::new();
            net.message(42, &rsp);
            vec![wrap_luba(
                MSG_TYPE_ESP,
                DEV_COMM_ESP,
                sender,
                MSG_ATTR_RESP,
                seqs,
                8,
                &net,
            )]
        }

        // DevNet.IotCheckReq (8, 43 -> 44)
        (8, 43) => {
            let mut req_id = 0i32;
            let mut sr = PbReader::new(sub_bytes);
            while let Ok(Some((f, v))) = sr.next_field() {
                if f == 1 {
                    req_id = v.as_i32().unwrap_or(0);
                }
            }
            let mut rsp = PbWriter::new();
            rsp.int32(1, req_id);
            rsp.uint32(2, if cloud_connected { 1 } else { 0 });
            rsp.string(6, &creds.broker_host);
            let mut net = PbWriter::new();
            net.message(44, &rsp);
            vec![wrap_luba(
                MSG_TYPE_ESP,
                DEV_COMM_ESP,
                sender,
                MSG_ATTR_RESP,
                seqs,
                8,
                &net,
            )]
        }

        _ => Vec::new(),
    }
}

pub fn decode_packed_hashes_for_test(raw: &[u8]) -> Vec<i64> {
    let mut r = PbReader::new(raw);
    let mut out = Vec::new();
    while let Ok(Some((f, v))) = r.next_field() {
        if f == 11 {
            if let PbValue::Bytes(nav) = v {
                let mut nr = PbReader::new(nav);
                while let Ok(Some((nf, nv))) = nr.next_field() {
                    if nf == 31 {
                        if let PbValue::Bytes(ack) = nv {
                            let mut ar = PbReader::new(ack);
                            while let Ok(Some((af, av))) = ar.next_field() {
                                if af == 13 {
                                    match av {
                                        PbValue::Varint(x) => out.push(x as i64),
                                        PbValue::Bytes(packed) => {
                                            if let Ok(vs) = decode_packed_varints(packed) {
                                                for x in vs {
                                                    out.push(x as i64);
                                                }
                                            }
                                        }
                                        _ => {}
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::crypto::base64_encode;
    use libremotion_hw::SimulationBackend;
    use std::process::Command;
    use std::sync::Arc;
    use tokio::sync::Mutex as TokioMutex;

    fn test_creds(rsa_path: PathBuf) -> MammotionDeviceCreds {
        MammotionDeviceCreds {
            product_key: "PK".to_string(),
            product_secret: "PS".to_string(),
            device_name: "Yuka-Test".to_string(),
            device_secret: "DS".to_string(),
            broker_host: "mqtt-eu.mammotion.com".to_string(),
            broker_port: 3083,
            soc_uid: "0123456789abcdef01234567".to_string(),
            soc_uid_path: PathBuf::from("/dev/null"),
            ble_rsa_key_path: rsa_path,
            has_mqtt_config_file: true,
        }
    }

    fn temp_dir(tag: &str) -> PathBuf {
        let dir = std::env::temp_dir().join(format!("lm-luba-{}-{}", tag, std::process::id()));
        let _ = std::fs::remove_dir_all(&dir);
        std::fs::create_dir_all(dir.join("usr/config/nav/elements")).unwrap();
        std::fs::create_dir_all(dir.join("usr/colmap_data/host/map")).unwrap();
        dir
    }

    fn make_backend(dir: &Path) -> SharedBackend {
        let mut garden = GardenMap::empty_with_dirs(
            dir,
            &dir.join("usr/colmap_data/host/map"),
            &dir.join("usr/config/nav"),
        );
        garden.zones.elements.push(ElementEntry {
            belong_to: -1,
            element_id: 1,
            gen_method: 1,
            hash: 0x1122_3344_5566_7788,
            hash_id: 0,
            hash_visual: 0,
            id: 1,
            modified: false,
            points: vec![0.0, 0.0, 5.0, 0.0, 5.0, 5.0, 0.0, 5.0],
            points_num: Some(4),
            points_visual: None,
            extra: Default::default(),
        });
        let _ = garden.save_zones();
        Arc::new(TokioMutex::new(Box::new(SimulationBackend::new(garden))))
    }

    fn wrap_inbound(msgtype: u32, sub_field: u32, sub_msg: &PbWriter, echo: i64) -> Vec<u8> {
        let mut w = PbWriter::new();
        w.uint32(1, msgtype);
        w.uint32(2, DEV_MOBILEAPP);
        w.uint32(3, DEV_MAINCTL);
        w.uint32(4, 1);
        w.int32(5, 42);
        w.int64(7, echo);
        w.message(sub_field, sub_msg);
        w.into_bytes()
    }

    fn read_sub_msg(raw: &[u8], top_field: u32, inner_field: u32) -> Option<(i64, Vec<u8>)> {
        let mut r = PbReader::new(raw);
        let mut echo = 0i64;
        let mut out = None;
        while let Ok(Some((f, v))) = r.next_field() {
            if f == 7 {
                echo = v.as_i64().unwrap_or(0);
            } else if f == top_field {
                let mut ir = PbReader::new(v.as_bytes()?);
                while let Ok(Some((sf, sv))) = ir.next_field() {
                    if sf == inner_field {
                        out = Some(sv.as_bytes()?.to_vec());
                    }
                }
            }
        }
        out.map(|b| (echo, b))
    }

    #[tokio::test]
    async fn ble_signature_rsa_and_pairing_anti_hijack_gate() {
        let dir = temp_dir("sig");
        let priv_pem = dir.join("rsa_priv.pem");
        let pub_pem = dir.join("rsa_pub.pem");
        let challenge = dir.join("challenge.txt");
        let enc_out = dir.join("challenge.enc");
        std::fs::write(&challenge, b"pair-nonce-77").unwrap();
        let ok_gen = Command::new("openssl")
            .args([
                "genpkey",
                "-algorithm",
                "RSA",
                "-pkeyopt",
                "rsa_keygen_bits:1024",
                "-out",
                priv_pem.to_str().unwrap(),
            ])
            .status()
            .is_ok_and(|s| s.success());
        let ok_pub = ok_gen
            && Command::new("openssl")
                .args([
                    "pkey",
                    "-in",
                    priv_pem.to_str().unwrap(),
                    "-pubout",
                    "-out",
                    pub_pem.to_str().unwrap(),
                ])
                .status()
                .is_ok_and(|s| s.success());
        let ok_enc = ok_pub
            && Command::new("openssl")
                .args([
                    "pkeyutl",
                    "-encrypt",
                    "-pubin",
                    "-inkey",
                    pub_pem.to_str().unwrap(),
                    "-pkeyopt",
                    "rsa_padding_mode:pkcs1",
                    "-in",
                    challenge.to_str().unwrap(),
                    "-out",
                    enc_out.to_str().unwrap(),
                ])
                .status()
                .is_ok_and(|s| s.success());
        let creds = test_creds(priv_pem.clone());
        let backend = make_backend(&dir);
        let ctrl = MammotionCompatController::new(dir.join("compat.json"), Some(&creds), true, true);
        let mut sig_ok = false;

        // Closed pairing window and unverified signature -> status 2.
        let mut pair_req = PbWriter::new();
        pair_req.int32(1, 10);
        pair_req.uint32(2, 1);
        let mut net = PbWriter::new();
        net.message(40, &pair_req);
        let raw_pair = wrap_inbound(MSG_TYPE_ESP, 8, &net, 99);
        let rsp_denied = handle_inbound_luba_with_ctx(
            &raw_pair,
            TransportSource::LocalBle,
            &creds,
            true,
            &backend,
            Some(&mut sig_ok),
            Some(&ctrl),
        )
        .await;
        let (echo, body) = read_sub_msg(&rsp_denied[0], 8, 41).expect("BlePairRsp");
        assert_eq!(echo, 99);
        let mut pr = PbReader::new(&body);
        let mut status = 0u32;
        while let Ok(Some((f, v))) = pr.next_field() {
            if f == 2 {
                status = v.as_u32().unwrap_or(0);
            }
        }
        assert_eq!(status, 2);

        // Unbind (pair_flag == 0) is always allowed.
        let mut unbind_req = PbWriter::new();
        unbind_req.int32(1, 11);
        let mut unbind_net = PbWriter::new();
        unbind_net.message(40, &unbind_req);
        let raw_unbind = wrap_inbound(MSG_TYPE_ESP, 8, &unbind_net, 100);
        let rsp_unbind = handle_inbound_luba_with_ctx(
            &raw_unbind,
            TransportSource::LocalBle,
            &creds,
            true,
            &backend,
            Some(&mut sig_ok),
            Some(&ctrl),
        )
        .await;
        let (_, ubody) = read_sub_msg(&rsp_unbind[0], 8, 41).unwrap();
        let mut ur = PbReader::new(&ubody);
        let mut ustatus = 0u32;
        while let Ok(Some((f, v))) = ur.next_field() {
            if f == 2 {
                ustatus = v.as_u32().unwrap_or(0);
            }
        }
        assert_eq!(ustatus, 9);

        // If OpenSSL CLI is available, verify RSA BleSignatureReq unlocks pairing.
        if ok_enc {
            let ct = std::fs::read(&enc_out).unwrap();
            let mut sig_req = PbWriter::new();
            sig_req.string(1, &base64_encode(&ct));
            sig_req.string(2, "pair-nonce-77");
            let mut snet = PbWriter::new();
            snet.message(29, &sig_req);
            let raw_sig = wrap_inbound(MSG_TYPE_ESP, 8, &snet, 101);
            let _ = handle_inbound_luba_with_ctx(
                &raw_sig,
                TransportSource::LocalBle,
                &creds,
                true,
                &backend,
                Some(&mut sig_ok),
                Some(&ctrl),
            )
            .await;
            assert!(sig_ok);

            let rsp_ok = handle_inbound_luba_with_ctx(
                &raw_pair,
                TransportSource::LocalBle,
                &creds,
                true,
                &backend,
                Some(&mut sig_ok),
                Some(&ctrl),
            )
            .await;
            let (_, ok_body) = read_sub_msg(&rsp_ok[0], 8, 41).unwrap();
            let mut or = PbReader::new(&ok_body);
            let mut ostatus = 0u32;
            while let Ok(Some((f, v))) = or.next_field() {
                if f == 2 {
                    ostatus = v.as_u32().unwrap_or(0);
                }
            }
            assert_eq!(ostatus, 9);
        }

        // Open pairing window also unlocks pairing without signature.
        sig_ok = false;
        ctrl.set_pairing_window(true, 600);
        let rsp_win = handle_inbound_luba_with_ctx(
            &raw_pair,
            TransportSource::LocalBle,
            &creds,
            true,
            &backend,
            Some(&mut sig_ok),
            Some(&ctrl),
        )
        .await;
        let (_, wbody) = read_sub_msg(&rsp_win[0], 8, 41).unwrap();
        let mut wr = PbReader::new(&wbody);
        let mut wstatus = 0u32;
        while let Ok(Some((f, v))) = wr.next_field() {
            if f == 2 {
                wstatus = v.as_u32().unwrap_or(0);
            }
        }
        assert_eq!(wstatus, 9);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[tokio::test]
    async fn batch_config_set_and_query_roundtrip() {
        let dir = temp_dir("batch");
        let creds = test_creds(dir.join("missing.pem"));
        let backend = make_backend(&dir);

        // Set batchcfg id=1 (RainStateCfg enabled=1, tactics=2) and id=4 (FillLightState on=1).
        let mut rain = PbWriter::new();
        rain.int32(1, 1);
        rain.int32(2, 2);
        let mut c1 = PbWriter::new();
        c1.uint32(1, 1);
        c1.message(3, &rain);

        let mut light = PbWriter::new();
        light.int32(1, 1);
        let mut c4 = PbWriter::new();
        c4.uint32(1, 4);
        c4.message(6, &light);

        let mut set_req = PbWriter::new();
        set_req.int32(1, 1);
        set_req.message(2, &c1);
        set_req.message(2, &c4);
        let mut sys_set = PbWriter::new();
        sys_set.message(85, &set_req);
        let raw_set = wrap_inbound(MSG_TYPE_EMBED_SYS, 10, &sys_set, 55);
        let rsp_set = handle_inbound_luba(&raw_set, TransportSource::CloudMqtt, &creds, true, &backend).await;
        assert!(read_sub_msg(&rsp_set[0], 10, 86).is_some());

        let st = backend.lock().await.get_state();
        assert!(st.settings.rain_protection);
        assert_eq!(st.settings.rain_tactics, RainTactics::Delay);
        assert!(st.settings.headlights);

        // Query back id=1 and id=4.
        let mut q_req = PbWriter::new();
        q_req.int32(1, 1);
        q_req.packed_uint32(2, &[1, 4]);
        let mut sys_q = PbWriter::new();
        sys_q.message(83, &q_req);
        let raw_q = wrap_inbound(MSG_TYPE_EMBED_SYS, 10, &sys_q, 56);
        let rsp_q = handle_inbound_luba(&raw_q, TransportSource::CloudMqtt, &creds, true, &backend).await;
        let (echo, qbody) = read_sub_msg(&rsp_q[0], 10, 84).expect("batch query resp");
        assert_eq!(echo, 56);
        let mut count = 0;
        let mut qr = PbReader::new(&qbody);
        while let Ok(Some((f, _))) = qr.next_field() {
            if f == 2 {
                count += 1;
            }
        }
        assert_eq!(count, 2);

        // 2.3.35.18 batchcfg id=10 (ChildProtection, field 12) and id=11 (ReverseMode, field 13).
        let mut cp = PbWriter::new();
        cp.int32(1, 1);
        cp.int32(2, 2);
        let mut c10 = PbWriter::new();
        c10.uint32(1, 10);
        c10.message(12, &cp);

        let mut rm = PbWriter::new();
        rm.int32(1, 0);
        rm.int32(2, 1);
        let mut c11 = PbWriter::new();
        c11.uint32(1, 11);
        c11.message(13, &rm);

        let mut set_req2 = PbWriter::new();
        set_req2.int32(1, 2);
        set_req2.message(2, &c10);
        set_req2.message(2, &c11);
        let mut sys_set2 = PbWriter::new();
        sys_set2.message(85, &set_req2);
        let raw_set2 = wrap_inbound(MSG_TYPE_EMBED_SYS, 10, &sys_set2, 57);
        let rsp_set2 = handle_inbound_luba(&raw_set2, TransportSource::CloudMqtt, &creds, true, &backend).await;
        assert!(read_sub_msg(&rsp_set2[0], 10, 86).is_some());

        let st2 = backend.lock().await.get_state();
        assert!(st2.settings.child_protection);
        assert!(!st2.settings.reverse_safety_mode);

        let mut q_req2 = PbWriter::new();
        q_req2.int32(1, 2);
        q_req2.packed_uint32(2, &[10, 11]);
        let mut sys_q2 = PbWriter::new();
        sys_q2.message(83, &q_req2);
        let raw_q2 = wrap_inbound(MSG_TYPE_EMBED_SYS, 10, &sys_q2, 58);
        let rsp_q2 = handle_inbound_luba(&raw_q2, TransportSource::CloudMqtt, &creds, true, &backend).await;
        let (_, qbody2) = read_sub_msg(&rsp_q2[0], 10, 84).expect("batch query 10/11 resp");
        let mut count2 = 0;
        let mut qr2 = PbReader::new(&qbody2);
        while let Ok(Some((f, _))) = qr2.next_field() {
            if f == 2 {
                count2 += 1;
            }
        }
        assert_eq!(count2, 2);

        // 2.3.35.18 MctlDriver.DrvSessionExitAppNfty (12, 20) -> zero manual drive + (12, 21) ack.
        let mut exit_req = PbWriter::new();
        exit_req.string(1, "sess-abc");
        exit_req.uint32(2, 99);
        let mut drv_exit = PbWriter::new();
        drv_exit.message(20, &exit_req);
        let raw_exit = wrap_inbound(MSG_TYPE_EMBED_DRIVER, 12, &drv_exit, 59);
        let rsp_exit = handle_inbound_luba(&raw_exit, TransportSource::CloudMqtt, &creds, true, &backend).await;
        let (echo_exit, ebody) = read_sub_msg(&rsp_exit[0], 12, 21).expect("DrvSessionExitNfty");
        assert_eq!(echo_exit, 59);
        let mut er = PbReader::new(&ebody);
        let mut ack_seq = 0u32;
        while let Ok(Some((f, v))) = er.next_field() {
            if f == 1 {
                ack_seq = v.as_u32().unwrap_or(0);
            }
        }
        assert_eq!(ack_seq, 99);
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[tokio::test]
    async fn zone_rename_persists_and_echoes_device_id() {
        let dir = temp_dir("rename");
        let creds = test_creds(dir.join("missing.pem"));
        let backend = make_backend(&dir);

        let mut req = PbWriter::new();
        req.int32(1, 1);
        req.fixed64(2, 0x1122_3344_5566_7788);
        req.string(3, "Front Lawn");
        req.string(5, "CUSTOM-DEV-ID");
        let mut nav = PbWriter::new();
        nav.message(58, &req);
        let raw = wrap_inbound(MSG_TYPE_NAV, 11, &nav, 77);
        let rsp = handle_inbound_luba(&raw, TransportSource::CloudMqtt, &creds, true, &backend).await;
        let (echo, body) = read_sub_msg(&rsp[0], 11, 61).expect("AppGetAllAreaHashName");
        assert_eq!(echo, 77);

        let mut dev_echo = String::new();
        let mut name_found = String::new();
        let mut r = PbReader::new(&body);
        while let Ok(Some((f, v))) = r.next_field() {
            match f {
                1 => dev_echo = v.as_str().unwrap_or("").to_string(),
                2 => {
                    let mut ir = PbReader::new(v.as_bytes().unwrap());
                    while let Ok(Some((ff, vv))) = ir.next_field() {
                        if ff == 2 {
                            name_found = vv.as_str().unwrap_or("").to_string();
                        }
                    }
                }
                _ => {}
            }
        }
        assert_eq!(dev_echo, "CUSTOM-DEV-ID");
        assert_eq!(name_found, "Front Lawn");
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[tokio::test]
    async fn safe_user_reset_backs_up_before_clearing() {
        let dir = temp_dir("reset");
        let creds = test_creds(dir.join("missing.pem"));
        let backend = make_backend(&dir);
        let ctrl = MammotionCompatController::new(dir.join("compat.json"), Some(&creds), true, true);
        assert!(!ctrl.is_pairing_open());

        let backup = perform_safe_user_reset(&backend, Some(&ctrl))
            .await
            .expect("safe reset should succeed while docked");
        assert!(backup.exists(), "backup file must exist");
        let backup_text = std::fs::read_to_string(&backup).unwrap();
        assert!(backup_text.contains("zones.json"));

        let guard = backend.lock().await;
        assert!(guard.garden().zones.elements.is_empty());
        assert!(guard.garden().task_schedule.subtasks.is_empty());
        assert!(ctrl.is_pairing_open());
        let _ = std::fs::remove_dir_all(&dir);
        let _ = std::fs::remove_file(&backup);
    }

    fn make_v2_backend(dir: &Path) -> SharedBackend {
        let mut garden = GardenMap::empty_with_dirs(
            dir,
            &dir.join("usr/colmap_data/host/map"),
            &dir.join("usr/config/nav"),
        );
        garden.charger_pose.charge_pos_0.x = 0.009;
        garden.charger_pose.charge_pos_0.y = -0.011;
        garden.charger_pose.charge_pos_0.yaw = -0.002088;
        garden.upload_texture_hash = Some("639b76da7824f99a710794458267cc28".to_string());
        garden.zones.elements.push(ElementEntry {
            belong_to: -1,
            element_id: 1,
            gen_method: 1,
            hash: 8_126_788_665_168_170_649,
            hash_id: 0,
            hash_visual: 4_925_066_544_058_295_837,
            id: 0,
            modified: false,
            points: vec![0.0, 0.0, 10.0, 0.0, 10.0, 10.0, 0.0, 10.0],
            points_num: Some(4),
            points_visual: Some(vec![1.0, 1.0, 9.0, 1.0, 9.0, 9.0, 1.0, 9.0]),
            extra: Default::default(),
        });
        garden.task_schedule.subtasks.insert(
            "subtask0".to_string(),
            json!({
                "userId": "618118969030606848",
                "deviceId": "Yuka-Test",
                "planId": "17799530517622627164",
                "taskId": "1",
                "taskName": "Aufgabe-1",
                "triggerTime": "08:00",
                "validFlag": true,
                "requestCoverageParam": {
                    "knifeHeight": 70,
                    "jobMode": 4,
                    "edgeMode": 4,
                    "channelWidth": 12,
                    "UltraWave": 11,
                    "channelMode": 1,
                    "speed": 0.4,
                    "zoneHashs": [4_925_066_544_058_295_837u64]
                }
            }),
        );
        garden.task_schedule.total_schedule_num = 1;
        let _ = garden.save_zones();
        let _ = garden.save_schedules();
        Arc::new(TokioMutex::new(Box::new(SimulationBackend::new(garden))))
    }

    #[test]
    fn enu_yaw_converts_to_mammotion_app_toward_deg() {
        assert!((enu_yaw_to_app_toward_deg(0.0) - 90.0).abs() < 1e-6);
        assert!((enu_yaw_to_app_toward_deg(std::f64::consts::FRAC_PI_2) - 0.0).abs() < 1e-6);
        assert!((enu_yaw_to_app_toward_deg(std::f64::consts::PI) - (-90.0)).abs() < 1e-6);
        assert!((enu_yaw_to_app_toward_deg(-std::f64::consts::FRAC_PI_2).abs() - 180.0).abs() < 1e-6);
        let dock_toward = enu_yaw_to_app_toward_deg(-0.002088218316124235);
        assert!((dock_toward - 90.119646).abs() < 1e-4);
        assert_eq!((dock_toward * 10000.0).round() as i32, 901196);
    }

    #[test]
    fn murmur64b_61_matches_stock_mower_hashes() {
        let map_hashes: [u64; 7] = [
            4_925_066_544_058_295_837,
            3_548_337_261_184_540_530,
            5_784_540_588_730_217_558,
            7_558_180_432_545_301_069,
            2_218_344_282_284_053_582,
            1_697_289_008_997_110_592,
            3_766_160_411_932_212_655,
        ];
        assert_eq!(murmur64b_u64_slice(&map_hashes), 4_568_035_569_515_734_581);
        assert_eq!(murmur64b_i64_slice(&SYS_UPDATE_BUF_3), 2_718_892_255_234_030_597);
    }

    #[tokio::test]
    async fn yuka_product_type_report_info_and_update_buf() {
        let dir = temp_dir("yuka-report");
        let creds = test_creds(dir.join("missing.pem"));
        let backend = make_v2_backend(&dir);

        // (10, 36) product type info
        let mut sys_pt = PbWriter::new();
        sys_pt.int32(36, 1);
        let raw_pt = wrap_inbound(MSG_TYPE_EMBED_SYS, 10, &sys_pt, 10);
        let rsp_pt = handle_inbound_luba(&raw_pt, TransportSource::CloudMqtt, &creds, true, &backend).await;
        let (_, pt_body) = read_sub_msg(&rsp_pt[0], 10, 36).expect("product type info");
        let mut f1 = 0i32;
        let mut f2 = String::new();
        let mut f3 = String::new();
        let mut ptr = PbReader::new(&pt_body);
        while let Ok(Some((f, v))) = ptr.next_field() {
            match f {
                1 => f1 = v.as_i32().unwrap_or(0),
                2 => f2 = v.as_str().unwrap_or("").to_string(),
                3 => f3 = v.as_str().unwrap_or("").to_string(),
                _ => {}
            }
        }
        assert_eq!(f1, 136);
        assert_eq!(f2, "YUKA mini 2 800 LiDAR");
        assert_eq!(f3, "136");

        // (10, 38) -> (10, 39) with bol_hash, pos_type=11, rpt_work fields, and texture hash
        let mut sys_cfg = PbWriter::new();
        sys_cfg.message(38, &PbWriter::new());
        let raw_cfg = wrap_inbound(MSG_TYPE_EMBED_SYS, 10, &sys_cfg, 11);
        let rsp_cfg = handle_inbound_luba(&raw_cfg, TransportSource::CloudMqtt, &creds, true, &backend).await;
        let (_, rep_body) = read_sub_msg(&rsp_cfg[0], 10, 39).expect("report_info_data");
        let mut loc_x = 0i32;
        let mut loc_y = 0i32;
        let mut loc_toward = 0i32;
        let mut loc_pos_type = 0i32;
        let mut loc_bol_hash = 0u64;
        let mut work_ub_zone = 0u64;
        let mut work_init_cfg = 0u64;
        let mut work_tex = String::new();
        let mut work_area = 0i32;
        let mut rr = PbReader::new(&rep_body);
        while let Ok(Some((f, v))) = rr.next_field() {
            match f {
                4 => {
                    let mut lr = PbReader::new(v.as_bytes().unwrap());
                    while let Ok(Some((lf, lv))) = lr.next_field() {
                        match lf {
                            1 => loc_x = lv.as_i32().unwrap_or(0),
                            2 => loc_y = lv.as_i32().unwrap_or(0),
                            3 => loc_toward = lv.as_i32().unwrap_or(0),
                            4 => loc_pos_type = lv.as_i32().unwrap_or(0),
                            6 => loc_bol_hash = lv.as_u64().unwrap_or(0),
                            _ => {}
                        }
                    }
                }
                5 => {
                    let mut wr = PbReader::new(v.as_bytes().unwrap());
                    while let Ok(Some((wf, wv))) = wr.next_field() {
                        match wf {
                            4 => work_area = wv.as_i32().unwrap_or(0),
                            12 => work_ub_zone = wv.as_u64().unwrap_or(0),
                            14 => work_init_cfg = wv.as_u64().unwrap_or(0),
                            24 => {
                                let mut tr = PbReader::new(wv.as_bytes().unwrap());
                                while let Ok(Some((tf, tv))) = tr.next_field() {
                                    if tf == 1 {
                                        work_tex = tv.as_str().unwrap_or("").to_string();
                                    }
                                }
                            }
                            _ => {}
                        }
                    }
                }
                _ => {}
            }
        }
        let expected_bol = murmur64b_u64_slice(&[4_925_066_544_058_295_837]);
        assert_eq!(loc_x, 90);
        assert_eq!(loc_y, -110);
        assert_eq!(loc_toward, 901196);
        assert_eq!(loc_pos_type, 11);
        assert_eq!(loc_bol_hash, expected_bol);
        assert!(work_area > 0);
        assert_eq!(work_ub_zone, 2_718_892_255_234_030_597);
        assert_ne!(work_init_cfg, 0);
        assert_eq!(work_tex, "639b76da7824f99a710794458267cc28");

        // (10, 12) context=3 -> (10, 27) 17-int64 config buf with charge_pos_valid = 1
        let mut comm = PbWriter::new();
        comm.int32(1, 1);
        comm.int32(2, 5);
        comm.int32(3, 3);
        let mut sys_comm = PbWriter::new();
        sys_comm.message(12, &comm);
        let raw_comm = wrap_inbound(MSG_TYPE_EMBED_SYS, 10, &sys_comm, 12);
        let rsp_comm = handle_inbound_luba(&raw_comm, TransportSource::CloudMqtt, &creds, true, &backend).await;
        let (_, upd_body) = read_sub_msg(&rsp_comm[1], 10, 27).expect("systemUpdateBuf_msg");
        let mut ur = PbReader::new(&upd_body);
        let mut buf_vals = Vec::new();
        while let Ok(Some((f, v))) = ur.next_field() {
            if f == 1 {
                if let PbValue::Bytes(packed) = v {
                    buf_vals = decode_packed_varints(packed).unwrap();
                }
            }
        }
        assert_eq!(buf_vals.len(), 17);
        assert_eq!(buf_vals[0], 1);
        assert_eq!(buf_vals[9], 1);
        assert_eq!(
            murmur64b_i64_slice(&buf_vals.iter().map(|&v| v as i64).collect::<Vec<_>>()),
            work_init_cfg
        );
        let _ = std::fs::remove_dir_all(&dir);
    }

    #[tokio::test]
    async fn nav_hash_list_comm_data_and_readonly_queries() {
        let dir = temp_dir("yuka-nav");
        let creds = test_creds(dir.join("missing.pem"));
        let backend = make_v2_backend(&dir);
        let zone_vh = 4_925_066_544_058_295_837u64;

        // (11, 30) sub_cmd=0 returns hash_visual and hash_len = 8 bytes
        let mut hl_req = PbWriter::new();
        hl_req.int32(1, 1);
        hl_req.int32(2, 0);
        let mut nav_hl = PbWriter::new();
        nav_hl.message(30, &hl_req);
        let raw_hl = wrap_inbound(MSG_TYPE_NAV, 11, &nav_hl, 20);
        let rsp_hl = handle_inbound_luba(&raw_hl, TransportSource::CloudMqtt, &creds, true, &backend).await;
        let (_, hl_body) = read_sub_msg(&rsp_hl[0], 11, 31).expect("NavGetHashListAck");
        let mut hl_hash = 0u64;
        let mut hl_len = 0i32;
        let mut hl_vals = Vec::new();
        let mut hr = PbReader::new(&hl_body);
        while let Ok(Some((f, v))) = hr.next_field() {
            match f {
                5 => hl_hash = v.as_u64().unwrap_or(0),
                6 => hl_len = v.as_i32().unwrap_or(0),
                13 => hl_vals.push(v.as_u64().unwrap_or(0)),
                _ => {}
            }
        }
        assert_eq!(hl_vals, vec![zone_vh]);
        assert_eq!(hl_len, 8);
        assert_eq!(hl_hash, murmur64b_u64_slice(&[zone_vh]));

        // (11, 30) sub_cmd=2 is App frame ACK -> empty reply
        let mut hl_ack = PbWriter::new();
        hl_ack.int32(1, 1);
        hl_ack.int32(2, 2);
        let mut nav_hl_ack = PbWriter::new();
        nav_hl_ack.message(30, &hl_ack);
        let raw_hl_ack = wrap_inbound(MSG_TYPE_NAV, 11, &nav_hl_ack, 21);
        assert!(
            handle_inbound_luba(&raw_hl_ack, TransportSource::CloudMqtt, &creds, true, &backend)
                .await
                .is_empty()
        );

        // (11, 32) sub_cmd=2 is App frame ACK -> empty reply and MUST NOT delete zones
        let mut cd_ack = PbWriter::new();
        cd_ack.int32(1, 1);
        cd_ack.int32(2, 2);
        cd_ack.int32(3, 8);
        cd_ack.int32(4, 3);
        cd_ack.fixed64(5, zone_vh);
        let mut nav_cd_ack = PbWriter::new();
        nav_cd_ack.message(32, &cd_ack);
        let raw_cd_ack = wrap_inbound(MSG_TYPE_NAV, 11, &nav_cd_ack, 22);
        assert!(
            handle_inbound_luba(&raw_cd_ack, TransportSource::CloudMqtt, &creds, true, &backend)
                .await
                .is_empty()
        );
        assert_eq!(backend.lock().await.garden().zones.elements.len(), 1);

        // (11, 32) action=8, type=3, hash=0 -> 5-point dock polygon with data_len=40
        let mut dock_req = PbWriter::new();
        dock_req.int32(1, 1);
        dock_req.int32(2, 1);
        dock_req.int32(3, 8);
        dock_req.int32(4, 3);
        let mut nav_dock = PbWriter::new();
        nav_dock.message(32, &dock_req);
        let raw_dock = wrap_inbound(MSG_TYPE_NAV, 11, &nav_dock, 23);
        let rsp_dock = handle_inbound_luba(&raw_dock, TransportSource::CloudMqtt, &creds, true, &backend).await;
        let (_, dock_body) = read_sub_msg(&rsp_dock[0], 11, 33).expect("dock boundary ack");
        let mut dock_len = 0i32;
        let mut dock_pts = 0usize;
        let mut dock_dh = 0u64;
        let mut dr = PbReader::new(&dock_body);
        while let Ok(Some((f, v))) = dr.next_field() {
            match f {
                11 => dock_dh = v.as_u64().unwrap_or(0),
                12 => dock_len = v.as_i32().unwrap_or(0),
                13 => dock_pts += 1,
                _ => {}
            }
        }
        assert_eq!(dock_dh, 0x91);
        assert_eq!(dock_pts, 5);
        assert_eq!(dock_len, 40);

        // (11, 32) action=8 with hash_visual returns points_visual and data_len = 4 * 8 = 32
        let mut z_req = PbWriter::new();
        z_req.int32(1, 1);
        z_req.int32(2, 1);
        z_req.int32(3, 8);
        z_req.fixed64(5, zone_vh);
        let mut nav_z = PbWriter::new();
        nav_z.message(32, &z_req);
        let raw_z = wrap_inbound(MSG_TYPE_NAV, 11, &nav_z, 24);
        let rsp_z = handle_inbound_luba(&raw_z, TransportSource::CloudMqtt, &creds, true, &backend).await;
        let (_, z_body) = read_sub_msg(&rsp_z[0], 11, 33).expect("zone visual ack");
        let mut z_len = 0i32;
        let mut first_x = 0.0f32;
        let mut zr = PbReader::new(&z_body);
        while let Ok(Some((f, v))) = zr.next_field() {
            match f {
                12 => z_len = v.as_i32().unwrap_or(0),
                13 if first_x == 0.0 => {
                    let mut cr = PbReader::new(v.as_bytes().unwrap());
                    while let Ok(Some((cf, cv))) = cr.next_field() {
                        if cf == 1 {
                            first_x = cv.as_f32().unwrap_or(0.0);
                        }
                    }
                }
                _ => {}
            }
        }
        assert_eq!(z_len, 32);
        assert!((first_x - 1.0).abs() < 1e-4);

        // (11, 40) sub_cmd=2 read-only schedule query preserves Aufgabe-1
        let mut sch_req = PbWriter::new();
        sch_req.int32(2, 2);
        let mut nav_sch = PbWriter::new();
        nav_sch.message(40, &sch_req);
        let raw_sch = wrap_inbound(MSG_TYPE_NAV, 11, &nav_sch, 25);
        let rsp_sch = handle_inbound_luba(&raw_sch, TransportSource::CloudMqtt, &creds, true, &backend).await;
        let (_, sch_body) = read_sub_msg(&rsp_sch[0], 11, 40).expect("NavPlanJobSet read");
        let mut sch_name = String::new();
        let mut sch_hashes = Vec::new();
        let mut sr = PbReader::new(&sch_body);
        while let Ok(Some((f, v))) = sr.next_field() {
            match f {
                27 => sch_name = v.as_str().unwrap_or("").to_string(),
                29 => sch_hashes = v.as_bytes().unwrap_or(&[]).to_vec(),
                _ => {}
            }
        }
        assert_eq!(sch_name, "Aufgabe-1");
        assert_eq!(sch_hashes, zone_vh.to_le_bytes().to_vec());
        assert_eq!(backend.lock().await.garden().task_schedule.subtasks.len(), 1);

        // Toggle planSwitch via (11, 40) sub_cmd=4 preserving existing fields.
        {
            let mut guard = backend.lock().await;
            let s0 = guard.garden_mut().task_schedule.subtasks.get_mut("subtask0").unwrap();
            s0["requestCoverageParam"]["planSwitch"] = json!(1);
        }
        let rsp_off = handle_inbound_luba(&raw_sch, TransportSource::CloudMqtt, &creds, true, &backend).await;
        let (_, off_body) = read_sub_msg(&rsp_off[0], 11, 40).expect("NavPlanJobSet off read");
        let mut off_ps = -1;
        let mut sr_off = PbReader::new(&off_body);
        while let Ok(Some((f, v))) = sr_off.next_field() {
            if f == 20 {
                off_ps = v.as_i32().unwrap_or(-1);
            }
        }
        assert_eq!(off_ps, 1);

        let mut tog_on = PbWriter::new();
        tog_on.int32(2, 4);
        tog_on.string(9, "17799530517622627164");
        tog_on.int32(20, 0);
        let mut nav_on = PbWriter::new();
        nav_on.message(40, &tog_on);
        let raw_on = wrap_inbound(MSG_TYPE_NAV, 11, &nav_on, 27);
        let _ = handle_inbound_luba(&raw_on, TransportSource::CloudMqtt, &creds, true, &backend).await;
        {
            let guard = backend.lock().await;
            let s0 = guard.garden().task_schedule.subtasks.get("subtask0").unwrap();
            assert_eq!(s0["validFlag"].as_bool(), Some(true));
            assert_eq!(s0["requestCoverageParam"]["planSwitch"].as_i64(), Some(0));
            assert_eq!(s0["requestCoverageParam"]["knifeHeight"].as_i64(), Some(70));
            assert!(libremotion_map::is_subtask_schedule_enabled(s0));
        }

        let mut tog_off = PbWriter::new();
        tog_off.int32(2, 4);
        tog_off.string(9, "17799530517622627164");
        tog_off.int32(20, 1);
        let mut nav_off = PbWriter::new();
        nav_off.message(40, &tog_off);
        let raw_off = wrap_inbound(MSG_TYPE_NAV, 11, &nav_off, 28);
        let _ = handle_inbound_luba(&raw_off, TransportSource::CloudMqtt, &creds, true, &backend).await;
        {
            let guard = backend.lock().await;
            let s0 = guard.garden().task_schedule.subtasks.get("subtask0").unwrap();
            assert_eq!(s0["validFlag"].as_bool(), Some(true));
            assert_eq!(s0["requestCoverageParam"]["planSwitch"].as_i64(), Some(1));
            assert!(!libremotion_map::is_subtask_schedule_enabled(s0));
        }

        // (11, 41) sub_cmd=2 quiet hours read query (default and field_7=99)
        let mut qh_req = PbWriter::new();
        qh_req.int32(1, 2);
        let mut nav_qh = PbWriter::new();
        nav_qh.message(41, &qh_req);
        let raw_qh = wrap_inbound(MSG_TYPE_NAV, 11, &nav_qh, 26);
        let rsp_qh = handle_inbound_luba(&raw_qh, TransportSource::CloudMqtt, &creds, true, &backend).await;
        let (_, qh_body) = read_sub_msg(&rsp_qh[0], 11, 41).expect("NavUnableTimeSet read");
        let mut q3 = String::new();
        let mut q4 = String::new();
        let mut qr = PbReader::new(&qh_body);
        while let Ok(Some((f, v))) = qr.next_field() {
            match f {
                3 => q3 = v.as_str().unwrap_or("").to_string(),
                4 => q4 = v.as_str().unwrap_or("").to_string(),
                _ => {}
            }
        }
        assert_eq!((q3.as_str(), q4.as_str()), ("0", "0"));

        let mut qh99 = PbWriter::new();
        qh99.int32(1, 2);
        qh99.int32(7, 99);
        let mut nav_qh99 = PbWriter::new();
        nav_qh99.message(41, &qh99);
        let raw_qh99 = wrap_inbound(MSG_TYPE_NAV, 11, &nav_qh99, 27);
        let rsp_qh99 = handle_inbound_luba(&raw_qh99, TransportSource::CloudMqtt, &creds, true, &backend).await;
        let (_, qh99_body) = read_sub_msg(&rsp_qh99[0], 11, 41).expect("NavUnableTimeSet 99 read");
        let mut q99_3 = String::new();
        let mut q99_4 = String::new();
        let mut q99_7 = 0i32;
        let mut qr99 = PbReader::new(&qh99_body);
        while let Ok(Some((f, v))) = qr99.next_field() {
            match f {
                3 => q99_3 = v.as_str().unwrap_or("").to_string(),
                4 => q99_4 = v.as_str().unwrap_or("").to_string(),
                7 => q99_7 = v.as_i32().unwrap_or(0),
                _ => {}
            }
        }
        assert_eq!((q99_3.as_str(), q99_4.as_str(), q99_7), ("484", "1001", 99));
        let _ = std::fs::remove_dir_all(&dir);
    }
}
