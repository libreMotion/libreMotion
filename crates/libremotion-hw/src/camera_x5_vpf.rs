//! Pure-Rust Horizon X5 native VPF/MIPI/ION/I2C camera capture driver.
//!
//! Bypasses the proprietary `cam-service` / `libvpf.so` / `libsc132gs.so` userspace blobs by
//! speaking directly to the GPL Horizon X5 kernel drivers (`vs_sif_nat`, `hobot_vin_vnode`,
//! `hobot_mipicsi`, `hobot_mipiphy`, `/dev/ion`, `/dev/i2c-*`, and `/dev/gpiochip*`).

use std::fs;
#[cfg(target_os = "linux")]
use std::io;
use std::path::Path;
#[cfg(target_os = "linux")]
use std::path::PathBuf;
use std::time::Instant;

/// Default persisted camera orientation override file (`none`, `rot90_cw`, `rot90_ccw`, `rot180`).
pub const DEFAULT_CAM_ORIENT_PATH: &str = "/userdata/libremotion-cam-orient";

/// Verified SC132GS 1-lane linear init sequence extracted from stock `2.3.35.18`
/// `libsc132gs.so.1.0.0` (`.data+0x7f8`), modified to stay in free-running master mode
/// (`framelenth = 1500` via `0x320E=0x05, 0x320F=0xDC`) without waiting for external FSYNC pulses.
pub const SC132GS_1LANE_INIT_1088X1280_MASTER: &[(u16, u8)] = &[
    (0x0103, 0x01), (0x0100, 0x00), (0x36E9, 0x80), (0x36F9, 0x80),
    (0x3018, 0x12), (0x3019, 0x0E), (0x301A, 0xB4), (0x301F, 0x45),
    (0x3032, 0x60), (0x3038, 0x44), (0x3200, 0x00), (0x3201, 0x02),
    (0x3202, 0x00), (0x3203, 0x02), (0x3204, 0x04), (0x3205, 0x55),
    (0x3206, 0x05), (0x3207, 0x15), (0x3208, 0x04), (0x3209, 0x40),
    (0x320A, 0x05), (0x320B, 0x00), (0x3210, 0x00), (0x3211, 0x0A),
    (0x3212, 0x00), (0x3213, 0x0C), (0x320C, 0x02), (0x320D, 0xEE),
    (0x320E, 0x05), (0x320F, 0xDC), (0x3250, 0xCC), (0x3251, 0x02),
    (0x3252, 0x05), (0x3253, 0x73), (0x3254, 0x05), (0x3255, 0x3B),
    (0x3306, 0x78), (0x330A, 0x00), (0x330B, 0xC8), (0x330F, 0x24),
    (0x3314, 0x80), (0x3315, 0x40), (0x3317, 0xF0), (0x331F, 0x12),
    (0x3364, 0x00), (0x3385, 0x41), (0x3387, 0x41), (0x3389, 0x09),
    (0x33AB, 0x00), (0x33AC, 0x00), (0x33B1, 0x03), (0x33B2, 0x12),
    (0x33F8, 0x02), (0x33FA, 0x01), (0x3409, 0x08), (0x34F0, 0xC0),
    (0x34F1, 0x20), (0x34F2, 0x03), (0x3622, 0xF5), (0x3630, 0x5C),
    (0x3631, 0x80), (0x3632, 0xC8), (0x3633, 0x32), (0x3638, 0x2A),
    (0x3639, 0x07), (0x363B, 0x48), (0x363C, 0x83), (0x363D, 0x10),
    (0x36EA, 0x37), (0x36EB, 0x04), (0x36EC, 0x03), (0x36ED, 0x24),
    (0x36FA, 0x2B), (0x36FB, 0x0B), (0x36FC, 0x01), (0x36FD, 0x34),
    (0x3900, 0x11), (0x3901, 0x05), (0x3902, 0xC5), (0x3904, 0x04),
    (0x3908, 0x91), (0x391E, 0x00), (0x3E01, 0x57), (0x3E02, 0x00),
    (0x3E09, 0x20), (0x3E0E, 0xD2), (0x3E14, 0xB0), (0x3E1E, 0x7C),
    (0x3E26, 0x20), (0x4418, 0x38), (0x4503, 0x10), (0x4837, 0x0F),
    (0x5000, 0x0E), (0x540C, 0x51), (0x550F, 0x38), (0x5780, 0x67),
    (0x5784, 0x10), (0x5785, 0x06), (0x5787, 0x02), (0x5788, 0x00),
    (0x5789, 0x00), (0x578A, 0x02), (0x578B, 0x00), (0x578C, 0x00),
    (0x5790, 0x00), (0x5791, 0x00), (0x5792, 0x00), (0x5793, 0x00),
    (0x5794, 0x00), (0x5795, 0x00), (0x5799, 0x04), (0x3E01, 0x32),
    (0x3E02, 0x80), (0x36E9, 0x24), (0x36F9, 0x50),
];

/// Detected physical sensor identity.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum X5SensorKind {
    Sc132gs,
    Sc231ai,
}

impl X5SensorKind {
    pub fn name(self) -> &'static str {
        match self {
            X5SensorKind::Sc132gs => "sc132gs",
            X5SensorKind::Sc231ai => "sc231ai",
        }
    }

    pub fn from_chip_id(chip_id: u16) -> Option<Self> {
        match chip_id {
            0x0132 => Some(X5SensorKind::Sc132gs),
            0xCB6A => Some(X5SensorKind::Sc231ai),
            _ => None,
        }
    }
}

/// Hardware slot mapping verified from `x5-yuka-mini2-0x0202.dts` and stock `camera` binary.
#[derive(Debug, Clone, Copy)]
pub struct X5CameraSlot {
    pub mipi_host: u32,
    pub vin_index: u32,
    pub i2c_bus: i32,
    pub reset_gpio: u32,
    pub i2c_addrs: &'static [u8],
}

pub const YUKA_MINI2_CAMERA_SLOTS: &[X5CameraSlot] = &[
    // vcon0 / front-left SC132GS (cam0, sensor2_mclk -> 0x32)
    X5CameraSlot {
        mipi_host: 0,
        vin_index: 0,
        i2c_bus: 4,
        reset_gpio: 498,
        i2c_addrs: &[0x32, 0x30, 0x33],
    },
    // vcon1 / front-right SC132GS (cam1, sensor3_mclk -> 0x30)
    X5CameraSlot {
        mipi_host: 1,
        vin_index: 1,
        i2c_bus: 4,
        reset_gpio: 409,
        i2c_addrs: &[0x30, 0x32],
    },
    // vcon2 / optional secondary slot on i2c-3
    X5CameraSlot {
        mipi_host: 2,
        vin_index: 2,
        i2c_bus: 3,
        reset_gpio: 502,
        i2c_addrs: &[0x30, 0x32],
    },
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CameraOrientation {
    None,
    Rot90Cw,
    Rot90Ccw,
    Rot180,
}

impl CameraOrientation {
    pub fn parse(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "none" | "0" => Self::None,
            "rot90_ccw" | "ccw" | "270" | "-90" => Self::Rot90Ccw,
            "rot180" | "180" => Self::Rot180,
            _ => Self::Rot90Cw,
        }
    }

    pub fn load_override(path: &Path) -> Self {
        fs::read_to_string(path)
            .map(|s| Self::parse(&s))
            .unwrap_or(Self::Rot90Cw)
    }
}

/// Cached live camera frame shared lock-free between the capture thread, HTTP, ESPHome, and AI.
#[derive(Debug, Clone)]
pub struct LiveCameraFrame {
    pub width: u32,
    pub height: u32,
    pub gray8: Vec<u8>,
    pub png_bytes: Vec<u8>,
    pub frame_id: u32,
    pub captured_at: Instant,
    pub sensor_name: String,
    pub mean_luma: u8,
    pub ae_lines: u32,
    pub ae_again: u8,
}

/// Normalize mean luma against current SC132GS exposure lines and analog gain so
/// darkness detection does not oscillate when headlamp reflection brightens the frame.
pub fn compute_ambient_luma_score(mean_luma: u8, ae_lines: u32, ae_again: u8) -> f32 {
    let rel_exp =
        ((ae_lines.max(16) as f32) / 1480.0) * ((ae_again.max(0x20) as f32) / 32.0);
    (mean_luma as f32) / rel_exp.max(0.02)
}

/// Convert raw 16-bit LE RAW10 DDR buffer (`stride_bytes` per row) into oriented 8-bit grayscale
/// downsampled 2x2 when the sensor outputs `1088x1280` (producing `640x544` matching
/// `cam_parameters.yaml`). Returns `(out_w, out_h, gray8, mean_luma)`.
pub fn decode_raw10_to_gray8(
    raw: &[u8],
    src_w: u32,
    src_h: u32,
    stride_bytes: usize,
    orient: CameraOrientation,
    downsample_2x: bool,
) -> Option<(u32, u32, Vec<u8>, u8)> {
    let w = src_w as usize;
    let h = src_h as usize;
    if w == 0 || h == 0 || stride_bytes < w * 2 {
        return None;
    }
    let need = stride_bytes.checked_mul(h)?;
    if raw.len() < need {
        return None;
    }

    // Auto-detect whether X5 CIM packed 10-bit samples in MSBs (`bits 15:6`) or LSBs (`bits 9:0`).
    let mut or_mask: u16 = 0;
    let step_y = (h / 32).max(1);
    let step_x = (w / 32).max(1);
    for y in (0..h).step_by(step_y) {
        let row = &raw[y * stride_bytes..];
        for x in (0..w).step_by(step_x) {
            let v = u16::from_le_bytes([row[x * 2], row[x * 2 + 1]]);
            or_mask |= v;
        }
    }
    let shift: u32 = if (or_mask & 0xFC00) != 0 && (or_mask & 0x003F) == 0 {
        // 16-bit MSB aligned (top 8 bits = bits 15..8).
        8
    } else if (or_mask & 0xFC00) != 0 && (or_mask & 0x000F) == 0 {
        // 12-bit/10-bit shifted left by 4 or 6.
        6
    } else {
        // Standard 10-bit LSB aligned (bits 9..0 -> 8-bit via >> 2).
        2
    };

    let sample = |sx: usize, sy: usize| -> u8 {
        let off = sy * stride_bytes + sx * 2;
        let v = u16::from_le_bytes([raw[off], raw[off + 1]]);
        (v >> shift).min(255) as u8
    };

    let (rot_w, rot_h) = match orient {
        CameraOrientation::Rot90Cw | CameraOrientation::Rot90Ccw => (h, w),
        CameraOrientation::None | CameraOrientation::Rot180 => (w, h),
    };
    let sample_rot = |dx: usize, dy: usize| -> u8 {
        let (sx, sy) = match orient {
            CameraOrientation::None => (dx, dy),
            CameraOrientation::Rot180 => (w - 1 - dx, h - 1 - dy),
            CameraOrientation::Rot90Cw => (dy, h - 1 - dx),
            CameraOrientation::Rot90Ccw => (w - 1 - dy, dx),
        };
        sample(sx, sy)
    };

    let (out_w, out_h) = if downsample_2x && rot_w >= 64 && rot_h >= 64 {
        (rot_w / 2, rot_h / 2)
    } else {
        (rot_w, rot_h)
    };

    let mut out = vec![0u8; out_w * out_h];
    let mut sum: u64 = 0;
    if downsample_2x && rot_w >= 64 && rot_h >= 64 {
        for oy in 0..out_h {
            let y0 = oy * 2;
            for ox in 0..out_w {
                let x0 = ox * 2;
                let acc = sample_rot(x0, y0) as u16
                    + sample_rot(x0 + 1, y0) as u16
                    + sample_rot(x0, y0 + 1) as u16
                    + sample_rot(x0 + 1, y0 + 1) as u16;
                let px = (acc / 4) as u8;
                out[oy * out_w + ox] = px;
                sum += px as u64;
            }
        }
    } else {
        for oy in 0..out_h {
            for ox in 0..out_w {
                let px = sample_rot(ox, oy);
                out[oy * out_w + ox] = px;
                sum += px as u64;
            }
        }
    }

    let mean = if out.is_empty() {
        0
    } else {
        (sum / out.len() as u64) as u8
    };
    Some((out_w as u32, out_h as u32, out, mean))
}

/// Encode 8-bit grayscale buffer to a clean PNG.
pub fn encode_gray8_png(width: u32, height: u32, gray: &[u8]) -> Vec<u8> {
    let pixels = (width as usize).saturating_mul(height as usize);
    let mut rgba = vec![0u8; pixels * 4];
    for i in 0..pixels.min(gray.len()) {
        let g = gray[i];
        rgba[i * 4] = g;
        rgba[i * 4 + 1] = g;
        rgba[i * 4 + 2] = g;
        rgba[i * 4 + 3] = 255;
    }
    libremotion_map::encode_rgba_png(width, height, &rgba)
}

/// Compute SC132GS exposure registers `(0x3E00, 0x3E01, 0x3E02)` and analog gain `(0x3E09)`.
/// `exp_lines` is clamped to `16..=1480` (1/16 line units in registers).
pub fn sc132gs_exposure_regs(exp_lines: u32, again: u8) -> [(u16, u8); 4] {
    let lines = exp_lines.clamp(16, 1480);
    let reg_val = lines << 4;
    [
        (0x3E00, ((reg_val >> 16) & 0x0F) as u8),
        (0x3E01, ((reg_val >> 8) & 0xFF) as u8),
        (0x3E02, (reg_val & 0xF0) as u8),
        (0x3E09, again.clamp(0x20, 0xF8)),
    ]
}

/// Simple proportional auto-exposure step targeting mean luma ~115 (`85..=145` deadband).
pub fn next_auto_exposure(mean_luma: u8, cur_lines: u32, cur_again: u8) -> Option<(u32, u8)> {
    if (85..=145).contains(&mean_luma) {
        return None;
    }
    let ratio = if mean_luma < 8 {
        3.0
    } else {
        (115.0 / (mean_luma as f32)).clamp(0.45, 2.2)
    };
    let mut new_lines = ((cur_lines as f32) * ratio).round() as i32;
    let mut new_again = cur_again as i32;
    if new_lines > 1480 {
        new_lines = 1480;
        new_again = (new_again as f32 * ratio.min(1.5)).round() as i32;
    } else if new_lines < 20 {
        new_lines = 20;
        new_again = (new_again as f32 * ratio.max(0.7)).round() as i32;
    } else if cur_again > 0x20 && ratio < 0.85 {
        new_again = (new_again as f32 * 0.85).round() as i32;
        new_lines = cur_lines as i32;
    }
    let nl = new_lines.clamp(16, 1480) as u32;
    let ng = new_again.clamp(0x20, 0x7C) as u8;
    if nl == cur_lines && ng == cur_again {
        None
    } else {
        Some((nl, ng))
    }
}

#[cfg(target_os = "linux")]
pub mod linux_x5 {
    use super::*;
    use std::ffi::CString;
    use std::mem;
    use std::ptr;
    use std::thread;
    use std::time::Duration;

    const IOC_WRITE: libc::c_ulong = 1;
    const IOC_READ: libc::c_ulong = 2;
    const fn ioc(dir: libc::c_ulong, ty: u8, nr: u8, size: usize) -> libc::c_ulong {
        (dir << 30)
            | ((size as libc::c_ulong) << 16)
            | ((ty as libc::c_ulong) << 8)
            | (nr as libc::c_ulong)
    }
    const fn ior(ty: u8, nr: u8, size: usize) -> libc::c_ulong {
        ioc(IOC_READ, ty, nr, size)
    }
    const fn iow(ty: u8, nr: u8, size: usize) -> libc::c_ulong {
        ioc(IOC_WRITE, ty, nr, size)
    }
    const fn iowr(ty: u8, nr: u8, size: usize) -> libc::c_ulong {
        ioc(IOC_READ | IOC_WRITE, ty, nr, size)
    }

    // Exact Horizon X5 VPF ioctl numbers (all carry sizeof(int)==4 per vpf/vio_config.h).
    const VIO_IOC_MAGIC: u8 = b'p';
    const VIO_IOC_BIND_CTX: libc::c_ulong = iowr(VIO_IOC_MAGIC, 0, 4);
    const VIO_IOC_SET_ATTR: libc::c_ulong = iow(VIO_IOC_MAGIC, 1, 4);
    const VIO_IOC_SET_ATTR_EX: libc::c_ulong = iow(VIO_IOC_MAGIC, 3, 4);
    const VIO_IOC_SET_ICH_ATTR: libc::c_ulong = iow(VIO_IOC_MAGIC, 5, 4);
    const VIO_IOC_SET_OCH_ATTR: libc::c_ulong = iow(VIO_IOC_MAGIC, 8, 4);
    const VIO_IOC_QUERYBUF: libc::c_ulong = iowr(VIO_IOC_MAGIC, 11, 4);
    const VIO_IOC_REQBUFS: libc::c_ulong = iow(VIO_IOC_MAGIC, 12, 4);
    const VIO_IOC_START: libc::c_ulong = iow(VIO_IOC_MAGIC, 13, 4);
    const VIO_IOC_STOP: libc::c_ulong = iow(VIO_IOC_MAGIC, 14, 4);
    const VIO_IOC_DQBUF: libc::c_ulong = ior(VIO_IOC_MAGIC, 15, 4);
    const VIO_IOC_QBUF: libc::c_ulong = iow(VIO_IOC_MAGIC, 16, 4);
    const VIO_IOC_SET_INTER_ATTR: libc::c_ulong = iow(VIO_IOC_MAGIC, 20, 4);
    const VIO_IOC_GET_STRUCT_SIZE: libc::c_ulong = ior(VIO_IOC_MAGIC, 22, 4);
    const VIO_IOC_BIND_FLOW: libc::c_ulong = iowr(VIO_IOC_MAGIC, 30, 4);
    const VIO_IOC_ADD_NODE: libc::c_ulong = iow(VIO_IOC_MAGIC, 32, 4);

    const VIN_STATIC_MCLK_ATTR: u32 = 7;

    // Exact ION ioctls from include/uapi/ion.h.
    const ION_MAGIC: u8 = 0x49;
    const ION_IOC_FREE: libc::c_ulong = iowr(ION_MAGIC, 1, mem::size_of::<IonHandleData>());
    const ION_IOC_MAP: libc::c_ulong = iowr(ION_MAGIC, 2, mem::size_of::<IonFdData>());
    const ION_IOC_IMPORT_SHARE_ID: libc::c_ulong =
        iowr(ION_MAGIC, 9, mem::size_of::<IonShareHandleData>());

    // Standard Linux dma-buf cache sync ioctl (<linux/dma-buf.h>).
    const DMA_BUF_IOCTL_SYNC: libc::c_ulong = iow(b'b', 0, 8);
    const DMA_BUF_SYNC_READ: u64 = 1;
    const DMA_BUF_SYNC_START: u64 = 0;
    const DMA_BUF_SYNC_END: u64 = 1 << 2;

    const I2C_RDWR: libc::c_ulong = 0x0707;
    const I2C_SLAVE: libc::c_ulong = 0x0703;
    const I2C_M_RD: u16 = 0x0001;

    const HW_FORMAT_RAW10: u32 = 0x2B;
    const HB_MEM_USAGE_CPU_READ_OFTEN: i64 = 0x0000_0001;
    const HB_MEM_USAGE_CPU_WRITE_OFTEN: i64 = 0x0000_0010;
    const HB_MEM_USAGE_HW_CIM: i64 = 0x0000_0100;
    const HB_MEM_USAGE_PRIV_HEAP_2_RESERVERD: i64 = 0x0400_0000;
    const HB_MEM_USAGE_GRAPHIC_CONTIGUOUS_BUF: i64 = 0x0800_0000;

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct VioStructSize {
        type_: u32,
        size: i32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct CimFuncDesc {
        enable_frame_id: u32,
        set_init_frame_id: u32,
        time_stamp_en: u32,
        time_stamp_mode: u32,
        ts_src: u32,
        pps_src: u32,
        enable_pattern: u32,
        skip_frame: u32,
        input_fps: u32,
        output_fps: u32,
        skip_nums: u32,
        hw_extract_m: u32,
        hw_extract_n: u32,
        hdr_mode: u32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct CimInputTpg {
        tpg_en: u32,
        fps: u32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct CimAttr {
        mipi_en: u32,
        mipi_rx: u32,
        vc_index: u32,
        ipi_channel: u32,
        cim_pym_flyby: u32,
        cim_isp_flyby: u32,
        tpg_input: CimInputTpg,
        func: CimFuncDesc,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct LpwmChnAttr {
        trigger_source: u32,
        trigger_mode: u32,
        period: u32,
        offset: u32,
        duty_time: u32,
        threshold: u32,
        adjust_step: u32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct LpwmAttr {
        enable: u32,
        lpwm_chn_attr: [LpwmChnAttr; 4],
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct VconAttr {
        attr_valid: i32,
        bus_main: i32,
        bus_second: i32,
        gpios: [i32; 32],
        sensor_err: [i32; 4],
        lpwm_chn: [i32; 4],
        rx_phy_mode: i32,
        rx_phy_index: i32,
        rx_phy_link: i32,
        tx_phy_mode: i32,
        tx_phy_index: i32,
        tx_phy_link: i32,
        vcon_type: i32,
        vcon_link: i32,
    }

    impl Default for VconAttr {
        fn default() -> Self {
            Self {
                attr_valid: 0,
                bus_main: 0,
                bus_second: 0,
                gpios: [-1; 32],
                sensor_err: [-1; 4],
                lpwm_chn: [-1; 4],
                rx_phy_mode: 0,
                rx_phy_index: 0,
                rx_phy_link: 0,
                tx_phy_mode: 0,
                tx_phy_index: 0,
                tx_phy_link: 0,
                vcon_type: 0,
                vcon_link: 0,
            }
        }
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct VinNodeAttr {
        cim_attr: CimAttr,
        lpwm_attr: LpwmAttr,
        vcon_attr: VconAttr,
        flow_id: u32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct VinIchnAttr {
        format: u32,
        width: u32,
        height: u32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct VinBasicAttr {
        pack_mode: u32,
        wstride: u32,
        vstride: u32,
        format: u32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct VinOchnAttr {
        ddr_en: u32,
        pdaf_en: u32,
        emb_en: u32,
        rawds_en: u32,
        ochn_attr_type: u32,
        vin_basic_attr: VinBasicAttr,
        rawds_mode: u32,
        pdaf_attr: [u32; 5],
        emb_attr: [u32; 4],
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct MipiHostCfg {
        phy: u16,
        lane: u16,
        datatype: u16,
        fps: u16,
        mclk: u16,
        mipiclk: u16,
        width: u16,
        height: u16,
        linelenth: u16,
        framelenth: u16,
        settle: u16,
        ppi_pg: u16,
        hsa_time: u16,
        hbp_time: u16,
        hsd_time: u16,
        channel_num: u16,
        channel_sel: [u16; 4],
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct MipiDevCfg {
        lane: u16,
        datatype: u16,
        fps: u16,
        mclk: u16,
        mipiclk: u16,
        width: u16,
        height: u16,
        linelenth: u16,
        framelenth: u16,
        settle: u16,
        vpg: u16,
        ipi_lines: u16,
        channel_num: u16,
        channel_sel: [u16; 4],
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct MipiAttr {
        attr_valid: i32,
        attach: i32,
        rx_enable: i32,
        tx_enable: i32,
        tx_index: i32,
        rx_attr: MipiHostCfg,
        tx_attr: MipiDevCfg,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct VconInterAttr {
        attr_valid: i32,
        flow_id: i32,
        ctx_id: i32,
        attach: i32,
        deserial_attach: i32,
        deserial_index: i32,
        deserial_link: i32,
        sensor_attach: i32,
        sensor_index: i32,
        tx_attach: i32,
        tx_index: i32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct VinInterAttr {
        mipi_inter_attr: MipiAttr,
        vcon_inter_attr: VconInterAttr,
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct VinAttrEx {
        ex_attr_type: u32,           // offset 0: 7 = VIN_STATIC_MCLK_ATTR
        _pad_before_mclk: [u8; 344], // offsets 4..348
        mclk_freq: u32,              // offset 348: 24_000_000
        ipi_reset: u32,              // offset 352
        bypass_enable: u32,          // offset 356
        vin_attr_ex_mask: u64,       // offset 360: 1 << 7
    }

    impl Default for VinAttrEx {
        fn default() -> Self {
            Self {
                ex_attr_type: 0,
                _pad_before_mclk: [0; 344],
                mclk_freq: 0,
                ipi_reset: 0,
                bypass_enable: 0,
                vin_attr_ex_mask: 0,
            }
        }
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct HbnBufAllocAttr {
        flags: i64,
        buffers_num: u32,
        is_contig: u32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct VbufAttr {
        format: i32,
        planecount: u32,
        width: u32,
        height: u32,
        wstride: u32,
        vstride: u32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct VbufInfo {
        buf_attr: VbufAttr,
        share_id: [u32; 4],
        plane_size: [usize; 4],
        paddr: [u64; 4],
        addr: [usize; 4],
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct VbufGroupInfo {
        index: u32,
        info: [VbufInfo; 6],
        bit_map: u32,
        is_alloc: u32,
        vbuf_type_mask: u32,
        flags: i64,
        is_contig: u32,
        buffers_num: u32,
        metadata_en: u32,
        dev_num: u32,
        reserved: [u32; 5],
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct FrameIdDesc {
        frame_id: u32,
        timestamps: u64,
        sys_timestamps: u64,
        tv_sec: u64,
        tv_usec: u64,
        trig_tv_sec: u64,
        trig_tv_usec: u64,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct FrameInfo {
        frameid: FrameIdDesc,
        frame_done: u32,
        bufferindex: i32,
        num_planes: u32,
        internal_buf: u32,
        is_contig: u32,
        ion_id: [i32; 4],
        addr_offset: [u32; 4],
        crc_value: [u32; 4],
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct IonHandleData {
        handle: i64,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct IonFdData {
        handle: i64,
        hb_fd: i32,
    }

    #[repr(C)]
    #[derive(Clone, Copy, Default)]
    struct IonShareHandleData {
        handle: i64,
        flags: i64,
        sh_handle: i32,
        phys_addr: u64,
        size: u64,
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct I2cMsg {
        addr: u16,
        flags: u16,
        len: u16,
        buf: *mut u8,
    }

    #[repr(C)]
    struct I2cRdwrIoctlData {
        msgs: *mut I2cMsg,
        nmsgs: u32,
    }

    const _: () = assert!(mem::size_of::<VinNodeAttr>() == 412);
    const _: () = assert!(mem::size_of::<VinIchnAttr>() == 12);
    const _: () = assert!(mem::size_of::<VinOchnAttr>() == 76);
    const _: () = assert!(mem::size_of::<VinAttrEx>() == 368);
    const _: () = assert!(mem::offset_of!(VinAttrEx, mclk_freq) == 348);
    const _: () = assert!(mem::size_of::<MipiHostCfg>() == 40);
    const _: () = assert!(mem::size_of::<MipiAttr>() == 96);
    const _: () = assert!(mem::size_of::<VinInterAttr>() == 140);
    const _: () = assert!(mem::size_of::<HbnBufAllocAttr>() == 16);
    const _: () = assert!(mem::size_of::<VbufInfo>() == 136);
    const _: () = assert!(mem::size_of::<VbufGroupInfo>() == 888);
    const _: () = assert!(mem::size_of::<FrameInfo>() == 128);
    const _: () = assert!(mem::size_of::<IonShareHandleData>() == 40);
    const _: () = assert!(mem::size_of::<IonFdData>() == 16);

    fn open_dev(path: &str) -> io::Result<libc::c_int> {
        let c = CString::new(path)
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "NUL in path"))?;
        let fd = unsafe { libc::open(c.as_ptr(), libc::O_RDWR) };
        if fd < 0 {
            Err(io::Error::new(
                io::ErrorKind::Other,
                format!("open {path}: {}", io::Error::last_os_error()),
            ))
        } else {
            Ok(fd)
        }
    }

    pub fn i2c_read_reg16(bus_num: i32, addr7: u8, reg: u16) -> io::Result<u8> {
        let path = format!("/dev/i2c-{bus_num}");
        let fd = open_dev(&path)?;
        let mut reg_buf = reg.to_be_bytes();
        let mut val_buf = [0u8; 1];
        let mut msgs = [
            I2cMsg {
                addr: addr7 as u16,
                flags: 0,
                len: 2,
                buf: reg_buf.as_mut_ptr(),
            },
            I2cMsg {
                addr: addr7 as u16,
                flags: I2C_M_RD,
                len: 1,
                buf: val_buf.as_mut_ptr(),
            },
        ];
        let mut data = I2cRdwrIoctlData {
            msgs: msgs.as_mut_ptr(),
            nmsgs: 2,
        };
        let rc = unsafe { libc::ioctl(fd, I2C_RDWR, &mut data) };
        let err = io::Error::last_os_error();
        unsafe { libc::close(fd) };
        if rc < 0 {
            Err(err)
        } else {
            Ok(val_buf[0])
        }
    }

    pub fn i2c_write_seq16(bus_num: i32, addr7: u8, seq: &[(u16, u8)]) -> io::Result<()> {
        let path = format!("/dev/i2c-{bus_num}");
        let fd = open_dev(&path)?;
        let res = (|| -> io::Result<()> {
            if unsafe { libc::ioctl(fd, I2C_SLAVE, addr7 as libc::c_ulong) } < 0 {
                return Err(io::Error::last_os_error());
            }
            for &(reg, val) in seq {
                let b = reg.to_be_bytes();
                let buf = [b[0], b[1], val];
                let n = unsafe { libc::write(fd, buf.as_ptr().cast(), buf.len()) };
                if n != buf.len() as isize {
                    return Err(if n < 0 {
                        io::Error::last_os_error()
                    } else {
                        io::Error::new(io::ErrorKind::WriteZero, "short i2c write")
                    });
                }
            }
            Ok(())
        })();
        unsafe { libc::close(fd) };
        res
    }

    /// Pulse sensor reset GPIO active-low -> high using sysfs (verified present on Yuka kernel).
    fn pulse_reset_gpio(gpio: u32) -> io::Result<()> {
        let gpio_dir = PathBuf::from(format!("/sys/class/gpio/gpio{gpio}"));
        let we_exported = if !gpio_dir.exists() {
            fs::write("/sys/class/gpio/export", gpio.to_string()).ok();
            thread::sleep(Duration::from_millis(20));
            true
        } else {
            false
        };
        if gpio_dir.exists() {
            let _ = fs::write(gpio_dir.join("direction"), "out");
            let _ = fs::write(gpio_dir.join("value"), "0");
            thread::sleep(Duration::from_millis(12));
            let _ = fs::write(gpio_dir.join("value"), "1");
            thread::sleep(Duration::from_millis(30));
            if we_exported {
                let _ = fs::write("/sys/class/gpio/unexport", gpio.to_string());
            }
            Ok(())
        } else {
            Err(io::Error::new(
                io::ErrorKind::NotFound,
                format!("gpio{gpio} unavailable in /sys/class/gpio"),
            ))
        }
    }

    struct MappedIonBuf {
        ptr: *mut u8,
        len: usize,
        hb_fd: libc::c_int,
        ion_handle: i64,
    }

    pub struct X5VpfCapture {
        slot: X5CameraSlot,
        sensor: X5SensorKind,
        i2c_addr: u8,
        width: u32,
        height: u32,
        wstride: u32,
        flow_id: u32,
        flow_fd: libc::c_int,
        src_fd: libc::c_int,
        cap_fd: libc::c_int,
        ion_fd: libc::c_int,
        buffers: Vec<MappedIonBuf>,
        streaming: bool,
        orient: CameraOrientation,
        ae_lines: u32,
        ae_again: u8,
        ae_counter: u32,
    }

    // Safety: X5VpfCapture owns all raw fds and mappings exclusively and is moved onto one thread.
    unsafe impl Send for X5VpfCapture {}

    impl X5VpfCapture {
        pub fn probe_and_open(orient: CameraOrientation) -> io::Result<Self> {
            let mut last_err = String::new();
            for &slot in YUKA_MINI2_CAMERA_SLOTS {
                match Self::try_open_slot(slot, orient) {
                    Ok(cap) => return Ok(cap),
                    Err(e) => {
                        eprintln!("x5-cam: slot {} skipped: {e}", slot.mipi_host);
                        last_err = format!("slot {}: {e}", slot.mipi_host);
                    }
                }
            }
            Err(io::Error::new(
                io::ErrorKind::NotFound,
                if last_err.is_empty() {
                    "no X5 camera devices available".to_string()
                } else {
                    last_err
                },
            ))
        }

        fn try_open_slot(slot: X5CameraSlot, orient: CameraOrientation) -> io::Result<Self> {
            let src_path = format!("/dev/vin{}_src", slot.vin_index);
            let cap_path = format!("/dev/vin{}_cap", slot.vin_index);
            if !Path::new("/dev/flow").exists()
                || !Path::new("/dev/ion").exists()
                || !Path::new(&src_path).exists()
                || !Path::new(&cap_path).exists()
            {
                return Err(io::Error::new(
                    io::ErrorKind::NotFound,
                    format!("missing device node for slot {}", slot.mipi_host),
                ));
            }

            let width = 1088u32;
            let height = 1280u32;
            let wstride = width * 2; // 2176 bytes per line (RAW10 unpacked 16-bit per SIF driver).

            // Store fds in dev immediately so Drop cleans up cleanly on any early error.
            let mut dev = Self {
                slot,
                sensor: X5SensorKind::Sc132gs,
                i2c_addr: 0,
                width,
                height,
                wstride,
                flow_id: 0,
                flow_fd: -1,
                src_fd: -1,
                cap_fd: -1,
                ion_fd: -1,
                buffers: Vec::new(),
                streaming: false,
                orient,
                ae_lines: 0x0328,
                ae_again: 0x20,
                ae_counter: 0,
            };
            dev.flow_fd = open_dev("/dev/flow")?;
            dev.src_fd = open_dev(&src_path)?;
            dev.cap_fd = open_dev(&cap_path)?;
            dev.ion_fd = open_dev("/dev/ion")?;

            // Log kernel struct sizes to verify ABI alignment immediately.
            for (ty, expected, label) in [
                (0u32, mem::size_of::<VinNodeAttr>(), "BASE_ATTR"),
                (1u32, mem::size_of::<VinIchnAttr>(), "ICHN_ATTR"),
                (2u32, mem::size_of::<VinOchnAttr>(), "OCHN_ATTR"),
            ] {
                let mut sz = VioStructSize { type_: ty, size: 0 };
                let rc = unsafe { libc::ioctl(dev.src_fd, VIO_IOC_GET_STRUCT_SIZE, &mut sz) };
                if rc == 0 && sz.size as usize != expected {
                    eprintln!(
                        "x5-cam: ABI mismatch {label}: kernel={} rust={expected}",
                        sz.size
                    );
                }
            }

            let mut flow_id: u32 = 0;
            if unsafe { libc::ioctl(dev.flow_fd, VIO_IOC_BIND_FLOW, &mut flow_id) } < 0 {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    format!("VIO_IOC_BIND_FLOW: {}", io::Error::last_os_error()),
                ));
            }
            dev.flow_id = flow_id;

            let mut ctx_id: i32 = -1;
            if unsafe { libc::ioctl(dev.src_fd, VIO_IOC_BIND_CTX, &mut ctx_id) } < 0 {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    format!("src VIO_IOC_BIND_CTX: {}", io::Error::last_os_error()),
                ));
            }
            let mut cap_ctx = ctx_id;
            if unsafe { libc::ioctl(dev.cap_fd, VIO_IOC_BIND_CTX, &mut cap_ctx) } < 0 {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    format!("cap VIO_IOC_BIND_CTX: {}", io::Error::last_os_error()),
                ));
            }

            let mut node_attr = VinNodeAttr::default();
            node_attr.cim_attr.mipi_en = 1;
            node_attr.cim_attr.mipi_rx = slot.mipi_host;
            node_attr.cim_attr.vc_index = 0;
            node_attr.cim_attr.ipi_channel = 1;
            node_attr.vcon_attr.attr_valid = 1;
            node_attr.vcon_attr.bus_main = slot.i2c_bus;
            node_attr.vcon_attr.bus_second = 0;
            node_attr.vcon_attr.rx_phy_mode = 1;
            node_attr.vcon_attr.rx_phy_index = slot.mipi_host as i32;
            node_attr.flow_id = flow_id;
            if unsafe { libc::ioctl(dev.cap_fd, VIO_IOC_SET_ATTR, &node_attr) } < 0 {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    format!("cap VIO_IOC_SET_ATTR: {}", io::Error::last_os_error()),
                ));
            }
            if unsafe { libc::ioctl(dev.src_fd, VIO_IOC_SET_ATTR, &node_attr) } < 0 {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    format!("src VIO_IOC_SET_ATTR: {}", io::Error::last_os_error()),
                ));
            }

            let ichn = VinIchnAttr {
                format: HW_FORMAT_RAW10,
                width,
                height,
            };
            if unsafe { libc::ioctl(dev.src_fd, VIO_IOC_SET_ICH_ATTR, &ichn) } < 0 {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    format!("VIO_IOC_SET_ICH_ATTR: {}", io::Error::last_os_error()),
                ));
            }

            let ochn = VinOchnAttr {
                ddr_en: 1,
                pdaf_en: 0,
                emb_en: 0,
                rawds_en: 0,
                ochn_attr_type: 0,
                vin_basic_attr: VinBasicAttr {
                    pack_mode: 0,
                    wstride,
                    vstride: height,
                    format: HW_FORMAT_RAW10,
                },
                ..Default::default()
            };
            if unsafe { libc::ioctl(dev.cap_fd, VIO_IOC_SET_OCH_ATTR, &ochn) } < 0 {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    format!("VIO_IOC_SET_OCH_ATTR: {}", io::Error::last_os_error()),
                ));
            }

            // Enable 24 MHz sensor MCLK via unified VIN_MIPI subdevice (src_fd must be in VIO_VIDEO_CHN_ATTR).
            let mclk_attr = VinAttrEx {
                ex_attr_type: VIN_STATIC_MCLK_ATTR,
                mclk_freq: 24_000_000,
                vin_attr_ex_mask: 1u64 << VIN_STATIC_MCLK_ATTR,
                ..Default::default()
            };
            if unsafe { libc::ioctl(dev.src_fd, VIO_IOC_SET_ATTR_EX, &mclk_attr) } < 0 {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    format!("VIO_IOC_SET_ATTR_EX(MCLK): {}", io::Error::last_os_error()),
                ));
            }
            thread::sleep(Duration::from_millis(10));
            let _ = pulse_reset_gpio(slot.reset_gpio);

            let mut found: Option<(X5SensorKind, u8)> = None;
            for &addr in slot.i2c_addrs {
                let hi = i2c_read_reg16(slot.i2c_bus, addr, 0x3107);
                let lo = i2c_read_reg16(slot.i2c_bus, addr, 0x3108);
                if let (Ok(h), Ok(l)) = (hi, lo) {
                    let cid = ((h as u16) << 8) | (l as u16);
                    eprintln!(
                        "x5-cam: slot {} i2c-{}/0x{:02x} chip_id=0x{:04x}",
                        slot.mipi_host, slot.i2c_bus, addr, cid
                    );
                    if let Some(kind) = X5SensorKind::from_chip_id(cid) {
                        found = Some((kind, addr));
                        break;
                    }
                }
            }
            let Some((sensor, i2c_addr)) = found else {
                return Err(io::Error::new(
                    io::ErrorKind::NotFound,
                    format!(
                        "no SmartSens sensor ACK on slot {} (i2c-{}, gpio{})",
                        slot.mipi_host, slot.i2c_bus, slot.reset_gpio
                    ),
                ));
            };
            if sensor != X5SensorKind::Sc132gs {
                return Err(io::Error::new(
                    io::ErrorKind::Unsupported,
                    format!("detected unsupported sensor {}", sensor.name()),
                ));
            }
            dev.sensor = sensor;
            dev.i2c_addr = i2c_addr;

            // Initialize sensor registers in standby mode (0x0100 = 0x00).
            i2c_write_seq16(slot.i2c_bus, i2c_addr, SC132GS_1LANE_INIT_1088X1280_MASTER)?;
            i2c_write_seq16(slot.i2c_bus, i2c_addr, &[(0x0100, 0x00)])?;

            let primary_flags = HB_MEM_USAGE_PRIV_HEAP_2_RESERVERD
                | HB_MEM_USAGE_GRAPHIC_CONTIGUOUS_BUF
                | HB_MEM_USAGE_HW_CIM
                | HB_MEM_USAGE_CPU_WRITE_OFTEN
                | HB_MEM_USAGE_CPU_READ_OFTEN;
            let fallback_flags = HB_MEM_USAGE_GRAPHIC_CONTIGUOUS_BUF
                | HB_MEM_USAGE_HW_CIM
                | HB_MEM_USAGE_CPU_WRITE_OFTEN
                | HB_MEM_USAGE_CPU_READ_OFTEN;
            let mut alloc = HbnBufAllocAttr {
                flags: primary_flags,
                buffers_num: 4,
                is_contig: 1,
            };
            if unsafe { libc::ioctl(dev.cap_fd, VIO_IOC_REQBUFS, &alloc) } < 0 {
                let first_err = io::Error::last_os_error();
                alloc.flags = fallback_flags;
                if unsafe { libc::ioctl(dev.cap_fd, VIO_IOC_REQBUFS, &alloc) } < 0 {
                    return Err(io::Error::new(
                        io::ErrorKind::Other,
                        format!(
                            "VIO_IOC_REQBUFS: primary({first_err}) fallback({})",
                            io::Error::last_os_error()
                        ),
                    ));
                }
            }

            for idx in 0..4u32 {
                let mut g = VbufGroupInfo::default();
                g.index = idx;
                if unsafe { libc::ioctl(dev.cap_fd, VIO_IOC_QUERYBUF, &mut g) } < 0 {
                    return Err(io::Error::new(
                        io::ErrorKind::Other,
                        format!("VIO_IOC_QUERYBUF[{idx}]: {}", io::Error::last_os_error()),
                    ));
                }
                let share_id = g.info[0].share_id[0] as i32;
                let plane_size = g.info[0].plane_size[0];
                let phys_addr = g.info[0].paddr[0];
                if plane_size == 0 || share_id < 0 {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidData,
                        format!("invalid ION buffer {idx}: share_id={share_id} size={plane_size}"),
                    ));
                }
                let mut imp = IonShareHandleData {
                    handle: 0,
                    flags: alloc.flags,
                    sh_handle: share_id,
                    phys_addr,
                    size: plane_size as u64,
                };
                if unsafe { libc::ioctl(dev.ion_fd, ION_IOC_IMPORT_SHARE_ID, &mut imp) } < 0 {
                    return Err(io::Error::new(
                        io::ErrorKind::Other,
                        format!("ION_IOC_IMPORT_SHARE_ID: {}", io::Error::last_os_error()),
                    ));
                }
                let mut map_data = IonFdData {
                    handle: imp.handle,
                    hb_fd: -1,
                };
                if unsafe { libc::ioctl(dev.ion_fd, ION_IOC_MAP, &mut map_data) } < 0 {
                    return Err(io::Error::new(
                        io::ErrorKind::Other,
                        format!("ION_IOC_MAP: {}", io::Error::last_os_error()),
                    ));
                }
                let mapped = unsafe {
                    libc::mmap(
                        ptr::null_mut(),
                        plane_size,
                        libc::PROT_READ,
                        libc::MAP_SHARED,
                        map_data.hb_fd,
                        0,
                    )
                };
                if mapped == libc::MAP_FAILED {
                    let err = io::Error::last_os_error();
                    unsafe { libc::close(map_data.hb_fd) };
                    return Err(io::Error::new(
                        io::ErrorKind::Other,
                        format!("ion mmap[{idx}]: {err}"),
                    ));
                }
                dev.buffers.push(MappedIonBuf {
                    ptr: mapped.cast::<u8>(),
                    len: plane_size,
                    hb_fd: map_data.hb_fd,
                    ion_handle: imp.handle,
                });
            }

            if unsafe { libc::ioctl(dev.src_fd, VIO_IOC_ADD_NODE, &flow_id) } < 0 {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    format!("VIO_IOC_ADD_NODE: {}", io::Error::last_os_error()),
                ));
            }

            let mipi_cfg = MipiHostCfg {
                phy: 0,
                lane: 1,
                datatype: HW_FORMAT_RAW10 as u16,
                fps: 30,
                mclk: 1,
                mipiclk: 1200,
                width: width as u16,
                height: height as u16,
                linelenth: 1400,
                framelenth: 1500,
                settle: 20,
                ppi_pg: 0,
                hsa_time: 0,
                hbp_time: 0,
                hsd_time: 0,
                channel_num: 1,
                channel_sel: [0, 0, 0, 0],
            };
            let mut inter = VinInterAttr::default();
            inter.mipi_inter_attr.attr_valid = 1;
            inter.mipi_inter_attr.attach = 1;
            inter.mipi_inter_attr.rx_enable = 1;
            inter.mipi_inter_attr.rx_attr = mipi_cfg;
            if unsafe { libc::ioctl(dev.src_fd, VIO_IOC_SET_INTER_ATTR, &inter) } < 0 {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    format!("VIO_IOC_SET_INTER_ATTR: {}", io::Error::last_os_error()),
                ));
            }

            // Do not call VIO_IOC_QBUF before VIO_IOC_START: vpf_video_start queues internal buffers automatically.
            if unsafe { libc::ioctl(dev.cap_fd, VIO_IOC_START, &flow_id) } < 0 {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    format!("cap VIO_IOC_START: {}", io::Error::last_os_error()),
                ));
            }
            // Start SC132GS CSI-2 HS transmission after LP-11 stop-state check in SET_INTER_ATTR
            // and before src VIO_IOC_START polls mipi_host_dphy_start_hs_reception.
            if let Err(err) = i2c_write_seq16(slot.i2c_bus, i2c_addr, &[(0x0100, 0x01)]) {
                let _ = unsafe { libc::ioctl(dev.cap_fd, VIO_IOC_STOP, &flow_id) };
                return Err(err);
            }
            thread::sleep(Duration::from_millis(15));
            if unsafe { libc::ioctl(dev.src_fd, VIO_IOC_START, &flow_id) } < 0 {
                let err = io::Error::last_os_error();
                let _ = unsafe { libc::ioctl(dev.cap_fd, VIO_IOC_STOP, &flow_id) };
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    format!("src VIO_IOC_START: {err}"),
                ));
            }
            dev.streaming = true;
            eprintln!(
                "x5-cam: streaming {} on vin{}/mipi_host{} (i2c-{}/0x{:02x}, {}x{} stride={})",
                sensor.name(),
                slot.vin_index,
                slot.mipi_host,
                slot.i2c_bus,
                i2c_addr,
                width,
                height,
                wstride
            );
            Ok(dev)
        }

        pub fn capture_frame(&mut self, timeout_ms: i32) -> io::Result<LiveCameraFrame> {
            if !self.streaming {
                return Err(io::Error::new(
                    io::ErrorKind::NotConnected,
                    "X5 VPF stream stopped",
                ));
            }
            let mut pfd = libc::pollfd {
                fd: self.cap_fd,
                events: libc::POLLIN,
                revents: 0,
            };
            let prc = unsafe { libc::poll(&mut pfd, 1, timeout_ms.max(50)) };
            if prc == 0 {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "X5 VPF frame poll timeout",
                ));
            }
            if prc < 0 {
                return Err(io::Error::last_os_error());
            }

            let mut fi = FrameInfo::default();
            if unsafe { libc::ioctl(self.cap_fd, VIO_IOC_DQBUF, &mut fi) } < 0 {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    format!("VIO_IOC_DQBUF: {}", io::Error::last_os_error()),
                ));
            }

            let idx = fi.bufferindex as usize;
            let decoded = if let Some(buf) = self.buffers.get(idx) {
                let sync_start: u64 = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ;
                let _ = unsafe { libc::ioctl(buf.hb_fd, DMA_BUF_IOCTL_SYNC, &sync_start) };
                let raw = unsafe { std::slice::from_raw_parts(buf.ptr, buf.len) };
                let res = decode_raw10_to_gray8(
                    raw,
                    self.width,
                    self.height,
                    self.wstride as usize,
                    self.orient,
                    true,
                );
                let sync_end: u64 = DMA_BUF_SYNC_END | DMA_BUF_SYNC_READ;
                let _ = unsafe { libc::ioctl(buf.hb_fd, DMA_BUF_IOCTL_SYNC, &sync_end) };
                res
            } else {
                None
            };

            // Return buffer immediately to hardware ring.
            let _ = unsafe { libc::ioctl(self.cap_fd, VIO_IOC_QBUF, &fi) };

            let (out_w, out_h, gray8, mean_luma) = decoded.ok_or_else(|| {
                io::Error::new(
                    io::ErrorKind::InvalidData,
                    format!("failed to decode RAW10 bufferindex={idx}"),
                )
            })?;

            // Simple software auto-exposure every 4 frames.
            self.ae_counter = self.ae_counter.wrapping_add(1);
            if self.ae_counter % 4 == 0 {
                if let Some((nl, ng)) =
                    next_auto_exposure(mean_luma, self.ae_lines, self.ae_again)
                {
                    let regs = sc132gs_exposure_regs(nl, ng);
                    if i2c_write_seq16(self.slot.i2c_bus, self.i2c_addr, &regs).is_ok() {
                        self.ae_lines = nl;
                        self.ae_again = ng;
                    }
                }
            }

            let png_bytes = encode_gray8_png(out_w, out_h, &gray8);
            Ok(LiveCameraFrame {
                width: out_w,
                height: out_h,
                gray8,
                png_bytes,
                frame_id: fi.frameid.frame_id,
                captured_at: Instant::now(),
                sensor_name: self.sensor.name().to_string(),
                mean_luma,
                ae_lines: self.ae_lines,
                ae_again: self.ae_again,
            })
        }
    }

    impl Drop for X5VpfCapture {
        fn drop(&mut self) {
            if self.i2c_addr != 0 {
                let _ = i2c_write_seq16(self.slot.i2c_bus, self.i2c_addr, &[(0x0100, 0x00)]);
            }
            if self.streaming {
                let _ = unsafe { libc::ioctl(self.src_fd, VIO_IOC_STOP, &self.flow_id) };
                let _ = unsafe { libc::ioctl(self.cap_fd, VIO_IOC_STOP, &self.flow_id) };
                self.streaming = false;
            }
            for b in self.buffers.drain(..) {
                unsafe {
                    libc::munmap(b.ptr.cast(), b.len);
                    libc::close(b.hb_fd);
                    if self.ion_fd >= 0 {
                        let hd = IonHandleData {
                            handle: b.ion_handle,
                        };
                        let _ = libc::ioctl(self.ion_fd, ION_IOC_FREE, &hd);
                    }
                }
            }
            unsafe {
                if self.ion_fd >= 0 {
                    libc::close(self.ion_fd);
                }
                if self.cap_fd >= 0 {
                    libc::close(self.cap_fd);
                }
                if self.src_fd >= 0 {
                    libc::close(self.src_fd);
                }
                if self.flow_fd >= 0 {
                    libc::close(self.flow_fd);
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sc132gs_1lane_table_and_ae_encoding() {
        assert_eq!(SC132GS_1LANE_INIT_1088X1280_MASTER[0], (0x0103, 0x01));
        assert_eq!(SC132GS_1LANE_INIT_1088X1280_MASTER[1], (0x0100, 0x00));
        // Free-running master framelenth = 1500 (0x05DC).
        assert!(SC132GS_1LANE_INIT_1088X1280_MASTER.contains(&(0x320E, 0x05)));
        assert!(SC132GS_1LANE_INIT_1088X1280_MASTER.contains(&(0x320F, 0xDC)));

        let regs = sc132gs_exposure_regs(0x0328, 0x40);
        // 0x0328 << 4 = 0x03280
        assert_eq!(
            regs,
            [(0x3E00, 0x00), (0x3E01, 0x32), (0x3E02, 0x80), (0x3E09, 0x40)]
        );
        assert!(next_auto_exposure(110, 800, 0x20).is_none());
        let brighter = next_auto_exposure(25, 400, 0x20).expect("should brighten");
        assert!(brighter.0 > 400);
        let darker = next_auto_exposure(230, 800, 0x20).expect("should darken");
        assert!(darker.0 < 800);
    }

    #[test]
    fn decodes_raw10_lsb_and_msb_and_rotates() {
        let w = 8u32;
        let h = 6u32;
        let stride = (w * 2) as usize;
        let mut raw_lsb = vec![0u8; stride * h as usize];
        for y in 0..h as usize {
            for x in 0..w as usize {
                let v10 = ((y * 100 + x * 40) & 0x03FF) as u16;
                raw_lsb[y * stride + x * 2..y * stride + x * 2 + 2]
                    .copy_from_slice(&v10.to_le_bytes());
            }
        }
        let (ow, oh, gray, mean) =
            decode_raw10_to_gray8(&raw_lsb, w, h, stride, CameraOrientation::Rot90Cw, false)
                .expect("decode");
        assert_eq!((ow, oh), (h, w));
        assert_eq!(gray.len(), (w * h) as usize);
        assert!(mean > 0);
        // Rot90Cw: (dx=0, dy=0) maps to (sx=0, sy=h-1=5) -> 500 >> 2 = 125.
        assert_eq!(gray[0], 125);
        // Downsample 2x2 on 64x64 synthetic MSB-aligned image.
        let (sw, sh) = (64u32, 64u32);
        let sstride = (sw * 2) as usize;
        let mut raw_msb = vec![0u8; sstride * sh as usize];
        for px in raw_msb.chunks_exact_mut(2) {
            px.copy_from_slice(&(0x8000u16).to_le_bytes());
        }
        let (dw, dh, dgray, dmean) =
            decode_raw10_to_gray8(&raw_msb, sw, sh, sstride, CameraOrientation::None, true)
                .expect("decode msb");
        assert_eq!((dw, dh), (32, 32));
        assert_eq!(dmean, 128);
        assert_eq!(dgray[0], 128);
    }

    #[test]
    fn ambient_luma_score_separates_daylight_dusk_and_headlamp_lit_dark() {
        let daylight = compute_ambient_luma_score(120, 120, 0x20);
        let dusk = compute_ambient_luma_score(65, 1480, 0x7C);
        let pitch_dark = compute_ambient_luma_score(10, 1480, 0x7C);
        let dark_with_headlamp = compute_ambient_luma_score(95, 1480, 0x7C);
        assert!(daylight > 1000.0);
        assert!(dusk < 25.0);
        assert!(pitch_dark < 5.0);
        assert!(dark_with_headlamp < 75.0);
    }
}
