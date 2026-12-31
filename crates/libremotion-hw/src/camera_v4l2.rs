use crate::lidar_calib::{parse_f64_list, unquote_yaml, Mat4};
use serde::{Deserialize, Serialize};
use std::fs;
use std::io;
use std::path::{Path, PathBuf};

/// Default Linux V4L2 capture devices on Horizon X5 / Yuka Mini 2.
pub const DEFAULT_DEV_CAM0: &str = "/dev/vin0_cap";
pub const DEFAULT_DEV_CAM1: &str = "/dev/vin1_cap";

/// Default SC132GS stereo I2C bus and 7-bit addresses.
pub const SC132GS_I2C_BUS: &str = "/dev/i2c-4";
pub const SC132GS_I2C_ADDR_LEFT: u8 = 0x30;
pub const SC132GS_I2C_ADDR_RIGHT: u8 = 0x32;

pub const SC132GS_STREAM_ON: (u16, u8) = (0x0100, 0x01);
pub const SC132GS_STREAM_OFF: (u16, u8) = (0x0100, 0x00);
pub const SC132GS_REG_EXP_LINE: u16 = 0x3E00;
pub const SC132GS_REG_DIG_GAIN: u16 = 0x3E06;

/// Linear global-shutter init sequence from D-Robotics `x5-libcam-sensor`
/// commit `8c4159238e5a0db768d273853e4dce0039522cba` (`sc132gs/inc/sc132gs_setting.h`,
/// `sc132gs_linear_init_1088x1280_60fps_setting_master`, 119 `(reg16, val8)` pairs).
///
/// Note: upstream `x5-libcam-sensor` provides `1088x1280` and `896x896` tables, not a native
/// `640x544` register table. The Yuka Mini 2 `640x544` calibration size is applied downstream
/// (ISP/scaler/ROI or proprietary vendor table not included in upstream).
pub const SC132GS_LINEAR_INIT_1088X1280_60FPS_MASTER: &[(u16, u8)] = &[
    (0x0103, 0x01), (0x0100, 0x00), (0x36E9, 0x80), (0x36F9, 0x80),
    (0x3018, 0x12), (0x3019, 0x0E), (0x301A, 0xB4), (0x301F, 0x45),
    (0x3032, 0x60), (0x3038, 0x44), (0x3200, 0x00), (0x3201, 0x02),
    (0x3202, 0x00), (0x3203, 0x02), (0x3204, 0x04), (0x3205, 0x55),
    (0x3206, 0x05), (0x3207, 0x15), (0x3208, 0x04), (0x3209, 0x40),
    (0x320A, 0x05), (0x320B, 0x00), (0x3210, 0x00), (0x3211, 0x0A),
    (0x3212, 0x00), (0x3213, 0x0C), (0x320C, 0x02), (0x320D, 0xEE),
    (0x320E, 0x05), (0x320F, 0x78), (0x3250, 0xCC), (0x3251, 0x02),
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
    (0x3908, 0x91), (0x391E, 0x00), (0x3E00, 0x00), (0x3E01, 0x34),
    (0x3E02, 0x80), (0x3E06, 0x00), (0x3E07, 0x80), (0x3E08, 0x27),
    (0x3E09, 0x22), (0x3E0E, 0xD2), (0x3E14, 0xB0), (0x3E1E, 0x7C),
    (0x3E26, 0x20), (0x4418, 0x38), (0x4503, 0x10), (0x4837, 0x0F),
    (0x5000, 0x0E), (0x540C, 0x51), (0x550F, 0x38), (0x5780, 0x67),
    (0x5784, 0x10), (0x5785, 0x06), (0x5787, 0x02), (0x5788, 0x00),
    (0x5789, 0x00), (0x578A, 0x02), (0x578B, 0x00), (0x578C, 0x00),
    (0x5790, 0x00), (0x5791, 0x00), (0x5792, 0x00), (0x5793, 0x00),
    (0x5794, 0x00), (0x5795, 0x00), (0x5799, 0x04), (0x3E01, 0x32),
    (0x3E02, 0x80), (0x36E9, 0x24), (0x36F9, 0x50),
];

/// Kannala-Brandt equidistant fisheye camera model (`KANNALA_BRANDT`).
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct KannalaBrandtCamera {
    pub camera_name: String,
    pub image_width: u32,
    pub image_height: u32,
    pub k2: f64,
    pub k3: f64,
    pub k4: f64,
    pub k5: f64,
    pub mu: f64,
    pub mv: f64,
    pub u0: f64,
    pub v0: f64,
}

impl KannalaBrandtCamera {
    /// Project a 3D point in the camera frame `[x, y, z]` to pixel coordinates `[u, v]`.
    pub fn project(&self, point_cam: [f64; 3]) -> Option<[f64; 2]> {
        let [x, y, z] = point_cam;
        if !x.is_finite() || !y.is_finite() || !z.is_finite() {
            return None;
        }
        let r = x.hypot(y);
        if r < 1e-12 {
            return if z > 0.0 {
                Some([self.u0, self.v0])
            } else {
                None
            };
        }
        let theta = r.atan2(z);
        let t2 = theta * theta;
        let t4 = t2 * t2;
        let t6 = t4 * t2;
        let t8 = t4 * t4;
        let theta_d = theta * (1.0 + self.k2 * t2 + self.k3 * t4 + self.k4 * t6 + self.k5 * t8);
        let scale = theta_d / r;
        Some([
            self.mu * (x * scale) + self.u0,
            self.mv * (y * scale) + self.v0,
        ])
    }

    /// Unproject pixel coordinates `[u, v]` to a unit bearing ray `[x, y, z]` using
    /// Newton-Raphson inversion of `theta + k2*theta^3 + k3*theta^5 + k4*theta^7 + k5*theta^9`.
    pub fn unproject(&self, px: [f64; 2]) -> Option<[f64; 3]> {
        if !px[0].is_finite() || !px[1].is_finite() || self.mu == 0.0 || self.mv == 0.0 {
            return None;
        }
        let mx = (px[0] - self.u0) / self.mu;
        let my = (px[1] - self.v0) / self.mv;
        let theta_d = mx.hypot(my);
        if theta_d < 1e-12 {
            return Some([0.0, 0.0, 1.0]);
        }

        let mut theta = theta_d;
        let mut converged = false;
        for _ in 0..32 {
            let t2 = theta * theta;
            let t3 = t2 * theta;
            let t4 = t2 * t2;
            let t5 = t4 * theta;
            let t6 = t4 * t2;
            let t7 = t6 * theta;
            let t8 = t4 * t4;
            let t9 = t8 * theta;

            let f = theta + self.k2 * t3 + self.k3 * t5 + self.k4 * t7 + self.k5 * t9 - theta_d;
            let df = 1.0
                + 3.0 * self.k2 * t2
                + 5.0 * self.k3 * t4
                + 7.0 * self.k4 * t6
                + 9.0 * self.k5 * t8;
            if df.abs() < 1e-12 || !df.is_finite() {
                return None;
            }
            let step = f / df;
            theta -= step;
            if step.abs() < 1e-12 {
                converged = true;
                break;
            }
        }
        if !converged || !theta.is_finite() {
            return None;
        }
        let sin_t = theta.sin();
        let cos_t = theta.cos();
        Some([sin_t * mx / theta_d, sin_t * my / theta_d, cos_t])
    }
}

/// Stereo camera calibration parsed from `/usr/factory/cam_parameters.yaml`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct StereoCameraCalibration {
    pub version: String,
    pub device_name: String,
    pub serial_number: String,
    pub cam0: KannalaBrandtCamera,
    pub cam1: KannalaBrandtCamera,
    pub focal_length: f64,
    pub td: [f64; 2],
    pub body_t_cam0: Mat4,
    pub body_t_cam1: Mat4,
}

#[derive(Default)]
struct CameraBuilder {
    camera_name: String,
    model_type: String,
    image_width: Option<u32>,
    image_height: Option<u32>,
    k2: Option<f64>,
    k3: Option<f64>,
    k4: Option<f64>,
    k5: Option<f64>,
    mu: Option<f64>,
    mv: Option<f64>,
    u0: Option<f64>,
    v0: Option<f64>,
}

impl CameraBuilder {
    fn build(self, fallback_name: &str) -> Result<KannalaBrandtCamera, String> {
        if !self.model_type.is_empty() && self.model_type != "KANNALA_BRANDT" {
            return Err(format!("unsupported camera model: {}", self.model_type));
        }
        Ok(KannalaBrandtCamera {
            camera_name: if self.camera_name.is_empty() {
                fallback_name.to_string()
            } else {
                self.camera_name
            },
            image_width: self
                .image_width
                .ok_or_else(|| format!("{fallback_name}: missing image_width"))?,
            image_height: self
                .image_height
                .ok_or_else(|| format!("{fallback_name}: missing image_height"))?,
            k2: self.k2.ok_or_else(|| format!("{fallback_name}: missing k2"))?,
            k3: self.k3.ok_or_else(|| format!("{fallback_name}: missing k3"))?,
            k4: self.k4.ok_or_else(|| format!("{fallback_name}: missing k4"))?,
            k5: self.k5.ok_or_else(|| format!("{fallback_name}: missing k5"))?,
            mu: self.mu.ok_or_else(|| format!("{fallback_name}: missing mu"))?,
            mv: self.mv.ok_or_else(|| format!("{fallback_name}: missing mv"))?,
            u0: self.u0.ok_or_else(|| format!("{fallback_name}: missing u0"))?,
            v0: self.v0.ok_or_else(|| format!("{fallback_name}: missing v0"))?,
        })
    }
}

impl StereoCameraCalibration {
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self, String> {
        let content = fs::read_to_string(path.as_ref())
            .map_err(|e| format!("read {}: {e}", path.as_ref().display()))?;
        Self::parse_yaml(&content)
    }

    pub fn parse_yaml(src: &str) -> Result<Self, String> {
        let mut version = String::new();
        let mut device_name = String::new();
        let mut serial_number = String::new();
        let mut cam0 = CameraBuilder::default();
        let mut cam1 = CameraBuilder::default();
        let mut focal_length: Option<f64> = None;
        let mut td: Option<[f64; 2]> = None;
        let mut body_t_cam0: Option<Mat4> = None;
        let mut body_t_cam1: Option<Mat4> = None;

        #[derive(Clone, Copy)]
        enum Section {
            Root,
            Device,
            Task,
            Cam0,
            Cam1,
            BodyTCam0,
            BodyTCam1,
        }

        let mut section = Section::Root;
        for raw_line in src.lines() {
            let trimmed = raw_line.trim();
            if trimmed.is_empty()
                || trimmed.starts_with('#')
                || trimmed.starts_with('%')
                || trimmed == "---"
            {
                continue;
            }
            let indent = raw_line.len() - raw_line.trim_start().len();
            let Some((k, v)) = trimmed.split_once(':') else {
                continue;
            };
            let key = k.trim();
            let val = v.trim();

            if indent == 0 {
                section = match key {
                    "device" => Section::Device,
                    "task" => Section::Task,
                    "cameras" => Section::Root,
                    "body_T_cam0" => Section::BodyTCam0,
                    "body_T_cam1" => Section::BodyTCam1,
                    _ => Section::Root,
                };
                if matches!(section, Section::Root) {
                    match key {
                        "version" => version = unquote_yaml(val),
                        "focal_length" => {
                            focal_length = Some(
                                val.parse::<f64>()
                                    .map_err(|e| format!("invalid focal_length: {e}"))?,
                            );
                        }
                        "td" => {
                            let vals = parse_f64_list(val)?;
                            if vals.len() != 2 {
                                return Err(format!("td expected 2 elements, got {}", vals.len()));
                            }
                            td = Some([vals[0], vals[1]]);
                        }
                        _ => {}
                    }
                }
                continue;
            }

            if indent == 2 && key == "cam0" {
                section = Section::Cam0;
                continue;
            }
            if indent == 2 && key == "cam1" {
                section = Section::Cam1;
                continue;
            }

            match section {
                Section::Device => match key {
                    "name" => device_name = unquote_yaml(val),
                    "sn" => serial_number = unquote_yaml(val),
                    _ => {}
                },
                Section::Task | Section::Root => {}
                Section::Cam0 | Section::Cam1 => {
                    let b = if matches!(section, Section::Cam0) {
                        &mut cam0
                    } else {
                        &mut cam1
                    };
                    match key {
                        "model_type" => b.model_type = unquote_yaml(val),
                        "camera_name" => b.camera_name = unquote_yaml(val),
                        "image_width" => {
                            b.image_width = Some(
                                val.parse::<u32>()
                                    .map_err(|e| format!("invalid image_width: {e}"))?,
                            );
                        }
                        "image_height" => {
                            b.image_height = Some(
                                val.parse::<u32>()
                                    .map_err(|e| format!("invalid image_height: {e}"))?,
                            );
                        }
                        "k2" => b.k2 = Some(parse_f64(key, val)?),
                        "k3" => b.k3 = Some(parse_f64(key, val)?),
                        "k4" => b.k4 = Some(parse_f64(key, val)?),
                        "k5" => b.k5 = Some(parse_f64(key, val)?),
                        "mu" => b.mu = Some(parse_f64(key, val)?),
                        "mv" => b.mv = Some(parse_f64(key, val)?),
                        "u0" => b.u0 = Some(parse_f64(key, val)?),
                        "v0" => b.v0 = Some(parse_f64(key, val)?),
                        _ => {}
                    }
                }
                Section::BodyTCam0 => {
                    if key == "data" {
                        body_t_cam0 = Some(Mat4::from_row_major_slice(&parse_f64_list(val)?)?);
                    }
                }
                Section::BodyTCam1 => {
                    if key == "data" {
                        body_t_cam1 = Some(Mat4::from_row_major_slice(&parse_f64_list(val)?)?);
                    }
                }
            }
        }

        Ok(Self {
            version,
            device_name,
            serial_number,
            cam0: cam0.build("cam0")?,
            cam1: cam1.build("cam1")?,
            focal_length: focal_length
                .ok_or_else(|| "missing focal_length in cam_parameters.yaml".to_string())?,
            td: td.ok_or_else(|| "missing td in cam_parameters.yaml".to_string())?,
            body_t_cam0: body_t_cam0
                .ok_or_else(|| "missing body_T_cam0 in cam_parameters.yaml".to_string())?,
            body_t_cam1: body_t_cam1
                .ok_or_else(|| "missing body_T_cam1 in cam_parameters.yaml".to_string())?,
        })
    }

    /// Euclidean baseline distance between `cam0` and `cam1` optical centers in meters.
    pub fn stereo_baseline_m(&self) -> f64 {
        let t0 = self.body_t_cam0.translation();
        let t1 = self.body_t_cam1.translation();
        let dx = t1[0] - t0[0];
        let dy = t1[1] - t0[1];
        let dz = t1[2] - t0[2];
        (dx * dx + dy * dy + dz * dz).sqrt()
    }
}

fn parse_f64(key: &str, val: &str) -> Result<f64, String> {
    val.parse::<f64>()
        .map_err(|e| format!("invalid {key}: {e}"))
}

/// SC132GS I2C register initializer (`A16D8`: 16-bit BE register address, 8-bit data).
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Sc132GsSensorInit {
    pub bus_path: PathBuf,
    pub addr: u8,
}

impl Sc132GsSensorInit {
    pub fn new(bus_path: impl Into<PathBuf>, addr: u8) -> Self {
        Self {
            bus_path: bus_path.into(),
            addr,
        }
    }

    pub fn left() -> Self {
        Self::new(SC132GS_I2C_BUS, SC132GS_I2C_ADDR_LEFT)
    }

    pub fn right() -> Self {
        Self::new(SC132GS_I2C_BUS, SC132GS_I2C_ADDR_RIGHT)
    }

    /// Encode a single 16-bit big-endian register write with 8-bit value (`A16D8`).
    pub fn encode_reg_write(reg: u16, val: u8) -> [u8; 3] {
        let be = reg.to_be_bytes();
        [be[0], be[1], val]
    }

    #[cfg(target_os = "linux")]
    pub fn write_sequence(&self, seq: &[(u16, u8)]) -> io::Result<()> {
        use std::ffi::CString;
        use std::os::unix::ffi::OsStrExt;

        const I2C_SLAVE: libc::c_ulong = 0x0703;
        let path_c = CString::new(self.bus_path.as_os_str().as_bytes())
            .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "interior NUL in i2c path"))?;
        let fd = unsafe { libc::open(path_c.as_ptr(), libc::O_RDWR) };
        if fd < 0 {
            return Err(io::Error::last_os_error());
        }
        let res = (|| -> io::Result<()> {
            let rc = unsafe { libc::ioctl(fd, I2C_SLAVE, self.addr as libc::c_ulong) };
            if rc < 0 {
                return Err(io::Error::last_os_error());
            }
            for &(reg, val) in seq {
                let buf = Self::encode_reg_write(reg, val);
                let n = unsafe { libc::write(fd, buf.as_ptr().cast(), buf.len()) };
                if n != buf.len() as isize {
                    return Err(if n < 0 {
                        io::Error::last_os_error()
                    } else {
                        io::Error::new(io::ErrorKind::WriteZero, "short i2c register write")
                    });
                }
            }
            Ok(())
        })();
        unsafe {
            libc::close(fd);
        }
        res
    }

    #[cfg(not(target_os = "linux"))]
    pub fn write_sequence(&self, _seq: &[(u16, u8)]) -> io::Result<()> {
        Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "SC132GS I2C writes are only supported on Linux",
        ))
    }

    pub fn init_linear_master(&self) -> io::Result<()> {
        self.write_sequence(SC132GS_LINEAR_INIT_1088X1280_60FPS_MASTER)
    }

    pub fn set_streaming(&self, on: bool) -> io::Result<()> {
        let pair = if on {
            SC132GS_STREAM_ON
        } else {
            SC132GS_STREAM_OFF
        };
        self.write_sequence(&[pair])
    }
}

pub const fn v4l2_fourcc(a: u8, b: u8, c: u8, d: u8) -> u32 {
    (a as u32) | ((b as u32) << 8) | ((c as u32) << 16) | ((d as u32) << 24)
}

pub const V4L2_PIX_FMT_GREY: u32 = v4l2_fourcc(b'G', b'R', b'E', b'Y');
pub const V4L2_PIX_FMT_NV12: u32 = v4l2_fourcc(b'N', b'V', b'1', b'2');
pub const V4L2_PIX_FMT_SBGGR10: u32 = v4l2_fourcc(b'B', b'G', b'1', b'0');

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct V4l2Config {
    pub width: u32,
    pub height: u32,
    pub pixel_format: u32,
    pub buffer_count: u32,
}

impl Default for V4l2Config {
    fn default() -> Self {
        Self {
            width: 640,
            height: 544,
            pixel_format: V4L2_PIX_FMT_GREY,
            buffer_count: 4,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct V4l2Capability {
    pub driver: String,
    pub card: String,
    pub bus_info: String,
    pub version: u32,
    pub capabilities: u32,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct V4l2Frame {
    pub index: u32,
    pub sequence: u32,
    pub timestamp_ns: u64,
    pub bytes_used: usize,
    pub data: Vec<u8>,
}

#[cfg(target_os = "linux")]
mod linux_v4l2 {
    use super::*;
    use std::ffi::CString;
    use std::mem;
    use std::os::unix::ffi::OsStrExt;
    use std::ptr;

    const V4L2_BUF_TYPE_VIDEO_CAPTURE: u32 = 1;
    const V4L2_MEMORY_MMAP: u32 = 1;
    const V4L2_FIELD_NONE: u32 = 1;

    const IOC_WRITE: libc::c_ulong = 1;
    const IOC_READ: libc::c_ulong = 2;

    const fn ioc(dir: libc::c_ulong, ty: u8, nr: u8, size: usize) -> libc::c_ulong {
        (dir << 30) | ((size as libc::c_ulong) << 16) | ((ty as libc::c_ulong) << 8) | (nr as libc::c_ulong)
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

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct V4l2CapabilityRaw {
        driver: [u8; 16],
        card: [u8; 32],
        bus_info: [u8; 32],
        version: u32,
        capabilities: u32,
        device_caps: u32,
        reserved: [u32; 3],
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct V4l2PixFormatRaw {
        width: u32,
        height: u32,
        pixelformat: u32,
        field: u32,
        bytesperline: u32,
        sizeimage: u32,
        colorspace: u32,
        priv_: u32,
        flags: u32,
        ycbcr_enc: u32,
        quantization: u32,
        xfer_func: u32,
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct V4l2FormatRaw {
        type_: u32,
        _pad: u32,
        fmt: [u8; 200],
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct V4l2RequestBuffersRaw {
        count: u32,
        type_: u32,
        memory: u32,
        capabilities: u32,
        flags: u8,
        reserved: [u8; 3],
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct V4l2TimecodeRaw {
        type_: u32,
        flags: u32,
        frames: u8,
        seconds: u8,
        minutes: u8,
        hours: u8,
        userbits: [u8; 4],
    }

    #[repr(C)]
    #[derive(Clone, Copy)]
    struct V4l2BufferRaw {
        index: u32,
        type_: u32,
        bytesused: u32,
        flags: u32,
        field: u32,
        _pad0: u32,
        timestamp: libc::timeval,
        timecode: V4l2TimecodeRaw,
        sequence: u32,
        memory: u32,
        m: u64,
        length: u32,
        reserved2: u32,
        request_fd: i32,
        _pad1: u32,
    }

    const _: () = assert!(mem::size_of::<V4l2CapabilityRaw>() == 104);
    const _: () = assert!(mem::size_of::<V4l2FormatRaw>() == 208);
    const _: () = assert!(mem::size_of::<V4l2RequestBuffersRaw>() == 20);
    const _: () = assert!(mem::size_of::<V4l2BufferRaw>() == 88);

    const VIDIOC_QUERYCAP: libc::c_ulong = ior(b'V', 0, mem::size_of::<V4l2CapabilityRaw>());
    const VIDIOC_S_FMT: libc::c_ulong = iowr(b'V', 5, mem::size_of::<V4l2FormatRaw>());
    const VIDIOC_REQBUFS: libc::c_ulong = iowr(b'V', 8, mem::size_of::<V4l2RequestBuffersRaw>());
    const VIDIOC_QUERYBUF: libc::c_ulong = iowr(b'V', 9, mem::size_of::<V4l2BufferRaw>());
    const VIDIOC_QBUF: libc::c_ulong = iowr(b'V', 15, mem::size_of::<V4l2BufferRaw>());
    const VIDIOC_DQBUF: libc::c_ulong = iowr(b'V', 17, mem::size_of::<V4l2BufferRaw>());
    const VIDIOC_STREAMON: libc::c_ulong = iow(b'V', 18, mem::size_of::<u32>());
    const VIDIOC_STREAMOFF: libc::c_ulong = iow(b'V', 19, mem::size_of::<u32>());

    struct MappedBuffer {
        ptr: *mut u8,
        len: usize,
    }

    pub struct V4l2MmapCapture {
        fd: libc::c_int,
        device_path: PathBuf,
        config: V4l2Config,
        buffers: Vec<MappedBuffer>,
        streaming: bool,
    }

    fn c_buf_to_string(buf: &[u8]) -> String {
        let end = buf.iter().position(|&b| b == 0).unwrap_or(buf.len());
        String::from_utf8_lossy(&buf[..end]).into_owned()
    }

    impl V4l2MmapCapture {
        pub fn open(path: impl AsRef<Path>, config: V4l2Config) -> io::Result<Self> {
            let device_path = path.as_ref().to_path_buf();
            let c_path = CString::new(device_path.as_os_str().as_bytes())
                .map_err(|_| io::Error::new(io::ErrorKind::InvalidInput, "interior NUL in device path"))?;
            let fd = unsafe { libc::open(c_path.as_ptr(), libc::O_RDWR) };
            if fd < 0 {
                return Err(io::Error::last_os_error());
            }
            Ok(Self {
                fd,
                device_path,
                config,
                buffers: Vec::new(),
                streaming: false,
            })
        }

        pub fn device_path(&self) -> &Path {
            &self.device_path
        }

        pub fn config(&self) -> &V4l2Config {
            &self.config
        }

        pub fn query_cap(&self) -> io::Result<V4l2Capability> {
            let mut cap: V4l2CapabilityRaw = unsafe { mem::zeroed() };
            let rc = unsafe { libc::ioctl(self.fd, VIDIOC_QUERYCAP, &mut cap) };
            if rc < 0 {
                return Err(io::Error::last_os_error());
            }
            Ok(V4l2Capability {
                driver: c_buf_to_string(&cap.driver),
                card: c_buf_to_string(&cap.card),
                bus_info: c_buf_to_string(&cap.bus_info),
                version: cap.version,
                capabilities: cap.capabilities,
            })
        }

        pub fn start(&mut self) -> io::Result<()> {
            if self.streaming {
                return Ok(());
            }

            let mut fmt: V4l2FormatRaw = unsafe { mem::zeroed() };
            fmt.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            let pix = V4l2PixFormatRaw {
                width: self.config.width,
                height: self.config.height,
                pixelformat: self.config.pixel_format,
                field: V4L2_FIELD_NONE,
                bytesperline: 0,
                sizeimage: 0,
                colorspace: 0,
                priv_: 0,
                flags: 0,
                ycbcr_enc: 0,
                quantization: 0,
                xfer_func: 0,
            };
            unsafe {
                ptr::write_unaligned(fmt.fmt.as_mut_ptr().cast::<V4l2PixFormatRaw>(), pix);
            }
            if unsafe { libc::ioctl(self.fd, VIDIOC_S_FMT, &mut fmt) } < 0 {
                return Err(io::Error::last_os_error());
            }
            let actual_pix = unsafe { ptr::read_unaligned(fmt.fmt.as_ptr().cast::<V4l2PixFormatRaw>()) };
            self.config.width = actual_pix.width;
            self.config.height = actual_pix.height;
            self.config.pixel_format = actual_pix.pixelformat;

            let mut req: V4l2RequestBuffersRaw = unsafe { mem::zeroed() };
            req.count = self.config.buffer_count;
            req.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            req.memory = V4L2_MEMORY_MMAP;
            if unsafe { libc::ioctl(self.fd, VIDIOC_REQBUFS, &mut req) } < 0 {
                return Err(io::Error::last_os_error());
            }
            if req.count == 0 {
                return Err(io::Error::new(
                    io::ErrorKind::Other,
                    "VIDIOC_REQBUFS returned 0 buffers",
                ));
            }

            for idx in 0..req.count {
                let mut buf: V4l2BufferRaw = unsafe { mem::zeroed() };
                buf.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                buf.memory = V4L2_MEMORY_MMAP;
                buf.index = idx;
                if unsafe { libc::ioctl(self.fd, VIDIOC_QUERYBUF, &mut buf) } < 0 {
                    return Err(io::Error::last_os_error());
                }
                let offset = (buf.m & 0xFFFF_FFFF) as libc::off_t;
                let len = buf.length as usize;
                let mapped = unsafe {
                    libc::mmap(
                        ptr::null_mut(),
                        len,
                        libc::PROT_READ | libc::PROT_WRITE,
                        libc::MAP_SHARED,
                        self.fd,
                        offset,
                    )
                };
                if mapped == libc::MAP_FAILED {
                    return Err(io::Error::last_os_error());
                }
                self.buffers.push(MappedBuffer {
                    ptr: mapped.cast::<u8>(),
                    len,
                });
                if unsafe { libc::ioctl(self.fd, VIDIOC_QBUF, &mut buf) } < 0 {
                    return Err(io::Error::last_os_error());
                }
            }

            let mut buf_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            if unsafe { libc::ioctl(self.fd, VIDIOC_STREAMON, &mut buf_type) } < 0 {
                return Err(io::Error::last_os_error());
            }
            self.streaming = true;
            Ok(())
        }

        pub fn capture_frame(&mut self) -> io::Result<V4l2Frame> {
            self.capture_frame_timeout(600)
        }

        pub fn capture_frame_timeout(&mut self, timeout_ms: i32) -> io::Result<V4l2Frame> {
            if !self.streaming {
                return Err(io::Error::new(io::ErrorKind::NotConnected, "stream not started"));
            }
            let mut pfd = libc::pollfd {
                fd: self.fd,
                events: libc::POLLIN,
                revents: 0,
            };
            let prc = unsafe { libc::poll(&mut pfd, 1, timeout_ms.max(10)) };
            if prc == 0 {
                return Err(io::Error::new(
                    io::ErrorKind::TimedOut,
                    "V4L2 frame poll timed out",
                ));
            }
            if prc < 0 {
                return Err(io::Error::last_os_error());
            }
            let mut buf: V4l2BufferRaw = unsafe { mem::zeroed() };
            buf.type_ = V4L2_BUF_TYPE_VIDEO_CAPTURE;
            buf.memory = V4L2_MEMORY_MMAP;
            if unsafe { libc::ioctl(self.fd, VIDIOC_DQBUF, &mut buf) } < 0 {
                return Err(io::Error::last_os_error());
            }
            let idx = buf.index as usize;
            let frame_res = (|| -> io::Result<V4l2Frame> {
                let mapped = self
                    .buffers
                    .get(idx)
                    .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidData, "invalid buffer index"))?;
                let bytes_used = (buf.bytesused as usize).min(mapped.len);
                let data = unsafe { std::slice::from_raw_parts(mapped.ptr, bytes_used) }.to_vec();
                let ts_ns = (buf.timestamp.tv_sec.max(0) as u64)
                    .saturating_mul(1_000_000_000)
                    .saturating_add((buf.timestamp.tv_usec.max(0) as u64).saturating_mul(1_000));
                Ok(V4l2Frame {
                    index: buf.index,
                    sequence: buf.sequence,
                    timestamp_ns: ts_ns,
                    bytes_used,
                    data,
                })
            })();
            if unsafe { libc::ioctl(self.fd, VIDIOC_QBUF, &mut buf) } < 0 {
                return Err(io::Error::last_os_error());
            }
            frame_res
        }

        pub fn stop(&mut self) -> io::Result<()> {
            let mut first_err = None;
            if self.streaming {
                let mut buf_type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
                if unsafe { libc::ioctl(self.fd, VIDIOC_STREAMOFF, &mut buf_type) } < 0 {
                    first_err = Some(io::Error::last_os_error());
                }
                self.streaming = false;
            }
            for buf in self.buffers.drain(..) {
                unsafe {
                    libc::munmap(buf.ptr.cast(), buf.len);
                }
            }
            if let Some(err) = first_err {
                Err(err)
            } else {
                Ok(())
            }
        }
    }

    impl Drop for V4l2MmapCapture {
        fn drop(&mut self) {
            let _ = self.stop();
            unsafe {
                libc::close(self.fd);
            }
        }
    }
}

#[cfg(not(target_os = "linux"))]
mod stub_v4l2 {
    use super::*;

    pub struct V4l2MmapCapture {
        device_path: PathBuf,
        config: V4l2Config,
    }

    impl V4l2MmapCapture {
        pub fn open(path: impl AsRef<Path>, config: V4l2Config) -> io::Result<Self> {
            Err(io::Error::new(
                io::ErrorKind::Unsupported,
                format!(
                    "V4L2 capture for {} ({}x{}) is only supported on Linux",
                    path.as_ref().display(),
                    config.width,
                    config.height
                ),
            ))
        }

        pub fn device_path(&self) -> &Path {
            &self.device_path
        }

        pub fn config(&self) -> &V4l2Config {
            &self.config
        }

        pub fn query_cap(&self) -> io::Result<V4l2Capability> {
            Err(io::Error::new(
                io::ErrorKind::Unsupported,
                "V4L2 capture is only supported on Linux",
            ))
        }

        pub fn start(&mut self) -> io::Result<()> {
            Err(io::Error::new(
                io::ErrorKind::Unsupported,
                "V4L2 capture is only supported on Linux",
            ))
        }

        pub fn capture_frame(&mut self) -> io::Result<V4l2Frame> {
            Err(io::Error::new(
                io::ErrorKind::Unsupported,
                "V4L2 capture is only supported on Linux",
            ))
        }

        pub fn stop(&mut self) -> io::Result<()> {
            Ok(())
        }
    }
}

#[cfg(target_os = "linux")]
pub use linux_v4l2::V4l2MmapCapture;
#[cfg(not(target_os = "linux"))]
pub use stub_v4l2::V4l2MmapCapture;

/// Convert a captured V4L2 frame (`GREY`, `NV12`, or `SBGGR10`) into 8-bit grayscale luminance.
pub fn frame_to_gray8(width: u32, height: u32, pixel_format: u32, data: &[u8]) -> Option<Vec<u8>> {
    let pixels = (width as usize).checked_mul(height as usize)?;
    if pixels == 0 {
        return None;
    }
    if pixel_format == V4L2_PIX_FMT_GREY || pixel_format == V4L2_PIX_FMT_NV12 {
        if data.len() >= pixels {
            return Some(data[..pixels].to_vec());
        }
        return None;
    }
    if pixel_format == V4L2_PIX_FMT_SBGGR10 && data.len() >= pixels * 2 {
        let mut out = Vec::with_capacity(pixels);
        for pair in data[..pixels * 2].chunks_exact(2) {
            let v10 = u16::from_le_bytes([pair[0], pair[1]]) & 0x03FF;
            out.push((v10 >> 2) as u8);
        }
        return Some(out);
    }
    if data.len() >= pixels {
        return Some(data[..pixels].to_vec());
    }
    None
}

/// Capture a single 8-bit grayscale frame from `cam0` with a hard 600 ms poll timeout so it
/// can never stall callers. Falls back cleanly with an `io::Error` if V4L2 is absent or idle.
pub fn capture_single_cam0_gray(cam_dev: &Path, i2c_bus: &Path) -> io::Result<(u32, u32, Vec<u8>)> {
    #[cfg(not(target_os = "linux"))]
    {
        let _ = (cam_dev, i2c_bus);
        return Err(io::Error::new(
            io::ErrorKind::Unsupported,
            "V4L2 capture is only supported on Linux",
        ));
    }
    #[cfg(target_os = "linux")]
    {
        if !cam_dev.exists() {
            return Err(io::Error::new(
                io::ErrorKind::NotFound,
                format!("{} absent", cam_dev.display()),
            ));
        }
        let mut try_capture = |init_i2c: bool| -> io::Result<(u32, u32, Vec<u8>)> {
            if init_i2c && i2c_bus.exists() {
                let sensor = Sc132GsSensorInit::new(i2c_bus, SC132GS_I2C_ADDR_LEFT);
                let _ = sensor.init_linear_master();
                let _ = sensor.set_streaming(true);
            }
            let mut cap = V4l2MmapCapture::open(cam_dev, V4l2Config::default())?;
            cap.start()?;
            let frame = cap.capture_frame_timeout(600)?;
            let w = cap.config().width;
            let h = cap.config().height;
            let fmt = cap.config().pixel_format;
            let _ = cap.stop();
            let gray = frame_to_gray8(w, h, fmt, &frame.data).ok_or_else(|| {
                io::Error::new(io::ErrorKind::InvalidData, "unexpected V4L2 frame format")
            })?;
            Ok((w, h, gray))
        };
        match try_capture(false) {
            Ok(ok) => Ok(ok),
            Err(_) => try_capture(true),
        }
    }
}

/// Annotate either a real grayscale camera frame (projected via `body_t_cam0^-1` and
/// `KannalaBrandtCamera::project`) or a crisp synthetic ego-centric LiDAR perspective +
/// top-down sector diagnostic frame (`640x544`) for the vision triage model.
pub fn render_triage_snapshot_png(
    ctx: &crate::types::TriageCaptureContext,
    live_gray: Option<(u32, u32, &[u8])>,
) -> (Vec<u8>, String) {
    use libremotion_map::{
        blend_rgba_px, draw_line_rgba, draw_rect_outline_rgba, draw_text_5x7, encode_rgba_png,
        fill_rect_rgba,
    };

    let (w, h, mut buf, source) = if let Some((cw, ch, gray)) = live_gray {
        let uw = cw.max(64) as usize;
        let uh = ch.max(64) as usize;
        let mut rgba = vec![0u8; uw * uh * 4];
        for i in 0..(uw * uh).min(gray.len()) {
            let g = gray[i];
            rgba[i * 4] = g;
            rgba[i * 4 + 1] = g;
            rgba[i * 4 + 2] = g;
            rgba[i * 4 + 3] = 255;
        }
        (uw, uh, rgba, "cam0_v4l2_gray".to_string())
    } else {
        let uw = 640usize;
        let uh = 544usize;
        let mut rgba = vec![0u8; uw * uh * 4];
        for p in rgba.chunks_exact_mut(4) {
            p.copy_from_slice(&[13, 20, 30, 255]);
        }
        // Subtle horizon grid for synthetic view (left: front perspective, right: top-down).
        fill_rect_rgba(&mut rgba, uw, uh, 0, 0, 399, 543, [15, 25, 36, 255]);
        fill_rect_rgba(&mut rgba, uw, uh, 400, 0, 639, 543, [11, 16, 23, 255]);
        draw_line_rgba(&mut rgba, uw, uh, [400.0, 0.0], [400.0, 543.0], 1.0, [45, 62, 85, 255]);
        draw_line_rgba(&mut rgba, uw, uh, [0.0, 240.0], [399.0, 240.0], 0.8, [45, 62, 85, 190]);
        for i in 1..6 {
            let y = 240.0 + (i as f32) * 50.0;
            draw_line_rgba(&mut rgba, uw, uh, [0.0, y], [399.0, y], 0.5, [30, 46, 66, 150]);
        }
        // Plot ego-centric top-down grid on right pane (center at (520, 420), 110 px/m).
        let ox = 520.0f32;
        let oy = 420.0f32;
        let scale = 110.0f32;
        for r_m in [0.5f32, 1.0, 1.5, 2.0] {
            let rr = r_m * scale;
            draw_rect_outline_rgba(
                &mut rgba,
                uw,
                uh,
                (ox - rr) as i32,
                (oy - rr) as i32,
                (ox + rr) as i32,
                (oy + rr) as i32,
                1,
                [28, 42, 60, 120],
            );
        }
        // Mower body box.
        draw_rect_outline_rgba(
            &mut rgba,
            uw,
            uh,
            (ox - 0.255 * scale) as i32,
            (oy - 0.345 * scale) as i32,
            (ox + 0.255 * scale) as i32,
            (oy + 0.345 * scale) as i32,
            2,
            [52, 211, 153, 255],
        );
        // Project body scan points into both synthetic views.
        for &p in &ctx.body_scan {
            let (x, y, z) = (p[0], p[1], p[2]);
            if x > 0.1 && x < 4.0 {
                let u = 200.0 - (y / x) * 180.0;
                let v = 240.0 - ((z - 0.22) / x) * 180.0;
                let col = if z > 0.14 { [250, 204, 21, 220] } else { [56, 189, 248, 160] };
                fill_rect_rgba(&mut rgba, uw, uh, u as i32 - 2, v as i32 - 2, u as i32 + 2, v as i32 + 2, col);
            }
            let tx = ox - y * scale;
            let ty = oy - x * scale;
            if tx >= 402.0 && tx < 638.0 && ty >= 30.0 && ty < 540.0 {
                let col = if z > 0.14 { [251, 146, 60, 230] } else { [56, 189, 248, 150] };
                fill_rect_rgba(&mut rgba, uw, uh, tx as i32 - 1, ty as i32 - 1, tx as i32 + 1, ty as i32 + 1, col);
            }
        }
        // Highlight front cluster bounding box in both panes when an obstacle exists.
        if ctx.cluster.point_count > 0 {
            let c = &ctx.cluster;
            let cx0 = (200.0 - (c.max_xyz[1] / c.min_xyz[0].max(0.2)) * 180.0).clamp(10.0, 389.0) as i32;
            let cx1 = (200.0 - (c.min_xyz[1] / c.min_xyz[0].max(0.2)) * 180.0).clamp(10.0, 389.0) as i32;
            let cy0 = (240.0 - ((c.max_xyz[2] - 0.22) / c.min_xyz[0].max(0.2)) * 180.0).clamp(32.0, 500.0) as i32;
            let cy1 = (240.0 - ((c.min_xyz[2] - 0.22) / c.min_xyz[0].max(0.2)) * 180.0).clamp(32.0, 500.0) as i32;
            draw_rect_outline_rgba(&mut rgba, uw, uh, cx0 - 6, cy0 - 6, cx1 + 6, cy1 + 6, 2, [239, 68, 68, 255]);
            let bx0 = (ox - c.max_xyz[1] * scale) as i32 - 4;
            let bx1 = (ox - c.min_xyz[1] * scale) as i32 + 4;
            let by0 = (oy - c.max_xyz[0] * scale) as i32 - 4;
            let by1 = (oy - c.min_xyz[0] * scale) as i32 + 4;
            draw_rect_outline_rgba(&mut rgba, uw, uh, bx0, by0, bx1, by1, 2, [239, 68, 68, 255]);
        }
        draw_text_5x7(&mut rgba, uw, uh, 12, 34, "LIDAR FRONT VIEW (NO LIVE CAM0)", 1, [203, 213, 225, 255], Some([11, 16, 23, 200]));
        draw_text_5x7(&mut rgba, uw, uh, 412, 34, "TOP-DOWN BODY FRAME", 1, [203, 213, 225, 255], Some([11, 16, 23, 200]));
        (uw, uh, rgba, "synthetic_lidar_snapshot".to_string())
    };

    // If real cam0 image + calibration are available, project LiDAR points and cluster box onto cam0.
    if live_gray.is_some() {
        if let Some(calib) = ctx.cam_calib.as_ref() {
            let cam0_t_body = crate::lidar_calib::Mat4::yuka_mini2_imu_to_body()
                .mul(&calib.body_t_cam0)
                .inverse_rigid();
            let stride = (ctx.body_scan.len() / 600).max(1);
            for p in ctx.body_scan.iter().step_by(stride) {
                let pc = cam0_t_body.transform_point_f64([p[0] as f64, p[1] as f64, p[2] as f64]);
                if pc[2] <= 0.12 {
                    continue;
                }
                if let Some([u, v]) = calib.cam0.project(pc) {
                    let ui = u.round() as i32;
                    let vi = v.round() as i32;
                    if ui >= 0 && vi >= 0 && ui < w as i32 && vi < h as i32 {
                        let col = if p[2] > 0.14 {
                            [251, 146, 60, 210]
                        } else {
                            [56, 189, 248, 160]
                        };
                        blend_rgba_px(&mut buf, w, h, ui, vi, col);
                        blend_rgba_px(&mut buf, w, h, ui + 1, vi, col);
                    }
                }
            }
            if ctx.cluster.point_count > 0 {
                let c = &ctx.cluster;
                let mut min_u = f64::INFINITY;
                let mut max_u = f64::NEG_INFINITY;
                let mut min_v = f64::INFINITY;
                let mut max_v = f64::NEG_INFINITY;
                for x in [c.min_xyz[0], c.max_xyz[0]] {
                    for y in [c.min_xyz[1], c.max_xyz[1]] {
                        for z in [c.min_xyz[2], c.max_xyz[2]] {
                            let pc = cam0_t_body.transform_point_f64([x as f64, y as f64, z as f64]);
                            if pc[2] > 0.10 {
                                if let Some([u, v]) = calib.cam0.project(pc) {
                                    min_u = min_u.min(u);
                                    max_u = max_u.max(u);
                                    min_v = min_v.min(v);
                                    max_v = max_v.max(v);
                                }
                            }
                        }
                    }
                }
                if min_u.is_finite() && max_u.is_finite() && min_v.is_finite() && max_v.is_finite() {
                    draw_rect_outline_rgba(
                        &mut buf,
                        w,
                        h,
                        (min_u as i32 - 8).max(4),
                        (min_v as i32 - 8).max(24),
                        (max_u as i32 + 8).min(w as i32 - 5),
                        (max_v as i32 + 8).min(h as i32 - 5),
                        2,
                        [239, 68, 68, 255],
                    );
                }
            }
        }
    }

    // Top telemetry HUD bar.
    fill_rect_rgba(&mut buf, w, h, 0, 0, w as i32 - 1, 22, [11, 16, 23, 220]);
    let hud = if ctx.cluster.point_count > 0 {
        format!(
            "D={:.2}M H={:.2}M PTS={} X={:.2} Y={:.2} SRC={}",
            ctx.cluster.edge_distance_m,
            ctx.cluster.height_above_ground_m,
            ctx.cluster.point_count,
            ctx.pose.x,
            ctx.pose.y,
            source.to_ascii_uppercase()
        )
    } else {
        format!(
            "CLEAR D={:.2}M X={:.2} Y={:.2} SRC={}",
            ctx.cluster.edge_distance_m.min(99.9),
            ctx.pose.x,
            ctx.pose.y,
            source.to_ascii_uppercase()
        )
    };
    draw_text_5x7(&mut buf, w, h, 8, 7, &hud, 1, [226, 232, 240, 255], None);

    (encode_rgba_png(w as u32, h as u32, &buf), source)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn factory_cam_yaml() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../firmware/stock/2.3.30.39/garden-backup/usr/factory/cam_parameters.yaml")
    }

    #[test]
    fn parses_real_stereo_calibration_and_baseline() {
        let calib = StereoCameraCalibration::from_file(factory_cam_yaml())
            .expect("parse cam_parameters.yaml");
        assert_eq!(calib.device_name, "MN232");
        assert_eq!(calib.serial_number, "L4Q0J263P0001290");
        assert_eq!(calib.cam0.image_width, 640);
        assert_eq!(calib.cam0.image_height, 544);
        assert_eq!(calib.cam1.image_width, 640);
        assert_eq!(calib.cam1.image_height, 544);

        let baseline_m = calib.stereo_baseline_m();
        assert!(
            (0.0689..=0.0702).contains(&baseline_m),
            "unexpected stereo baseline: {baseline_m} m"
        );
    }

    #[test]
    fn kannala_brandt_project_unproject_roundtrip() {
        let calib = StereoCameraCalibration::from_file(factory_cam_yaml())
            .expect("parse cam_parameters.yaml");

        for cam in [&calib.cam0, &calib.cam1] {
            for &u in &[40.0, 160.0, cam.u0, 480.0, 600.0] {
                for &v in &[40.0, 140.0, cam.v0, 400.0, 504.0] {
                    let ray = cam.unproject([u, v]).expect("unproject");
                    let norm = (ray[0] * ray[0] + ray[1] * ray[1] + ray[2] * ray[2]).sqrt();
                    assert!((norm - 1.0).abs() < 1e-12);
                    let reproj = cam.project(ray).expect("reproject");
                    let err = (reproj[0] - u).hypot(reproj[1] - v);
                    assert!(
                        err < 1e-4,
                        "{} pixel ({u}, {v}) roundtrip error {err} px",
                        cam.camera_name
                    );
                }
            }
        }
    }

    #[test]
    fn sc132gs_init_table_and_a16d8_encoding() {
        assert_eq!(SC132GS_LINEAR_INIT_1088X1280_60FPS_MASTER.len(), 119);
        assert_eq!(SC132GS_LINEAR_INIT_1088X1280_60FPS_MASTER[0], (0x0103, 0x01));
        assert_eq!(SC132GS_LINEAR_INIT_1088X1280_60FPS_MASTER[1], SC132GS_STREAM_OFF);
        assert_eq!(
            Sc132GsSensorInit::encode_reg_write(0x3E01, 0x32),
            [0x3E, 0x01, 0x32]
        );
    }
}
