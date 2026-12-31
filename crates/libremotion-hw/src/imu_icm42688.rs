use std::fs;
use std::path::Path;

pub const DEFAULT_IMU_DEVICE: &str = "/dev/imu_icm42688";
pub const DEFAULT_IMU_CALIB_PATH: &str = "/usr/factory/imu_parameters.yaml";
pub const IOCTL_IMU_GET_SAMPLE: libc::c_ulong = 0x8020_6901;

/// Exact 14-entry bank initialization table verified from stock 6.1.83 `agilex_imu`.
pub const ICM42688_INIT_TABLE: [(u8, u8); 14] = [
    (0x76, 0x01), // Bank 1
    (0x0C, 0x01),
    (0x0D, 0x01),
    (0x0E, 0xF0),
    (0x76, 0x02), // Bank 2
    (0x03, 0x02),
    (0x04, 0x01),
    (0x05, 0xF0),
    (0x76, 0x00), // Bank 0
    (0x4E, 0x0F), // PWR_MGMT0: accel + gyro low-noise
    (0x4F, 0x46), // GYRO_CONFIG0: +/-500 dps, 1 kHz ODR
    (0x50, 0x26), // ACCEL_CONFIG0: +/-8 g, 1 kHz ODR
    (0x14, 0x03), // INT_CONFIG: INT1 active-high push-pull
    (0x65, 0x08), // INT_SOURCE0: UI_DRDY_INT1_EN
];

/// Verified 32-byte sample ABI for `/dev/imu_icm42688` ioctl `0x80206901`.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct AgilexImuSample {
    pub temp: i16,
    pub accel: [i16; 3],
    pub gyro: [i16; 3],
    pub reserved0: u16,
    pub trigger_tick: u64,
    pub seq: u32,
    pub reserved1: u32,
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct ImuReading {
    pub temp_c: f64,
    pub accel_mps2: [f64; 3],
    pub gyro_rads: [f64; 3],
    pub stamp_s: f64,
    pub seq: u32,
}

impl ImuReading {
    /// Rotate calibrated VINS `RFU` (`+X` right, `+Y` forward, `+Z` up) IMU measurements into
    /// rear-axle ROS `FLU` (`+X` forward, `+Y` left, `+Z` up), matching `Options::T_imu_to_body`.
    pub fn flu_from_rfu(mut self) -> Self {
        self.accel_mps2 = [self.accel_mps2[1], -self.accel_mps2[0], self.accel_mps2[2]];
        self.gyro_rads = [self.gyro_rads[1], -self.gyro_rads[0], self.gyro_rads[2]];
        self
    }
}

impl AgilexImuSample {
    /// Convert raw register sample using stock axis remap `(y, -x, z)` and scaling.
    pub fn to_reading(self, calib: Option<&ImuCalibration>) -> ImuReading {
        let temp_c = (self.temp as f64) / 132.48 + 25.0;
        let ax = (self.accel[0] as f64) * (1.0 / 4096.0) * 9.780_326_771_4;
        let ay = (self.accel[1] as f64) * (1.0 / 4096.0) * 9.780_326_771_4;
        let az = (self.accel[2] as f64) * (1.0 / 4096.0) * 9.780_326_771_4;

        let gx = (self.gyro[0] as f64) / 65.572 * std::f64::consts::PI / 180.0;
        let gy = (self.gyro[1] as f64) / 65.572 * std::f64::consts::PI / 180.0;
        let gz = (self.gyro[2] as f64) / 65.572 * std::f64::consts::PI / 180.0;

        let (mut accel_mps2, mut gyro_rads) = ([ay, -ax, az], [gy, -gx, gz]);
        if let Some(c) = calib {
            accel_mps2 = apply_mat3_sub_bias(&c.acc_intrinsics, &c.acc_bias, accel_mps2);
            gyro_rads = apply_mat3_sub_bias(&c.gyr_intrinsics, &c.gyr_bias, gyro_rads);
        }

        ImuReading {
            temp_c,
            accel_mps2,
            gyro_rads,
            stamp_s: (self.trigger_tick as f64) * 0.001,
            seq: self.seq,
        }
    }
}

fn apply_mat3_sub_bias(m: &[f64; 9], bias: &[f64; 3], v: [f64; 3]) -> [f64; 3] {
    [
        m[0] * v[0] + m[1] * v[1] + m[2] * v[2] - bias[0],
        m[3] * v[0] + m[4] * v[1] + m[5] * v[2] - bias[1],
        m[6] * v[0] + m[7] * v[1] + m[8] * v[2] - bias[2],
    ]
}

#[derive(Debug, Clone, PartialEq)]
pub struct ImuCalibration {
    pub acc_intrinsics: [f64; 9],
    pub acc_bias: [f64; 3],
    pub gyr_intrinsics: [f64; 9],
    pub gyr_bias: [f64; 3],
}

impl ImuCalibration {
    pub fn load_yaml(path: &Path) -> Result<Self, String> {
        let text = fs::read_to_string(path)
            .map_err(|e| format!("read IMU calibration '{}': {}", path.display(), e))?;
        Self::parse_yaml(&text)
    }

    pub fn parse_yaml(text: &str) -> Result<Self, String> {
        let acc_intrinsics = parse_data_array::<9>(text, "acc_intrinsics")?;
        let acc_bias = parse_data_array::<3>(text, "acc_bias")?;
        let gyr_intrinsics = parse_data_array::<9>(text, "gyr_intrinsics")?;
        let gyr_bias = parse_data_array::<3>(text, "gyr_bias")?;
        Ok(Self {
            acc_intrinsics,
            acc_bias,
            gyr_intrinsics,
            gyr_bias,
        })
    }
}

fn parse_data_array<const N: usize>(text: &str, key: &str) -> Result<[f64; N], String> {
    let header = format!("{}:", key);
    let mut in_section = false;
    for line in text.lines() {
        let trimmed = line.trim();
        if !in_section {
            if trimmed == header {
                in_section = true;
            }
            continue;
        }
        if let Some(rest) = trimmed.strip_prefix("data:") {
            let inner = rest
                .trim()
                .trim_start_matches('[')
                .trim_end_matches(']');
            let vals: Result<Vec<f64>, _> = inner
                .split(',')
                .map(|s| s.trim().parse::<f64>())
                .collect();
            let vals = vals.map_err(|e| format!("parse {} data float: {}", key, e))?;
            if vals.len() != N {
                return Err(format!("{} expected {} floats, got {}", key, N, vals.len()));
            }
            let mut out = [0.0f64; N];
            out.copy_from_slice(&vals);
            return Ok(out);
        }
        if !trimmed.is_empty()
            && !trimmed.starts_with("rows:")
            && !trimmed.starts_with("cols:")
            && !trimmed.starts_with("dt:")
        {
            break;
        }
    }
    Err(format!("missing section '{}' in imu_parameters.yaml", key))
}

/// Read one blocking sample from `/dev/imu_icm42688` via verified ioctl `0x80206901`.
#[cfg(target_os = "linux")]
pub fn read_sample_ioctl(dev_fd: libc::c_int) -> std::io::Result<AgilexImuSample> {
    let mut sample = AgilexImuSample::default();
    let ret = unsafe { libc::ioctl(dev_fd, IOCTL_IMU_GET_SAMPLE as _, &mut sample) };
    if ret < 0 {
        return Err(std::io::Error::last_os_error());
    }
    Ok(sample)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn sample_struct_size_matches_kernel_abi() {
        assert_eq!(std::mem::size_of::<AgilexImuSample>(), 32);
    }

    #[test]
    fn parses_real_imu_yaml_schema() {
        let yaml = r#"%YAML:1.0
---
acc_intrinsics:
  rows: 3
  cols: 3
  dt: d
  data: [0.996, 0.0, 0.0, 0, 1.001, 0.0, 0, 0, 1.004]
acc_bias:
  rows: 3
  cols: 1
  dt: d
  data: [-0.001, -0.02, -0.004]
gyr_intrinsics:
  rows: 3
  cols: 3
  dt: d
  data: [1.0, 0.0, 0.0, 0, 1.0, 0.0, 0, 0, 1.0]
gyr_bias:
  rows: 3
  cols: 1
  dt: d
  data: [-0.01, -0.002, -0.005]
"#;
        let cal = ImuCalibration::parse_yaml(yaml).expect("parse imu yaml");
        assert!((cal.acc_bias[1] + 0.02).abs() < 1e-9);
        assert!((cal.acc_intrinsics[8] - 1.004).abs() < 1e-9);
    }
}
