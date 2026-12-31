use serde::{Deserialize, Serialize};
use std::fs;
use std::path::Path;

/// Row-major 4x4 homogeneous transform matrix (`SE(3)`).
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct Mat4 {
    pub m: [[f64; 4]; 4],
}

impl Default for Mat4 {
    fn default() -> Self {
        Self::identity()
    }
}

impl Mat4 {
    pub const fn identity() -> Self {
        Self {
            m: [
                [1.0, 0.0, 0.0, 0.0],
                [0.0, 1.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    /// Rotation from VINS RFU (`+X` right, `+Y` forward, `+Z` up) to ROS FLU
    /// (`+X` forward, `+Y` left, `+Z` up): `(x_rfu, y_rfu, z_rfu) -> (y_rfu, -x_rfu, z_rfu)`.
    pub const fn flu_from_rfu() -> Self {
        Self {
            m: [
                [0.0, 1.0, 0.0, 0.0],
                [-1.0, 0.0, 0.0, 0.0],
                [0.0, 0.0, 1.0, 0.0],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    /// Stock `Options::T_body_to_imu` for `MN260` (YUKA mini 2): rear-axle FLU `body` -> front-nose RFU `imu`.
    pub const fn yuka_mini2_body_to_imu() -> Self {
        Self {
            m: [
                [0.0, -1.0, 0.0, 0.01203],
                [1.0, 0.0, 0.0, -0.39251],
                [0.0, 0.0, 1.0, -0.13445],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    /// Stock `Options::T_imu_to_body = (T_body_to_imu)^(-1)` for `MN260` (YUKA mini 2):
    /// front-nose RFU `imu` -> rear-axle FLU `body`.
    pub const fn yuka_mini2_imu_to_body() -> Self {
        Self {
            m: [
                [0.0, 1.0, 0.0, 0.39251],
                [-1.0, 0.0, 0.0, 0.01203],
                [0.0, 0.0, 1.0, 0.13445],
                [0.0, 0.0, 0.0, 1.0],
            ],
        }
    }

    pub fn from_row_major_slice(vals: &[f64]) -> Result<Self, String> {
        if vals.len() != 16 {
            return Err(format!("expected 16 matrix elements, got {}", vals.len()));
        }
        let mut m = [[0.0; 4]; 4];
        for r in 0..4 {
            for c in 0..4 {
                m[r][c] = vals[r * 4 + c];
            }
        }
        Ok(Self { m })
    }

    pub fn mul(&self, rhs: &Self) -> Self {
        let mut out = [[0.0; 4]; 4];
        for r in 0..4 {
            for c in 0..4 {
                out[r][c] = self.m[r][0] * rhs.m[0][c]
                    + self.m[r][1] * rhs.m[1][c]
                    + self.m[r][2] * rhs.m[2][c]
                    + self.m[r][3] * rhs.m[3][c];
            }
        }
        Self { m: out }
    }

    pub fn translation(&self) -> [f64; 3] {
        [self.m[0][3], self.m[1][3], self.m[2][3]]
    }

    pub fn transform_point_f64(&self, p: [f64; 3]) -> [f64; 3] {
        [
            self.m[0][0] * p[0] + self.m[0][1] * p[1] + self.m[0][2] * p[2] + self.m[0][3],
            self.m[1][0] * p[0] + self.m[1][1] * p[1] + self.m[1][2] * p[2] + self.m[1][3],
            self.m[2][0] * p[0] + self.m[2][1] * p[1] + self.m[2][2] * p[2] + self.m[2][3],
        ]
    }

    pub fn transform_point(&self, p: [f32; 3]) -> [f32; 3] {
        let out = self.transform_point_f64([p[0] as f64, p[1] as f64, p[2] as f64]);
        [out[0] as f32, out[1] as f32, out[2] as f32]
    }

    /// Invert a rigid homogeneous SE(3) matrix `[R t; 0 1]` -> `[R^T -R^T t; 0 1]`.
    pub fn inverse_rigid(&self) -> Self {
        let mut out = [[0.0; 4]; 4];
        for r in 0..3 {
            for c in 0..3 {
                out[r][c] = self.m[c][r];
            }
        }
        for r in 0..3 {
            out[r][3] = -(out[r][0] * self.m[0][3]
                + out[r][1] * self.m[1][3]
                + out[r][2] * self.m[2][3]);
        }
        out[3][3] = 1.0;
        Self { m: out }
    }
}

/// Factory LiDAR extrinsic and IMU bias calibration from `/usr/factory/lidar_parameters.yaml`.
#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct LidarCalibration {
    pub calib_version: String,
    pub calibration_date: String,
    pub dev_name: String,
    pub sensor_id: String,
    pub soc_id: String,
    /// Transform mapping points from LiDAR frame to camera (`cam0`) frame.
    pub camera_t_lidar: Mat4,
    /// Transform mapping points from LiDAR frame to IMU frame.
    pub lidar_t_imu: Mat4,
    /// `imu_real_ts = imu_sensor_ts - lidar_t_imu_timelag`.
    pub lidar_t_imu_timelag: f64,
    pub gyro_bias: [f64; 3],
}

impl LidarCalibration {
    pub fn from_file(path: impl AsRef<Path>) -> Result<Self, String> {
        let content = fs::read_to_string(path.as_ref())
            .map_err(|e| format!("read {}: {e}", path.as_ref().display()))?;
        Self::parse_yaml(&content)
    }

    pub fn parse_yaml(src: &str) -> Result<Self, String> {
        let mut calib_version = String::new();
        let mut calibration_date = String::new();
        let mut dev_name = String::new();
        let mut sensor_id = String::new();
        let mut soc_id = String::new();
        let mut camera_t_lidar: Option<Mat4> = None;
        let mut lidar_t_imu: Option<Mat4> = None;
        let mut lidar_t_imu_timelag: Option<f64> = None;
        let mut gyro_bias: Option<[f64; 3]> = None;

        let mut active_matrix: Option<&str> = None;
        for raw_line in src.lines() {
            let line = raw_line.trim();
            if line.is_empty() || line.starts_with('#') || line.starts_with('%') || line == "---" {
                continue;
            }
            if !raw_line.starts_with(' ') && !raw_line.starts_with('\t') {
                active_matrix = None;
            }
            if let Some((k, v)) = line.split_once(':') {
                let key = k.trim();
                let val = v.trim();
                match key {
                    "calib_version" => calib_version = unquote_yaml(val),
                    "calibration_date" => calibration_date = unquote_yaml(val),
                    "dev_name" => dev_name = unquote_yaml(val),
                    "sensor_id" => sensor_id = unquote_yaml(val),
                    "soc_id" => soc_id = unquote_yaml(val),
                    "camera_T_lidar" => active_matrix = Some("camera_T_lidar"),
                    "Lidar_T_IMU" => active_matrix = Some("Lidar_T_IMU"),
                    "Lidar_T_IMU_timelag" => {
                        lidar_t_imu_timelag = Some(
                            val.parse::<f64>()
                                .map_err(|e| format!("invalid Lidar_T_IMU_timelag: {e}"))?,
                        );
                    }
                    "gyro_bias" => {
                        let vals = parse_f64_list(val)?;
                        if vals.len() != 3 {
                            return Err(format!("gyro_bias expected 3 elements, got {}", vals.len()));
                        }
                        gyro_bias = Some([vals[0], vals[1], vals[2]]);
                    }
                    "data" => {
                        if let Some(target) = active_matrix {
                            let vals = parse_f64_list(val)?;
                            let mat = Mat4::from_row_major_slice(&vals)?;
                            match target {
                                "camera_T_lidar" => camera_t_lidar = Some(mat),
                                "Lidar_T_IMU" => lidar_t_imu = Some(mat),
                                _ => {}
                            }
                            active_matrix = None;
                        }
                    }
                    _ => {}
                }
            }
        }

        Ok(Self {
            calib_version,
            calibration_date,
            dev_name,
            sensor_id,
            soc_id,
            camera_t_lidar: camera_t_lidar
                .ok_or_else(|| "missing camera_T_lidar in lidar_parameters.yaml".to_string())?,
            lidar_t_imu: lidar_t_imu
                .ok_or_else(|| "missing Lidar_T_IMU in lidar_parameters.yaml".to_string())?,
            lidar_t_imu_timelag: lidar_t_imu_timelag
                .ok_or_else(|| "missing Lidar_T_IMU_timelag in lidar_parameters.yaml".to_string())?,
            gyro_bias: gyro_bias
                .ok_or_else(|| "missing gyro_bias in lidar_parameters.yaml".to_string())?,
        })
    }

    /// Compute raw RFU `body_T_lidar = body_T_cam0 * camera_T_lidar`.
    pub fn body_t_lidar(&self, body_t_cam0: &Mat4) -> Mat4 {
        body_t_cam0.mul(&self.camera_t_lidar)
    }

    /// Compute rear-axle ROS FLU `body_T_lidar = T_imu_to_body(MN260) * Lidar_T_IMU`.
    /// Required for `ObstacleShield`, `EkfPoseEstimator`, and `MultiResNdtMap` (`+X` forward,
    /// `+Y` left, `+Z` up, origin at rear axle), matching `GardenMap` and `Options::GetMowerExtrinsics("MN260")`.
    pub fn flu_body_t_lidar(&self, _body_t_cam0: &Mat4) -> Mat4 {
        Mat4::yuka_mini2_imu_to_body().mul(&self.lidar_t_imu)
    }

    /// Transform a slice of LiDAR-frame points `[x, y, z]` into the body frame using
    /// `body_T_lidar = body_T_cam0 * camera_T_lidar`.
    pub fn transform_points_to_body(
        &self,
        body_t_cam0: &Mat4,
        points: &[[f32; 3]],
    ) -> Vec<[f32; 3]> {
        let body_t_lidar = self.body_t_lidar(body_t_cam0);
        points.iter().map(|&p| body_t_lidar.transform_point(p)).collect()
    }

    pub fn corrected_imu_timestamp(&self, imu_sensor_ts: f64) -> f64 {
        imu_sensor_ts - self.lidar_t_imu_timelag
    }
}

pub(crate) fn unquote_yaml(s: &str) -> String {
    s.trim().trim_matches('"').trim_matches('\'').to_string()
}

pub(crate) fn parse_f64_list(s: &str) -> Result<Vec<f64>, String> {
    let inner = s
        .trim()
        .strip_prefix('[')
        .and_then(|t| t.strip_suffix(']'))
        .ok_or_else(|| format!("expected bracketed float list, got {s:?}"))?;
    let mut out = Vec::new();
    for part in inner.split(',') {
        let t = part.trim();
        if t.is_empty() {
            continue;
        }
        out.push(
            t.parse::<f64>()
                .map_err(|e| format!("invalid float {t:?}: {e}"))?,
        );
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::camera_v4l2::StereoCameraCalibration;
    use std::path::PathBuf;

    fn factory_path(name: &str) -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../firmware/stock/2.3.30.39/garden-backup/usr/factory")
            .join(name)
    }

    #[test]
    fn parses_real_factory_lidar_and_chains_extrinsics() {
        let lidar = LidarCalibration::from_file(factory_path("lidar_parameters.yaml"))
            .expect("parse lidar_parameters.yaml");
        let stereo = StereoCameraCalibration::from_file(factory_path("cam_parameters.yaml"))
            .expect("parse cam_parameters.yaml");

        assert_eq!(lidar.dev_name, "MN232-AK1-06");
        assert_eq!(lidar.sensor_id, "L4Q0J263P0001290");
        assert!((lidar.lidar_t_imu_timelag - 0.005975755593360721).abs() < 1e-12);
        assert!((lidar.gyro_bias[0] - (-0.01097211466428585)).abs() < 1e-12);

        // Verify upper-left 3x3 rotation blocks are orthonormal.
        // Note: factory `camera_T_lidar` has max |R^T*R - I| = 6.27e-6; `Lidar_T_IMU` is ~2.1e-15.
        for (name, mat, tol) in [
            ("camera_T_lidar", lidar.camera_t_lidar.m, 1e-5),
            ("Lidar_T_IMU", lidar.lidar_t_imu.m, 1e-12),
        ] {
            for i in 0..3 {
                for j in 0..3 {
                    let dot = mat[0][i] * mat[0][j] + mat[1][i] * mat[1][j] + mat[2][i] * mat[2][j];
                    let expected = if i == j { 1.0 } else { 0.0 };
                    assert!(
                        (dot - expected).abs() < tol,
                        "{name} R^T*R[{i}][{j}] = {dot} (tol {tol})"
                    );
                }
            }
        }

        let body_t_lidar = lidar.body_t_lidar(&stereo.body_t_cam0);
        assert_eq!(body_t_lidar.m[3], [0.0, 0.0, 0.0, 1.0]);

        let transformed = lidar.transform_points_to_body(&stereo.body_t_cam0, &[[0.0, 0.0, 0.0]]);
        let t = body_t_lidar.translation();
        for axis in 0..3 {
            assert!((transformed[0][axis] as f64 - t[axis]).abs() < 1e-6);
        }

        let direct = stereo
            .body_t_cam0
            .transform_point_f64(lidar.camera_t_lidar.transform_point_f64([1.2, -0.5, 0.3]));
        let chained = body_t_lidar.transform_point_f64([1.2, -0.5, 0.3]);
        for axis in 0..3 {
            assert!((direct[axis] - chained[axis]).abs() < 1e-12);
        }

        // Verify MN260 T_body_to_imu * T_imu_to_body = I and rear-axle FLU lever arm.
        let prod = Mat4::yuka_mini2_body_to_imu().mul(&Mat4::yuka_mini2_imu_to_body());
        let id = Mat4::identity();
        for r in 0..4 {
            for c in 0..4 {
                assert!(
                    (prod.m[r][c] - id.m[r][c]).abs() < 1e-12,
                    "prod[{r}][{c}] = {}",
                    prod.m[r][c]
                );
            }
        }

        // Verify RFU -> rear-axle FLU rotation on real factory matrices:
        // LiDAR +Y (forward in cam0 optical +Z) maps to FLU +X (front sector);
        // LiDAR +X (right along stereo baseline) maps to FLU -Y (right sector).
        let flu = lidar.flu_body_t_lidar(&stereo.body_t_cam0);
        let ft = flu.translation();
        assert!((ft[0] - 0.3861).abs() < 0.002, "flu t={ft:?}");
        assert!((ft[1] - (-0.0217)).abs() < 0.002, "flu t={ft:?}");
        assert!((ft[2] - 0.1429).abs() < 0.002, "flu t={ft:?}");
        let fwd = flu.transform_point_f64([0.0, 1.0, 0.0]);
        assert!(fwd[0] > 1.30, "expected +X forward in FLU (+0.386m lever arm), got {:?}", fwd);
        assert!(fwd[1].abs() < 0.10, "expected |Y| < 0.10 in FLU, got {:?}", fwd);
        let right = flu.transform_point_f64([1.0, 0.0, 0.0]);
        assert!(right[1] < -0.95, "expected -Y right in FLU, got {:?}", right);
    }
}
