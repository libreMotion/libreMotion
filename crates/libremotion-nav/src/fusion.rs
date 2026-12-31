use crate::math::{invert_matrix, normalize_angle, Pose3D};
use crate::ndt::NdtAlignmentResult;
use serde::{Deserialize, Serialize};

const GRAVITY_MPS2: f64 = 9.80665;

fn default_corridor_anisotropy() -> f64 {
    12.0
}

fn default_degenerate_std_m() -> f64 {
    2.50
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct EkfConfig {
    pub pos_process_std_per_sqrt_s: f64,
    pub vel_slip_std_ratio: f64,
    pub gyro_std_radps: f64,
    pub gyro_bias_rw_std: f64,
    pub accel_tilt_std_rad: f64,
    pub mahalanobis_gate_sq: f64,
    pub min_ndt_correspondence: f32,
    pub ndt_pos_std_floor_m: f64,
    pub ndt_ang_std_floor_rad: f64,
    pub ndt_pos_std_ceil_m: f64,
    pub ndt_ang_std_ceil_rad: f64,
    /// Eigenvalue ratio threshold matching stock `translation_anisotropy` (`7.0..16.0`).
    #[serde(default = "default_corridor_anisotropy")]
    pub ndt_corridor_anisotropy: f64,
    /// Upper cap on measurement std along a degenerate corridor axis.
    #[serde(default = "default_degenerate_std_m")]
    pub ndt_degenerate_pos_std_m: f64,
}

impl Default for EkfConfig {
    fn default() -> Self {
        Self {
            pos_process_std_per_sqrt_s: 0.02,
            vel_slip_std_ratio: 0.12,
            gyro_std_radps: 0.015,
            gyro_bias_rw_std: 0.002,
            accel_tilt_std_rad: 0.08,
            // 99% chi-square threshold for 6 DOF.
            mahalanobis_gate_sq: 16.81,
            min_ndt_correspondence: 0.25,
            ndt_pos_std_floor_m: 0.025,
            ndt_ang_std_floor_rad: 0.010,
            ndt_pos_std_ceil_m: 0.50,
            ndt_ang_std_ceil_rad: 0.25,
            ndt_corridor_anisotropy: default_corridor_anisotropy(),
            ndt_degenerate_pos_std_m: default_degenerate_std_m(),
        }
    }
}

/// 7-state Extended Kalman Filter tracking `[x, y, z, roll, pitch, yaw, gyro_z_bias]`.
#[derive(Debug, Clone)]
pub struct EkfPoseEstimator {
    /// State vector: `[x, y, z, roll, pitch, yaw, gyro_z_bias]`.
    state: [f64; 7],
    cov: [[f64; 7]; 7],
    config: EkfConfig,
    /// Counts down after each IMU sample so wheel odometry does not double-integrate yaw.
    imu_fresh_timer_s: f64,
    last_imu_wz: f64,
}

impl EkfPoseEstimator {
    pub fn new(initial_pose: Pose3D) -> Self {
        Self::with_config(initial_pose, EkfConfig::default())
    }

    pub fn with_config(initial_pose: Pose3D, config: EkfConfig) -> Self {
        let mut cov = [[0.0; 7]; 7];
        cov[0][0] = 0.04;
        cov[1][1] = 0.04;
        cov[2][2] = 0.04;
        cov[3][3] = 0.01;
        cov[4][4] = 0.01;
        cov[5][5] = 0.02;
        cov[6][6] = 0.0025;
        Self {
            state: [
                initial_pose.x,
                initial_pose.y,
                initial_pose.z,
                normalize_angle(initial_pose.roll),
                normalize_angle(initial_pose.pitch),
                normalize_angle(initial_pose.yaw),
                0.0,
            ],
            cov,
            config,
            imu_fresh_timer_s: 0.0,
            last_imu_wz: 0.0,
        }
    }

    pub fn reset(&mut self, pose: Pose3D) {
        *self = Self::with_config(pose, self.config.clone());
    }

    pub fn pose(&self) -> Pose3D {
        Pose3D::from_xyz_rpy(
            self.state[0],
            self.state[1],
            self.state[2],
            self.state[3],
            self.state[4],
            self.state[5],
        )
    }

    #[inline]
    pub fn gyro_z_bias(&self) -> f64 {
        self.state[6]
    }

    #[inline]
    pub fn last_imu_wz(&self) -> f64 {
        self.last_imu_wz
    }

    #[inline]
    pub fn covariance(&self) -> &[[f64; 7]; 7] {
        &self.cov
    }

    /// Normalized localization confidence in `[0.0, 1.0]`.
    pub fn confidence(&self) -> f32 {
        let pos_var = (self.cov[0][0] + self.cov[1][1]).max(0.0);
        let yaw_var = self.cov[5][5].max(0.0);
        // High confidence when XY std < 0.05m and yaw std < 1.5deg; decays smoothly under drift.
        let metric = pos_var / 0.05 + yaw_var / 0.02;
        let conf = (-metric).exp().clamp(0.0, 1.0);
        conf as f32
    }

    /// 200 Hz IMU attitude propagation (with gyro-Z bias removal) and gravity tilt aiding.
    pub fn update_imu(&mut self, dt: f64, accel_mps2: [f64; 3], gyro_radps: [f64; 3]) {
        if !dt.is_finite() || dt <= 0.0 || dt > 1.0 {
            return;
        }
        let [gx, gy, gz] = gyro_radps;
        let [ax, ay, az] = accel_mps2;
        if !gx.is_finite() || !gy.is_finite() || !gz.is_finite() {
            return;
        }

        let roll = self.state[3];
        let pitch = self.state[4];
        let wz = gz - self.state[6];

        let (sr, cr) = roll.sin_cos();
        let cp = pitch.cos().max(0.15);
        let tp = pitch.sin() / cp;

        // ZYX Euler rate kinematics.
        let d_roll = gx + sr * tp * gy + cr * tp * wz;
        let d_pitch = cr * gy - sr * wz;
        let d_yaw = (sr / cp) * gy + (cr / cp) * wz;

        self.state[3] = normalize_angle(roll + d_roll * dt);
        self.state[4] = normalize_angle(pitch + d_pitch * dt);
        self.state[5] = normalize_angle(self.state[5] + d_yaw * dt);

        // Linearized transition Jacobian F = I + d(f)/dx * dt.
        let mut f = eye7();
        f[3][6] = -(cr * tp) * dt;
        f[4][6] = sr * dt;
        f[5][6] = -(cr / cp) * dt;

        // Process noise Q.
        let gyro_var = self.config.gyro_std_radps * self.config.gyro_std_radps * dt;
        let bias_var = self.config.gyro_bias_rw_std * self.config.gyro_bias_rw_std * dt;
        let mut q = [0.0f64; 7];
        q[3] = gyro_var;
        q[4] = gyro_var;
        q[5] = gyro_var;
        q[6] = bias_var;

        self.propagate_cov(&f, &q);
        self.imu_fresh_timer_s = 0.05;
        self.last_imu_wz = wz;

        // Accelerometer gravity aiding for roll and pitch when near static 1g.
        if ax.is_finite() && ay.is_finite() && az.is_finite() {
            let a_norm = (ax * ax + ay * ay + az * az).sqrt();
            if (a_norm - GRAVITY_MPS2).abs() < 1.5 && a_norm > 1e-3 {
                let roll_acc = ay.atan2(az);
                let pitch_acc = (-ax).atan2((ay * ay + az * az).sqrt());
                let r_tilt = self.config.accel_tilt_std_rad * self.config.accel_tilt_std_rad;
                self.scalar_angle_update(3, roll_acc, r_tilt);
                self.scalar_angle_update(4, pitch_acc, r_tilt);
            }
        }
    }

    /// Stationary zero-velocity / zero-angular-rate update (ZUPT).
    /// Learns `gyro_z_bias` from residual resting rate and keeps roll/pitch gravity-aligned
    /// without integrating yaw bias or adding XY/yaw drift while parked.
    pub fn update_stationary_zupt(&mut self, dt: f64, accel_mps2: [f64; 3], gyro_radps: [f64; 3]) {
        if !dt.is_finite() || dt <= 0.0 || dt > 1.0 {
            return;
        }
        let [gx, gy, gz] = gyro_radps;
        let [ax, ay, az] = accel_mps2;
        if !gx.is_finite()
            || !gy.is_finite()
            || !gz.is_finite()
            || !ax.is_finite()
            || !ay.is_finite()
            || !az.is_finite()
        {
            return;
        }
        if gx.hypot(gy).hypot(gz) >= 0.08 {
            self.update_imu(dt, accel_mps2, gyro_radps);
            return;
        }
        self.imu_fresh_timer_s = 0.05;
        self.last_imu_wz = 0.0;

        // Scalar Kalman update for gyro_z_bias (state[6]) toward resting gz measurement.
        let r_gz = self.config.gyro_std_radps * self.config.gyro_std_radps;
        let q_bias = self.config.gyro_bias_rw_std * self.config.gyro_bias_rw_std * dt;
        self.cov[6][6] += q_bias;
        let s = self.cov[6][6] + r_gz;
        if s.is_finite() && s > 1e-12 {
            let innov = gz - self.state[6];
            let mut k = [0.0f64; 7];
            for r in 0..7 {
                k[r] = self.cov[r][6] / s;
            }
            for r in 0..7 {
                self.state[r] += k[r] * innov;
            }
            self.state[3] = normalize_angle(self.state[3]);
            self.state[4] = normalize_angle(self.state[4]);
            self.state[5] = normalize_angle(self.state[5]);
            self.state[6] = self.state[6].clamp(-0.15, 0.15);
            let old = self.cov;
            for r in 0..7 {
                for c in 0..7 {
                    self.cov[r][c] = old[r][c] - k[r] * old[6][c];
                }
            }
            symmetrize_cov(&mut self.cov);
        }

        // Accelerometer gravity aiding for roll and pitch when near static 1g.
        let a_norm = (ax * ax + ay * ay + az * az).sqrt();
        if (a_norm - GRAVITY_MPS2).abs() < 1.2 && a_norm > 1e-3 {
            let roll_acc = ay.atan2(az);
            let pitch_acc = (-ax).atan2((ay * ay + az * az).sqrt());
            let r_tilt = self.config.accel_tilt_std_rad * self.config.accel_tilt_std_rad;
            self.scalar_angle_update(3, roll_acc, r_tilt);
            self.scalar_angle_update(4, pitch_acc, r_tilt);
        }
    }

    /// 50 Hz wheel odometry prediction. When IMU samples are arriving, only translation
    /// is integrated here to avoid double-counting yaw.
    pub fn update_wheel_odom(&mut self, dt: f64, linear_vel_mps: f64, angular_vel_radps: f64) {
        if !dt.is_finite()
            || dt <= 0.0
            || dt > 1.0
            || !linear_vel_mps.is_finite()
            || !angular_vel_radps.is_finite()
        {
            return;
        }

        let use_odom_yaw = self.imu_fresh_timer_s <= 0.0;
        self.imu_fresh_timer_s = (self.imu_fresh_timer_s - dt).max(0.0);

        let pitch = self.state[4];
        let yaw = self.state[5];
        let d_yaw = if use_odom_yaw {
            angular_vel_radps * dt
        } else {
            0.0
        };
        let yaw_mid = yaw + 0.5 * d_yaw;
        let (sy, cy) = yaw_mid.sin_cos();
        let (sp, cp) = pitch.sin_cos();

        let ds = linear_vel_mps * dt;
        self.state[0] += ds * cp * cy;
        self.state[1] += ds * cp * sy;
        self.state[2] -= ds * sp;
        if use_odom_yaw {
            self.state[5] = normalize_angle(yaw + d_yaw);
        }

        let mut f = eye7();
        f[0][4] = -ds * sp * cy;
        f[0][5] = -ds * cp * sy;
        f[1][4] = -ds * sp * sy;
        f[1][5] = ds * cp * cy;
        f[2][4] = -ds * cp;

        let mut pos_q = (self.config.pos_process_std_per_sqrt_s.powi(2)) * dt
            + (self.config.vel_slip_std_ratio * ds).powi(2);
        // Stock `odom_slip_ratio_threshold`: inflate position process noise when wheel yaw rate diverges from IMU.
        let wheel_slip = self.imu_fresh_timer_s > 0.0 && (angular_vel_radps - self.last_imu_wz).abs() > 0.35;
        if wheel_slip {
            pos_q *= 4.0;
        }
        // Non-holonomic differential-drive covariance: restrict lateral cross-axle drift unless wheel slip is detected.
        let pos_q_lon = pos_q;
        let pos_q_lat = if wheel_slip { pos_q } else { 0.08 * pos_q };
        let q_xx = pos_q_lon * cy * cy + pos_q_lat * sy * sy;
        let q_yy = pos_q_lon * sy * sy + pos_q_lat * cy * cy;
        let q_xy = (pos_q_lon - pos_q_lat) * cy * sy;
        let mut q = [0.0f64; 7];
        q[0] = q_xx;
        q[1] = q_yy;
        q[2] = pos_q * 0.25;
        if use_odom_yaw {
            let yaw_q = (0.04 * dt) + (0.08 * angular_vel_radps * dt).powi(2);
            q[5] = yaw_q;
        }
        self.propagate_cov(&f, &q);
        self.cov[0][1] += q_xy;
        self.cov[1][0] += q_xy;
        symmetrize_cov(&mut self.cov);
    }

    /// 10 Hz NDT pose measurement update with 6-DOF Mahalanobis innovation gating.
    /// Returns `true` if the measurement passed gating and updated the filter.
    pub fn update_ndt(&mut self, ndt: &NdtAlignmentResult) -> bool {
        if !ndt.converged
            || !ndt.pose.is_finite()
            || ndt.correspondence_ratio < self.config.min_ndt_correspondence
        {
            return false;
        }

        let z = [
            ndt.pose.x,
            ndt.pose.y,
            ndt.pose.z,
            ndt.pose.roll,
            ndt.pose.pitch,
            ndt.pose.yaw,
        ];
        let mut y = [0.0f64; 6];
        for i in 0..3 {
            y[i] = z[i] - self.state[i];
        }
        for i in 3..6 {
            y[i] = normalize_angle(z[i] - self.state[i]);
        }

        // Derive anisotropic planar XY measurement covariance from 2x2 Hessian eigendecomposition
        // (matching stock `DegeneracyImpl` / `translation_anisotropy` along parallel hedge corridors).
        let corr_scale = (1.0 / (ndt.correspondence_ratio as f64).max(0.25)).min(3.0);
        let h00 = if ndt.info_diag[0].is_finite() {
            ndt.info_diag[0].max(0.0)
        } else {
            0.0
        };
        let h11 = if ndt.info_diag[1].is_finite() {
            ndt.info_diag[1].max(0.0)
        } else {
            0.0
        };
        let h01 = if ndt.info_offdiag[0].is_finite() {
            ndt.info_offdiag[0]
        } else {
            0.0
        };
        let trace = h00 + h11;
        let diff = h00 - h11;
        let disc = (diff * diff + 4.0 * h01 * h01).sqrt();
        let lam_max = (0.5 * (trace + disc)).max(0.0);
        let lam_min = (0.5 * (trace - disc)).max(0.0);
        let theta = 0.5 * (2.0 * h01).atan2(diff);
        let (st, ct) = theta.sin_cos();

        let std_max = if lam_max > 1.0 {
            (1.0 / lam_max.sqrt()) * 1.1 * corr_scale
        } else {
            0.08 * corr_scale
        }
        .clamp(self.config.ndt_pos_std_floor_m, self.config.ndt_pos_std_ceil_m);
        let std_min = if lam_max > 1.0 {
            let base = if lam_min > 1.0 {
                (1.0 / lam_min.sqrt()) * 1.1 * corr_scale
            } else {
                self.config.ndt_pos_std_ceil_m
            }
            .clamp(self.config.ndt_pos_std_floor_m, self.config.ndt_pos_std_ceil_m);
            let ratio = if lam_min > 1e-6 {
                lam_max / lam_min
            } else {
                1e6
            };
            let aniso = self.config.ndt_corridor_anisotropy.max(1.0);
            if ratio > aniso {
                (base * (ratio / aniso).sqrt()).clamp(base, self.config.ndt_degenerate_pos_std_m)
            } else {
                base
            }
        } else {
            (0.08 * corr_scale)
                .clamp(self.config.ndt_pos_std_floor_m, self.config.ndt_pos_std_ceil_m)
        };
        let var_max = std_max * std_max;
        let var_min = std_min * std_min;
        let r_xx = var_max * ct * ct + var_min * st * st;
        let r_yy = var_max * st * st + var_min * ct * ct;
        let r_xy = (var_max - var_min) * ct * st;

        let mut r_diag = [0.0f64; 6];
        r_diag[0] = r_xx;
        r_diag[1] = r_yy;
        let info_z = ndt.info_diag[2];
        let std_z = if info_z.is_finite() && info_z > 1.0 {
            (1.0 / info_z.sqrt()) * 1.1 * corr_scale
        } else {
            0.08 * corr_scale
        }
        .clamp(self.config.ndt_pos_std_floor_m, self.config.ndt_pos_std_ceil_m);
        r_diag[2] = std_z * std_z;
        for i in 3..6 {
            let info = ndt.info_diag[i];
            let std = if info.is_finite() && info > 1.0 {
                (1.0 / info.sqrt()) * 1.1 * corr_scale
            } else {
                0.04 * corr_scale
            }
            .clamp(self.config.ndt_ang_std_floor_rad, self.config.ndt_ang_std_ceil_rad);
            r_diag[i] = std * std;
        }
        // Keep vertical and tilt NDT terms softly weighted so turf vibration never rejects planar fixes.
        r_diag[2] = r_diag[2].max(0.0064);
        r_diag[3] = r_diag[3].max(0.0036);
        r_diag[4] = r_diag[4].max(0.0036);

        // H = [I_6 | 0], so S = P[0..6, 0..6] + R (including anisotropic XY cross-term r_xy).
        let mut s = [[0.0f64; 6]; 6];
        for r in 0..6 {
            for c in 0..6 {
                s[r][c] = self.cov[r][c];
            }
            s[r][r] += r_diag[r];
        }
        s[0][1] += r_xy;
        s[1][0] += r_xy;

        let Some(s_inv) = invert_matrix(&s) else {
            return false;
        };

        // Mahalanobis distance squared: y^T * S^-1 * y.
        let mut d2 = 0.0f64;
        for r in 0..6 {
            let mut tmp = 0.0;
            for c in 0..6 {
                tmp += s_inv[r][c] * y[c];
            }
            d2 += y[r] * tmp;
        }
        if !d2.is_finite() || d2 > self.config.mahalanobis_gate_sq {
            return false;
        }

        // Kalman gain K = P * H^T * S^-1 (7x6).
        let mut k = [[0.0f64; 6]; 7];
        for r in 0..7 {
            for c in 0..6 {
                let mut sum = 0.0;
                for m in 0..6 {
                    sum += self.cov[r][m] * s_inv[m][c];
                }
                k[r][c] = sum;
            }
        }

        // State update.
        for r in 0..7 {
            let mut dy = 0.0;
            for c in 0..6 {
                dy += k[r][c] * y[c];
            }
            self.state[r] += dy;
        }
        self.state[3] = normalize_angle(self.state[3]);
        self.state[4] = normalize_angle(self.state[4]);
        self.state[5] = normalize_angle(self.state[5]);

        // Joseph-form covariance update: P = (I - K H) P (I - K H)^T + K R K^T.
        let mut ikh = eye7();
        for r in 0..7 {
            for c in 0..6 {
                ikh[r][c] -= k[r][c];
            }
        }
        let mut tmp = [[0.0f64; 7]; 7];
        for r in 0..7 {
            for c in 0..7 {
                let mut sum = 0.0;
                for m in 0..7 {
                    sum += ikh[r][m] * self.cov[m][c];
                }
                tmp[r][c] = sum;
            }
        }
        let mut new_cov = [[0.0f64; 7]; 7];
        for r in 0..7 {
            for c in 0..7 {
                let mut sum = 0.0;
                for m in 0..7 {
                    sum += tmp[r][m] * ikh[c][m];
                }
                for m in 0..6 {
                    sum += k[r][m] * r_diag[m] * k[c][m];
                }
                sum += k[r][0] * r_xy * k[c][1] + k[r][1] * r_xy * k[c][0];
                new_cov[r][c] = sum;
            }
        }
        symmetrize_cov(&mut new_cov);
        self.cov = new_cov;
        true
    }

    /// Lateral centerline update when the mower sees the centered dock IR beam `[6, 6]`.
    pub fn update_dock_ir_centerline(
        &mut self,
        dock_x: f64,
        dock_y: f64,
        dock_yaw: f64,
        std_m: f64,
    ) -> bool {
        if !dock_x.is_finite()
            || !dock_y.is_finite()
            || !dock_yaw.is_finite()
            || !std_m.is_finite()
        {
            return false;
        }
        let (sy, cy) = dock_yaw.sin_cos();
        let fwd = (self.state[0] - dock_x) * cy + (self.state[1] - dock_y) * sy;
        let dyaw = normalize_angle(self.state[5] - dock_yaw).abs();
        if !(0.10..=2.80).contains(&fwd) || dyaw > 22.0_f64.to_radians() {
            return false;
        }
        let nx = -sy;
        let ny = cy;
        let lat = (self.state[0] - dock_x) * nx + (self.state[1] - dock_y) * ny;
        if lat.abs() > 0.85 {
            return false;
        }
        let r = std_m.max(0.05).powi(2);
        let mut hp = [0.0f64; 7];
        for i in 0..7 {
            hp[i] = nx * self.cov[0][i] + ny * self.cov[1][i];
        }
        let s = nx * hp[0] + ny * hp[1] + r;
        if !s.is_finite() || s <= 1e-12 {
            return false;
        }
        let innov = -lat;
        let mut k = [0.0f64; 7];
        for r_idx in 0..7 {
            k[r_idx] = (self.cov[r_idx][0] * nx + self.cov[r_idx][1] * ny) / s;
        }
        for r_idx in 0..7 {
            self.state[r_idx] += k[r_idx] * innov;
        }
        self.state[3] = normalize_angle(self.state[3]);
        self.state[4] = normalize_angle(self.state[4]);
        self.state[5] = normalize_angle(self.state[5]);
        let old = self.cov;
        for r_idx in 0..7 {
            for c_idx in 0..7 {
                self.cov[r_idx][c_idx] = old[r_idx][c_idx] - k[r_idx] * hp[c_idx];
            }
        }
        symmetrize_cov(&mut self.cov);
        true
    }

    fn propagate_cov(&mut self, f: &[[f64; 7]; 7], q_diag: &[f64; 7]) {
        let mut fp = [[0.0f64; 7]; 7];
        for r in 0..7 {
            for c in 0..7 {
                let mut sum = 0.0;
                for m in 0..7 {
                    sum += f[r][m] * self.cov[m][c];
                }
                fp[r][c] = sum;
            }
        }
        let mut next = [[0.0f64; 7]; 7];
        for r in 0..7 {
            for c in 0..7 {
                let mut sum = 0.0;
                for m in 0..7 {
                    sum += fp[r][m] * f[c][m];
                }
                next[r][c] = sum;
            }
            next[r][r] += q_diag[r];
        }
        symmetrize_cov(&mut next);
        self.cov = next;
    }

    fn scalar_angle_update(&mut self, idx: usize, meas: f64, var: f64) {
        let innov = normalize_angle(meas - self.state[idx]);
        let s = self.cov[idx][idx] + var;
        if !s.is_finite() || s <= 1e-12 {
            return;
        }
        let mut k = [0.0f64; 7];
        for r in 0..7 {
            k[r] = self.cov[r][idx] / s;
        }
        for r in 0..7 {
            self.state[r] += k[r] * innov;
        }
        self.state[3] = normalize_angle(self.state[3]);
        self.state[4] = normalize_angle(self.state[4]);
        self.state[5] = normalize_angle(self.state[5]);

        let old = self.cov;
        for r in 0..7 {
            for c in 0..7 {
                self.cov[r][c] = old[r][c] - k[r] * old[idx][c];
            }
        }
        symmetrize_cov(&mut self.cov);
        if idx == 3 || idx == 4 {
            // Prevent 200 Hz accelerometer updates from collapsing roll/pitch variance below ~(2 deg)^2
            // during turf vibration, which would cause 6-DOF NDT Mahalanobis rejections.
            self.cov[idx][idx] = self.cov[idx][idx].max(0.0012);
        }
    }
}

#[inline]
fn eye7() -> [[f64; 7]; 7] {
    let mut m = [[0.0; 7]; 7];
    for i in 0..7 {
        m[i][i] = 1.0;
    }
    m
}

#[inline]
fn symmetrize_cov(p: &mut [[f64; 7]; 7]) {
    for r in 0..7 {
        for c in (r + 1)..7 {
            let avg = 0.5 * (p[r][c] + p[c][r]);
            p[r][c] = avg;
            p[c][r] = avg;
        }
        if !p[r][r].is_finite() || p[r][r] < 1e-9 {
            p[r][r] = 1e-9;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ekf_corrects_odom_drift_and_gyro_bias() {
        let true_bias = 0.035; // rad/s
        let mut ekf = EkfPoseEstimator::new(Pose3D::identity());

        let mut truth = Pose3D::identity();
        let v_true = 0.4;
        let w_true = 0.12;
        let dt_imu = 0.005; // 200 Hz

        // Run 12 seconds of motion with biased gyro and drifted wheel odometry.
        for step in 0..2400 {
            // Propagate ground truth.
            let yaw_mid = truth.yaw + 0.5 * w_true * dt_imu;
            truth.x += v_true * yaw_mid.cos() * dt_imu;
            truth.y += v_true * yaw_mid.sin() * dt_imu;
            truth.yaw = normalize_angle(truth.yaw + w_true * dt_imu);

            // Biased 200 Hz IMU.
            ekf.update_imu(dt_imu, [0.0, 0.0, GRAVITY_MPS2], [0.0, 0.0, w_true + true_bias]);

            // Drifted 50 Hz wheel odometry (10% scale error).
            if (step + 1) % 4 == 0 {
                ekf.update_wheel_odom(0.02, v_true * 1.10, w_true * 1.05);
            }

            // 10 Hz NDT pose measurement with small noise.
            if (step + 1) % 20 == 0 {
                let meas = NdtAlignmentResult {
                    pose: truth,
                    score: 1.8,
                    correspondence_ratio: 0.90,
                    iterations: 4,
                    converged: true,
                    info_diag: [800.0, 800.0, 600.0, 400.0, 400.0, 1200.0],
                    info_offdiag: [0.0; 3],
                };
                assert!(ekf.update_ndt(&meas));
            }
        }

        let est = ekf.pose();
        let xy_err = ((est.x - truth.x).powi(2) + (est.y - truth.y).powi(2)).sqrt();
        let yaw_err_deg = normalize_angle(est.yaw - truth.yaw).abs().to_degrees();
        let bias_err = (ekf.gyro_z_bias() - true_bias).abs();
        eprintln!(
            "EKF: xy_err={:.4}m yaw_err={:.3}deg bias_est={:.4} (true={:.4}) conf={:.3}",
            xy_err,
            yaw_err_deg,
            ekf.gyro_z_bias(),
            true_bias,
            ekf.confidence()
        );
        assert!(xy_err < 0.04, "xy_err={}", xy_err);
        assert!(yaw_err_deg < 1.0, "yaw_err_deg={}", yaw_err_deg);
        assert!(bias_err < 0.012, "bias_err={}", bias_err);
        assert!(ekf.confidence() > 0.7);
    }

    #[test]
    fn ekf_rejects_outlier_ndt_via_mahalanobis_gate() {
        let mut ekf = EkfPoseEstimator::new(Pose3D::identity());
        let bad = NdtAlignmentResult {
            pose: Pose3D::from_xyz_rpy(5.0, -4.0, 0.0, 0.0, 0.0, 1.8),
            score: 0.9,
            correspondence_ratio: 0.8,
            iterations: 10,
            converged: true,
            info_diag: [500.0; 6],
            info_offdiag: [0.0; 3],
        };
        assert!(!ekf.update_ndt(&bad));
        assert!(ekf.pose().x.abs() < 1e-9);
        assert!(ekf.pose().y.abs() < 1e-9);
    }

    #[test]
    fn stationary_zupt_learns_gyro_bias_without_yaw_or_xy_drift() {
        let mut ekf = EkfPoseEstimator::new(Pose3D::from_xyz_rpy(0.1, -0.05, 0.0, 0.0, 0.0, 0.4));
        let start = ekf.pose();
        for _ in 0..120_000 {
            ekf.update_stationary_zupt(0.005, [0.0, 0.0, GRAVITY_MPS2], [0.0, 0.0, 0.02]);
        }
        let end = ekf.pose();
        let xy_drift = (end.x - start.x).hypot(end.y - start.y);
        let yaw_drift_deg = normalize_angle(end.yaw - start.yaw).abs().to_degrees();
        assert!(xy_drift < 0.001, "xy_drift={xy_drift}");
        assert!(yaw_drift_deg < 0.5, "yaw_drift_deg={yaw_drift_deg}");
        assert!(
            (ekf.gyro_z_bias() - 0.02).abs() < 0.002,
            "bias={}",
            ekf.gyro_z_bias()
        );
    }

    #[test]
    fn moving_turf_pitch_vibration_does_not_reject_planar_ndt() {
        let mut ekf = EkfPoseEstimator::new(Pose3D::identity());
        let mut x_true = 0.0;
        for step in 0..400u32 {
            let ripple = if (step / 20) % 2 == 0 { 0.6 } else { -0.6 };
            ekf.update_imu(0.005, [ripple, 0.0, GRAVITY_MPS2], [0.0, 0.0, 0.0]);
            x_true += 0.20 * 0.005;
            if (step + 1) % 4 == 0 {
                ekf.update_wheel_odom(0.02, 0.20, 0.0);
            }
            if (step + 1) % 20 == 0 {
                let meas = NdtAlignmentResult {
                    pose: Pose3D::from_xyz_rpy(x_true, 0.0, 0.0, 0.0, 0.0, 0.0),
                    score: 1.6,
                    correspondence_ratio: 0.85,
                    iterations: 4,
                    converged: true,
                    info_diag: [800.0, 800.0, 600.0, 400.0, 400.0, 1200.0],
                    info_offdiag: [0.0; 3],
                };
                assert!(
                    ekf.update_ndt(&meas),
                    "planar NDT rejected under turf pitch ripple at step {step}"
                );
            }
        }
        assert!(ekf.confidence() > 0.75, "conf={}", ekf.confidence());
    }

    #[test]
    fn anisotropic_corridor_ndt_locks_cross_track_without_pulling_along_corridor() {
        let mut ekf = EkfPoseEstimator::new(Pose3D::from_xyz_rpy(2.20, 0.0, 0.0, 0.0, 0.0, 0.0));
        // Parallel N-S hedge: strong X constraint (800), nearly blind Y constraint (4).
        let corridor = NdtAlignmentResult {
            pose: Pose3D::from_xyz_rpy(2.05, 0.65, 0.0, 0.0, 0.0, 0.0),
            score: 1.4,
            correspondence_ratio: 0.85,
            iterations: 4,
            converged: true,
            info_diag: [800.0, 4.0, 400.0, 300.0, 300.0, 1000.0],
            info_offdiag: [0.0; 3],
        };
        assert!(ekf.update_ndt(&corridor));
        let p = ekf.pose();
        assert!((p.x - 2.05).abs() < 0.03, "x should snap toward 2.05, got {}", p.x);
        assert!(p.y.abs() < 0.02, "y must resist corridor drift, got {}", p.y);

        // Centered `[6, 6]` dock IR beam pulls lateral Y error back toward dock centerline.
        let mut ir_ekf = EkfPoseEstimator::new(Pose3D::from_xyz_rpy(1.80, 0.35, 0.0, 0.0, 0.0, 0.0));
        assert!(ir_ekf.update_dock_ir_centerline(0.0, 0.0, 0.0, 0.14));
        assert!(ir_ekf.pose().y < 0.20, "expected IR centerline pull, got {}", ir_ekf.pose().y);
    }

    #[test]
    fn non_holonomic_wheel_odom_suppresses_cross_axle_ndt_crabwalk() {
        let mut ekf = EkfPoseEstimator::new(Pose3D::identity());
        ekf.cov = [[0.0; 7]; 7];
        for i in 0..7 {
            ekf.cov[i][i] = 1e-4;
        }
        let mut x_est = 0.0;
        for step in 0..250u32 {
            ekf.update_imu(0.005, [0.0, 0.0, GRAVITY_MPS2], [0.0, 0.0, 0.0]);
            if (step + 1) % 4 == 0 {
                ekf.update_wheel_odom(0.02, 0.12, 0.0);
                x_est += 0.12 * 0.02;
            }
        }
        assert!(
            ekf.cov[1][1] < 0.25 * ekf.cov[0][0],
            "expected lateral variance << longitudinal variance: cov_xx={} cov_yy={}",
            ekf.cov[0][0],
            ekf.cov[1][1]
        );
        // Feed repeated sideways-biased NDT measurements while wheels run straight along X.
        for _ in 0..10 {
            let meas = NdtAlignmentResult {
                pose: Pose3D::from_xyz_rpy(x_est + 0.06, 0.25, 0.0, 0.0, 0.0, 0.0),
                score: 1.0,
                correspondence_ratio: 0.45,
                iterations: 6,
                converged: true,
                info_diag: [120.0, 120.0, 200.0, 200.0, 200.0, 400.0],
                info_offdiag: [0.0; 3],
            };
            let _ = ekf.update_ndt(&meas);
        }
        let p = ekf.pose();
        let dx = p.x - x_est;
        assert!(
            p.y.abs() < 0.10 && p.y.abs() < dx.abs() + 0.05,
            "expected non-holonomic resistance to crabwalk: dx={dx:.4} y={:.4}",
            p.y
        );
    }
}
