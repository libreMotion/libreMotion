use crate::math::{normalize_angle, so3_exp, solve_6x6, Mat3, Pose3D, Vec3};
use libremotion_map::PointCloud;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fs;
use std::hash::{BuildHasherDefault, Hasher};
use std::path::Path;

pub const DEFAULT_RESOLUTIONS: [f64; 4] = [4.0, 2.0, 1.0, 0.5];
pub const DEFAULT_MIN_POINTS: usize = 5;
pub const DEFAULT_MIN_EIGENVALUE: f64 = 0.01;
pub const DEFAULT_OUTLIER_RATIO: f64 = 0.55;

/// Fast non-cryptographic multiplicative hasher for integer voxel coordinates.
#[derive(Default)]
pub struct VoxelHasher(u64);

impl Hasher for VoxelHasher {
    #[inline]
    fn finish(&self) -> u64 {
        self.0
    }

    #[inline]
    fn write(&mut self, bytes: &[u8]) {
        let mut h = self.0;
        for &b in bytes {
            h = (h ^ b as u64).wrapping_mul(0x517cc1b727220a95);
        }
        self.0 = h;
    }

    #[inline]
    fn write_i32(&mut self, i: i32) {
        self.0 = (self.0 ^ (i as u32 as u64)).wrapping_mul(0x517cc1b727220a95);
    }
}

pub type VoxelHashMap<V> = HashMap<(i32, i32, i32), V, BuildHasherDefault<VoxelHasher>>;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NdtVoxel {
    pub mean: Vec3,
    pub cov: Mat3,
    pub inv_cov: Mat3,
    pub point_count: usize,
}

#[derive(Debug, Clone)]
pub struct NdtGrid {
    resolution: f64,
    inv_resolution: f64,
    voxels: VoxelHashMap<NdtVoxel>,
}

struct VoxelAccum {
    anchor: Vec3,
    count: usize,
    sum: Vec3,
    sum_outer: [[f64; 3]; 3],
}

impl VoxelAccum {
    fn new(p: Vec3) -> Self {
        Self {
            anchor: p,
            count: 1,
            sum: Vec3::zero(),
            sum_outer: [[0.0; 3]; 3],
        }
    }

    fn push(&mut self, p: Vec3) {
        let d = p.sub(self.anchor);
        self.count += 1;
        self.sum = self.sum.add(d);
        let a = [d.x, d.y, d.z];
        for r in 0..3 {
            for c in r..3 {
                self.sum_outer[r][c] += a[r] * a[c];
            }
        }
    }

    fn finalize(self, min_eig: f64) -> NdtVoxel {
        let n = self.count as f64;
        let d_mean = self.sum.scale(1.0 / n);
        let mean = self.anchor.add(d_mean);
        let dm = [d_mean.x, d_mean.y, d_mean.z];
        let denom = (self.count.saturating_sub(1)).max(1) as f64;
        let mut cov_raw = [[0.0; 3]; 3];
        for r in 0..3 {
            for c in r..3 {
                let val = (self.sum_outer[r][c] - n * dm[r] * dm[c]) / denom;
                cov_raw[r][c] = val;
                cov_raw[c][r] = val;
            }
        }
        let cov = Mat3(cov_raw).symmetrize();
        let (_, inv_cov) = cov.regularize_covariance(min_eig);
        NdtVoxel {
            mean,
            cov,
            inv_cov,
            point_count: self.count,
        }
    }
}

impl NdtGrid {
    pub fn new(resolution: f64) -> Self {
        let res = if resolution.is_finite() && resolution > 1e-3 {
            resolution
        } else {
            1.0
        };
        Self {
            resolution: res,
            inv_resolution: 1.0 / res,
            voxels: VoxelHashMap::default(),
        }
    }

    pub fn from_points(
        points: &[[f32; 3]],
        resolution: f64,
        min_points: usize,
        min_eig: f64,
    ) -> Self {
        let res = if resolution.is_finite() && resolution > 1e-3 {
            resolution
        } else {
            1.0
        };
        let inv_res = 1.0 / res;
        let mut accums: VoxelHashMap<VoxelAccum> = VoxelHashMap::default();

        for &raw in points {
            let p = Vec3::from_f32(raw);
            if !p.is_finite() {
                continue;
            }
            let key = voxel_key(p, inv_res);
            match accums.get_mut(&key) {
                Some(acc) => acc.push(p),
                None => {
                    accums.insert(key, VoxelAccum::new(p));
                }
            }
        }

        let mut voxels = VoxelHashMap::with_capacity_and_hasher(accums.len(), BuildHasherDefault::default());
        for (key, acc) in accums {
            if acc.count >= min_points {
                voxels.insert(key, acc.finalize(min_eig));
            }
        }

        Self {
            resolution: res,
            inv_resolution: inv_res,
            voxels,
        }
    }

    /// Decode a stock Mammotion `global_ndt_map_{1.0,2.0,4.0}` binary file.
    ///
    /// Verified layout across `global_ndt_map_4.0` (72,903 B, 95 cells, 511 voxels),
    /// `global_ndt_map_2.0` (248,194 B, 297 cells, 1,750 voxels), and
    /// `global_ndt_map_1.0` (601,477 B, 1,088 cells, 4,097 voxels), exact to EOF:
    /// - Cell header (52 bytes, little-endian):
    ///   - `cell_ix, cell_iy, cell_iz`: `[i32; 3]` (3x3x3 super-voxel coordinate)
    ///   - `min_xyz1`: `[f32; 4]` (corner of super-voxel, `w == 1.0`)
    ///   - `center_xyz1`: `[f32; 4]` (center of super-voxel, `w == 1.0`; `resolution = (cx - min_x) * 2 / 3`)
    ///   - `voxel_count`: `u64` (`0..=27`)
    /// - Followed by `voxel_count` sub-voxel records (133 bytes each, little-endian):
    ///   - `slot`: `u64` (`0..27`, `dx = slot % 3`, `dy = (slot / 3) % 3`, `dz = slot / 9`)
    ///   - `mean`: `[f32; 3]`
    ///   - `cov`: `[f32; 9]` (row-major 3x3 sample covariance, matches `global_map.pcd`)
    ///   - `cov_aux`: `[f32; 9]` (stock pre-scaled/regularized covariance)
    ///   - `inv_cov_aux`: `[f32; 9]` (inverse of `cov_aux`)
    ///   - `valid`: `u8` (observed `1`)
    ///   - `point_count`: `u32`
    ///
    /// `inv_cov` is recomputed from `cov` with `DEFAULT_MIN_EIGENVALUE` so scores match
    /// grids built directly via `MultiResNdtMap::from_point_cloud`.
    pub fn from_stock_ndt_file(path: &Path) -> Result<Self, String> {
        let bytes = fs::read(path)
            .map_err(|e| format!("failed to read {}: {}", path.display(), e))?;
        Self::parse_stock_ndt_bytes(&bytes)
    }

    pub fn parse_stock_ndt_bytes(bytes: &[u8]) -> Result<Self, String> {
        const CELL_HEADER_LEN: usize = 52;
        const VOXEL_RECORD_LEN: usize = 133;

        if bytes.is_empty() {
            return Err("empty stock NDT map file".to_string());
        }

        let mut offset = 0usize;
        let mut resolution: Option<f64> = None;
        let mut voxels = VoxelHashMap::default();

        while offset < bytes.len() {
            if offset + CELL_HEADER_LEN > bytes.len() {
                return Err(format!(
                    "truncated stock NDT cell header at offset {} of {}",
                    offset,
                    bytes.len()
                ));
            }
            let cix = read_i32_le(bytes, offset);
            let ciy = read_i32_le(bytes, offset + 4);
            let ciz = read_i32_le(bytes, offset + 8);
            let min_x = read_f32_le(bytes, offset + 12);
            let w0 = read_f32_le(bytes, offset + 24);
            let ctr_x = read_f32_le(bytes, offset + 28);
            let w1 = read_f32_le(bytes, offset + 40);
            let voxel_count = read_u64_le(bytes, offset + 44);
            offset += CELL_HEADER_LEN;

            if (w0 - 1.0).abs() > 1e-5 || (w1 - 1.0).abs() > 1e-5 {
                return Err(format!(
                    "invalid stock NDT homogeneous marker ({}, {}) near offset {}",
                    w0, w1, offset
                ));
            }
            if voxel_count > 27 {
                return Err(format!(
                    "invalid stock NDT voxel_count {} (> 27) near offset {}",
                    voxel_count, offset
                ));
            }

            let cell_res = ((ctr_x - min_x) as f64) * (2.0 / 3.0);
            if !cell_res.is_finite() || cell_res <= 1e-3 {
                return Err(format!("invalid stock NDT resolution {}", cell_res));
            }
            match resolution {
                None => resolution = Some(cell_res),
                Some(r) if (r - cell_res).abs() > 1e-3 => {
                    return Err(format!(
                        "inconsistent stock NDT resolution: {} vs {}",
                        r, cell_res
                    ));
                }
                _ => {}
            }

            let needed = (voxel_count as usize)
                .checked_mul(VOXEL_RECORD_LEN)
                .ok_or_else(|| "stock NDT size overflow".to_string())?;
            if offset + needed > bytes.len() {
                return Err(format!(
                    "truncated stock NDT sub-voxels at offset {}: need {}, have {}",
                    offset,
                    needed,
                    bytes.len() - offset
                ));
            }

            for _ in 0..voxel_count {
                let slot = read_u64_le(bytes, offset);
                if slot >= 27 {
                    return Err(format!(
                        "invalid stock NDT sub-voxel slot {} at offset {}",
                        slot, offset
                    ));
                }
                let mx = read_f32_le(bytes, offset + 8) as f64;
                let my = read_f32_le(bytes, offset + 12) as f64;
                let mz = read_f32_le(bytes, offset + 16) as f64;
                let mut cov_flat = [0.0f64; 9];
                for i in 0..9 {
                    cov_flat[i] = read_f32_le(bytes, offset + 20 + i * 4) as f64;
                }
                let valid = bytes[offset + 128];
                let point_count = read_u32_le(bytes, offset + 129) as usize;
                offset += VOXEL_RECORD_LEN;

                let mean = Vec3::new(mx, my, mz);
                let cov = Mat3::from_flat_row_major(cov_flat).symmetrize();
                if valid == 0 || !mean.is_finite() || !cov.is_finite() {
                    continue;
                }
                let (_, inv_cov) = cov.regularize_covariance(DEFAULT_MIN_EIGENVALUE);
                let dx = (slot % 3) as i32;
                let dy = ((slot / 3) % 3) as i32;
                let dz = (slot / 9) as i32;
                let key = (cix * 3 + dx, ciy * 3 + dy, ciz * 3 + dz);
                voxels.insert(
                    key,
                    NdtVoxel {
                        mean,
                        cov,
                        inv_cov,
                        point_count,
                    },
                );
            }
        }

        let res = resolution.unwrap_or(1.0);
        Ok(Self {
            resolution: res,
            inv_resolution: 1.0 / res,
            voxels,
        })
    }

    #[inline]
    pub fn resolution(&self) -> f64 {
        self.resolution
    }

    #[inline]
    pub fn len(&self) -> usize {
        self.voxels.len()
    }

    #[inline]
    pub fn is_empty(&self) -> bool {
        self.voxels.is_empty()
    }

    #[inline]
    pub fn get(&self, key: &(i32, i32, i32)) -> Option<&NdtVoxel> {
        self.voxels.get(key)
    }

    #[inline]
    pub fn key_for(&self, p: Vec3) -> (i32, i32, i32) {
        voxel_key(p, self.inv_resolution)
    }

    pub fn total_points(&self) -> usize {
        self.voxels.values().map(|v| v.point_count).sum()
    }

    pub fn voxels(&self) -> &VoxelHashMap<NdtVoxel> {
        &self.voxels
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NdtAlignOptions {
    pub outlier_ratio: f64,
    pub max_iterations_per_level: usize,
    pub max_step_translation_m: f64,
    pub max_step_rotation_rad: f64,
    pub convergence_translation_m: f64,
    pub convergence_rotation_rad: f64,
    pub min_correspondence_ratio: f32,
    /// Optional XY translation bound relative to `initial_guess` (meters).
    pub max_translation_drift_m: Option<f64>,
    /// Optional lateral (cross-axle) drift bound perpendicular to `initial_guess.yaw` (meters).
    #[serde(default)]
    pub max_lateral_drift_m: Option<f64>,
    /// Optional upper bound on voxel grid resolution (meters) so tracking skips coarse pull.
    pub max_grid_resolution_m: Option<f64>,
    /// Optional Z translation bound relative to `initial_guess` (meters).
    pub max_z_drift_m: Option<f64>,
}

impl Default for NdtAlignOptions {
    fn default() -> Self {
        Self {
            outlier_ratio: DEFAULT_OUTLIER_RATIO,
            max_iterations_per_level: 25,
            max_step_translation_m: 0.8,
            max_step_rotation_rad: 0.25,
            convergence_translation_m: 5e-4,
            convergence_rotation_rad: 3e-4,
            min_correspondence_ratio: 0.20,
            max_translation_drift_m: None,
            max_lateral_drift_m: None,
            max_grid_resolution_m: None,
            max_z_drift_m: None,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct NdtAlignmentResult {
    pub pose: Pose3D,
    pub score: f64,
    pub correspondence_ratio: f32,
    pub iterations: usize,
    pub converged: bool,
    pub info_diag: [f64; 6],
    /// Off-diagonal translational Hessian terms `[H_xy, H_xz, H_yz]` for anisotropic corridor gating.
    #[serde(default)]
    pub info_offdiag: [f64; 3],
}

#[derive(Debug, Clone)]
pub struct MultiResNdtMap {
    /// Stored coarse-to-fine (descending voxel resolution).
    grids: Vec<NdtGrid>,
}

impl MultiResNdtMap {
    pub fn from_point_cloud(cloud: &PointCloud) -> Self {
        Self::from_points(&cloud.points)
    }

    pub fn from_points(points: &[[f32; 3]]) -> Self {
        let grids = DEFAULT_RESOLUTIONS
            .iter()
            .map(|&res| NdtGrid::from_points(points, res, DEFAULT_MIN_POINTS, DEFAULT_MIN_EIGENVALUE))
            .collect();
        Self { grids }
    }

    pub fn from_grids(mut grids: Vec<NdtGrid>) -> Self {
        grids.sort_by(|a, b| {
            b.resolution
                .partial_cmp(&a.resolution)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        Self { grids }
    }

    pub fn grids(&self) -> &[NdtGrid] {
        &self.grids
    }

    pub fn align_scan(&self, body_scan: &[[f32; 3]], initial_guess: Pose3D) -> NdtAlignmentResult {
        self.align_scan_with_options(body_scan, initial_guess, &NdtAlignOptions::default())
    }

    /// Fine-grid online tracking alignment matching stock `base/frontend.yaml` (`p2d_ndt` at 1.0 m).
    /// Skips coarse 4.0 m / 2.0 m voxels and bounds Z drift so flat lawn scans never pull pose sideways.
    pub fn align_scan_tracking(
        &self,
        body_scan: &[[f32; 3]],
        initial_guess: Pose3D,
    ) -> NdtAlignmentResult {
        let opts = NdtAlignOptions {
            max_grid_resolution_m: Some(1.25),
            max_iterations_per_level: 10,
            max_step_translation_m: 0.08,
            max_step_rotation_rad: 0.06,
            max_translation_drift_m: Some(0.10),
            max_lateral_drift_m: Some(0.035),
            max_z_drift_m: Some(0.05),
            ..NdtAlignOptions::default()
        };
        self.align_scan_with_options(body_scan, initial_guess, &opts)
    }

    /// Score only elevated 3D structure (walls, hedges, trees with `body_z >= min_body_z`)
    /// to disambiguate yaw on flat lawn scans where ground points dominate correspondence ratio.
    pub fn score_elevated_structure(
        &self,
        body_scan: &[[f32; 3]],
        pose: Pose3D,
        min_body_z: f32,
    ) -> (f64, usize) {
        if self.grids.is_empty() || !pose.is_finite() {
            return (0.0, 0);
        }
        let elevated: Vec<[f32; 3]> = body_scan
            .iter()
            .copied()
            .filter(|p| {
                p[0].is_finite() && p[1].is_finite() && p[2].is_finite() && p[2] >= min_body_z
            })
            .collect();
        if elevated.len() < 20 {
            return (0.0, 0);
        }
        let downsampled = voxel_downsample(&elevated, 0.35, 360);
        if downsampled.len() < 20 {
            return (0.0, downsampled.len());
        }
        let rot = pose.rotation_matrix();
        let t = pose.translation();
        let mut weighted_score = 0.0;
        for grid in &self.grids {
            if grid.is_empty() {
                continue;
            }
            let res = grid.resolution();
            let weight = if (res - 1.0).abs() < 0.15 {
                1.0
            } else if res <= 2.05 {
                0.5
            } else {
                continue;
            };
            let (d1, d2) = magnusson_params(DEFAULT_OUTLIER_RATIO, res);
            weighted_score += weight
                * evaluate_score_only(grid, &downsampled, &rot, t, d1, d2, res >= 4.0);
        }
        (weighted_score, downsampled.len())
    }

    pub fn align_scan_with_options(
        &self,
        body_scan: &[[f32; 3]],
        initial_guess: Pose3D,
        opts: &NdtAlignOptions,
    ) -> NdtAlignmentResult {
        if body_scan.is_empty() || self.grids.is_empty() || !initial_guess.is_finite() {
            return NdtAlignmentResult {
                pose: initial_guess,
                score: 0.0,
                correspondence_ratio: 0.0,
                iterations: 0,
                converged: false,
                info_diag: [0.0; 6],
                info_offdiag: [0.0; 3],
            };
        }

        let anchor = initial_guess.translation();
        let mut current = initial_guess;
        let mut total_iters = 0usize;
        let mut report_score = 0.0;
        let mut report_corr = 0.0f32;
        let mut report_info = [0.0; 6];
        let mut report_info_offdiag = [0.0; 3];
        let mut any_level_converged = false;
        let mut last_level_converged = false;
        let mut had_dense_level = false;

        let num_levels = self.grids.len();
        for (level_idx, grid) in self.grids.iter().enumerate() {
            if grid.is_empty() {
                continue;
            }
            let res = grid.resolution();
            if let Some(max_res) = opts.max_grid_resolution_m {
                if res > max_res + 1e-6 && level_idx + 1 < num_levels {
                    continue;
                }
            }
            // 27-neighbor search at coarsest scale (res >= 4.0 m); 7-neighbor (self + 6) at finer scales.
            let use_27 = res >= 4.0;
            // Adaptive scan downsampling keeps registration fast while uniformly covering the scan.
            let ds_voxel = (res * 0.50).clamp(0.25, 1.25);
            let max_pts = match level_idx {
                0 => 220,
                1 => 320,
                _ => 640,
            };
            let downsampled = voxel_downsample(body_scan, ds_voxel, max_pts);
            if downsampled.is_empty() {
                continue;
            }

            let (d1, d2) = magnusson_params(opts.outlier_ratio, res);
            let trans_tol = if res <= 1.0 || level_idx + 1 == num_levels {
                opts.convergence_translation_m
            } else {
                (res * 0.01).max(opts.convergence_translation_m)
            };
            let rot_tol = if res <= 1.0 || level_idx + 1 == num_levels {
                opts.convergence_rotation_rad
            } else {
                0.004
            };
            let max_trans = (res * 0.45).min(opts.max_step_translation_m).max(0.01);
            let max_rot = opts.max_step_rotation_rad.clamp(0.05, 0.5);
            let max_iters = if res >= 2.0 {
                opts.max_iterations_per_level.min(12)
            } else {
                opts.max_iterations_per_level.min(20)
            };

            let mut rot = current.rotation_matrix();
            let mut t = current.translation();
            let mut lambda = 1e-2;
            let mut level_converged = false;

            let mut eval = evaluate_ndt(grid, &downsampled, &rot, t, d1, d2, use_27, true);
            // Do not let an overly sparse finer level (e.g. 0.5m on a pre-downsampled map)
            // drag a well-constrained coarser alignment off its optimum.
            if had_dense_level
                && (eval.matched_points < 12
                    || eval.correspondence_ratio < opts.min_correspondence_ratio)
            {
                continue;
            }

            for _ in 0..max_iters {
                total_iters += 1;
                if eval.matched_points < 3 {
                    break;
                }

                // Try solving LM-damped normal equations with adaptive damping.
                let mut accepted = false;
                let mut step_trans_norm = 0.0;
                let mut step_rot_norm = 0.0;

                for _ in 0..5 {
                    let mut h = eval.hessian;
                    for i in 0..6 {
                        let scale = h[i][i].abs().max(1.0);
                        h[i][i] += lambda * scale;
                    }
                    let neg_g = [
                        -eval.gradient[0],
                        -eval.gradient[1],
                        -eval.gradient[2],
                        -eval.gradient[3],
                        -eval.gradient[4],
                        -eval.gradient[5],
                    ];
                    let Some(mut delta) = solve_6x6(&h, &neg_g) else {
                        lambda *= 10.0;
                        continue;
                    };

                    // Clamp step norm while preserving direction.
                    let dt_norm =
                        (delta[0] * delta[0] + delta[1] * delta[1] + delta[2] * delta[2]).sqrt();
                    let dw_norm =
                        (delta[3] * delta[3] + delta[4] * delta[4] + delta[5] * delta[5]).sqrt();
                    let s_t = if dt_norm > max_trans {
                        max_trans / dt_norm
                    } else {
                        1.0
                    };
                    let s_r = if dw_norm > max_rot {
                        max_rot / dw_norm
                    } else {
                        1.0
                    };
                    let s = s_t.min(s_r);
                    for d in &mut delta {
                        *d *= s;
                    }

                    let dt = Vec3::new(delta[0], delta[1], delta[2]);
                    let dw = Vec3::new(delta[3], delta[4], delta[5]);
                    step_trans_norm = dt.norm();
                    step_rot_norm = dw.norm();

                    if step_trans_norm < trans_tol && step_rot_norm < rot_tol {
                        level_converged = true;
                        accepted = true;
                        break;
                    }

                    let cand_rot = so3_exp(dw).mul_mat(&rot);
                    let mut cand_t = t.add(dt);
                    if let Some(max_drift) = opts.max_translation_drift_m {
                        let dx = cand_t.x - anchor.x;
                        let dy = cand_t.y - anchor.y;
                        let xy_norm = dx.hypot(dy);
                        if xy_norm > max_drift && xy_norm > 1e-9 {
                            let scale = max_drift / xy_norm;
                            cand_t.x = anchor.x + dx * scale;
                            cand_t.y = anchor.y + dy * scale;
                        }
                    }
                    if let Some(max_lat) = opts.max_lateral_drift_m {
                        let (sy0, cy0) = initial_guess.yaw.sin_cos();
                        let dx = cand_t.x - anchor.x;
                        let dy = cand_t.y - anchor.y;
                        let lon = dx * cy0 + dy * sy0;
                        let lat = (-dx * sy0 + dy * cy0).clamp(-max_lat, max_lat);
                        cand_t.x = anchor.x + lon * cy0 - lat * sy0;
                        cand_t.y = anchor.y + lon * sy0 + lat * cy0;
                    }
                    if let Some(max_z) = opts.max_z_drift_m {
                        cand_t.z = cand_t.z.clamp(anchor.z - max_z, anchor.z + max_z);
                    }
                    let cand_score =
                        evaluate_score_only(grid, &downsampled, &cand_rot, cand_t, d1, d2, use_27);
                    if cand_score > eval.score + 1e-9 {
                        let score_gain = cand_score - eval.score;
                        step_trans_norm = cand_t.sub(t).norm();
                        rot = cand_rot;
                        t = cand_t;
                        eval = evaluate_ndt(grid, &downsampled, &rot, t, d1, d2, use_27, true);
                        lambda = (lambda * 0.3).max(1e-6);
                        accepted = true;
                        if score_gain < 1e-6 && step_trans_norm < 0.002 && step_rot_norm < 0.001 {
                            level_converged = true;
                        }
                        break;
                    } else {
                        lambda = (lambda * 4.0).min(1e6);
                    }
                }

                if level_converged || !accepted {
                    if !accepted && eval.matched_points >= 6 {
                        level_converged = true;
                    }
                    break;
                }
                if step_trans_norm < trans_tol && step_rot_norm < rot_tol {
                    level_converged = true;
                    break;
                }
            }

            current = Pose3D::from_rotation_and_translation(rot, t);
            // Update reported score/correspondence/info from any well-supported grid scale;
            // sparse sub-meter maps still polish the pose without masking healthy coarser overlap.
            if !had_dense_level || eval.correspondence_ratio >= opts.min_correspondence_ratio {
                report_score = eval.score;
                report_corr = eval.correspondence_ratio;
                report_info = eval.info_diag;
                report_info_offdiag = eval.info_offdiag;
                if eval.correspondence_ratio >= opts.min_correspondence_ratio {
                    had_dense_level = true;
                }
            }
            last_level_converged = level_converged;
            any_level_converged = any_level_converged || level_converged;
        }

        let converged =
            (last_level_converged || any_level_converged) && report_corr >= opts.min_correspondence_ratio;
        NdtAlignmentResult {
            pose: current,
            score: report_score,
            correspondence_ratio: report_corr,
            iterations: total_iters,
            converged,
            info_diag: report_info,
            info_offdiag: report_info_offdiag,
        }
    }
}

struct NdtEval {
    score: f64,
    correspondence_ratio: f32,
    matched_points: usize,
    gradient: [f64; 6],
    hessian: [[f64; 6]; 6],
    info_diag: [f64; 6],
    info_offdiag: [f64; 3],
}

const NEIGHBORS_7: [(i32, i32, i32); 7] = [
    (0, 0, 0),
    (1, 0, 0),
    (-1, 0, 0),
    (0, 1, 0),
    (0, -1, 0),
    (0, 0, 1),
    (0, 0, -1),
];

const NEIGHBORS_27: [(i32, i32, i32); 27] = [
    (0, 0, 0),
    (-1, -1, -1),
    (-1, -1, 0),
    (-1, -1, 1),
    (-1, 0, -1),
    (-1, 0, 0),
    (-1, 0, 1),
    (-1, 1, -1),
    (-1, 1, 0),
    (-1, 1, 1),
    (0, -1, -1),
    (0, -1, 0),
    (0, -1, 1),
    (0, 0, -1),
    (0, 0, 1),
    (0, 1, -1),
    (0, 1, 0),
    (0, 1, 1),
    (1, -1, -1),
    (1, -1, 0),
    (1, -1, 1),
    (1, 0, -1),
    (1, 0, 0),
    (1, 0, 1),
    (1, 1, -1),
    (1, 1, 0),
    (1, 1, 1),
];

#[inline]
fn magnusson_params(outlier_ratio: f64, res: f64) -> (f64, f64) {
    let or = outlier_ratio.clamp(0.05, 0.95);
    let c1 = 10.0 * (1.0 - or);
    let c2 = or / (res * res * res).max(1e-6);
    let d3 = -c2.ln();
    let d1 = -(c1 + c2).ln() - d3;
    let num = -(c1 * (-0.5f64).exp() + c2).ln() - d3;
    let ratio = (num / d1).clamp(1e-6, 0.999_999);
    let d2 = -2.0 * ratio.ln();
    (d1, d2)
}

#[inline]
fn accumulate_voxel_term(
    voxel: &NdtVoxel,
    r_w: Vec3,
    t: Vec3,
    d1: f64,
    d2: f64,
    max_mahal: f64,
    grad: &mut [f64; 6],
    hess: &mut [[f64; 6]; 6],
) -> Option<f64> {
    let q = r_w.add(t).sub(voxel.mean);
    let s_inv = &voxel.inv_cov;
    let s_q = s_inv.mul_vec(q);
    let m = q.dot(s_q);
    if !m.is_finite() || m > max_mahal {
        return None;
    }

    let e = (-0.5 * d2 * m).exp();
    let score = (-d1) * e;
    let w = (-d1 * d2) * e;

    // Decoupled left-perturbation Jacobian: J = [I_3 | -skew(r_w)].
    // Gradient: g += w * J^T * s_q.
    let g_rot = r_w.cross(s_q);
    grad[0] += w * s_q.x;
    grad[1] += w * s_q.y;
    grad[2] += w * s_q.z;
    grad[3] += w * g_rot.x;
    grad[4] += w * g_rot.y;
    grad[5] += w * g_rot.z;

    // Gauss-Newton Hessian: H += w * J^T * S^-1 * J (symmetric PSD), expanded inline.
    // B = -skew(r_w) = [[0, rz, -ry], [-rz, 0, rx], [ry, -rx, 0]].
    let sm = &s_inv.0;
    let rx = r_w.x;
    let ry = r_w.y;
    let rz = r_w.z;

    // SR = S^-1 * (-skew(r_w)).
    let sr00 = -sm[0][1] * rz + sm[0][2] * ry;
    let sr01 = sm[0][0] * rz - sm[0][2] * rx;
    let sr02 = -sm[0][0] * ry + sm[0][1] * rx;
    let sr10 = -sm[1][1] * rz + sm[1][2] * ry;
    let sr11 = sm[1][0] * rz - sm[1][2] * rx;
    let sr12 = -sm[1][0] * ry + sm[1][1] * rx;
    let sr20 = -sm[2][1] * rz + sm[2][2] * ry;
    let sr21 = sm[2][0] * rz - sm[2][2] * rx;
    let sr22 = -sm[2][0] * ry + sm[2][1] * rx;

    // Top-left 3x3: w * S^-1.
    hess[0][0] += w * sm[0][0];
    hess[0][1] += w * sm[0][1];
    hess[0][2] += w * sm[0][2];
    hess[1][1] += w * sm[1][1];
    hess[1][2] += w * sm[1][2];
    hess[2][2] += w * sm[2][2];

    // Top-right 3x3: w * SR.
    hess[0][3] += w * sr00;
    hess[0][4] += w * sr01;
    hess[0][5] += w * sr02;
    hess[1][3] += w * sr10;
    hess[1][4] += w * sr11;
    hess[1][5] += w * sr12;
    hess[2][3] += w * sr20;
    hess[2][4] += w * sr21;
    hess[2][5] += w * sr22;

    // Bottom-right 3x3: w * skew(r_w) * SR (symmetric).
    hess[3][3] += w * (-rz * sr10 + ry * sr20);
    hess[3][4] += w * (-rz * sr11 + ry * sr21);
    hess[3][5] += w * (-rz * sr12 + ry * sr22);
    hess[4][4] += w * (rz * sr01 - rx * sr21);
    hess[4][5] += w * (rz * sr02 - rx * sr22);
    hess[5][5] += w * (-ry * sr02 + rx * sr12);

    Some(score)
}

fn evaluate_ndt(
    grid: &NdtGrid,
    scan: &[Vec3],
    rot: &Mat3,
    t: Vec3,
    d1: f64,
    d2: f64,
    use_27: bool,
    with_derivatives: bool,
) -> NdtEval {
    let neighbors: &[(i32, i32, i32)] = if use_27 { &NEIGHBORS_27 } else { &NEIGHBORS_7 };
    let max_mahal = (16.0 / d2.max(0.05)).max(12.0);
    let inv_res = grid.inv_resolution;
    let mut grad = [0.0f64; 6];
    let mut hess = [[0.0f64; 6]; 6];
    let mut total_score = 0.0f64;
    let mut matched = 0usize;

    // At fine scales (res <= 1.0 m, 7-neighbor), pick the minimum-Mahalanobis voxel
    // per point to eliminate cross-voxel mean-pull bias; at coarse scales sum all occupied neighbors.
    let best_single = !use_27 && grid.resolution() <= 1.0;

    for &p_body in scan {
        let r_w = rot.mul_vec(p_body);
        let p_w = r_w.add(t);
        let (kx, ky, kz) = voxel_key(p_w, inv_res);

        if best_single {
            let mut best_voxel: Option<&NdtVoxel> = None;
            let mut best_m = max_mahal;
            for &(dx, dy, dz) in neighbors {
                if let Some(voxel) = grid.voxels.get(&(kx + dx, ky + dy, kz + dz)) {
                    let q = p_w.sub(voxel.mean);
                    let m = q.dot(voxel.inv_cov.mul_vec(q));
                    if m.is_finite() && m <= best_m {
                        best_m = m;
                        best_voxel = Some(voxel);
                    }
                }
            }
            if let Some(voxel) = best_voxel {
                if with_derivatives {
                    if let Some(s) =
                        accumulate_voxel_term(voxel, r_w, t, d1, d2, max_mahal, &mut grad, &mut hess)
                    {
                        total_score += s;
                        matched += 1;
                    }
                } else {
                    total_score += (-d1) * (-0.5 * d2 * best_m).exp();
                    matched += 1;
                }
            }
            continue;
        }

        let mut hit_any = false;
        for &(dx, dy, dz) in neighbors {
            if let Some(voxel) = grid.voxels.get(&(kx + dx, ky + dy, kz + dz)) {
                if with_derivatives {
                    if let Some(s) =
                        accumulate_voxel_term(voxel, r_w, t, d1, d2, max_mahal, &mut grad, &mut hess)
                    {
                        total_score += s;
                        hit_any = true;
                    }
                } else {
                    let q = p_w.sub(voxel.mean);
                    let m = q.dot(voxel.inv_cov.mul_vec(q));
                    if m.is_finite() && m <= max_mahal {
                        total_score += (-d1) * (-0.5 * d2 * m).exp();
                        hit_any = true;
                    }
                }
            }
        }
        if hit_any {
            matched += 1;
        }
    }

    // Mirror upper triangle once after accumulating all point terms.
    for r in 0..6 {
        for c in (r + 1)..6 {
            hess[c][r] = hess[r][c];
        }
    }

    let n = scan.len().max(1) as f64;
    let info_diag = [
        hess[0][0], hess[1][1], hess[2][2], hess[3][3], hess[4][4], hess[5][5],
    ];
    let info_offdiag = [hess[0][1], hess[0][2], hess[1][2]];
    NdtEval {
        score: total_score / n,
        correspondence_ratio: (matched as f64 / n) as f32,
        matched_points: matched,
        gradient: grad,
        hessian: hess,
        info_diag,
        info_offdiag,
    }
}

fn evaluate_score_only(
    grid: &NdtGrid,
    scan: &[Vec3],
    rot: &Mat3,
    t: Vec3,
    d1: f64,
    d2: f64,
    use_27: bool,
) -> f64 {
    let neighbors: &[(i32, i32, i32)] = if use_27 { &NEIGHBORS_27 } else { &NEIGHBORS_7 };
    let max_mahal = (16.0 / d2.max(0.05)).max(12.0);
    let inv_res = grid.inv_resolution;
    let best_single = !use_27 && grid.resolution() <= 1.0;
    let mut total_score = 0.0f64;

    for &p_body in scan {
        let p_w = rot.mul_vec(p_body).add(t);
        let (kx, ky, kz) = voxel_key(p_w, inv_res);
        if best_single {
            let mut best_m = max_mahal;
            let mut found = false;
            for &(dx, dy, dz) in neighbors {
                if let Some(voxel) = grid.voxels.get(&(kx + dx, ky + dy, kz + dz)) {
                    let q = p_w.sub(voxel.mean);
                    let m = q.dot(voxel.inv_cov.mul_vec(q));
                    if m.is_finite() && m <= best_m {
                        best_m = m;
                        found = true;
                    }
                }
            }
            if found {
                total_score += (-d1) * (-0.5 * d2 * best_m).exp();
            }
            continue;
        }
        for &(dx, dy, dz) in neighbors {
            if let Some(voxel) = grid.voxels.get(&(kx + dx, ky + dy, kz + dz)) {
                let q = p_w.sub(voxel.mean);
                let m = q.dot(voxel.inv_cov.mul_vec(q));
                if m.is_finite() && m <= max_mahal {
                    total_score += (-d1) * (-0.5 * d2 * m).exp();
                }
            }
        }
    }
    total_score / scan.len().max(1) as f64
}

fn voxel_downsample(points: &[[f32; 3]], voxel_size: f64, max_points: usize) -> Vec<Vec3> {
    if points.is_empty() || max_points == 0 {
        return Vec::new();
    }
    let inv = 1.0 / voxel_size.max(0.05);
    let mut bins: VoxelHashMap<(Vec3, usize)> = VoxelHashMap::default();
    for &raw in points {
        let p = Vec3::from_f32(raw);
        if !p.is_finite() {
            continue;
        }
        let key = voxel_key(p, inv);
        match bins.get_mut(&key) {
            Some((sum, cnt)) => {
                *sum = sum.add(p);
                *cnt += 1;
            }
            None => {
                bins.insert(key, (p, 1));
            }
        }
    }
    let mut out: Vec<Vec3> = bins
        .into_values()
        .map(|(sum, cnt)| sum.scale(1.0 / cnt as f64))
        .collect();

    if out.len() > max_points {
        // Deterministic stride selection so alignment stays repeatable.
        let mut selected = Vec::with_capacity(max_points);
        let step = out.len() as f64 / max_points as f64;
        for i in 0..max_points {
            let idx = ((i as f64) * step).floor() as usize;
            selected.push(out[idx.min(out.len() - 1)]);
        }
        out = selected;
    }
    out
}

#[inline]
fn voxel_key(p: Vec3, inv_res: f64) -> (i32, i32, i32) {
    (
        (p.x * inv_res).floor() as i32,
        (p.y * inv_res).floor() as i32,
        (p.z * inv_res).floor() as i32,
    )
}

#[inline]
fn read_i32_le(b: &[u8], off: usize) -> i32 {
    i32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}

#[inline]
fn read_u32_le(b: &[u8], off: usize) -> u32 {
    u32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}

#[inline]
fn read_u64_le(b: &[u8], off: usize) -> u64 {
    u64::from_le_bytes([
        b[off],
        b[off + 1],
        b[off + 2],
        b[off + 3],
        b[off + 4],
        b[off + 5],
        b[off + 6],
        b[off + 7],
    ])
}

#[inline]
fn read_f32_le(b: &[u8], off: usize) -> f32 {
    f32::from_le_bytes([b[off], b[off + 1], b[off + 2], b[off + 3]])
}

/// Helper for tests and diagnostics: extract a local body-frame scan within `radius_m`
/// around `world_pose`.
pub fn extract_local_body_scan(
    cloud: &PointCloud,
    world_pose: Pose3D,
    radius_m: f64,
) -> Vec<[f32; 3]> {
    let inv = world_pose.inverse();
    let r2 = radius_m * radius_m;
    let mut out = Vec::new();
    for &p in &cloud.points {
        let wp = Vec3::from_f32(p);
        let dx = wp.x - world_pose.x;
        let dy = wp.y - world_pose.y;
        let dz = wp.z - world_pose.z;
        if dx * dx + dy * dy + dz * dz <= r2 {
            out.push(inv.transform_point(wp).to_f32());
        }
    }
    out
}

/// Compute wrapped yaw error between two poses in radians.
#[inline]
pub fn yaw_error_rad(estimated: &Pose3D, truth: &Pose3D) -> f64 {
    normalize_angle(estimated.yaw - truth.yaw).abs()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::PathBuf;
    use std::time::Instant;

    fn backup_map_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../firmware/stock/2.3.30.39/garden-backup/usr/colmap_data/host/map")
    }

    #[test]
    fn decode_stock_ndt_maps() {
        let dir = backup_map_dir();
        let expected = [
            ("global_ndt_map_4.0", 4.0, 511usize, 54_614usize),
            ("global_ndt_map_2.0", 2.0, 1_750usize, 53_157usize),
            ("global_ndt_map_1.0", 1.0, 4_097usize, 41_843usize),
        ];
        for (name, res, voxels, pts) in expected {
            let path = dir.join(name);
            let grid = NdtGrid::from_stock_ndt_file(&path)
                .unwrap_or_else(|e| panic!("failed to decode {}: {}", name, e));
            assert!((grid.resolution() - res).abs() < 1e-6, "{name} res mismatch");
            assert_eq!(grid.len(), voxels, "{name} voxel count mismatch");
            assert_eq!(grid.total_points(), pts, "{name} point count mismatch");
            for v in grid.voxels().values() {
                assert!(v.mean.is_finite());
                assert!(v.cov.is_finite());
                assert!(v.inv_cov.is_finite());
            }
        }
    }

    #[test]
    fn real_garden_multires_ndt_convergence() {
        let pcd_path = backup_map_dir().join("global_map.pcd");
        let mut cloud = PointCloud::from_file(&pcd_path).expect("load global_map.pcd");
        cloud.transform_mn260_w_imu_to_w_body();
        assert_eq!(cloud.points.len(), 54_922);

        let ndt = MultiResNdtMap::from_point_cloud(&cloud);
        assert_eq!(ndt.grids().len(), 4);

        let poses = [
            Pose3D::from_xyz_rpy(0.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            Pose3D::from_xyz_rpy(-2.5, -8.0, 0.0, 0.0, 0.0, 0.9),
            Pose3D::from_xyz_rpy(-5.0, -14.0, 0.0, 0.0, 0.0, -1.6),
        ];

        for (idx, gt) in poses.iter().enumerate() {
            let scan = extract_local_body_scan(&cloud, *gt, 18.0);
            assert!(scan.len() > 1000, "pose {idx} scan too small: {}", scan.len());

            let guess = Pose3D::from_xyz_rpy(
                gt.x + 0.45,
                gt.y - 0.35,
                gt.z,
                gt.roll,
                gt.pitch,
                gt.yaw + 18.0_f64.to_radians(),
            );
            let t0 = Instant::now();
            let res = ndt.align_scan(&scan, guess);
            let elapsed = t0.elapsed();

            let xy_err = ((res.pose.x - gt.x).powi(2) + (res.pose.y - gt.y).powi(2)).sqrt();
            let yaw_err_deg = yaw_error_rad(&res.pose, gt).to_degrees();
            eprintln!(
                "NDT pose[{idx}]: converged={} iters={} corr={:.3} score={:.3} xy_err={:.4}m yaw_err={:.3}deg time={:?}",
                res.converged, res.iterations, res.correspondence_ratio, res.score, xy_err, yaw_err_deg, elapsed
            );

            assert!(res.converged, "pose {idx} did not converge");
            assert!(
                xy_err < 0.03,
                "pose {idx} xy_err={:.4}m exceeds 0.03m",
                xy_err
            );
            assert!(
                yaw_err_deg < 0.5,
                "pose {idx} yaw_err={:.3}deg exceeds 0.5deg",
                yaw_err_deg
            );
        }
    }

    #[test]
    fn tracking_ndt_skips_coarse_4m_pull_and_bounds_z() {
        let pcd_path = backup_map_dir().join("global_map.pcd");
        let mut cloud = PointCloud::from_file(&pcd_path).expect("load global_map.pcd");
        cloud.transform_mn260_w_imu_to_w_body();
        let ndt = MultiResNdtMap::from_point_cloud(&cloud);

        let gt = Pose3D::from_xyz_rpy(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        let scan = extract_local_body_scan(&cloud, gt, 18.0);
        let guess = Pose3D::from_xyz_rpy(0.06, -0.05, 0.02, 0.0, 0.0, 2.0_f64.to_radians());
        let res = ndt.align_scan_tracking(&scan, guess);
        assert!(res.converged, "tracking NDT did not converge");
        assert!(
            (res.pose.z - guess.z).abs() <= 0.08 + 1e-6,
            "z drift exceeded bound: {} -> {}",
            guess.z,
            res.pose.z
        );
        assert!(
            (res.pose.x - gt.x).hypot(res.pose.y - gt.y) < 0.05,
            "xy error too large: ({}, {})",
            res.pose.x,
            res.pose.y
        );
    }

    #[test]
    fn tracking_ndt_clamps_cross_axle_lateral_drift() {
        let mut pts = Vec::new();
        for ix in -10..=10 {
            for iz in 0..=4 {
                let x = ix as f32 * 0.25;
                let z = iz as f32 * 0.15;
                pts.push([x, 2.0, z]);
                pts.push([x, -2.0, z]);
            }
        }
        for iy in -8..=8 {
            for iz in 0..=4 {
                let y = iy as f32 * 0.25;
                let z = iz as f32 * 0.15;
                pts.push([2.5, y, z]);
                pts.push([-2.5, y, z]);
            }
        }
        let ndt = MultiResNdtMap::from_points(&pts);
        let yaw = 30.0_f64.to_radians();
        let (sy, cy) = yaw.sin_cos();
        let gt = Pose3D::from_xyz_rpy(0.0, 0.0, 0.0, 0.0, 0.0, yaw);
        let inv = gt.inverse();
        let scan: Vec<[f32; 3]> = pts
            .iter()
            .map(|p| inv.transform_point(Vec3::from_f32(*p)).to_f32())
            .collect();
        // Shift initial guess 0.12 m laterally (perpendicular to yaw=30 deg).
        let guess = Pose3D::from_xyz_rpy(-0.12 * sy, 0.12 * cy, 0.0, 0.0, 0.0, yaw);
        let opts = NdtAlignOptions {
            max_grid_resolution_m: Some(1.25),
            max_step_translation_m: 0.08,
            max_translation_drift_m: Some(0.15),
            max_lateral_drift_m: Some(0.035),
            max_z_drift_m: Some(0.05),
            ..NdtAlignOptions::default()
        };
        let res = ndt.align_scan_with_options(&scan, guess, &opts);
        let dx = res.pose.x - guess.x;
        let dy = res.pose.y - guess.y;
        let lat = -dx * sy + dy * cy;
        assert!(
            lat.abs() <= 0.0351,
            "lateral displacement {lat:.4} m exceeded 0.035 m clamp"
        );
    }
}
