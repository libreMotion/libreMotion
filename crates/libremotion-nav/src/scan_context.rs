use crate::math::{normalize_angle, Pose2D, Pose3D};
use crate::ndt::{MultiResNdtMap, NdtAlignOptions, NdtAlignmentResult};
use libremotion_map::PointCloud;
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::f64::consts::PI;

pub const SC_NUM_RINGS: usize = 20;
pub const SC_NUM_SECTORS: usize = 60;
pub const SC_MAX_RANGE_M: f64 = 20.0;
const SC_HEIGHT_OFFSET_M: f64 = 2.0;

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ScanContextDescriptor {
    /// Row-major `SC_NUM_RINGS x SC_NUM_SECTORS` max relative height bins (`0.0` = empty).
    pub matrix: Vec<f32>,
    /// Yaw-invariant per-ring mean height key for fast candidate prefiltering.
    pub ring_key: Vec<f32>,
}

impl ScanContextDescriptor {
    /// Build a polar ring-sector descriptor from body-frame points `[x, y, z]`.
    pub fn from_body_scan(points: &[[f32; 3]]) -> Self {
        let mut matrix = vec![0.0f32; SC_NUM_RINGS * SC_NUM_SECTORS];
        let ring_inv = SC_NUM_RINGS as f64 / SC_MAX_RANGE_M;
        let sector_inv = SC_NUM_SECTORS as f64 / (2.0 * PI);

        for &p in points {
            let x = p[0] as f64;
            let y = p[1] as f64;
            let z = p[2] as f64;
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                continue;
            }
            let r = (x * x + y * y).sqrt();
            if r < 0.05 || r >= SC_MAX_RANGE_M {
                continue;
            }
            let ring = ((r * ring_inv).floor() as usize).min(SC_NUM_RINGS - 1);
            let mut angle = y.atan2(x);
            if angle < 0.0 {
                angle += 2.0 * PI;
            }
            let sector = ((angle * sector_inv).floor() as usize).min(SC_NUM_SECTORS - 1);
            let h = (z + SC_HEIGHT_OFFSET_M).max(0.01) as f32;
            let idx = ring * SC_NUM_SECTORS + sector;
            if h > matrix[idx] {
                matrix[idx] = h;
            }
        }

        let ring_key = compute_ring_key(&matrix);
        Self { matrix, ring_key }
    }

    /// Compute yaw-invariant column-shifted cosine distance against `other`.
    /// Returns `(min_distance, shift)` where shifting `other`'s columns forward by `shift`
    /// aligns `other` into `self`'s azimuthal frame:
    /// `self_sector ≈ (other_sector + shift) % SC_NUM_SECTORS`.
    pub fn cosine_distance(&self, other: &Self) -> (f32, usize) {
        let mut self_norms = [0.0f32; SC_NUM_SECTORS];
        let mut other_norms = [0.0f32; SC_NUM_SECTORS];
        for s in 0..SC_NUM_SECTORS {
            let mut sn = 0.0f32;
            let mut on = 0.0f32;
            for r in 0..SC_NUM_RINGS {
                let sv = self.matrix[r * SC_NUM_SECTORS + s];
                let ov = other.matrix[r * SC_NUM_SECTORS + s];
                sn += sv * sv;
                on += ov * ov;
            }
            self_norms[s] = sn.sqrt();
            other_norms[s] = on.sqrt();
        }

        let mut best_dist = 1.0f32;
        let mut best_shift = 0usize;

        for shift in 0..SC_NUM_SECTORS {
            let mut sum_sim = 0.0f32;
            let mut valid_cols = 0u32;

            for s_other in 0..SC_NUM_SECTORS {
                let s_self = (s_other + shift) % SC_NUM_SECTORS;
                let na = self_norms[s_self];
                let nb = other_norms[s_other];
                if na < 1e-6 && nb < 1e-6 {
                    continue;
                }
                valid_cols += 1;
                if na < 1e-6 || nb < 1e-6 {
                    continue;
                }
                let mut dot = 0.0f32;
                for r in 0..SC_NUM_RINGS {
                    let row = r * SC_NUM_SECTORS;
                    dot += self.matrix[row + s_self] * other.matrix[row + s_other];
                }
                sum_sim += (dot / (na * nb)).clamp(0.0, 1.0);
            }

            let dist = if valid_cols > 0 {
                1.0 - sum_sim / valid_cols as f32
            } else {
                1.0
            };
            if dist < best_dist {
                best_dist = dist;
                best_shift = shift;
            }
        }

        (best_dist, best_shift)
    }

    pub fn ring_key_distance(&self, other: &Self) -> f32 {
        let mut acc = 0.0f32;
        for i in 0..SC_NUM_RINGS.min(self.ring_key.len()).min(other.ring_key.len()) {
            let d = self.ring_key[i] - other.ring_key[i];
            acc += d * d;
        }
        acc.sqrt()
    }
}

fn compute_ring_key(matrix: &[f32]) -> Vec<f32> {
    let mut rk = vec![0.0f32; SC_NUM_RINGS];
    for r in 0..SC_NUM_RINGS {
        let row = &matrix[r * SC_NUM_SECTORS..(r + 1) * SC_NUM_SECTORS];
        let sum: f32 = row.iter().copied().sum();
        rk[r] = sum / SC_NUM_SECTORS as f32;
    }
    rk
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ScanContextEntry {
    pub pose: Pose2D,
    pub ground_z: f64,
    pub descriptor: ScanContextDescriptor,
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct ScanContextMatch {
    pub pose: Pose2D,
    pub ground_z: f64,
    /// Estimated world yaw (`rad`) of the query body scan frame.
    pub estimated_yaw: f64,
    pub distance: f32,
}

#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ScanContextDb {
    entries: Vec<ScanContextEntry>,
}

impl ScanContextDb {
    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn entries(&self) -> &[ScanContextEntry] {
        &self.entries
    }

    /// Build a ScanContext database from `cloud` at the supplied `candidate_poses`.
    /// If `candidate_poses` is empty, poses are auto-generated across the cloud's
    /// occupied ground footprint.
    pub fn build_from_point_cloud(cloud: &PointCloud, candidate_poses: &[Pose2D]) -> Self {
        if cloud.points.is_empty() {
            return Self::default();
        }
        let cell_size = 4.0f64;
        let inv_cell = 1.0 / cell_size;
        let mut cells: HashMap<(i32, i32), Vec<[f32; 3]>> = HashMap::new();
        for &p in &cloud.points {
            if !p[0].is_finite() || !p[1].is_finite() || !p[2].is_finite() {
                continue;
            }
            let key = (
                (p[0] as f64 * inv_cell).floor() as i32,
                (p[1] as f64 * inv_cell).floor() as i32,
            );
            cells.entry(key).or_default().push(p);
        }

        let poses_with_z: Vec<(Pose2D, f64)> = if candidate_poses.is_empty() {
            generate_ground_poses(cloud, 4.0)
        } else {
            candidate_poses
                .iter()
                .map(|&pose| {
                    let gz = estimate_local_ground_z(&cells, inv_cell, pose.x, pose.y);
                    (pose, gz)
                })
                .collect()
        };

        let range_cells = (SC_MAX_RANGE_M * inv_cell).ceil() as i32;
        let r2 = SC_MAX_RANGE_M * SC_MAX_RANGE_M;
        let mut entries = Vec::with_capacity(poses_with_z.len());

        for (pose, ground_z) in poses_with_z {
            let (sy, cy) = pose.yaw.sin_cos();
            let cx_i = (pose.x * inv_cell).floor() as i32;
            let cy_i = (pose.y * inv_cell).floor() as i32;
            let mut local_pts = Vec::with_capacity(2048);

            for gx in (cx_i - range_cells)..=(cx_i + range_cells) {
                for gy in (cy_i - range_cells)..=(cy_i + range_cells) {
                    if let Some(bucket) = cells.get(&(gx, gy)) {
                        for &p in bucket {
                            let dx = p[0] as f64 - pose.x;
                            let dy = p[1] as f64 - pose.y;
                            if dx * dx + dy * dy <= r2 {
                                // World-to-body rotation by -pose.yaw.
                                let bx = cy * dx + sy * dy;
                                let by = -sy * dx + cy * dy;
                                let bz = p[2] as f64 - ground_z;
                                local_pts.push([bx as f32, by as f32, bz as f32]);
                            }
                        }
                    }
                }
            }

            if local_pts.len() >= 16 {
                let visible_pts = filter_occluded_points(&local_pts, 4.0);
                let desc_pts = if visible_pts.len() >= 16 {
                    visible_pts.as_slice()
                } else {
                    local_pts.as_slice()
                };
                let descriptor = ScanContextDescriptor::from_body_scan(desc_pts);
                entries.push(ScanContextEntry {
                    pose,
                    ground_z,
                    descriptor,
                });
            }
        }

        Self { entries }
    }

    /// Return the top `top_k` candidate poses ranked by column-shifted cosine distance.
    pub fn query(&self, body_scan: &[[f32; 3]], top_k: usize) -> Vec<ScanContextMatch> {
        if self.entries.is_empty() || body_scan.is_empty() || top_k == 0 {
            return Vec::new();
        }
        let query_desc = ScanContextDescriptor::from_body_scan(body_scan);

        // Stage 1: fast ring-key prefiltering.
        let mut rk_ranked: Vec<(usize, f32)> = self
            .entries
            .iter()
            .enumerate()
            .map(|(i, e)| (i, query_desc.ring_key_distance(&e.descriptor)))
            .collect();
        rk_ranked.sort_by(|a, b| a.1.partial_cmp(&b.1).unwrap_or(std::cmp::Ordering::Equal));

        let prefilter_k = (top_k.saturating_mul(6)).max(24).min(rk_ranked.len());
        let sector_rad = 2.0 * PI / SC_NUM_SECTORS as f64;
        let mut matches = Vec::with_capacity(prefilter_k);

        // Stage 2: exact column-shifted cosine distance.
        for &(entry_idx, _) in &rk_ranked[..prefilter_k] {
            let entry = &self.entries[entry_idx];
            let (dist, shift) = entry.descriptor.cosine_distance(&query_desc);
            let estimated_yaw = normalize_angle(entry.pose.yaw + shift as f64 * sector_rad);
            matches.push(ScanContextMatch {
                pose: entry.pose,
                ground_z: entry.ground_z,
                estimated_yaw,
                distance: dist,
            });
        }

        matches.sort_by(|a, b| {
            a.distance
                .partial_cmp(&b.distance)
                .unwrap_or(std::cmp::Ordering::Equal)
        });
        matches.truncate(top_k);
        matches
    }

    /// Globally relocalize a body-frame scan with zero prior by matching top-K ScanContext
    /// descriptors and refining each yaw-aligned hypothesis via `MultiResNdtMap::align_scan`.
    pub fn relocalize_global(
        &self,
        ndt: &MultiResNdtMap,
        body_scan: &[[f32; 3]],
    ) -> Option<NdtAlignmentResult> {
        self.relocalize_global_where(ndt, body_scan, |_| true)
    }

    /// Globally relocalize like [`Self::relocalize_global`], filtering each converged NDT
    /// candidate with `accept` inside the top-K loop so a rejected #1 match does not discard
    /// valid runner-up hypotheses.
    pub fn relocalize_global_where<F>(
        &self,
        ndt: &MultiResNdtMap,
        body_scan: &[[f32; 3]],
        mut accept: F,
    ) -> Option<NdtAlignmentResult>
    where
        F: FnMut(&NdtAlignmentResult) -> bool,
    {
        let candidates = self.query(body_scan, 8);
        if candidates.is_empty() {
            return None;
        }

        let mut best: Option<(f64, NdtAlignmentResult)> = None;
        for cand in candidates {
            let guess = Pose3D::from_xyz_rpy(
                cand.pose.x,
                cand.pose.y,
                cand.ground_z,
                0.0,
                0.0,
                cand.estimated_yaw,
            );
            let res = ndt.align_scan(body_scan, guess);
            if !res.converged || !accept(&res) {
                continue;
            }
            let (elev_score, elev_n) = ndt.score_elevated_structure(body_scan, res.pose, 0.28);
            let rank = if elev_n >= 20 {
                elev_score + 0.15 * res.score
            } else {
                res.score
            };
            let replace = match &best {
                None => true,
                Some((prev_rank, _)) => rank > *prev_rank,
            };
            if replace {
                best = Some((rank, res));
            }
        }
        best.map(|(_, res)| res)
    }
}

/// Filter background points occluded behind a dense foreground obstacle within each azimuthal
/// sector, matching Mammotion `2.3.35.18` `base/relocalization.yaml` `visibility_filter`
/// (`occlusion_depth: 4.0`).
pub fn filter_occluded_points(body_pts: &[[f32; 3]], occlusion_depth_m: f64) -> Vec<[f32; 3]> {
    const MIN_OBSTACLE_CELL_POINTS: u32 = 4;
    const RADIAL_BIN_M: f64 = 1.0;
    let num_radial = (SC_MAX_RANGE_M / RADIAL_BIN_M).ceil() as usize;
    let sector_inv = SC_NUM_SECTORS as f64 / (2.0 * PI);

    let mut counts = vec![0u32; SC_NUM_SECTORS * num_radial];
    for &p in body_pts {
        let x = p[0] as f64;
        let y = p[1] as f64;
        let z = p[2] as f64;
        if !x.is_finite() || !y.is_finite() || !z.is_finite() || !(0.25..=2.5).contains(&z) {
            continue;
        }
        let r = x.hypot(y);
        if r < 0.05 || r >= SC_MAX_RANGE_M {
            continue;
        }
        let mut angle = y.atan2(x);
        if angle < 0.0 {
            angle += 2.0 * PI;
        }
        let sec = ((angle * sector_inv).floor() as usize).min(SC_NUM_SECTORS - 1);
        let rbin = ((r / RADIAL_BIN_M).floor() as usize).min(num_radial - 1);
        counts[sec * num_radial + rbin] += 1;
    }

    let mut occluder_r = vec![f64::INFINITY; SC_NUM_SECTORS];
    for sec in 0..SC_NUM_SECTORS {
        let row = &counts[sec * num_radial..(sec + 1) * num_radial];
        for (rbin, &cnt) in row.iter().enumerate() {
            if cnt >= MIN_OBSTACLE_CELL_POINTS {
                occluder_r[sec] = (rbin as f64 + 1.0) * RADIAL_BIN_M;
                break;
            }
        }
    }

    body_pts
        .iter()
        .copied()
        .filter(|&p| {
            let x = p[0] as f64;
            let y = p[1] as f64;
            let r = x.hypot(y);
            if !r.is_finite() || r < 0.05 {
                return true;
            }
            let mut angle = y.atan2(x);
            if angle < 0.0 {
                angle += 2.0 * PI;
            }
            let sec = ((angle * sector_inv).floor() as usize).min(SC_NUM_SECTORS - 1);
            r <= occluder_r[sec] + occlusion_depth_m
        })
        .collect()
}

/// On-dock relocalization matching `2.3.35.18` `MN260/relocalization.yaml`
/// (`dock_relocalization_strategy: on_dock`). Searches all 12 yaw hypotheses (30 deg steps)
/// around `charger` and ranks converged matches primarily by elevated 3D structure (walls/hedges)
/// so flat lawn points cannot lock onto a 90/180-degree flipped heading.
pub fn relocalize_on_dock(
    ndt: &MultiResNdtMap,
    body_scan: &[[f32; 3]],
    charger: Pose2D,
) -> Option<NdtAlignmentResult> {
    if body_scan.is_empty() {
        return None;
    }
    let (sy, cy) = charger.yaw.sin_cos();
    let mut best: Option<(f64, NdtAlignmentResult)> = None;
    for &fwd_m in &[0.0_f64, 0.75] {
        let seed_x = charger.x + fwd_m * cy;
        let seed_y = charger.y + fwd_m * sy;
        for k in 0..12 {
            let dyaw = k as f64 * (PI / 6.0);
            let guess = Pose3D::from_xyz_rpy(
                seed_x,
                seed_y,
                0.0,
                0.0,
                0.0,
                normalize_angle(charger.yaw + dyaw),
            );
            let res = ndt.align_scan(body_scan, guess);
            if !res.converged
                || res.correspondence_ratio < 0.45
                || (res.pose.x - charger.x).hypot(res.pose.y - charger.y) > 2.2
            {
                continue;
            }
            let (elev_score, elev_n) = ndt.score_elevated_structure(body_scan, res.pose, 0.28);
            let rank = if elev_n >= 20 {
                elev_score + 0.15 * res.score
            } else {
                res.score
            };
            let replace = match &best {
                None => true,
                Some((prev_rank, _)) => rank > *prev_rank,
            };
            if replace {
                best = Some((rank, res));
            }
        }
    }
    best.map(|(_, res)| res)
}

/// Constrained apron relocalization used when the rear IR sensors actively receive
/// the charging station beacon (`sensor_pair != [0, 0]`), preventing global ScanContext
/// from flipping heading by 140..180 deg or jumping far down the lawn.
pub fn relocalize_in_dock_ir_cone(
    ndt: &MultiResNdtMap,
    body_scan: &[[f32; 3]],
    charger: Pose2D,
) -> Option<NdtAlignmentResult> {
    if body_scan.is_empty() {
        return None;
    }
    let opts = NdtAlignOptions {
        max_translation_drift_m: Some(0.55),
        max_z_drift_m: Some(0.20),
        ..NdtAlignOptions::default()
    };
    let (sy, cy) = charger.yaw.sin_cos();
    let max_yaw = 80.0_f64.to_radians();
    let mut best: Option<(f64, NdtAlignmentResult)> = None;
    for &fwd_m in &[0.35_f64, 0.75, 1.15] {
        let seed_x = charger.x + fwd_m * cy;
        let seed_y = charger.y + fwd_m * sy;
        for &dyaw_deg in &[-60.0_f64, -30.0, -15.0, 0.0, 15.0, 30.0, 60.0] {
            let guess = Pose3D::from_xyz_rpy(
                seed_x,
                seed_y,
                0.0,
                0.0,
                0.0,
                normalize_angle(charger.yaw + dyaw_deg.to_radians()),
            );
            let res = ndt.align_scan_with_options(body_scan, guess, &opts);
            let dist = (res.pose.x - charger.x).hypot(res.pose.y - charger.y);
            let yaw_diff = normalize_angle(res.pose.yaw - charger.yaw).abs();
            if !res.converged
                || res.correspondence_ratio < 0.40
                || dist > 2.20
                || yaw_diff > max_yaw
            {
                continue;
            }
            let (elev_score, elev_n) = ndt.score_elevated_structure(body_scan, res.pose, 0.28);
            let rank = if elev_n >= 20 {
                elev_score + 0.15 * res.score
            } else {
                res.score
            };
            let replace = match &best {
                None => true,
                Some((prev_rank, _)) => rank > *prev_rank,
            };
            if replace {
                best = Some((rank, res));
            }
        }
    }
    best.map(|(_, res)| res)
}

/// Tightly constrained `on_dock` relocalization for when the mower is physically seated
/// on the charging station contacts (`charge_state != 0`), matching `MN260` `relocalization.yaml`
/// bounds (`translation_prior_sigma = 0.3`, `max_rotation_angle_diff = 30 deg`).
pub fn relocalize_pinned_on_dock(
    ndt: &MultiResNdtMap,
    body_scan: &[[f32; 3]],
    charger: Pose2D,
) -> Option<NdtAlignmentResult> {
    if body_scan.is_empty() {
        return None;
    }
    let opts = NdtAlignOptions {
        max_grid_resolution_m: Some(1.25),
        max_translation_drift_m: Some(0.12),
        max_z_drift_m: Some(0.03),
        ..NdtAlignOptions::default()
    };
    let max_yaw = 12.0_f64.to_radians();
    let mut best: Option<NdtAlignmentResult> = None;
    for &dyaw_deg in &[-8.0_f64, 0.0, 8.0] {
        let guess = Pose3D::from_xyz_rpy(
            charger.x,
            charger.y,
            0.0,
            0.0,
            0.0,
            normalize_angle(charger.yaw + dyaw_deg.to_radians()),
        );
        let res = ndt.align_scan_with_options(body_scan, guess, &opts);
        let xy_drift = (res.pose.x - charger.x).hypot(res.pose.y - charger.y);
        let yaw_diff = normalize_angle(res.pose.yaw - charger.yaw).abs();
        if !res.converged || res.correspondence_ratio < 0.40 || xy_drift > 0.14 || yaw_diff > max_yaw
        {
            continue;
        }
        let replace = match best {
            None => true,
            Some(prev) => res.score > prev.score,
        };
        if replace {
            best = Some(res);
        }
    }
    best
}

fn generate_ground_poses(cloud: &PointCloud, spacing_m: f64) -> Vec<(Pose2D, f64)> {
    let mut zs: Vec<f32> = cloud.points.iter().map(|p| p[2]).collect();
    if zs.is_empty() {
        return Vec::new();
    }
    zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let ground_ref = zs[(zs.len() / 20).min(zs.len() - 1)] as f64;
    let z_max = ground_ref + 1.5;

    let inv_s = 1.0 / spacing_m.max(1.0);
    let mut bins: HashMap<(i32, i32), (f64, f64, f64, usize)> = HashMap::new();
    for &p in &cloud.points {
        let z = p[2] as f64;
        if z < ground_ref - 1.0 || z > z_max {
            continue;
        }
        let x = p[0] as f64;
        let y = p[1] as f64;
        let key = ((x * inv_s).floor() as i32, (y * inv_s).floor() as i32);
        let entry = bins.entry(key).or_insert((0.0, 0.0, 0.0, 0));
        entry.0 += x;
        entry.1 += y;
        entry.2 += z;
        entry.3 += 1;
    }

    let mut poses = Vec::new();
    for (_, (sx, sy, sz, cnt)) in bins {
        if cnt >= 12 {
            let n = cnt as f64;
            poses.push((Pose2D::new(sx / n, sy / n, 0.0), sz / n));
        }
    }
    poses.sort_by(|a, b| {
        a.0.x
            .partial_cmp(&b.0.x)
            .unwrap_or(std::cmp::Ordering::Equal)
            .then_with(|| a.0.y.partial_cmp(&b.0.y).unwrap_or(std::cmp::Ordering::Equal))
    });
    poses
}

fn estimate_local_ground_z(
    cells: &HashMap<(i32, i32), Vec<[f32; 3]>>,
    inv_cell: f64,
    x: f64,
    y: f64,
) -> f64 {
    let cx = (x * inv_cell).floor() as i32;
    let cy = (y * inv_cell).floor() as i32;
    let mut zs = Vec::new();
    for gx in (cx - 1)..=(cx + 1) {
        for gy in (cy - 1)..=(cy + 1) {
            if let Some(bucket) = cells.get(&(gx, gy)) {
                for &p in bucket {
                    let dx = p[0] as f64 - x;
                    let dy = p[1] as f64 - y;
                    if dx * dx + dy * dy <= 9.0 {
                        zs.push(p[2]);
                    }
                }
            }
        }
    }
    if zs.is_empty() {
        return 0.0;
    }
    zs.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    zs[zs.len() / 10] as f64
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ndt::{extract_local_body_scan, yaw_error_rad};
    use std::path::PathBuf;

    fn map_pcd_path() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../firmware/stock/2.3.30.39/garden-backup/usr/colmap_data/host/map/global_map.pcd")
    }

    #[test]
    fn yaw_shift_sign_convention() {
        // Place points squarely inside both 1.0 m rings and 6-degree azimuthal sectors.
        let pt = |r: f64, deg: f64, z: f32| -> [f32; 3] {
            let a = deg.to_radians();
            [(r * a.cos()) as f32, (r * a.sin()) as f32, z]
        };
        let map_pts = vec![
            pt(5.5, 3.0, 1.0),
            pt(8.5, 63.0, 3.0),
            pt(6.5, 123.0, 2.0),
            pt(4.5, 213.0, 1.5),
        ];
        let yaw_true = 72.0_f64.to_radians();
        let (s, c) = yaw_true.sin_cos();
        // World-to-body rotation by -yaw_true.
        let body_pts: Vec<[f32; 3]> = map_pts
            .iter()
            .map(|p| {
                let x = p[0] as f64;
                let y = p[1] as f64;
                [(c * x + s * y) as f32, (-s * x + c * y) as f32, p[2]]
            })
            .collect();

        let d_map = ScanContextDescriptor::from_body_scan(&map_pts);
        let d_body = ScanContextDescriptor::from_body_scan(&body_pts);
        let (dist, shift) = d_map.cosine_distance(&d_body);
        let est_yaw = normalize_angle(shift as f64 * (2.0 * PI / SC_NUM_SECTORS as f64));
        assert!(dist < 0.05, "unexpected SC distance: {}", dist);
        assert!(
            normalize_angle(est_yaw - yaw_true).abs().to_degrees() <= 6.5,
            "est_yaw={} deg, true={} deg",
            est_yaw.to_degrees(),
            yaw_true.to_degrees()
        );
    }

    #[test]
    fn real_garden_global_relocalization() {
        let mut cloud = PointCloud::from_file(&map_pcd_path()).expect("load global_map.pcd");
        cloud.transform_mn260_w_imu_to_w_body();
        let ndt = MultiResNdtMap::from_point_cloud(&cloud);

        // Build candidate pose grid across the lawn area and surrounding yard.
        let mut grid_poses = Vec::new();
        for ix in -4..=4 {
            for iy in -5..=4 {
                grid_poses.push(Pose2D::new(ix as f64 * 3.0, iy as f64 * 3.0, 0.0));
            }
        }
        let db = ScanContextDb::build_from_point_cloud(&cloud, &grid_poses);
        assert!(!db.is_empty());

        let gt = Pose3D::from_xyz_rpy(-2.2, -7.4, 0.0, 0.0, 0.0, 1.35);
        let scan = extract_local_body_scan(&cloud, gt, 18.0);
        let res = db
            .relocalize_global(&ndt, &scan)
            .expect("ScanContext global relocalization failed");

        let xy_err = ((res.pose.x - gt.x).powi(2) + (res.pose.y - gt.y).powi(2)).sqrt();
        let yaw_err_deg = yaw_error_rad(&res.pose, &gt).to_degrees();
        eprintln!(
            "SC reloc: converged={} corr={:.3} score={:.3} xy_err={:.4}m yaw_err={:.3}deg",
            res.converged, res.correspondence_ratio, res.score, xy_err, yaw_err_deg
        );
        assert!(res.converged);
        assert!(xy_err < 0.10, "xy_err={:.4}m >= 0.10m", xy_err);
        assert!(yaw_err_deg < 2.0, "yaw_err={:.3}deg >= 2.0deg", yaw_err_deg);

        // Verify on-dock relocalization around charger prior.
        let dock_pose = Pose2D::new(gt.x, gt.y, gt.yaw + 0.05);
        let dock_res =
            relocalize_on_dock(&ndt, &scan, dock_pose).expect("on-dock relocalization failed");
        assert!(dock_res.converged && dock_res.correspondence_ratio >= 0.50);
    }

    #[test]
    fn visibility_filter_culls_occluded_background_points() {
        let mut pts = Vec::new();
        // Dense foreground wall at x = 3.2 m (angle ~ 0 deg, sector 0).
        for i in 0..5 {
            pts.push([3.2, 0.02 * i as f32, 0.8]);
        }
        // Background point 8 m behind wall (> 4.0 + 4.0 = 8.0 m) -> culled.
        pts.push([12.0, 0.05, 1.0]);
        // Unoccluded point in opposite sector (180 deg) -> retained.
        pts.push([-12.0, 0.0, 1.0]);
        let kept = filter_occluded_points(&pts, 4.0);
        assert!(kept.iter().any(|p| p[0] < -11.0));
        assert!(!kept.iter().any(|p| p[0] > 11.0));
        assert_eq!(kept.len(), 6);
    }

    #[test]
    fn real_garden_dock_relocalizes_at_0_90_180_deg_with_rear_blind_zone() {
        let mut cloud = PointCloud::from_file(&map_pcd_path()).expect("load global_map.pcd");
        cloud.transform_mn260_w_imu_to_w_body();
        let ndt = MultiResNdtMap::from_point_cloud(&cloud);
        let charger = Pose2D::new(0.009, -0.011, 0.0);

        for &true_yaw in &[0.0_f64, std::f64::consts::FRAC_PI_2, -std::f64::consts::FRAC_PI_2, PI] {
            let gt = Pose3D::from_xyz_rpy(0.09, -0.045, 0.0, 0.0, 0.0, true_yaw);
            let full_scan = extract_local_body_scan(&cloud, gt, 18.0);
            let scan: Vec<[f32; 3]> = full_scan
                .into_iter()
                .filter(|p| {
                    let rear_box = p[0] < -0.15 && p[1].abs() < 0.5;
                    let rear_cone = p[1].atan2(p[0]).abs() > 2.2;
                    !rear_box && !rear_cone
                })
                .collect();
            let res = relocalize_on_dock(&ndt, &scan, charger)
                .expect("dock relocalization failed");
            let xy_err = (res.pose.x - gt.x).hypot(res.pose.y - gt.y);
            let yaw_err_deg = yaw_error_rad(&res.pose, &gt).to_degrees();
            assert!(
                xy_err < 0.15,
                "true_yaw={:.1}deg xy_err={:.3}m got=({:.3},{:.3},{:.1}deg)",
                true_yaw.to_degrees(),
                xy_err,
                res.pose.x,
                res.pose.y,
                res.pose.yaw.to_degrees()
            );
            assert!(
                yaw_err_deg < 4.0,
                "true_yaw={:.1}deg yaw_err={:.2}deg got={:.1}deg",
                true_yaw.to_degrees(),
                yaw_err_deg,
                res.pose.yaw.to_degrees()
            );
        }
    }

    #[test]
    fn pinned_on_dock_stays_within_charger_pose_bounds() {
        let mut cloud = PointCloud::from_file(&map_pcd_path()).expect("load global_map.pcd");
        cloud.transform_mn260_w_imu_to_w_body();
        let ndt = MultiResNdtMap::from_point_cloud(&cloud);
        let charger = Pose2D::new(0.009, -0.011, 0.0);

        let gt = Pose3D::from_xyz_rpy(0.05, -0.03, 0.0, 0.0, 0.0, 6.0_f64.to_radians());
        let scan = extract_local_body_scan(&cloud, gt, 18.0);
        let res = relocalize_pinned_on_dock(&ndt, &scan, charger)
            .expect("pinned on-dock relocalization failed");
        let xy_drift = (res.pose.x - charger.x).hypot(res.pose.y - charger.y);
        let yaw_diff_deg = normalize_angle(res.pose.yaw - charger.yaw).abs().to_degrees();
        assert!(xy_drift <= 0.40, "xy_drift={:.3}m > 0.40m", xy_drift);
        assert!(
            yaw_diff_deg <= 25.0,
            "yaw_diff={:.2}deg > 25.0deg",
            yaw_diff_deg
        );
        assert!(res.correspondence_ratio >= 0.40);

        // Even with a far-off scan, pinned mode must never return a drifted pose.
        let far_gt = Pose3D::from_xyz_rpy(-2.2, -7.4, 0.0, 0.0, 0.0, 1.35);
        let far_scan = extract_local_body_scan(&cloud, far_gt, 18.0);
        if let Some(far_res) = relocalize_pinned_on_dock(&ndt, &far_scan, charger) {
            assert!((far_res.pose.x - charger.x).hypot(far_res.pose.y - charger.y) <= 0.40);
            assert!(
                normalize_angle(far_res.pose.yaw - charger.yaw)
                    .abs()
                    .to_degrees()
                    <= 25.0
            );
        }
    }

    #[test]
    fn dock_ir_cone_relocalize_recovers_apron_pose_without_180_flip() {
        let mut cloud = PointCloud::from_file(&map_pcd_path()).expect("load global_map.pcd");
        cloud.transform_mn260_w_imu_to_w_body();
        let ndt = MultiResNdtMap::from_point_cloud(&cloud);
        let charger = Pose2D::new(0.009, -0.011, 0.0);

        let gt = Pose3D::from_xyz_rpy(0.75, -0.02, 0.0, 0.0, 0.0, -4.0_f64.to_radians());
        let scan = extract_local_body_scan(&cloud, gt, 18.0);
        let res = relocalize_in_dock_ir_cone(&ndt, &scan, charger)
            .expect("dock IR cone relocalization failed");
        let xy_err = (res.pose.x - gt.x).hypot(res.pose.y - gt.y);
        let yaw_err_deg = yaw_error_rad(&res.pose, &gt).to_degrees();
        assert!(
            xy_err < 0.25,
            "xy_err={:.3}m got=({:.3},{:.3},{:.1}deg)",
            xy_err,
            res.pose.x,
            res.pose.y,
            res.pose.yaw.to_degrees()
        );
        assert!(
            yaw_err_deg < 8.0,
            "yaw_err={:.2}deg got={:.1}deg",
            yaw_err_deg,
            res.pose.yaw.to_degrees()
        );
        assert!(
            normalize_angle(res.pose.yaw - charger.yaw)
                .abs()
                .to_degrees()
                <= 80.0
        );
    }

    #[test]
    fn relocalize_global_where_skips_rejected_pose_and_evaluates_remaining_candidates() {
        let mut cloud = PointCloud::from_file(&map_pcd_path()).expect("load global_map.pcd");
        cloud.transform_mn260_w_imu_to_w_body();
        let ndt = MultiResNdtMap::from_point_cloud(&cloud);

        let mut grid_poses = Vec::new();
        for ix in -4..=4 {
            for iy in -5..=4 {
                grid_poses.push(Pose2D::new(ix as f64 * 3.0, iy as f64 * 3.0, 0.0));
            }
        }
        let db = ScanContextDb::build_from_point_cloud(&cloud, &grid_poses);
        let gt = Pose3D::from_xyz_rpy(-2.2, -7.4, 0.0, 0.0, 0.0, 1.35);
        let scan = extract_local_body_scan(&cloud, gt, 18.0);

        let mut seen = 0usize;
        let mut rejected = 0usize;
        let alt = db.relocalize_global_where(&ndt, &scan, |res| {
            seen += 1;
            let near_gt = (res.pose.x - gt.x).hypot(res.pose.y - gt.y) < 1.0;
            if near_gt {
                rejected += 1;
                false
            } else {
                true
            }
        });
        assert!(seen >= 2, "expected multiple candidates evaluated, got {seen}");
        assert!(rejected >= 1, "expected gt candidate to be rejected");
        if let Some(res) = alt {
            assert!(
                (res.pose.x - gt.x).hypot(res.pose.y - gt.y) >= 1.0,
                "returned rejected pose ({:.3}, {:.3})",
                res.pose.x,
                res.pose.y
            );
        }
    }
}
