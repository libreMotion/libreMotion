use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::f64::consts::FRAC_PI_4;

fn default_voxel_leaf_size_m() -> f64 {
    0.12
}

fn default_min_points_per_voxel() -> u16 {
    1
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum Sector {
    Front,
    Left,
    Right,
    Rear,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct SafetyDirective {
    pub emergency_stop: bool,
    pub speed_scale: f64,
    pub nearest_obstacle_m: f32,
    pub blocked_sector: Option<Sector>,
}

impl Default for SafetyDirective {
    fn default() -> Self {
        Self {
            emergency_stop: false,
            speed_scale: 1.0,
            nearest_obstacle_m: f32::INFINITY,
            blocked_sector: None,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ObstacleCluster {
    pub min_xyz: [f32; 3],
    pub max_xyz: [f32; 3],
    pub centroid_body: [f64; 3],
    pub approx_radius_m: f64,
    pub height_above_ground_m: f64,
    pub edge_distance_m: f32,
    pub point_count: usize,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct PassThroughCell {
    pub cx: f64,
    pub cy: f64,
    pub radius_m: f64,
    pub max_clear_height_m: f64,
    pub expires_at_s: f64,
}

impl PassThroughCell {
    /// Stock `boarding_zone_polygon_ori_` / `clear boarding point nearby obstacles` mask.
    /// Suppresses low overhanging dock foliage (<= 0.65 m) while preserving tall obstacles,
    /// bumper, lift, tilt, and e-stop safety interlocks.
    pub fn dock_boarding_zone(
        charger_x: f64,
        charger_y: f64,
        charger_yaw: f64,
        undock_dist_m: f64,
        road_entry: Option<[f64; 2]>,
        expires_at_s: f64,
    ) -> Vec<Self> {
        let (sy, cy) = charger_yaw.sin_cos();
        let mut cells = vec![
            Self {
                cx: charger_x + 0.65 * cy,
                cy: charger_y + 0.65 * sy,
                radius_m: 0.85,
                max_clear_height_m: 0.65,
                expires_at_s,
            },
            Self {
                cx: charger_x + undock_dist_m * cy,
                cy: charger_y + undock_dist_m * sy,
                radius_m: 0.60,
                max_clear_height_m: 0.65,
                expires_at_s,
            },
        ];
        if let Some([rx, ry]) = road_entry {
            if (rx - charger_x).hypot(ry - charger_y) <= 2.2 {
                cells.push(Self {
                    cx: rx,
                    cy: ry,
                    radius_m: 0.55,
                    max_clear_height_m: 0.65,
                    expires_at_s,
                });
            }
        }
        cells
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct DynamicAvoidZone {
    pub cx: f64,
    pub cy: f64,
    pub radius_m: f64,
    pub stop_blades: bool,
    pub expires_at_s: f64,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ObstacleShieldConfig {
    pub ground_z_m: f64,
    pub ground_band_m: f64,
    pub max_height_m: f64,
    pub robot_length_m: f64,
    pub robot_width_m: f64,
    pub robot_height_m: f64,
    /// Longitudinal offset of the chassis rectangle center ahead of the origin (rear axle).
    #[serde(default)]
    pub robot_center_x_m: f64,
    pub stop_distance_m: f64,
    pub slow_distance_m: f64,
    pub rear_stop_distance_m: f64,
    pub rear_slow_distance_m: f64,
    pub max_eval_range_m: f64,
    /// Voxel leaf size for single-blade grass/leaf suppression (`lidar_motion_proto.yaml`: 0.12 m).
    #[serde(default = "default_voxel_leaf_size_m")]
    pub voxel_leaf_size_m: f64,
    /// Minimum points in voxel + 6 face-neighbors (`>= 2` on real hardware suppresses isolated blades).
    #[serde(default = "default_min_points_per_voxel")]
    pub min_points_per_voxel: u16,
}

impl Default for ObstacleShieldConfig {
    fn default() -> Self {
        Self {
            ground_z_m: 0.0,
            ground_band_m: 0.10,
            max_height_m: 1.20,
            // YUKA mini 2 800 LiDAR dimensions from 2.3.35.18 MN26002_LIDAR.cfg (0.555 x 0.4158 m).
            robot_length_m: 0.56,
            robot_width_m: 0.42,
            robot_height_m: 0.25,
            robot_center_x_m: 0.0,
            stop_distance_m: 0.35,
            slow_distance_m: 0.65,
            rear_stop_distance_m: 0.30,
            rear_slow_distance_m: 0.60,
            max_eval_range_m: 5.0,
            voxel_leaf_size_m: default_voxel_leaf_size_m(),
            min_points_per_voxel: default_min_points_per_voxel(),
        }
    }
}

impl ObstacleShieldConfig {
    /// YUKA mini 2 (`MN260`) footprint in rear-axle FLU frame (`rotationCenterOffset = 0.175 m`,
    /// spanning `x in [-0.105, +0.455] m`, enclosing the AK1 LiDAR at `x = +0.386 m`).
    pub fn yuka_mini2() -> Self {
        Self {
            robot_center_x_m: 0.175,
            ..Self::default()
        }
    }
}

#[derive(Debug, Clone)]
pub struct ObstacleShield {
    pub config: ObstacleShieldConfig,
}

impl Default for ObstacleShield {
    fn default() -> Self {
        Self::new(ObstacleShieldConfig::default())
    }
}

impl ObstacleShield {
    pub fn new(config: ObstacleShieldConfig) -> Self {
        Self { config }
    }

    #[inline]
    fn is_self_body(&self, xr: f64, y: f64, z: f64) -> bool {
        let cfg = &self.config;
        let half_len = cfg.robot_length_m * 0.5;
        let half_width = cfg.robot_width_m * 0.5;
        // Enclose rear dock-contact overhang (~-0.16 m behind rear axle on MN260),
        // front bumper (bumperOffsetDis = 0.47 m), and wheel fenders while keeping
        // edge_dist referenced to the nominal robot_length_m / robot_width_m box.
        xr >= -(half_len + 0.075)
            && xr <= half_len + 0.025
            && y.abs() <= half_width + 0.040
            && z <= cfg.ground_z_m + cfg.robot_height_m + 0.20
    }

    #[inline]
    fn voxel_key(&self, p: [f32; 3]) -> (i32, i32, i32) {
        let inv = 1.0 / self.config.voxel_leaf_size_m;
        (
            (p[0] as f64 * inv).floor() as i32,
            (p[1] as f64 * inv).floor() as i32,
            (p[2] as f64 * inv).floor() as i32,
        )
    }

    fn build_dense_voxels(&self, body_scan: &[[f32; 3]]) -> Option<HashMap<(i32, i32, i32), u16>> {
        let cfg = &self.config;
        if cfg.min_points_per_voxel <= 1 || cfg.voxel_leaf_size_m <= 0.01 {
            return None;
        }
        let max_r = cfg.max_eval_range_m + 1.0;
        let max_r_sq = max_r * max_r;
        let mut counts: HashMap<(i32, i32, i32), u16> = HashMap::new();
        for &p in body_scan {
            let x = p[0] as f64;
            let y = p[1] as f64;
            let z = p[2] as f64;
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                continue;
            }
            if (z - cfg.ground_z_m).abs() < cfg.ground_band_m || z < cfg.ground_z_m - cfg.ground_band_m
            {
                continue;
            }
            if z > cfg.ground_z_m + cfg.max_height_m {
                continue;
            }
            let xr = x - cfg.robot_center_x_m;
            if self.is_self_body(xr, y, z) || (xr * xr + y * y) > max_r_sq {
                continue;
            }
            let k = self.voxel_key(p);
            let entry = counts.entry(k).or_insert(0);
            *entry = entry.saturating_add(1);
        }
        Some(counts)
    }

    #[inline]
    fn voxel_is_dense(&self, counts: &HashMap<(i32, i32, i32), u16>, p: [f32; 3]) -> bool {
        let (ix, iy, iz) = self.voxel_key(p);
        let mut sum = 0u32;
        for (dx, dy, dz) in [
            (0, 0, 0),
            (1, 0, 0),
            (-1, 0, 0),
            (0, 1, 0),
            (0, -1, 0),
            (0, 0, 1),
            (0, 0, -1),
        ] {
            if let Some(&c) = counts.get(&(ix + dx, iy + dy, iz + dz)) {
                sum += c as u32;
                if sum >= self.config.min_points_per_voxel as u32 {
                    return true;
                }
            }
        }
        false
    }

    /// Compute nearest obstacle distance (meters from the robot footprint edge)
    /// for `[Front, Left, Right, Rear]`.
    pub fn nearest_by_sector(&self, body_scan: &[[f32; 3]]) -> [f32; 4] {
        let cfg = &self.config;
        let half_len = cfg.robot_length_m * 0.5;
        let half_width = cfg.robot_width_m * 0.5;
        let dense = self.build_dense_voxels(body_scan);
        let mut nearest = [f64::INFINITY; 4];

        for &p in body_scan {
            let x = p[0] as f64;
            let y = p[1] as f64;
            let z = p[2] as f64;
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                continue;
            }
            // Filter ground plane and points above robot clearance envelope.
            if (z - cfg.ground_z_m).abs() < cfg.ground_band_m || z < cfg.ground_z_m - cfg.ground_band_m
            {
                continue;
            }
            if z > cfg.ground_z_m + cfg.max_height_m {
                continue;
            }
            // Filter self-reflections inside the robot body box.
            let xr = x - cfg.robot_center_x_m;
            if self.is_self_body(xr, y, z) {
                continue;
            }
            if let Some(ref counts) = dense {
                if !self.voxel_is_dense(counts, p) {
                    continue;
                }
            }

            // Distance from robot footprint rectangle edge.
            let dx = (xr.abs() - half_len).max(0.0);
            let dy = (y.abs() - half_width).max(0.0);
            let edge_dist = (dx * dx + dy * dy).sqrt();
            if edge_dist > cfg.max_eval_range_m {
                continue;
            }

            let angle = y.atan2(xr);
            let idx = if angle.abs() <= FRAC_PI_4 {
                0 // Front
            } else if angle > FRAC_PI_4 && angle < 3.0 * FRAC_PI_4 {
                1 // Left
            } else if angle < -FRAC_PI_4 && angle > -3.0 * FRAC_PI_4 {
                2 // Right
            } else {
                3 // Rear
            };

            if edge_dist < nearest[idx] {
                nearest[idx] = edge_dist;
            }
        }

        [
            nearest[0] as f32,
            nearest[1] as f32,
            nearest[2] as f32,
            nearest[3] as f32,
        ]
    }

    pub fn evaluate(&self, body_scan: &[[f32; 3]]) -> SafetyDirective {
        self.evaluate_directional(body_scan, false, true)
    }

    pub fn evaluate_directional(
        &self,
        body_scan: &[[f32; 3]],
        reversing: bool,
        reverse_safety_mode: bool,
    ) -> SafetyDirective {
        let sector_d = self.nearest_by_sector(body_scan);
        self.directive_from_sectors(
            [
                sector_d[0] as f64,
                sector_d[1] as f64,
                sector_d[2] as f64,
                sector_d[3] as f64,
            ],
            reversing,
            reverse_safety_mode,
        )
    }

    fn directive_from_sectors(
        &self,
        nearest: [f64; 4],
        reversing: bool,
        reverse_safety_mode: bool,
    ) -> SafetyDirective {
        let mut overall_min = nearest[0] as f32;
        let mut overall_sector = Sector::Front;
        for (i, sec) in [Sector::Left, Sector::Right, Sector::Rear].iter().enumerate() {
            let v = nearest[i + 1] as f32;
            if v < overall_min {
                overall_min = v;
                overall_sector = *sec;
            }
        }

        if reversing && !reverse_safety_mode {
            return SafetyDirective {
                emergency_stop: false,
                speed_scale: 1.0,
                nearest_obstacle_m: overall_min,
                blocked_sector: None,
            };
        }
        let (active_sector, active_dist, stop_d, slow_d) = if reversing {
            let sd = self.config.rear_stop_distance_m;
            let sld = self.config.rear_slow_distance_m.max(sd + 1e-3);
            (Sector::Rear, nearest[3], sd, sld)
        } else {
            let sd = self.config.stop_distance_m;
            let sld = self.config.slow_distance_m.max(sd + 1e-3);
            (Sector::Front, nearest[0], sd, sld)
        };

        if active_dist < stop_d {
            return SafetyDirective {
                emergency_stop: true,
                speed_scale: 0.0,
                nearest_obstacle_m: overall_min,
                blocked_sector: Some(active_sector),
            };
        }

        let speed_scale = if active_dist < slow_d {
            ((active_dist - stop_d) / (slow_d - stop_d)).clamp(0.0, 1.0)
        } else {
            1.0
        };

        let blocked_sector = if active_dist < slow_d {
            Some(active_sector)
        } else if (overall_min as f64) < slow_d {
            Some(overall_sector)
        } else {
            None
        };

        SafetyDirective {
            emergency_stop: false,
            speed_scale,
            nearest_obstacle_m: overall_min,
            blocked_sector,
        }
    }

    pub fn extract_front_cluster(&self, body_scan: &[[f32; 3]]) -> Option<ObstacleCluster> {
        let cfg = &self.config;
        let half_len = cfg.robot_length_m * 0.5;
        let half_width = cfg.robot_width_m * 0.5;
        let max_range = cfg.slow_distance_m + 0.25;
        let max_angle = std::f64::consts::FRAC_PI_3;
        let dense = self.build_dense_voxels(body_scan);

        let mut candidates: Vec<([f32; 3], f64)> = Vec::new();
        let mut seed_idx: Option<usize> = None;
        let mut seed_dist = f64::INFINITY;

        for &p in body_scan {
            let x = p[0] as f64;
            let y = p[1] as f64;
            let z = p[2] as f64;
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                continue;
            }
            if z < cfg.ground_z_m + cfg.ground_band_m || z > cfg.ground_z_m + cfg.max_height_m {
                continue;
            }
            let xr = x - cfg.robot_center_x_m;
            if self.is_self_body(xr, y, z) {
                continue;
            }
            if let Some(ref counts) = dense {
                if !self.voxel_is_dense(counts, p) {
                    continue;
                }
            }
            let angle = y.atan2(xr);
            if angle.abs() > max_angle {
                continue;
            }
            let dx = (xr.abs() - half_len).max(0.0);
            let dy = (y.abs() - half_width).max(0.0);
            let edge_dist = (dx * dx + dy * dy).sqrt();
            if edge_dist > max_range {
                continue;
            }
            let idx = candidates.len();
            candidates.push((p, edge_dist));
            if edge_dist < seed_dist {
                seed_dist = edge_dist;
                seed_idx = Some(idx);
            }
        }

        let seed = candidates.get(seed_idx?)?.0;
        let mut min_xyz = [f32::INFINITY; 3];
        let mut max_xyz = [f32::NEG_INFINITY; 3];
        let mut sum_xyz = [0.0f64; 3];
        let mut nearest_edge = f64::INFINITY;
        let mut count = 0usize;

        for &(p, edge_dist) in &candidates {
            let dxy = ((p[0] - seed[0]) as f64).hypot((p[1] - seed[1]) as f64);
            if dxy <= 0.65 {
                for a in 0..3 {
                    if p[a] < min_xyz[a] {
                        min_xyz[a] = p[a];
                    }
                    if p[a] > max_xyz[a] {
                        max_xyz[a] = p[a];
                    }
                    sum_xyz[a] += p[a] as f64;
                }
                if edge_dist < nearest_edge {
                    nearest_edge = edge_dist;
                }
                count += 1;
            }
        }

        if count < 3 {
            return None;
        }

        let inv = 1.0 / (count as f64);
        let centroid_body = [sum_xyz[0] * inv, sum_xyz[1] * inv, sum_xyz[2] * inv];
        let rx = ((max_xyz[0] - min_xyz[0]) as f64) * 0.5;
        let ry = ((max_xyz[1] - min_xyz[1]) as f64) * 0.5;
        let approx_radius_m = rx.hypot(ry).clamp(0.08, 0.85);
        let height_above_ground_m = ((max_xyz[2] as f64) - cfg.ground_z_m).max(0.0);

        Some(ObstacleCluster {
            min_xyz,
            max_xyz,
            centroid_body,
            approx_radius_m,
            height_above_ground_m,
            edge_distance_m: nearest_edge as f32,
            point_count: count,
        })
    }

    /// Evaluate LiDAR obstacles with world-frame pass-through cells (for AI-cleared tall weeds)
    /// and dynamic avoidance zones (for animals or bypassed clutter).
    /// Hard physical safety inputs (`bumper`, `lifted`, `tilt`, `estop`) are enforced separately
    /// by `AutonomousNavigator` and cannot be overridden here.
    pub fn evaluate_with_world_overrides(
        &self,
        body_scan: &[[f32; 3]],
        pose_xy_yaw: (f64, f64, f64),
        now_s: f64,
        pass_cells: &[PassThroughCell],
        avoid_zones: &[DynamicAvoidZone],
    ) -> SafetyDirective {
        self.evaluate_directional_with_world_overrides(
            body_scan,
            pose_xy_yaw,
            now_s,
            pass_cells,
            avoid_zones,
            false,
            true,
        )
    }

    #[allow(clippy::too_many_arguments)]
    pub fn evaluate_directional_with_world_overrides(
        &self,
        body_scan: &[[f32; 3]],
        pose_xy_yaw: (f64, f64, f64),
        now_s: f64,
        pass_cells: &[PassThroughCell],
        avoid_zones: &[DynamicAvoidZone],
        reversing: bool,
        reverse_safety_mode: bool,
    ) -> SafetyDirective {
        let cfg = &self.config;
        let (rx, ry, yaw) = pose_xy_yaw;
        let (sin_y, cos_y) = yaw.sin_cos();
        let half_len = cfg.robot_length_m * 0.5;
        let half_width = cfg.robot_width_m * 0.5;
        let robot_half_extent = half_len.max(half_width);
        let dense = self.build_dense_voxels(body_scan);
        let mut nearest = [f64::INFINITY; 4];

        for &p in body_scan {
            let x = p[0] as f64;
            let y = p[1] as f64;
            let z = p[2] as f64;
            if !x.is_finite() || !y.is_finite() || !z.is_finite() {
                continue;
            }
            if (z - cfg.ground_z_m).abs() < cfg.ground_band_m || z < cfg.ground_z_m - cfg.ground_band_m
            {
                continue;
            }
            if z > cfg.ground_z_m + cfg.max_height_m {
                continue;
            }
            let xr = x - cfg.robot_center_x_m;
            if self.is_self_body(xr, y, z) {
                continue;
            }
            if let Some(ref counts) = dense {
                if !self.voxel_is_dense(counts, p) {
                    continue;
                }
            }

            if !pass_cells.is_empty() {
                let wx = rx + x * cos_y - y * sin_y;
                let wy = ry + x * sin_y + y * cos_y;
                let ignored = pass_cells.iter().any(|cell| {
                    now_s < cell.expires_at_s
                        && z <= cfg.ground_z_m + cell.max_clear_height_m
                        && (wx - cell.cx).hypot(wy - cell.cy) <= cell.radius_m
                });
                if ignored {
                    continue;
                }
            }

            let dx = (xr.abs() - half_len).max(0.0);
            let dy = (y.abs() - half_width).max(0.0);
            let edge_dist = (dx * dx + dy * dy).sqrt();
            if edge_dist > cfg.max_eval_range_m {
                continue;
            }

            let angle = y.atan2(xr);
            let idx = if angle.abs() <= FRAC_PI_4 {
                0
            } else if angle > FRAC_PI_4 && angle < 3.0 * FRAC_PI_4 {
                1
            } else if angle < -FRAC_PI_4 && angle > -3.0 * FRAC_PI_4 {
                2
            } else {
                3
            };
            if edge_dist < nearest[idx] {
                nearest[idx] = edge_dist;
            }
        }

        for zone in avoid_zones {
            if now_s >= zone.expires_at_s || !zone.stop_blades {
                continue;
            }
            let d_world_x = zone.cx - rx;
            let d_world_y = zone.cy - ry;
            let bx = d_world_x * cos_y + d_world_y * sin_y;
            let by = -d_world_x * sin_y + d_world_y * cos_y;
            let bx_rel = bx - cfg.robot_center_x_m;
            let dist_center = bx_rel.hypot(by);
            let virtual_dist = (dist_center - zone.radius_m - robot_half_extent).max(0.0);
            if virtual_dist > cfg.max_eval_range_m {
                continue;
            }
            let angle = by.atan2(bx_rel);
            let idx = if angle.abs() <= FRAC_PI_4 {
                0
            } else if angle > FRAC_PI_4 && angle < 3.0 * FRAC_PI_4 {
                1
            } else if angle < -FRAC_PI_4 && angle > -3.0 * FRAC_PI_4 {
                2
            } else {
                3
            };
            if virtual_dist < nearest[idx] {
                nearest[idx] = virtual_dist;
            }
        }

        self.directive_from_sectors(nearest, reversing, reverse_safety_mode)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn filters_ground_and_self_footprint() {
        let shield = ObstacleShield::default();
        let scan = [
            [1.0f32, 0.0, 0.05], // ground band
            [0.8, 0.0, -0.04],   // ground band
            [0.15, 0.05, 0.20],  // inside robot chassis
            [0.9, 0.0, 1.80],    // high overhanging branch
        ];
        let d = shield.evaluate(&scan);
        assert!(!d.emergency_stop);
        assert!((d.speed_scale - 1.0).abs() < 1e-9);
        assert!(d.nearest_obstacle_m.is_infinite());
        assert_eq!(d.blocked_sector, None);
    }

    #[test]
    fn emergency_stop_and_linear_speed_ramp() {
        let shield = ObstacleShield::default();
        let half_len = shield.config.robot_length_m as f32 * 0.5;

        // 0.25 m ahead of front bumper -> emergency stop.
        let close = [[half_len + 0.25, 0.0, 0.30]];
        let d_close = shield.evaluate(&close);
        assert!(d_close.emergency_stop);
        assert_eq!(d_close.speed_scale, 0.0);
        assert_eq!(d_close.blocked_sector, Some(Sector::Front));

        // Midpoint of stop_distance_m..slow_distance_m ramp -> speed_scale ~ 0.5.
        let mid_dist = 0.5 * (shield.config.stop_distance_m + shield.config.slow_distance_m);
        let mid = [[half_len + mid_dist as f32, 0.0, 0.30]];
        let d_mid = shield.evaluate(&mid);
        assert!(!d_mid.emergency_stop);
        assert!((d_mid.speed_scale - 0.5).abs() < 0.02, "scale={}", d_mid.speed_scale);

        // Beyond slow_distance_m -> full speed.
        let far = [[half_len + 1.5, 0.0, 0.30]];
        let d_far = shield.evaluate(&far);
        assert!(!d_far.emergency_stop);
        assert!((d_far.speed_scale - 1.0).abs() < 1e-9);
    }

    #[test]
    fn rear_obstacle_enforced_when_reversing_with_safety_mode() {
        let shield = ObstacleShield::default();
        let half_len = shield.config.robot_length_m as f32 * 0.5;
        let rear_scan = [[-(half_len + 0.20), 0.0, 0.30]];

        // Forward travel ignores rear close obstacle for stop.
        let fwd = shield.evaluate_directional(&rear_scan, false, true);
        assert!(!fwd.emergency_stop);

        // Reversing with reverse_safety_mode enabled stops immediately.
        let rev_on = shield.evaluate_directional(&rear_scan, true, true);
        assert!(rev_on.emergency_stop);
        assert_eq!(rev_on.speed_scale, 0.0);
        assert_eq!(rev_on.blocked_sector, Some(Sector::Rear));

        // Reversing with reverse_safety_mode disabled ignores rear obstacle.
        let rev_off = shield.evaluate_directional(&rear_scan, true, false);
        assert!(!rev_off.emergency_stop);
    }

    #[test]
    fn extract_cluster_and_world_overrides() {
        let shield = ObstacleShield::default();
        let half_len = shield.config.robot_length_m as f32 * 0.5;
        let scan = [
            [half_len + 0.25, -0.04, 0.22],
            [half_len + 0.26, 0.00, 0.30],
            [half_len + 0.24, 0.05, 0.27],
            [half_len + 0.28, 0.02, 0.35],
        ];
        let cl = shield
            .extract_front_cluster(&scan)
            .expect("expected front cluster");
        assert_eq!(cl.point_count, 4);
        assert!(cl.edge_distance_m < 0.30);
        assert!(cl.height_above_ground_m >= 0.34);

        // Tall weed pass-through cell ignores points up to max_clear_height_m.
        let pass = [PassThroughCell {
            cx: (half_len as f64) + 0.25,
            cy: 0.0,
            radius_m: 0.45,
            max_clear_height_m: 0.45,
            expires_at_s: 100.0,
        }];
        let cleared =
            shield.evaluate_with_world_overrides(&scan, (0.0, 0.0, 0.0), 10.0, &pass, &[]);
        assert!(!cleared.emergency_stop);
        assert!(cleared.nearest_obstacle_m.is_infinite());

        // Tall rigid object above max_clear_height_m is never ignored.
        let tall_scan = [[half_len + 0.25, 0.0, 0.75]];
        let tall =
            shield.evaluate_with_world_overrides(&tall_scan, (0.0, 0.0, 0.0), 10.0, &pass, &[]);
        assert!(tall.emergency_stop);

        // Expired pass-through stops ignoring.
        let expired =
            shield.evaluate_with_world_overrides(&scan, (0.0, 0.0, 0.0), 120.0, &pass, &[]);
        assert!(expired.emergency_stop);

        // Dynamic avoid zone injects virtual stop in front sector.
        let avoid = [DynamicAvoidZone {
            cx: 0.80,
            cy: 0.0,
            radius_m: 0.30,
            stop_blades: true,
            expires_at_s: 100.0,
        }];
        let avoided = shield.evaluate_with_world_overrides(&[], (0.0, 0.0, 0.0), 10.0, &[], &avoid);
        assert!(avoided.emergency_stop);
        assert_eq!(avoided.blocked_sector, Some(Sector::Front));
    }

    #[test]
    fn yuka_mini2_rear_axle_footprint_filters_lidar_self_hit() {
        let shield = ObstacleShield::new(ObstacleShieldConfig::yuka_mini2());
        let self_hit = [[0.386f32, 0.0, 0.16]];
        let d_self = shield.evaluate(&self_hit);
        assert!(!d_self.emergency_stop);
        assert!(d_self.nearest_obstacle_m.is_infinite());

        // Front bumper is at 0.175 + 0.28 = 0.455 m; 0.25 m ahead triggers front stop.
        let front_obj = [[0.455 + 0.25, 0.0, 0.30]];
        let d_front = shield.evaluate(&front_obj);
        assert!(d_front.emergency_stop);
        assert_eq!(d_front.blocked_sector, Some(Sector::Front));
    }

    #[test]
    fn reversing_without_reverse_safety_ignores_front_obstacle() {
        let shield = ObstacleShield::new(ObstacleShieldConfig::yuka_mini2());
        let front_leaf = [[0.455 + 0.05, 0.15, 0.22]];
        let d_rev_on = shield.evaluate_directional(&front_leaf, true, true);
        assert!(!d_rev_on.emergency_stop);
        let d_rev_off = shield.evaluate_directional(&front_leaf, true, false);
        assert!(!d_rev_off.emergency_stop);
        assert_eq!(d_rev_off.speed_scale, 1.0);
        assert_eq!(d_rev_off.blocked_sector, None);

        let rear_obj = [[0.175 - 0.28 - 0.10, 0.0, 0.22]];
        let d_rear_on = shield.evaluate_directional(&rear_obj, true, true);
        assert!(d_rear_on.emergency_stop);
        assert_eq!(d_rear_on.blocked_sector, Some(Sector::Rear));
        let d_rear_off = shield.evaluate_directional(&rear_obj, true, false);
        assert!(!d_rear_off.emergency_stop);
    }

    #[test]
    fn yuka_mini2_rear_overhang_and_bumper_self_hits_are_filtered() {
        let shield = ObstacleShield::new(ObstacleShieldConfig::yuka_mini2());
        let self_hits = [
            [-0.16f32, 0.0, 0.14],
            [0.47, 0.0, 0.14],
            [0.10, 0.23, 0.14],
        ];
        let d = shield.evaluate(&self_hits);
        assert!(!d.emergency_stop);
        assert!(d.nearest_obstacle_m.is_infinite());
    }

    #[test]
    fn voxel_filter_suppresses_isolated_blade_and_preserves_seam_pair() {
        let shield = ObstacleShield::new(ObstacleShieldConfig {
            voxel_leaf_size_m: 0.12,
            min_points_per_voxel: 2,
            ..ObstacleShieldConfig::yuka_mini2()
        });
        let single_blade = [[0.455 + 0.20, 0.0, 0.20]];
        let d_single = shield.evaluate(&single_blade);
        assert!(!d_single.emergency_stop);
        assert!(d_single.nearest_obstacle_m.is_infinite());

        // Two hits straddling a 0.12 m voxel boundary (`0.719` vs `0.721`) still trigger stop.
        let pair = [[0.719f32, 0.0, 0.22], [0.721, 0.0, 0.22]];
        let d_pair = shield.evaluate(&pair);
        assert!(d_pair.emergency_stop);
        assert_eq!(d_pair.blocked_sector, Some(Sector::Front));

        // Boarding zone masks foliage <= 0.65 m near dock and connect_road entry, keeps tall objects.
        let cells = PassThroughCell::dock_boarding_zone(0.0, 0.0, 0.0, 1.30, Some([1.45, -0.05]), 50.0);
        let low_foliage = [[0.72f32, 0.0, 0.30], [0.73, 0.01, 0.30]];
        let d_clear = shield.evaluate_with_world_overrides(&low_foliage, (0.0, 0.0, 0.0), 10.0, &cells, &[]);
        assert!(!d_clear.emergency_stop);
        let tall_obs = [[0.72f32, 0.0, 0.85], [0.73, 0.01, 0.85]];
        let d_tall = shield.evaluate_with_world_overrides(&tall_obs, (0.0, 0.0, 0.0), 10.0, &cells, &[]);
        assert!(d_tall.emergency_stop);
    }

    #[test]
    fn planner_only_avoid_zone_does_not_paralyze_shield_with_zero_virtual_distance() {
        let shield = ObstacleShield::new(ObstacleShieldConfig::yuka_mini2());
        let pose = (2.86, 0.50, -157.0_f64.to_radians());
        let planner_zone = [DynamicAvoidZone {
            cx: 2.14,
            cy: 0.20,
            radius_m: 0.85,
            stop_blades: false,
            expires_at_s: 100.0,
        }];
        let d_plan = shield.evaluate_directional_with_world_overrides(
            &[],
            pose,
            10.0,
            &[],
            &planner_zone,
            false,
            true,
        );
        assert!(!d_plan.emergency_stop);
        assert!(d_plan.nearest_obstacle_m.is_infinite());

        let animal_zone = [DynamicAvoidZone {
            stop_blades: true,
            ..planner_zone[0]
        }];
        let d_animal = shield.evaluate_directional_with_world_overrides(
            &[],
            pose,
            10.0,
            &[],
            &animal_zone,
            false,
            true,
        );
        assert!(d_animal.emergency_stop);
        assert_eq!(d_animal.nearest_obstacle_m, 0.0);
    }
}
