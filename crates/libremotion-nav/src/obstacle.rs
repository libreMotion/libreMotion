use serde::{Deserialize, Serialize};
use std::f64::consts::FRAC_PI_4;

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

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ObstacleShieldConfig {
    pub ground_z_m: f64,
    pub ground_band_m: f64,
    pub max_height_m: f64,
    pub robot_length_m: f64,
    pub robot_width_m: f64,
    pub robot_height_m: f64,
    pub stop_distance_m: f64,
    pub slow_distance_m: f64,
    pub max_eval_range_m: f64,
}

impl Default for ObstacleShieldConfig {
    fn default() -> Self {
        Self {
            ground_z_m: 0.0,
            ground_band_m: 0.10,
            max_height_m: 1.20,
            robot_length_m: 0.69,
            robot_width_m: 0.51,
            robot_height_m: 0.28,
            stop_distance_m: 0.35,
            slow_distance_m: 0.90,
            max_eval_range_m: 5.0,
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

    /// Compute nearest obstacle distance (meters from the robot footprint edge)
    /// for `[Front, Left, Right, Rear]`.
    pub fn nearest_by_sector(&self, body_scan: &[[f32; 3]]) -> [f32; 4] {
        let cfg = &self.config;
        let half_len = cfg.robot_length_m * 0.5;
        let half_width = cfg.robot_width_m * 0.5;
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
            if x.abs() <= half_len
                && y.abs() <= half_width
                && z <= cfg.ground_z_m + cfg.robot_height_m
            {
                continue;
            }

            // Distance from robot footprint rectangle edge.
            let dx = (x.abs() - half_len).max(0.0);
            let dy = (y.abs() - half_width).max(0.0);
            let edge_dist = (dx * dx + dy * dy).sqrt();
            if edge_dist > cfg.max_eval_range_m {
                continue;
            }

            let angle = y.atan2(x);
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
        let sector_d = self.nearest_by_sector(body_scan);
        let front = sector_d[0] as f64;

        let mut overall_min = sector_d[0];
        let mut overall_sector = Sector::Front;
        for (i, sec) in [Sector::Left, Sector::Right, Sector::Rear].iter().enumerate() {
            if sector_d[i + 1] < overall_min {
                overall_min = sector_d[i + 1];
                overall_sector = *sec;
            }
        }

        let stop_d = self.config.stop_distance_m;
        let slow_d = self.config.slow_distance_m.max(stop_d + 1e-3);

        if front < stop_d {
            return SafetyDirective {
                emergency_stop: true,
                speed_scale: 0.0,
                nearest_obstacle_m: overall_min,
                blocked_sector: Some(Sector::Front),
            };
        }

        let speed_scale = if front < slow_d {
            ((front - stop_d) / (slow_d - stop_d)).clamp(0.0, 1.0)
        } else {
            1.0
        };

        let blocked_sector = if front < slow_d {
            Some(Sector::Front)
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

        // Midpoint of 0.35..0.90 m ramp -> speed_scale ~ 0.5.
        let mid = [[half_len + 0.625, 0.0, 0.30]];
        let d_mid = shield.evaluate(&mid);
        assert!(!d_mid.emergency_stop);
        assert!((d_mid.speed_scale - 0.5).abs() < 0.02, "scale={}", d_mid.speed_scale);

        // Beyond 0.90 m -> full speed.
        let far = [[half_len + 1.5, 0.0, 0.30]];
        let d_far = shield.evaluate(&far);
        assert!(!d_far.emergency_stop);
        assert!((d_far.speed_scale - 1.0).abs() < 1e-9);
    }
}
