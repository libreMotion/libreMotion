use libremotion_nav::{NavigatorConfig, ObstacleShieldConfig};
use serde::Serialize;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SocFamily {
    HorizonX5,
    RockchipRk3576,
}

impl SocFamily {
    pub const fn as_str(self) -> &'static str {
        match self {
            SocFamily::HorizonX5 => "horizon-x5",
            SocFamily::RockchipRk3576 => "rockchip-rk3576",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum NavSensorStack {
    Lidar3dStereoVision,
    StereoVisionNetRtk,
}

impl NavSensorStack {
    pub const fn as_str(self) -> &'static str {
        match self {
            NavSensorStack::Lidar3dStereoVision => "3d-lidar+stereo-vision",
            NavSensorStack::StereoVisionNetRtk => "stereo-vision+netrtk",
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SupportTier {
    Tier1Verified,
    Tier2KinematicsReady,
}

impl SupportTier {
    pub const fn as_str(self) -> &'static str {
        match self {
            SupportTier::Tier1Verified => "tier-1-verified",
            SupportTier::Tier2KinematicsReady => "tier-2-kinematics-ready",
        }
    }
}

/// Static hardware and kinematics profile for a Mammotion robotic lawn mower family.
/// Geometry values are derived directly from upstream `fs-app/pkgs/nav/versions/*.cfg`.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct MowerModelProfile {
    pub slug: &'static str,
    pub display_name: &'static str,
    pub series: &'static str,
    pub internal_codes: &'static [&'static str],
    pub middleware_id: &'static str,
    pub soc: SocFamily,
    pub sensors: NavSensorStack,
    pub tier: SupportTier,
    pub board_id: Option<&'static str>,
    pub product_int_model: Option<i32>,
    pub robot_length_m: f64,
    pub robot_width_m: f64,
    pub robot_height_m: f64,
    pub wheel_base_m: f64,
    pub wheel_radius_m: f64,
    pub rotation_center_offset_m: f64,
    pub blade_width_m: f64,
    pub cutting_height_min_mm: u8,
    pub cutting_height_max_mm: u8,
    pub stereo_baseline_m: f64,
    pub undock_distance_m: f64,
    pub docking_speed_mps: f64,
}

impl MowerModelProfile {
    /// Convert this model's physical dimensions into a rear-axle FLU `ObstacleShieldConfig`.
    pub fn to_obstacle_shield_config(&self) -> ObstacleShieldConfig {
        ObstacleShieldConfig {
            robot_length_m: self.robot_length_m,
            robot_width_m: self.robot_width_m,
            robot_height_m: self.robot_height_m,
            robot_center_x_m: self.rotation_center_offset_m,
            ..ObstacleShieldConfig::default()
        }
    }

    /// Convert this model's docking parameters into a `NavigatorConfig`.
    pub fn to_navigator_config(&self) -> NavigatorConfig {
        NavigatorConfig {
            undock_distance_m: self.undock_distance_m,
            dock_approach_distance_m: self.undock_distance_m,
            docking_speed_mps: self.docking_speed_mps,
            ..NavigatorConfig::default()
        }
    }
}

pub static YUKA_MINI2_800_LIDAR: MowerModelProfile = MowerModelProfile {
    slug: "yuka-mini2-800-lidar",
    display_name: "Mammotion YUKA mini 2 (800 / 1000 LiDAR)",
    series: "YUKA mini 2",
    internal_codes: &["MN260", "MN26002", "MN26003", "YMNX5R"],
    middleware_id: "YMNX5RMidware",
    soc: SocFamily::HorizonX5,
    sensors: NavSensorStack::Lidar3dStereoVision,
    tier: SupportTier::Tier1Verified,
    board_id: Some("boardid-0x0202"),
    product_int_model: Some(136),
    robot_length_m: 0.56,
    robot_width_m: 0.42,
    robot_height_m: 0.25,
    wheel_base_m: 0.30,
    wheel_radius_m: 0.085,
    rotation_center_offset_m: 0.175,
    blade_width_m: 0.22,
    cutting_height_min_mm: 25,
    cutting_height_max_mm: 100,
    stereo_baseline_m: 0.0702,
    undock_distance_m: 1.30,
    docking_speed_mps: 0.20,
};

pub static YUKA_MINI_VISION: MowerModelProfile = MowerModelProfile {
    slug: "yuka-mini-vision",
    display_name: "Mammotion YUKA mini / mini 2 Vision (500 / 700 / 800)",
    series: "YUKA mini",
    internal_codes: &["MN231", "MN26001"],
    middleware_id: "YMNX5RMidware",
    soc: SocFamily::HorizonX5,
    sensors: NavSensorStack::StereoVisionNetRtk,
    tier: SupportTier::Tier2KinematicsReady,
    board_id: None,
    product_int_model: None,
    robot_length_m: 0.56,
    robot_width_m: 0.42,
    robot_height_m: 0.25,
    wheel_base_m: 0.30,
    wheel_radius_m: 0.085,
    rotation_center_offset_m: 0.175,
    blade_width_m: 0.22,
    cutting_height_min_mm: 25,
    cutting_height_max_mm: 100,
    stereo_baseline_m: 0.0702,
    undock_distance_m: 1.30,
    docking_speed_mps: 0.20,
};

pub static YUKA_LIDAR: MowerModelProfile = MowerModelProfile {
    slug: "yuka-lidar",
    display_name: "Mammotion YUKA (600 / 1000 / 1500 / 2000 LiDAR)",
    series: "YUKA",
    internal_codes: &["MN232", "MN101", "MN100"],
    middleware_id: "MN101X5Midware",
    soc: SocFamily::HorizonX5,
    sensors: NavSensorStack::Lidar3dStereoVision,
    tier: SupportTier::Tier2KinematicsReady,
    board_id: None,
    product_int_model: None,
    robot_length_m: 0.524,
    robot_width_m: 0.414,
    robot_height_m: 0.26,
    wheel_base_m: 0.343,
    wheel_radius_m: 0.10,
    rotation_center_offset_m: 0.170,
    blade_width_m: 0.20,
    cutting_height_min_mm: 20,
    cutting_height_max_mm: 90,
    stereo_baseline_m: 0.072,
    undock_distance_m: 1.30,
    docking_speed_mps: 0.20,
};

pub static LUBA_MINI2_AWD_LIDAR: MowerModelProfile = MowerModelProfile {
    slug: "luba-mini2-awd-lidar",
    display_name: "Mammotion LUBA mini / mini 2 AWD (800 / 1000 / 1500 LiDAR)",
    series: "LUBA mini AWD",
    internal_codes: &["HM432", "HM434", "LMNX5A"],
    middleware_id: "LMNX5AMidWare",
    soc: SocFamily::HorizonX5,
    sensors: NavSensorStack::Lidar3dStereoVision,
    tier: SupportTier::Tier2KinematicsReady,
    board_id: None,
    product_int_model: None,
    robot_length_m: 0.59,
    robot_width_m: 0.49,
    robot_height_m: 0.26,
    wheel_base_m: 0.34,
    wheel_radius_m: 0.085,
    rotation_center_offset_m: 0.170,
    blade_width_m: 0.20,
    cutting_height_min_mm: 20,
    cutting_height_max_mm: 65,
    stereo_baseline_m: 0.065,
    undock_distance_m: 1.30,
    docking_speed_mps: 0.20,
};

pub static LUBA2_AWD_LIDAR: MowerModelProfile = MowerModelProfile {
    slug: "luba2-awd-lidar",
    display_name: "Mammotion LUBA 2 AWD / AWD X (1500 / 3000 / 5000 / 10000)",
    series: "LUBA 2 AWD",
    internal_codes: &["LB2PLX5", "LUBA2"],
    middleware_id: "LB2PLX5MidWare",
    soc: SocFamily::HorizonX5,
    sensors: NavSensorStack::Lidar3dStereoVision,
    tier: SupportTier::Tier2KinematicsReady,
    board_id: None,
    product_int_model: None,
    robot_length_m: 0.69,
    robot_width_m: 0.52,
    robot_height_m: 0.28,
    wheel_base_m: 0.34,
    wheel_radius_m: 0.085,
    rotation_center_offset_m: 0.215,
    blade_width_m: 0.40,
    cutting_height_min_mm: 30,
    cutting_height_max_mm: 70,
    stereo_baseline_m: 0.070,
    undock_distance_m: 1.30,
    docking_speed_mps: 0.20,
};

pub static LUBA3_AWD: MowerModelProfile = MowerModelProfile {
    slug: "luba3-awd",
    display_name: "Mammotion LUBA 3 AWD (1500 / 3000 / 5000 Tri-Fusion)",
    series: "LUBA 3 AWD",
    internal_codes: &["HM435", "HM620"],
    middleware_id: "HM43AX5AMidWare",
    soc: SocFamily::HorizonX5,
    sensors: NavSensorStack::Lidar3dStereoVision,
    tier: SupportTier::Tier2KinematicsReady,
    board_id: None,
    product_int_model: None,
    robot_length_m: 0.635,
    robot_width_m: 0.47,
    robot_height_m: 0.28,
    wheel_base_m: 0.366,
    wheel_radius_m: 0.095,
    rotation_center_offset_m: 0.204,
    blade_width_m: 0.35,
    cutting_height_min_mm: 25,
    cutting_height_max_mm: 95,
    stereo_baseline_m: 0.080,
    undock_distance_m: 1.30,
    docking_speed_mps: 0.20,
};

pub static LUBA4_AWD: MowerModelProfile = MowerModelProfile {
    slug: "luba4-awd",
    display_name: "Mammotion LUBA 4 AWD (3000F / 6000F / 12000F)",
    series: "LUBA 4 AWD",
    internal_codes: &["HM610", "LB4RK3576"],
    middleware_id: "LB4RK3576MidWare",
    soc: SocFamily::RockchipRk3576,
    sensors: NavSensorStack::Lidar3dStereoVision,
    tier: SupportTier::Tier2KinematicsReady,
    board_id: None,
    product_int_model: None,
    robot_length_m: 0.706,
    robot_width_m: 0.561,
    robot_height_m: 0.29,
    wheel_base_m: 0.402,
    wheel_radius_m: 0.095,
    rotation_center_offset_m: 0.225,
    blade_width_m: 0.428,
    cutting_height_min_mm: 25,
    cutting_height_max_mm: 95,
    stereo_baseline_m: 0.080,
    undock_distance_m: 1.30,
    docking_speed_mps: 0.20,
};

static ALL_MODELS: &[MowerModelProfile] = &[
    YUKA_MINI2_800_LIDAR,
    YUKA_MINI_VISION,
    YUKA_LIDAR,
    LUBA_MINI2_AWD_LIDAR,
    LUBA2_AWD_LIDAR,
    LUBA3_AWD,
    LUBA4_AWD,
];

pub fn all_mower_models() -> &'static [MowerModelProfile] {
    ALL_MODELS
}

pub fn default_mower_model() -> &'static MowerModelProfile {
    &ALL_MODELS[0]
}

/// Look up a mower profile by slug, legacy alias (`yuka-mini2`), or internal code (`MN260`, `HM432`, etc.).
pub fn find_mower_model(query: &str) -> Option<&'static MowerModelProfile> {
    let q = query.trim();
    if q.is_empty() {
        return None;
    }
    if q.eq_ignore_ascii_case("yuka-mini2") {
        return Some(&ALL_MODELS[0]);
    }
    ALL_MODELS.iter().find(|m| {
        m.slug.eq_ignore_ascii_case(q)
            || m.middleware_id.eq_ignore_ascii_case(q)
            || m.internal_codes
                .iter()
                .any(|c| c.eq_ignore_ascii_case(q))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registry_contains_seven_unique_models_and_resolves_aliases() {
        let models = all_mower_models();
        assert_eq!(models.len(), 7);
        assert_eq!(default_mower_model().slug, "yuka-mini2-800-lidar");
        assert_eq!(
            find_mower_model("yuka-mini2").map(|m| m.slug),
            Some("yuka-mini2-800-lidar")
        );
        assert_eq!(
            find_mower_model("MN26002").map(|m| m.slug),
            Some("yuka-mini2-800-lidar")
        );
        assert_eq!(
            find_mower_model("hm432").map(|m| m.slug),
            Some("luba-mini2-awd-lidar")
        );
        assert_eq!(
            find_mower_model("LB4RK3576").map(|m| m.soc),
            Some(SocFamily::RockchipRk3576)
        );
        assert!(find_mower_model("does-not-exist").is_none());

        for (i, a) in models.iter().enumerate() {
            assert!(a.robot_length_m > 0.4 && a.robot_width_m > 0.3);
            assert!(a.cutting_height_min_mm < a.cutting_height_max_mm);
            for b in &models[i + 1..] {
                assert_ne!(a.slug, b.slug);
            }
        }

        let shield = default_mower_model().to_obstacle_shield_config();
        assert!((shield.robot_center_x_m - 0.175).abs() < 1e-6);
        assert!((shield.robot_length_m - 0.56).abs() < 1e-6);
        let nav = default_mower_model().to_navigator_config();
        assert!((nav.undock_distance_m - 1.30).abs() < 1e-6);
        assert!((nav.docking_speed_mps - 0.20).abs() < 1e-6);
    }
}
