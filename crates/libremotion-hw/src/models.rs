use libremotion_nav::{NavigatorConfig, ObstacleShieldConfig};
use serde::Serialize;

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum SocFamily {
    HorizonX3,
    HorizonX5,
    RockchipRk3576,
}

impl SocFamily {
    pub const fn as_str(self) -> &'static str {
        match self {
            SocFamily::HorizonX3 => "horizon-x3",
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
    TriFusionMid360StereoRtk,
}

impl NavSensorStack {
    pub const fn as_str(self) -> &'static str {
        match self {
            NavSensorStack::Lidar3dStereoVision => "3d-lidar+stereo-vision",
            NavSensorStack::StereoVisionNetRtk => "stereo-vision+netrtk",
            NavSensorStack::TriFusionMid360StereoRtk => "360-lidar+stereo-vision+rtk",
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
    pub bsp_id: Option<&'static str>,
    pub chassis_mcu: &'static str,
    pub product_keys: &'static [&'static str],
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
    pub max_mow_speed_mps: f64,
}

impl MowerModelProfile {
    /// Convert this model's physical dimensions into a rear-axle FLU `ObstacleShieldConfig`.
    pub fn to_obstacle_shield_config(&self) -> ObstacleShieldConfig {
        ObstacleShieldConfig {
            robot_length_m: self.robot_length_m,
            robot_width_m: self.robot_width_m,
            robot_height_m: self.robot_height_m,
            robot_center_x_m: self.rotation_center_offset_m,
            max_height_m: (self.robot_height_m + 0.55).clamp(0.75, 0.95),
            voxel_leaf_size_m: 0.12,
            min_points_per_voxel: 3,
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

/// Static hardware profile for a Mammotion RTK reference base station family.
#[derive(Debug, Clone, Copy, Serialize)]
pub struct RtkStationProfile {
    pub slug: &'static str,
    pub display_name: &'static str,
    pub model_codes: &'static [&'static str],
    pub mcu_or_soc: &'static str,
    pub gnss_chip: &'static str,
    pub radio_link: &'static str,
    pub product_keys: &'static [&'static str],
    pub usb_baud: Option<u32>,
    pub notes: &'static str,
}

pub static YUKA_MINI2_800_LIDAR: MowerModelProfile = MowerModelProfile {
    slug: "yuka-mini2-800-lidar",
    display_name: "Mammotion YUKA mini 2 (800 / 1000 LiDAR)",
    series: "YUKA mini 2",
    internal_codes: &[
        "MN260",
        "MN26002",
        "MN26003",
        "YMNX5R",
        "HM020060YKMNL10",
        "103",
        "118",
        "120",
        "136",
        "162",
        "YUKA mini 2 800 LiDAR",
        "YUKA mini 2 1000",
        "YUKA mini 2 1000H",
        "YUKA mini 2 2000R",
        "YUKA mini 1000 LIDAR",
    ],
    middleware_id: "YMNX5RMidware",
    bsp_id: Some("YMNX5RBsp"),
    chassis_mcu: "STM32H5",
    product_keys: &["5BMtap5Q3Yq", "a1OWGO8WXbh", "a1s6znKxGvI"],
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
    max_mow_speed_mps: 1.0,
};

pub static YUKA_MINI_VISION: MowerModelProfile = MowerModelProfile {
    slug: "yuka-mini-vision",
    display_name: "Mammotion YUKA mini / mini 2 Vision (500 / 700 / 800)",
    series: "YUKA mini",
    internal_codes: &[
        "MN231",
        "MN26001",
        "135",
        "HM020080YKMINI05",
        "HM020080YKMINI06",
        "HM020080YKMINI07",
        "HM020080YKMINI08",
        "HM020080YKMINI09",
        "HM020080YKMINIV07",
        "HM020080YKMINIV08",
        "HM020080YKMINIV09",
        "HM050090YKMINI05H",
        "HM050090YKMINI06H",
        "HM050090YKMINI07H",
        "HM050090YKMINI08H",
        "YUKA mini 500",
        "YUKA mini 600",
        "YUKA mini 700",
        "YUKA mini 800",
        "YUKA mini Vision 500",
        "YUKA mini Vision 700",
        "YUKA mini Vision 800",
        "YUKA mini 2 500",
        "YUKA mini 2 800",
    ],
    middleware_id: "YMNX5RMidware",
    bsp_id: None,
    chassis_mcu: "STM32H5",
    product_keys: &[
        "USpE46bNTC7",
        "a1jFe8HzcDb",
        "a16cz0iXgUJ",
        "pdA6uJrBfjz",
        "8xMGQS6DESC",
        "a1biqVGvxrE",
        "a1BqmEWMRbX",
    ],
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
    max_mow_speed_mps: 0.6,
};

pub static YUKA_LIDAR: MowerModelProfile = MowerModelProfile {
    slug: "yuka-lidar",
    display_name: "Mammotion YUKA (600 / 1000 / 1500 / 2000 LiDAR)",
    series: "YUKA",
    internal_codes: &[
        "MN232",
        "MN101",
        "MN100",
        "100",
        "117",
        "MN100X5Midware",
        "MN23201",
        "MN23202",
        "MN23203",
        "MN23204",
        "MN23205",
        "MN10101_EZYMOW_800_LIDAR",
    ],
    middleware_id: "MN101X5Midware",
    bsp_id: None,
    chassis_mcu: "STM32H5",
    product_keys: &["rBGTwYhfhyY", "NnbeYtaEUGE"],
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
    max_mow_speed_mps: 0.6,
};

pub static LUBA_MINI2_AWD_LIDAR: MowerModelProfile = MowerModelProfile {
    slug: "luba-mini2-awd-lidar",
    display_name: "Mammotion LUBA mini / mini 2 AWD (800 / 1000 / 1500 / 2000 LiDAR)",
    series: "LUBA mini AWD",
    internal_codes: &[
        "HM432",
        "HM434",
        "LMNX5A",
        "HM434X5MW",
        "56",
        "70",
        "106",
        "129",
        "130",
        "131",
        "132",
        "133",
        "149",
        "HM020065LB2MINIAWD12OMNILD",
        "HM020065LB2MINIAWDL10OMNI",
        "HM020065LB2MINIAWDL20OMNI",
        "HM020065LB2MINIAWDLA20OMNI",
        "LUBA mini AWD LiDAR",
        "LUBA mini AWD 360 LIDAR 1500",
        "LUBA mini AWD 360 LIDAR 1500H",
        "LUBA mini AWD 360 LIDAR 2000",
        "LUBA mini AWD LIDAR 1000",
        "LUBA mini AWD LIDAR 2000",
    ],
    middleware_id: "LMNX5AMidWare",
    bsp_id: None,
    chassis_mcu: "STM32H5",
    product_keys: &[
        "CDYuKXTYrSP",
        "a1YbcqQYFv2",
        "FpstPz2SpwH",
        "a1jDMfG2Fgj",
        "a1vtZq9LUFS",
    ],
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
    max_mow_speed_mps: 0.6,
};

pub static LUBA2_AWD_X3: MowerModelProfile = MowerModelProfile {
    slug: "luba2-awd-x3",
    display_name: "Mammotion LUBA 2 AWD X / Pro (3000X / 5000X / 10000X)",
    series: "LUBA 2 AWD X",
    internal_codes: &[
        "HM441",
        "VP",
        "LB2PX3",
        "HM030070LB2PAWD30OMNI",
        "HM060100LB2PAWD30OMNIH",
        "HM030070LB2PAWD50OMNI",
        "HM060100LB2PAWD50OMNIH",
        "HM030070LB2PAWD100OMNI",
        "HM060100LB2PAWD100OMNIH",
        "LUBA 2 AWD 3000X",
        "LUBA 2 AWD 3000HX",
        "LUBA 2 AWD 5000X",
        "LUBA 2 AWD 5000HX",
        "LUBA 2 AWD 10000X",
        "LUBA 2 AWD 10000HX",
        "LUBA2_PRO_AWD_3000",
        "LUBA2_PRO_AWD_5000",
        "LUBA2_PRO_AWD_10000",
    ],
    middleware_id: "LB2PX3Midware",
    bsp_id: Some("LB2PX3Bsp"),
    chassis_mcu: "STM32H562",
    product_keys: &["ATyVu9QkAdX", "a1pHsTqyoPR", "a1mb8v6tnAa"],
    soc: SocFamily::HorizonX3,
    sensors: NavSensorStack::StereoVisionNetRtk,
    tier: SupportTier::Tier2KinematicsReady,
    board_id: None,
    product_int_model: None,
    robot_length_m: 0.69,
    robot_width_m: 0.52,
    robot_height_m: 0.28,
    wheel_base_m: 0.35,
    wheel_radius_m: 0.085,
    rotation_center_offset_m: 0.215,
    blade_width_m: 0.37,
    cutting_height_min_mm: 30,
    cutting_height_max_mm: 70,
    stereo_baseline_m: 0.09,
    undock_distance_m: 1.30,
    docking_speed_mps: 0.20,
    max_mow_speed_mps: 1.0,
};

pub static LUBA3_AWD: MowerModelProfile = MowerModelProfile {
    slug: "luba3-awd",
    display_name: "Mammotion LUBA 3 AWD (1500 / 3000 / 5000 / 10000 Tri-Fusion)",
    series: "LUBA 3 AWD",
    internal_codes: &[
        "HM442",
        "VA",
        "LB2PLX5",
        "LUBA2_AWD_LIDAR",
        "HM025070LB2PAWDL10OMNI",
        "HM055100LB2PAWDL10OMNIH",
        "HM025070LB2PAWDL30OMNI",
        "HM055100LB2PAWDL30OMNIH",
        "HM025070LB2PAWDL50OMNI",
        "HM055100LB2PAWDL50OMNIH",
        "HM025070LB2PAWDL100OMNI",
        "HM055100LB2PAWDL100OMNIH",
        "HM030080LB2PAWD30OMNI",
        "LUBA 3 AWD 1500",
        "LUBA 3 AWD 1500H",
        "LUBA 3 AWD 3000",
        "LUBA 3 AWD 3000H",
        "LUBA 3 AWD 5000",
        "LUBA 3 AWD 5000H",
        "LUBA 3 AWD 10000",
        "LUBA 3 AWD 10000H",
        "LUBA AWD 3000 Vision",
        "61",
        "62",
        "63",
        "64",
        "65",
        "66",
        "67",
        "68",
        "91",
        "104",
        "107",
        "108",
        "109",
        "110",
        "111",
        "112",
        "113",
        "114",
        "115",
        "116",
        "119",
        "121",
        "122",
        "123",
        "124",
        "146",
        "147",
        "148",
    ],
    middleware_id: "LB2PLX5MidWare",
    bsp_id: Some("LB2PLX5Bsp"),
    chassis_mcu: "STM32H562",
    product_keys: &["uY54W5rM8YH", "a1Ce85210Be", "a1BBOJnnjb9"],
    soc: SocFamily::HorizonX5,
    sensors: NavSensorStack::TriFusionMid360StereoRtk,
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
    max_mow_speed_mps: 1.0,
};

pub static LUBA2_AWD_LIDAR: MowerModelProfile = MowerModelProfile {
    slug: "luba2-awd-lidar",
    display_name: "Mammotion LUBA 2 AWD LiDAR (1500 / 3000 / 5000 / 10000, LB2PLX5)",
    series: "LUBA 2 AWD",
    internal_codes: &[
        "LB2PLX5",
        "LUBA2",
        "LUBA2_AWD_LIDAR_1500",
        "LUBA2_AWD_LIDAR_3000",
        "LUBA2_AWD_LIDAR_5000",
        "LUBA2_AWD_LIDAR_10000",
        "LUBA 2 AWD LiDAR 1000",
        "LUBA 2 AWD LiDAR 1000H",
        "LUBA 2 AWD LiDAR 3000",
        "LUBA 2 AWD LiDAR 3000H",
        "LUBA 2 AWD LiDAR 5000",
        "LUBA 2 AWD LiDAR 5000H",
        "LUBA 2 AWD LiDAR 10000",
        "LUBA 2 AWD LiDAR 10000H",
    ],
    middleware_id: "LB2PLX5MidWare",
    bsp_id: Some("LB2PLX5Bsp"),
    chassis_mcu: "STM32H562",
    product_keys: &["uY54W5rM8YH", "a1Ce85210Be", "a1BBOJnnjb9"],
    soc: SocFamily::HorizonX5,
    sensors: NavSensorStack::TriFusionMid360StereoRtk,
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
    max_mow_speed_mps: 1.0,
};

pub static LUBA4_AWD: MowerModelProfile = MowerModelProfile {
    slug: "luba4-awd",
    display_name: "Mammotion LUBA 4 AWD (3000F / 6000F / 12000F)",
    series: "LUBA 4 AWD",
    internal_codes: &[
        "HM610",
        "LB4RK3576",
        "137",
        "138",
        "139",
        "143",
        "144",
        "LUBA 4 AWD 3000",
        "LUBA 4 AWD 5000",
        "LUBA 4 AWD 10000",
        "LUBA 4 Pro AWD 3000",
        "HM610_3000",
        "HM610_6000",
        "HM610_12000",
    ],
    middleware_id: "LB4RK3576MidWare",
    bsp_id: None,
    chassis_mcu: "STM32H5",
    product_keys: &[],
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
    max_mow_speed_mps: 1.0,
};

pub static RTK0001_LUBA1: RtkStationProfile = RtkStationProfile {
    slug: "rtk0001-luba1",
    display_name: "Mammotion RTK Reference Station V1 (LUBA 1 / RTK0001)",
    model_codes: &["RTK0001", "HMRTKV1", "RtkRefStationV1", "RTK1"],
    mcu_or_soc: "STM32G070 / STM32G071",
    gnss_chip: "Unicorecomm UM980",
    radio_link: "E22 LoRa (sub-GHz ISM)",
    product_keys: &["a1qXkZ5P39W", "a1Nc68bGZzX"],
    usb_baud: Some(230_400),
    notes: "Legacy V1 base station paired with LUBA 1 AWD. Primary USB baud 230400 (115200 fallback) verified from LubaBaseStationUpgrade bytecode.",
};

pub static RTK310_MN320: RtkStationProfile = RtkStationProfile {
    slug: "rtk310-mn320",
    display_name: "Mammotion RTK Reference Station V2 / RTK310 (MN320)",
    model_codes: &["RTK310", "RTK300", "RTK301", "MN320", "HMRTKV2", "SolarRtkV2"],
    mcu_or_soc: "ESP32-S3",
    gnss_chip: "Unicorecomm UM960E",
    radio_link: "Sub-GHz ISM LoRa",
    product_keys: &["a1wIIUUdAMX", "a1mGLcddn4u", "a1NfZqdSREf", "a1ZuQVL7UiN"],
    usb_baud: None,
    notes: "Second-generation reference station used with LUBA mini and YUKA series. Includes RTK300/RTK301/RTK310 product type codes; USB baud rate unconfirmed.",
};

pub static RTK3_RBS03: RtkStationProfile = RtkStationProfile {
    slug: "rtk3-rbs03",
    display_name: "Mammotion RTK3 Reference Station (RBS03A0 / A1 / A2)",
    model_codes: &["RBS03", "RBS03A0", "RBS03A1", "RBS03A2", "RTK3"],
    mcu_or_soc: "STM32 + LoRa transceiver (exact revision unconfirmed)",
    gnss_chip: "Unicorecomm UM960 / UM980",
    radio_link: "25-channel FHSS LoRa (SF7, BW 250 kHz, CR 4/5, sync 0x12, preamble 16, 1.0 MHz spacing, 600 ms dwell / 15 s cycle, RTCM3 + CRC16/MODBUS)",
    product_keys: &["a1wIIUUdAMX", "a1mGLcddn4u"],
    usb_baud: None,
    notes: "Proprietary frequency-hopping RTCM3 broadcast link documented by mammotion-rtk-lora. Shares RTK3 product keys with RTK310.",
};

static ALL_MODELS: &[MowerModelProfile] = &[
    YUKA_MINI2_800_LIDAR,
    YUKA_MINI_VISION,
    YUKA_LIDAR,
    LUBA_MINI2_AWD_LIDAR,
    LUBA2_AWD_X3,
    LUBA3_AWD,
    LUBA2_AWD_LIDAR,
    LUBA4_AWD,
];

static ALL_RTK_MODELS: &[RtkStationProfile] = &[RTK0001_LUBA1, RTK310_MN320, RTK3_RBS03];

pub fn all_mower_models() -> &'static [MowerModelProfile] {
    ALL_MODELS
}

pub fn default_mower_model() -> &'static MowerModelProfile {
    &ALL_MODELS[0]
}

pub fn all_rtk_models() -> &'static [RtkStationProfile] {
    ALL_RTK_MODELS
}

/// Look up a mower profile by slug, legacy alias (`yuka-mini2`), internal code,
/// `extMod` name, middleware/BSP identifier, or Aliyun/MaIoT `productKey`.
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
            || m.bsp_id.is_some_and(|b| b.eq_ignore_ascii_case(q))
            || m.internal_codes
                .iter()
                .any(|c| c.eq_ignore_ascii_case(q))
            || m.product_keys.iter().any(|k| k.eq_ignore_ascii_case(q))
    })
}

/// Look up an RTK reference station profile by slug, model code, or `productKey`.
pub fn find_rtk_model(query: &str) -> Option<&'static RtkStationProfile> {
    let q = query.trim();
    if q.is_empty() {
        return None;
    }
    ALL_RTK_MODELS.iter().find(|r| {
        r.slug.eq_ignore_ascii_case(q)
            || r.model_codes.iter().any(|c| c.eq_ignore_ascii_case(q))
            || r.product_keys.iter().any(|k| k.eq_ignore_ascii_case(q))
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn registry_contains_eight_unique_models_and_resolves_aliases() {
        let models = all_mower_models();
        assert_eq!(models.len(), 8);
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
            find_mower_model("5BMtap5Q3Yq").map(|m| m.slug),
            Some("yuka-mini2-800-lidar")
        );
        assert_eq!(
            find_mower_model("YMNX5RBsp").map(|m| m.slug),
            Some("yuka-mini2-800-lidar")
        );
        assert_eq!(
            find_mower_model("hm432").map(|m| m.slug),
            Some("luba-mini2-awd-lidar")
        );
        assert_eq!(
            find_mower_model("hm442").map(|m| m.slug),
            Some("luba3-awd")
        );
        assert_eq!(
            find_mower_model("uY54W5rM8YH").map(|m| m.slug),
            Some("luba3-awd")
        );
        assert_eq!(
            find_mower_model("uY54W5rM8YH").map(|m| m.sensors),
            Some(NavSensorStack::TriFusionMid360StereoRtk)
        );
        assert_eq!(
            find_mower_model("LUBA 3 AWD 5000").map(|m| m.slug),
            Some("luba3-awd")
        );
        assert_eq!(
            find_mower_model("luba2-awd-lidar").map(|m| m.middleware_id),
            Some("LB2PLX5MidWare")
        );
        assert_eq!(
            find_mower_model("hm441").map(|m| m.slug),
            Some("luba2-awd-x3")
        );
        assert_eq!(
            find_mower_model("ATyVu9QkAdX").map(|m| m.soc),
            Some(SocFamily::HorizonX3)
        );
        assert_eq!(
            find_mower_model("LB2PX3Bsp").map(|m| m.slug),
            Some("luba2-awd-x3")
        );
        assert_eq!(
            find_mower_model("LUBA 2 AWD 5000X").map(|m| m.slug),
            Some("luba2-awd-x3")
        );
        assert_eq!(
            find_mower_model("LB4RK3576").map(|m| m.soc),
            Some(SocFamily::RockchipRk3576)
        );
        assert!(find_mower_model("does-not-exist").is_none());

        for (i, a) in models.iter().enumerate() {
            assert!(a.robot_length_m > 0.4 && a.robot_width_m > 0.3);
            assert!(a.cutting_height_min_mm < a.cutting_height_max_mm);
            assert!(a.max_mow_speed_mps >= 0.5 && a.max_mow_speed_mps <= 2.0);
            assert!(!a.chassis_mcu.is_empty());
            for b in &models[i + 1..] {
                assert_ne!(a.slug, b.slug);
            }
        }

        let shield = default_mower_model().to_obstacle_shield_config();
        assert!((shield.robot_center_x_m - 0.175).abs() < 1e-6);
        assert!((shield.robot_length_m - 0.56).abs() < 1e-6);
        assert!((shield.max_height_m - 0.80).abs() < 1e-6);
        assert_eq!(shield.min_points_per_voxel, 3);
        let nav = default_mower_model().to_navigator_config();
        assert!((nav.undock_distance_m - 1.30).abs() < 1e-6);
        assert!((nav.docking_speed_mps - 0.20).abs() < 1e-6);
    }

    #[test]
    fn rtk_registry_resolves_models_and_product_keys() {
        let rtks = all_rtk_models();
        assert_eq!(rtks.len(), 3);
        assert_eq!(
            find_rtk_model("RTK0001").map(|r| r.slug),
            Some("rtk0001-luba1")
        );
        assert_eq!(
            find_rtk_model("a1qXkZ5P39W").map(|r| r.slug),
            Some("rtk0001-luba1")
        );
        assert_eq!(
            find_rtk_model("MN320").map(|r| r.slug),
            Some("rtk310-mn320")
        );
        assert_eq!(
            find_rtk_model("RBS03A1").map(|r| r.slug),
            Some("rtk3-rbs03")
        );
        assert_eq!(
            find_rtk_model("a1wIIUUdAMX").map(|r| r.slug),
            Some("rtk310-mn320")
        );
        assert!(find_rtk_model("unknown-rtk").is_none());
    }
}
