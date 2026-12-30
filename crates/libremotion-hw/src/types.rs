use libremotion_map::Point2;
use serde::{Deserialize, Serialize};
use std::fmt;

#[derive(Debug)]
pub struct HardwareError(pub String);

impl fmt::Display for HardwareError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for HardwareError {}

impl From<libremotion_map::MapError> for HardwareError {
    fn from(e: libremotion_map::MapError) -> Self {
        HardwareError(e.to_string())
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum MowerMode {
    Docked,
    Mowing,
    Paused,
    Returning,
    Error,
}

impl MowerMode {
    pub fn as_str(&self) -> &'static str {
        match self {
            MowerMode::Docked => "docked",
            MowerMode::Mowing => "mowing",
            MowerMode::Paused => "paused",
            MowerMode::Returning => "returning",
            MowerMode::Error => "error",
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq, Eq)]
#[serde(rename_all = "snake_case")]
pub enum RainTactics {
    Continue,
    ReturnAndPause,
    Delay,
}

impl RainTactics {
    pub fn as_label(&self) -> &'static str {
        match self {
            RainTactics::Continue => "Continue",
            RainTactics::ReturnAndPause => "Return & Pause",
            RainTactics::Delay => "Delay",
        }
    }

    pub fn from_label(s: &str) -> Self {
        match s.trim().to_ascii_lowercase().as_str() {
            "return & pause" | "return_and_pause" | "1" => RainTactics::ReturnAndPause,
            "delay" | "2" => RainTactics::Delay,
            _ => RainTactics::Continue,
        }
    }

    pub fn to_code(&self) -> i64 {
        match self {
            RainTactics::Continue => 0,
            RainTactics::ReturnAndPause => 1,
            RainTactics::Delay => 2,
        }
    }

    pub fn from_code(code: i64) -> Self {
        match code {
            1 => RainTactics::ReturnAndPause,
            2 => RainTactics::Delay,
            _ => RainTactics::Continue,
        }
    }
}

#[derive(Debug, Clone, Copy, Serialize, Deserialize, Default)]
pub struct Pose2D {
    pub x: f64,
    pub y: f64,
    /// Heading in radians.
    pub yaw: f64,
}

impl Pose2D {
    pub fn yaw_deg(&self) -> f64 {
        self.yaw.to_degrees()
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ZoneSummary {
    pub id: i64,
    pub name: String,
    pub area_m2: f64,
    pub perimeter_m: f64,
    pub vertex_count: usize,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MowerSettings {
    pub cutting_height_mm: u8,
    pub mowing_speed_mps: f64,
    pub path_spacing_cm: u8,
    pub mowing_angle_deg: f64,
    pub border_laps: u8,
    pub animal_friendly_mode: bool,
    pub rain_protection: bool,
    pub rain_tactics: RainTactics,
    pub headlights: bool,
    pub target_zone: String,
    #[serde(default)]
    pub blades_armed: bool,
}

impl Default for MowerSettings {
    fn default() -> Self {
        Self {
            cutting_height_mm: 55,
            mowing_speed_mps: 0.4,
            path_spacing_cm: 12,
            mowing_angle_deg: 90.0,
            border_laps: 2,
            animal_friendly_mode: true,
            rain_protection: false,
            rain_tactics: RainTactics::Continue,
            headlights: false,
            target_zone: "All Zones".to_string(),
            blades_armed: false,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MowerState {
    pub mode: MowerMode,
    pub docked: bool,
    pub charging: bool,
    pub mowing_active: bool,
    pub rain_protection_active: bool,
    pub error_present: bool,
    pub error_code: i32,
    pub error_message: String,
    pub battery_pct: f32,
    pub battery_voltage: f32,
    pub blade_rpm: f32,
    pub ground_speed_mps: f32,
    pub progress_pct: f32,
    pub total_lawn_area_m2: f64,
    pub active_zone_count: usize,
    pub active_zone_name: String,
    pub lidar_map_points: usize,
    pub pose: Pose2D,
    pub settings: MowerSettings,
    pub zones: Vec<ZoneSummary>,
    pub has_interrupted_task: bool,
    pub backend_name: String,
    pub completed_trail_sample: Vec<Point2>,
    #[serde(default)]
    pub localization_confidence: f32,
    #[serde(default)]
    pub cross_track_error_m: f32,
    #[serde(default)]
    pub nearest_obstacle_m: f32,
    #[serde(default)]
    pub nav_phase: String,
    #[serde(default)]
    pub bumper_active: bool,
    #[serde(default)]
    pub lifted: bool,
    #[serde(default)]
    pub camera_ready: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ManualDriveCmd {
    pub linear: f64,
    pub angular: f64,
    pub blades: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "action", rename_all = "snake_case")]
pub enum MowerCommand {
    StartMowing,
    MowZone { zone_id: i64 },
    Pause,
    Stop,
    ReturnToDock,
    ResumeInterrupted,
    ManualDrive {
        linear: f64,
        angular: f64,
        blades: bool,
    },
}

#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(tag = "param", content = "value", rename_all = "snake_case")]
pub enum ParamUpdate {
    CuttingHeightMm(u8),
    MowingSpeedMps(f64),
    PathSpacingCm(u8),
    MowingAngleDeg(f64),
    BorderLaps(u8),
    AnimalFriendlyMode(bool),
    RainProtection(bool),
    RainTactics(RainTactics),
    Headlights(bool),
    TargetZone(String),
    BladesArmed(bool),
}
