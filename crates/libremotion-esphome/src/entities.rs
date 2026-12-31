use crate::proto::{
    ProtoWriter, MSG_BINARY_SENSOR_STATE_RESPONSE, MSG_LIST_ENTITIES_BINARY_SENSOR_RESPONSE,
    MSG_LIST_ENTITIES_BUTTON_RESPONSE, MSG_LIST_ENTITIES_CAMERA_RESPONSE,
    MSG_LIST_ENTITIES_NUMBER_RESPONSE, MSG_LIST_ENTITIES_SELECT_RESPONSE,
    MSG_LIST_ENTITIES_SENSOR_RESPONSE, MSG_LIST_ENTITIES_SERVICES_RESPONSE,
    MSG_LIST_ENTITIES_SWITCH_RESPONSE, MSG_LIST_ENTITIES_TEXT_SENSOR_RESPONSE,
    MSG_NUMBER_STATE_RESPONSE, MSG_SELECT_STATE_RESPONSE, MSG_SENSOR_STATE_RESPONSE,
    MSG_SWITCH_STATE_RESPONSE, MSG_TEXT_SENSOR_STATE_RESPONSE,
};
use libremotion_hw::{MowerState, RainTactics};

/// Stable FNV-1a 32-bit key matching ESPHome entity key conventions.
pub fn entity_key(object_id: &str) -> u32 {
    let mut hash: u32 = 0x811c_9dc5;
    for b in object_id.bytes() {
        hash ^= b as u32;
        hash = hash.wrapping_mul(0x0100_0193);
    }
    if hash == 0 {
        1
    } else {
        hash
    }
}

// Well-known entity keys.
pub const OID_BATTERY_PCT: &str = "battery_percent";
pub const OID_BATTERY_VOLTAGE: &str = "battery_voltage";
pub const OID_BLADE_RPM: &str = "blade_rpm";
pub const OID_GROUND_SPEED: &str = "ground_speed";
pub const OID_PROGRESS_PCT: &str = "mowing_progress";
pub const OID_LAWN_AREA: &str = "total_lawn_area";
pub const OID_ZONE_COUNT: &str = "active_zone_count";
pub const OID_LIDAR_POINTS: &str = "lidar_map_points";
pub const OID_POSE_X: &str = "pose_x";
pub const OID_POSE_Y: &str = "pose_y";
pub const OID_POSE_YAW: &str = "heading_yaw";
pub const OID_ERROR_CODE: &str = "last_error_code";
pub const OID_LOC_CONFIDENCE: &str = "localization_confidence";
pub const OID_CROSS_TRACK_ERR: &str = "cross_track_error";
pub const OID_NEAREST_OBSTACLE: &str = "nearest_obstacle";
pub const OID_GPS_LAT: &str = "gps_latitude";
pub const OID_GPS_LON: &str = "gps_longitude";
pub const OID_WIFI_RSSI: &str = "wifi_rssi";

pub const OID_MOWER_STATE: &str = "mower_state";
pub const OID_ACTIVE_ZONE: &str = "active_zone_name";
pub const OID_NAV_PHASE: &str = "nav_phase";
pub const OID_ERROR_TEXT: &str = "last_error_message";

pub const OID_BIN_DOCKED: &str = "docked";
pub const OID_BIN_CHARGING: &str = "charging";
pub const OID_BIN_MOWING: &str = "mowing_active";
pub const OID_BIN_RAIN_PROT: &str = "rain_protection_active";
pub const OID_BIN_ERROR: &str = "error_present";
pub const OID_BIN_CAM_READY: &str = "camera_ready";
pub const OID_BIN_BUMPER: &str = "bumper_active";
pub const OID_BIN_LIFTED: &str = "lifted";

pub const OID_BTN_START: &str = "start_mowing";
pub const OID_BTN_PAUSE: &str = "pause_mowing";
pub const OID_BTN_STOP: &str = "stop_mowing";
pub const OID_BTN_DOCK: &str = "return_to_dock";
pub const OID_BTN_RESUME: &str = "resume_interrupted_task";
pub const OID_BTN_RELOCALIZE: &str = "relocalize_ndt";
pub const OID_BTN_AI_TRIAGE_NOW: &str = "ai_triage_now";

pub const OID_NUM_HEIGHT: &str = "cutting_height";
pub const OID_NUM_SPEED: &str = "mowing_speed";
pub const OID_NUM_SPACING: &str = "path_spacing";
pub const OID_NUM_ANGLE: &str = "mowing_angle";
pub const OID_NUM_BORDER_LAPS: &str = "border_laps";

pub const OID_SEL_ZONE: &str = "target_zone";
pub const OID_SEL_RAIN_TACTICS: &str = "rain_tactics";

pub const OID_SW_ANIMAL: &str = "animal_friendly_mode";
pub const OID_SW_RAIN_PROT: &str = "rain_protection";
pub const OID_SW_HEADLIGHTS: &str = "headlights";
pub const OID_SW_AUTO_HEADLIGHTS: &str = "auto_headlights";
pub const OID_SW_BLADES_ARMED: &str = "blades_armed";
pub const OID_SW_REVERSE_SAFETY: &str = "reverse_safety_mode";
pub const OID_SW_CHILD_PROT: &str = "child_protection";
pub const OID_SW_MAMMOTION_CLOUD: &str = "mammotion_cloud_bridge";
pub const OID_SW_MAMMOTION_BLE: &str = "mammotion_ble_bridge";
pub const OID_SW_MAMMOTION_PAIRING: &str = "mammotion_ble_pairing";
pub const OID_MAMMOTION_STATUS: &str = "mammotion_bridge_status";
pub const OID_SW_AI_TRIAGE: &str = "ai_obstacle_triage";
pub const OID_AI_LAST_VERDICT: &str = "ai_last_verdict";

pub const OID_CAMERA_MAP: &str = "live_garden_map";
pub const OID_CAMERA_FRONT: &str = "front_camera";

// ESPHome bidirectional user service names.
pub const SVC_GET_FULL_STATE: &str = "get_full_state";
pub const SVC_MOW_ZONE: &str = "mow_zone";
pub const SVC_MANUAL_DRIVE: &str = "manual_drive";
pub const SVC_SAVE_MAP_LAYER: &str = "save_map_layer";
pub const SVC_SAVE_SCHEDULES: &str = "save_schedules";
pub const SVC_SET_GPS_ANCHOR: &str = "set_gps_anchor";
pub const SVC_PREVIEW_PLAN: &str = "preview_plan";

pub const ARG_TYPE_BOOL: u32 = 0;
pub const ARG_TYPE_INT: u32 = 1;
pub const ARG_TYPE_FLOAT: u32 = 2;
pub const ARG_TYPE_STRING: u32 = 3;

pub const SUPPORTS_RESPONSE_NONE: u32 = 0;
pub const SUPPORTS_RESPONSE_OPTIONAL: u32 = 1;
pub const SUPPORTS_RESPONSE_ONLY: u32 = 2;

pub struct EntityCatalog;

impl EntityCatalog {
    pub fn list_entities_frames(state: &MowerState) -> Vec<(u32, Vec<u8>)> {
        Self::list_entities_frames_with_hooks(state, None, None)
    }

    pub fn list_entities_frames_with_compat(
        state: &MowerState,
        compat: Option<&dyn crate::server::CompatBridgeHook>,
    ) -> Vec<(u32, Vec<u8>)> {
        Self::list_entities_frames_with_hooks(state, compat, None)
    }

    pub fn list_entities_frames_with_hooks(
        state: &MowerState,
        compat: Option<&dyn crate::server::CompatBridgeHook>,
        ai: Option<&dyn crate::server::AiBridgeHook>,
    ) -> Vec<(u32, Vec<u8>)> {
        let mut out = Vec::with_capacity(48);

        // Sensors (12).
        out.push(sensor_info(
            OID_BATTERY_PCT,
            "Battery",
            "mdi:battery",
            "%",
            1,
            "battery",
            1,
        ));
        out.push(sensor_info(
            OID_BATTERY_VOLTAGE,
            "Battery Voltage",
            "mdi:flash",
            "V",
            2,
            "voltage",
            1,
        ));
        out.push(sensor_info(
            OID_BLADE_RPM,
            "Blade RPM",
            "mdi:fan",
            "rpm",
            0,
            "",
            1,
        ));
        out.push(sensor_info(
            OID_GROUND_SPEED,
            "Ground Speed",
            "mdi:speedometer",
            "m/s",
            2,
            "speed",
            1,
        ));
        out.push(sensor_info(
            OID_PROGRESS_PCT,
            "Mowing Progress",
            "mdi:progress-check",
            "%",
            1,
            "",
            1,
        ));
        out.push(sensor_info(
            OID_LAWN_AREA,
            "Total Mapped Lawn Area",
            "mdi:texture-box",
            "m²",
            1,
            "area",
            0,
        ));
        out.push(sensor_info(
            OID_ZONE_COUNT,
            "Active Zone Count",
            "mdi:vector-polygon",
            "",
            0,
            "",
            0,
        ));
        out.push(sensor_info(
            OID_LIDAR_POINTS,
            "LiDAR Map Points",
            "mdi:dots-hexagon",
            "",
            0,
            "",
            0,
        ));
        out.push(sensor_info(
            OID_POSE_X,
            "Pose X",
            "mdi:axis-x-arrow",
            "m",
            2,
            "",
            1,
        ));
        out.push(sensor_info(
            OID_POSE_Y,
            "Pose Y",
            "mdi:axis-y-arrow",
            "m",
            2,
            "",
            1,
        ));
        out.push(sensor_info(
            OID_POSE_YAW,
            "Heading Yaw",
            "mdi:compass",
            "°",
            1,
            "",
            4,
        ));
        out.push(sensor_info(
            OID_ERROR_CODE,
            "Last Error Code",
            "mdi:alert-circle-outline",
            "",
            0,
            "",
            0,
        ));
        out.push(sensor_info(
            OID_LOC_CONFIDENCE,
            "Localization Confidence",
            "mdi:crosshairs-gps",
            "%",
            1,
            "",
            1,
        ));
        out.push(sensor_info(
            OID_CROSS_TRACK_ERR,
            "Cross-Track Error",
            "mdi:vector-polyline",
            "m",
            3,
            "distance",
            1,
        ));
        out.push(sensor_info(
            OID_NEAREST_OBSTACLE,
            "Nearest Obstacle",
            "mdi:radar",
            "m",
            2,
            "distance",
            1,
        ));
        out.push(sensor_info(
            OID_GPS_LAT,
            "GPS Latitude",
            "mdi:latitude",
            "°",
            6,
            "",
            1,
        ));
        out.push(sensor_info(
            OID_GPS_LON,
            "GPS Longitude",
            "mdi:longitude",
            "°",
            6,
            "",
            1,
        ));
        out.push(sensor_info(
            OID_WIFI_RSSI,
            "Wi-Fi Signal",
            "mdi:wifi",
            "dBm",
            0,
            "signal_strength",
            1,
        ));

        // Text Sensors (4).
        out.push(text_sensor_info(
            OID_MOWER_STATE,
            "Mower State",
            "mdi:robot-mower",
        ));
        out.push(text_sensor_info(
            OID_ACTIVE_ZONE,
            "Active Zone Name",
            "mdi:map-marker",
        ));
        out.push(text_sensor_info(
            OID_NAV_PHASE,
            "Navigation Phase",
            "mdi:compass-rose",
        ));
        out.push(text_sensor_info(
            OID_ERROR_TEXT,
            "Last Error Message",
            "mdi:alert-octagon-outline",
        ));

        // Binary Sensors (8).
        out.push(binary_sensor_info(OID_BIN_DOCKED, "Docked", "", "mdi:home-battery"));
        out.push(binary_sensor_info(
            OID_BIN_CHARGING,
            "Charging",
            "battery_charging",
            "mdi:battery-charging",
        ));
        out.push(binary_sensor_info(
            OID_BIN_MOWING,
            "Mowing Active",
            "running",
            "mdi:content-cut",
        ));
        out.push(binary_sensor_info(
            OID_BIN_RAIN_PROT,
            "Rain Protection Active",
            "moisture",
            "mdi:weather-rainy",
        ));
        out.push(binary_sensor_info(
            OID_BIN_ERROR,
            "Error Present",
            "problem",
            "mdi:alert",
        ));
        out.push(binary_sensor_info(
            OID_BIN_CAM_READY,
            "Camera Ready",
            "connectivity",
            "mdi:camera-iris",
        ));
        out.push(binary_sensor_info(
            OID_BIN_BUMPER,
            "Bumper Active",
            "problem",
            "mdi:car-brake-alert",
        ));
        out.push(binary_sensor_info(
            OID_BIN_LIFTED,
            "Lifted",
            "problem",
            "mdi:arrow-up-bold-circle-outline",
        ));

        // Buttons (6 + optional AI button).
        out.push(button_info(OID_BTN_START, "Start Mowing", "mdi:play"));
        out.push(button_info(OID_BTN_PAUSE, "Pause", "mdi:pause"));
        out.push(button_info(OID_BTN_STOP, "Stop", "mdi:stop"));
        out.push(button_info(OID_BTN_DOCK, "Return to Dock", "mdi:home-import-outline"));
        out.push(button_info(
            OID_BTN_RESUME,
            "Resume Interrupted Task",
            "mdi:play-pause",
        ));
        out.push(button_info(
            OID_BTN_RELOCALIZE,
            "Relocalize (LiDAR NDT)",
            "mdi:crosshairs-gps",
        ));

        // Numbers (5).
        out.push(number_info(
            OID_NUM_HEIGHT,
            "Cutting Height",
            "mdi:arrow-expand-vertical",
            "mm",
            20.0,
            70.0,
            1.0,
        ));
        out.push(number_info(
            OID_NUM_SPEED,
            "Mowing Speed",
            "mdi:speedometer",
            "m/s",
            0.2,
            0.6,
            0.05,
        ));
        out.push(number_info(
            OID_NUM_SPACING,
            "Path Spacing",
            "mdi:arrow-split-vertical",
            "cm",
            8.0,
            25.0,
            1.0,
        ));
        out.push(number_info(
            OID_NUM_ANGLE,
            "Mowing Angle",
            "mdi:angle-acute",
            "°",
            -180.0,
            180.0,
            5.0,
        ));
        out.push(number_info(
            OID_NUM_BORDER_LAPS,
            "Border Laps",
            "mdi:border-outside",
            "laps",
            0.0,
            8.0,
            1.0,
        ));

        // Selects (2).
        let mut zone_options = vec!["All Zones".to_string()];
        for z in &state.zones {
            zone_options.push(z.name.clone());
        }
        out.push(select_info(
            OID_SEL_ZONE,
            "Target Zone",
            "mdi:layers-outline",
            &zone_options,
        ));
        let rain_options = vec![
            RainTactics::Continue.as_label().to_string(),
            RainTactics::ReturnAndPause.as_label().to_string(),
            RainTactics::Delay.as_label().to_string(),
        ];
        out.push(select_info(
            OID_SEL_RAIN_TACTICS,
            "Rain Tactics",
            "mdi:weather-pouring",
            &rain_options,
        ));

        // Switches (6).
        out.push(switch_info(
            OID_SW_ANIMAL,
            "Animal-Friendly Mode",
            "mdi:hedgehog",
        ));
        out.push(switch_info(
            OID_SW_RAIN_PROT,
            "Rain Protection",
            "mdi:weather-rainy",
        ));
        out.push(switch_info(
            OID_SW_HEADLIGHTS,
            "Headlights",
            "mdi:car-light-high",
        ));
        out.push(switch_info(
            OID_SW_BLADES_ARMED,
            "Blades Armed (Live Cutter)",
            "mdi:saw-blade",
        ));
        out.push(switch_info(
            OID_SW_REVERSE_SAFETY,
            "Reverse Safety Mode",
            "mdi:backup-restore",
        ));
        out.push(switch_info(
            OID_SW_CHILD_PROT,
            "Child Protection",
            "mdi:human-child",
        ));
        out.push(switch_info(
            OID_SW_AUTO_HEADLIGHTS,
            "Auto Headlights (Darkness)",
            "mdi:lightbulb-auto",
        ));

        // Dual Cameras (2): live front optical camera + rendered 2D garden map.
        out.push(camera_info(
            OID_CAMERA_FRONT,
            "Front Camera",
            "mdi:camera",
        ));
        out.push(camera_info(
            OID_CAMERA_MAP,
            "Live Garden Map",
            "mdi:map",
        ));

        if compat.is_some() {
            out.push(switch_info(
                OID_SW_MAMMOTION_CLOUD,
                "Mammotion Cloud Bridge",
                "mdi:cloud-lock-outline",
            ));
            out.push(switch_info(
                OID_SW_MAMMOTION_BLE,
                "Mammotion BLE Bridge",
                "mdi:bluetooth-connect",
            ));
            out.push(switch_info(
                OID_SW_MAMMOTION_PAIRING,
                "Mammotion BLE Pairing Window",
                "mdi:bluetooth-settings",
            ));
            out.push(text_sensor_info(
                OID_MAMMOTION_STATUS,
                "Mammotion Bridge Status",
                "mdi:shield-check-outline",
            ));
        }

        if ai.is_some() {
            out.push(switch_info(
                OID_SW_AI_TRIAGE,
                "AI Obstacle Triage",
                "mdi:eye-check-outline",
            ));
            out.push(text_sensor_info(
                OID_AI_LAST_VERDICT,
                "AI Last Verdict",
                "mdi:robot-outline",
            ));
            out.push(button_info(
                OID_BTN_AI_TRIAGE_NOW,
                "Run AI Obstacle Check",
                "mdi:eye-refresh-outline",
            ));
        }

        // Bidirectional ESPHome User Services for full Lovelace card control.
        out.push(service_info(
            SVC_GET_FULL_STATE,
            &[],
            SUPPORTS_RESPONSE_ONLY,
            "Return full mower state, garden layers, plan stripes, trail, schedules, GPS anchor, and localization JSON.",
        ));
        out.push(service_info(
            SVC_MOW_ZONE,
            &[("zone_id", ARG_TYPE_INT)],
            SUPPORTS_RESPONSE_OPTIONAL,
            "Start mowing a specific zone ID (or <= 0 for all zones).",
        ));
        out.push(service_info(
            SVC_MANUAL_DRIVE,
            &[
                ("linear", ARG_TYPE_FLOAT),
                ("angular", ARG_TYPE_FLOAT),
                ("blades", ARG_TYPE_BOOL),
            ],
            SUPPORTS_RESPONSE_NONE,
            "Send manual drive velocity command (0.6s dead-man watchdog).",
        ));
        out.push(service_info(
            SVC_SAVE_MAP_LAYER,
            &[("layer", ARG_TYPE_STRING), ("payload_json", ARG_TYPE_STRING)],
            SUPPORTS_RESPONSE_ONLY,
            "Save map layer JSON (zones, inner_boundary, no_go_zones, virtual_walls, connect_road, charger_pose).",
        ));
        out.push(service_info(
            SVC_SAVE_SCHEDULES,
            &[("kind", ARG_TYPE_STRING), ("payload_json", ARG_TYPE_STRING)],
            SUPPORTS_RESPONSE_ONLY,
            "Save schedules or quiet_hours JSON.",
        ));
        out.push(service_info(
            SVC_SET_GPS_ANCHOR,
            &[("anchor_json", ARG_TYPE_STRING)],
            SUPPORTS_RESPONSE_ONLY,
            "Set WGS84 GPS dock anchor JSON {lat, lon, heading_deg} with full double precision.",
        ));
        out.push(service_info(
            SVC_PREVIEW_PLAN,
            &[
                ("zone_id", ARG_TYPE_INT),
                ("spacing_cm", ARG_TYPE_INT),
                ("angle_deg", ARG_TYPE_FLOAT),
                ("border_laps", ARG_TYPE_INT),
            ],
            SUPPORTS_RESPONSE_ONLY,
            "Preview stripe coverage plan JSON without altering the active job.",
        ));

        out
    }

    pub fn state_frames(state: &MowerState) -> Vec<(u32, Vec<u8>)> {
        Self::state_frames_with_hooks(state, None, None)
    }

    pub fn state_frames_with_compat(
        state: &MowerState,
        compat: Option<&dyn crate::server::CompatBridgeHook>,
    ) -> Vec<(u32, Vec<u8>)> {
        Self::state_frames_with_hooks(state, compat, None)
    }

    pub fn state_frames_with_hooks(
        state: &MowerState,
        compat: Option<&dyn crate::server::CompatBridgeHook>,
        ai: Option<&dyn crate::server::AiBridgeHook>,
    ) -> Vec<(u32, Vec<u8>)> {
        let mut out = vec![
            sensor_state(OID_BATTERY_PCT, state.battery_pct),
            sensor_state(OID_BATTERY_VOLTAGE, state.battery_voltage),
            sensor_state(OID_BLADE_RPM, state.blade_rpm),
            sensor_state(OID_GROUND_SPEED, state.ground_speed_mps),
            sensor_state(OID_PROGRESS_PCT, state.progress_pct),
            sensor_state(OID_LAWN_AREA, state.total_lawn_area_m2 as f32),
            sensor_state(OID_ZONE_COUNT, state.active_zone_count as f32),
            sensor_state(OID_LIDAR_POINTS, state.lidar_map_points as f32),
            sensor_state(OID_POSE_X, state.pose.x as f32),
            sensor_state(OID_POSE_Y, state.pose.y as f32),
            sensor_state(OID_POSE_YAW, state.pose.yaw_deg() as f32),
            sensor_state(OID_ERROR_CODE, state.error_code as f32),
            sensor_state(OID_LOC_CONFIDENCE, state.localization_confidence * 100.0),
            sensor_state(OID_CROSS_TRACK_ERR, state.cross_track_error_m),
            sensor_state(OID_NEAREST_OBSTACLE, state.nearest_obstacle_m),
            sensor_state(OID_GPS_LAT, state.gps_lat as f32),
            sensor_state(OID_GPS_LON, state.gps_lon as f32),
            sensor_state(OID_WIFI_RSSI, state.wifi_rssi_dbm as f32),
            text_sensor_state(OID_MOWER_STATE, state.mode.as_str()),
            text_sensor_state(OID_ACTIVE_ZONE, &state.active_zone_name),
            text_sensor_state(OID_NAV_PHASE, &state.nav_phase),
            text_sensor_state(OID_ERROR_TEXT, &state.error_message),
            binary_sensor_state(OID_BIN_DOCKED, state.docked),
            binary_sensor_state(OID_BIN_CHARGING, state.charging),
            binary_sensor_state(OID_BIN_MOWING, state.mowing_active),
            binary_sensor_state(OID_BIN_RAIN_PROT, state.rain_protection_active),
            binary_sensor_state(OID_BIN_ERROR, state.error_present),
            binary_sensor_state(OID_BIN_CAM_READY, state.camera_ready),
            binary_sensor_state(OID_BIN_BUMPER, state.bumper_active),
            binary_sensor_state(OID_BIN_LIFTED, state.lifted),
            number_state(OID_NUM_HEIGHT, state.settings.cutting_height_mm as f32),
            number_state(OID_NUM_SPEED, state.settings.mowing_speed_mps as f32),
            number_state(OID_NUM_SPACING, state.settings.path_spacing_cm as f32),
            number_state(OID_NUM_ANGLE, state.settings.mowing_angle_deg as f32),
            number_state(OID_NUM_BORDER_LAPS, state.settings.border_laps as f32),
            select_state(OID_SEL_ZONE, &state.settings.target_zone),
            select_state(OID_SEL_RAIN_TACTICS, state.settings.rain_tactics.as_label()),
            switch_state(OID_SW_ANIMAL, state.settings.animal_friendly_mode),
            switch_state(OID_SW_RAIN_PROT, state.settings.rain_protection),
            switch_state(OID_SW_HEADLIGHTS, state.settings.headlights),
            switch_state(OID_SW_BLADES_ARMED, state.settings.blades_armed),
            switch_state(OID_SW_REVERSE_SAFETY, state.settings.reverse_safety_mode),
            switch_state(OID_SW_CHILD_PROT, state.settings.child_protection),
            switch_state(OID_SW_AUTO_HEADLIGHTS, state.settings.auto_headlights),
        ];
        if let Some(c) = compat {
            out.push(switch_state(OID_SW_MAMMOTION_CLOUD, c.cloud_enabled()));
            out.push(switch_state(OID_SW_MAMMOTION_BLE, c.ble_enabled()));
            out.push(switch_state(OID_SW_MAMMOTION_PAIRING, c.pairing_enabled()));
            out.push(text_sensor_state(OID_MAMMOTION_STATUS, &c.status_summary()));
        }
        if let Some(a) = ai {
            out.push(switch_state(OID_SW_AI_TRIAGE, a.triage_enabled()));
            out.push(text_sensor_state(OID_AI_LAST_VERDICT, &a.last_verdict()));
        }
        out
    }
}

fn sensor_info(
    oid: &str,
    name: &str,
    icon: &str,
    unit: &str,
    accuracy_decimals: i32,
    device_class: &str,
    state_class: u32,
) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.string(1, oid);
    w.fixed32(2, entity_key(oid));
    w.string(3, name);
    w.string(5, icon);
    w.string(6, unit);
    w.int32(7, accuracy_decimals);
    w.string(9, device_class);
    w.uint32(10, state_class);
    (MSG_LIST_ENTITIES_SENSOR_RESPONSE, w.into_bytes())
}

fn text_sensor_info(oid: &str, name: &str, icon: &str) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.string(1, oid);
    w.fixed32(2, entity_key(oid));
    w.string(3, name);
    w.string(5, icon);
    (MSG_LIST_ENTITIES_TEXT_SENSOR_RESPONSE, w.into_bytes())
}

fn binary_sensor_info(oid: &str, name: &str, device_class: &str, icon: &str) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.string(1, oid);
    w.fixed32(2, entity_key(oid));
    w.string(3, name);
    w.string(5, device_class);
    w.string(8, icon);
    (MSG_LIST_ENTITIES_BINARY_SENSOR_RESPONSE, w.into_bytes())
}

fn button_info(oid: &str, name: &str, icon: &str) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.string(1, oid);
    w.fixed32(2, entity_key(oid));
    w.string(3, name);
    w.string(5, icon);
    (MSG_LIST_ENTITIES_BUTTON_RESPONSE, w.into_bytes())
}

fn number_info(
    oid: &str,
    name: &str,
    icon: &str,
    unit: &str,
    min: f32,
    max: f32,
    step: f32,
) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.string(1, oid);
    w.fixed32(2, entity_key(oid));
    w.string(3, name);
    w.string(5, icon);
    w.float(6, min);
    w.float(7, max);
    w.float(8, step);
    w.string(11, unit);
    w.uint32(12, 2); // NUMBER_MODE_SLIDER
    (MSG_LIST_ENTITIES_NUMBER_RESPONSE, w.into_bytes())
}

fn select_info(oid: &str, name: &str, icon: &str, options: &[String]) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.string(1, oid);
    w.fixed32(2, entity_key(oid));
    w.string(3, name);
    w.string(5, icon);
    for opt in options {
        w.string(6, opt);
    }
    (MSG_LIST_ENTITIES_SELECT_RESPONSE, w.into_bytes())
}

fn switch_info(oid: &str, name: &str, icon: &str) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.string(1, oid);
    w.fixed32(2, entity_key(oid));
    w.string(3, name);
    w.string(5, icon);
    (MSG_LIST_ENTITIES_SWITCH_RESPONSE, w.into_bytes())
}

fn camera_info(oid: &str, name: &str, icon: &str) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.string(1, oid);
    w.fixed32(2, entity_key(oid));
    w.string(3, name);
    w.string(6, icon);
    (MSG_LIST_ENTITIES_CAMERA_RESPONSE, w.into_bytes())
}

fn service_info(
    name: &str,
    args: &[(&str, u32)],
    supports_response: u32,
    description: &str,
) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.string(1, name);
    w.fixed32(2, entity_key(name));
    for &(arg_name, arg_type) in args {
        let mut aw = ProtoWriter::new();
        aw.string(1, arg_name);
        aw.uint32(2, arg_type);
        w.bytes(3, &aw.into_bytes());
    }
    w.uint32(4, supports_response);
    w.string(5, description);
    (MSG_LIST_ENTITIES_SERVICES_RESPONSE, w.into_bytes())
}

fn sensor_state(oid: &str, value: f32) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.fixed32(1, entity_key(oid));
    w.float(2, value);
    w.bool_field(3, false);
    (MSG_SENSOR_STATE_RESPONSE, w.into_bytes())
}

fn text_sensor_state(oid: &str, value: &str) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.fixed32(1, entity_key(oid));
    w.string_always(2, value);
    w.bool_field(3, false);
    (MSG_TEXT_SENSOR_STATE_RESPONSE, w.into_bytes())
}

fn binary_sensor_state(oid: &str, value: bool) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.fixed32(1, entity_key(oid));
    w.bool_field(2, value);
    w.bool_field(3, false);
    (MSG_BINARY_SENSOR_STATE_RESPONSE, w.into_bytes())
}

fn number_state(oid: &str, value: f32) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.fixed32(1, entity_key(oid));
    w.float(2, value);
    w.bool_field(3, false);
    (MSG_NUMBER_STATE_RESPONSE, w.into_bytes())
}

fn select_state(oid: &str, value: &str) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.fixed32(1, entity_key(oid));
    w.string_always(2, value);
    w.bool_field(3, false);
    (MSG_SELECT_STATE_RESPONSE, w.into_bytes())
}

fn switch_state(oid: &str, value: bool) -> (u32, Vec<u8>) {
    let mut w = ProtoWriter::new();
    w.fixed32(1, entity_key(oid));
    w.bool_field(2, value);
    w.bool_field(4, false); // missing_state is field 4 in SwitchStateResponse
    (MSG_SWITCH_STATE_RESPONSE, w.into_bytes())
}
