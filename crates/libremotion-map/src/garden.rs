use crate::geometry::{flat_to_points, polygon_area, polygon_perimeter, Point2};
use crate::pcd::PointCloud;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::collections::BTreeMap;
use std::fmt;
use std::fs;
use std::io::Write;
use std::path::{Component, Path, PathBuf};
use std::time::{SystemTime, UNIX_EPOCH};

#[derive(Debug)]
pub struct MapError(pub String);

impl fmt::Display for MapError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for MapError {}

impl From<std::io::Error> for MapError {
    fn from(e: std::io::Error) -> Self {
        MapError(e.to_string())
    }
}

impl From<serde_json::Error> for MapError {
    fn from(e: serde_json::Error) -> Self {
        MapError(e.to_string())
    }
}

pub const DEFAULT_GPS_ANCHOR_LAT: f64 = 49.4915191;
pub const DEFAULT_GPS_ANCHOR_LON: f64 = 10.9288731;
pub const DEFAULT_GPS_ANCHOR_HEADING_DEG: f64 = 105.0;

#[derive(Debug, Clone, Copy, Serialize, Deserialize, PartialEq)]
pub struct GpsAnchor {
    pub lat: f64,
    pub lon: f64,
    pub heading_deg: f64,
}

impl Default for GpsAnchor {
    fn default() -> Self {
        Self {
            lat: DEFAULT_GPS_ANCHOR_LAT,
            lon: DEFAULT_GPS_ANCHOR_LON,
            heading_deg: DEFAULT_GPS_ANCHOR_HEADING_DEG,
        }
    }
}

impl GpsAnchor {
    /// Convert local mower coordinates `(x, y)` relative to dock `(dock_x, dock_y)` into WGS84
    /// `(lat, lon)`. `heading_deg` is compass bearing (degrees clockwise from North) of local +X.
    pub fn local_to_wgs84(&self, x: f64, y: f64, dock_x: f64, dock_y: f64) -> (f64, f64) {
        let dx = x - dock_x;
        let dy = y - dock_y;
        let th = self.heading_deg.to_radians();
        let (sin_h, cos_h) = th.sin_cos();
        // Local +X points along compass bearing `heading_deg` (East = sin, North = cos).
        // Local +Y (left, FLU) points 90 deg CCW from +X (East = -cos, North = sin).
        let east_m = dx * sin_h - dy * cos_h;
        let north_m = dx * cos_h + dy * sin_h;
        let lat_rad = self.lat.to_radians();
        let meters_per_deg_lat = 111_132.92 - 559.82 * (2.0 * lat_rad).cos();
        let meters_per_deg_lon = (111_412.84 * lat_rad.cos()).max(1.0);
        (
            self.lat + north_m / meters_per_deg_lat,
            self.lon + east_m / meters_per_deg_lon,
        )
    }

    pub fn is_valid(&self) -> bool {
        self.lat.is_finite()
            && self.lon.is_finite()
            && self.heading_deg.is_finite()
            && (-90.0..=90.0).contains(&self.lat)
            && (-180.0..=180.0).contains(&self.lon)
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ChargerPose {
    #[serde(default)]
    pub x: f64,
    #[serde(default)]
    pub y: f64,
    #[serde(default)]
    pub z: f64,
    #[serde(default)]
    pub qx: f64,
    #[serde(default)]
    pub qy: f64,
    #[serde(default)]
    pub qz: f64,
    #[serde(default = "default_one")]
    pub qw: f64,
    #[serde(default)]
    pub yaw: f64,
    #[serde(rename = "type", default)]
    pub charger_type: i64,
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

fn default_one() -> f64 {
    1.0
}

impl Default for ChargerPose {
    fn default() -> Self {
        Self {
            x: 0.0,
            y: 0.0,
            z: 0.0,
            qx: 0.0,
            qy: 0.0,
            qz: 0.0,
            qw: 1.0,
            yaw: 0.0,
            charger_type: 0,
            extra: BTreeMap::new(),
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct ChargerPoseFile {
    #[serde(default)]
    pub charge_pos_0: ChargerPose,
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ElementEntry {
    #[serde(default = "default_neg_one")]
    pub belong_to: i64,
    #[serde(default)]
    pub element_id: u64,
    #[serde(default)]
    pub gen_method: i64,
    #[serde(default)]
    pub hash: u64,
    #[serde(default)]
    pub hash_id: u64,
    #[serde(default)]
    pub hash_visual: u64,
    #[serde(default)]
    pub id: i64,
    #[serde(default)]
    pub modified: bool,
    #[serde(default)]
    pub points: Vec<f64>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub points_num: Option<usize>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub points_visual: Option<Vec<f64>>,
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

fn default_neg_one() -> i64 {
    -1
}

impl ElementEntry {
    pub fn polygon(&self) -> Vec<Point2> {
        flat_to_points(&self.points)
    }

    pub fn visual_polygon(&self) -> Vec<Point2> {
        self.points_visual
            .as_deref()
            .map(flat_to_points)
            .unwrap_or_else(|| self.polygon())
    }

    pub fn area_m2(&self) -> f64 {
        polygon_area(&self.polygon())
    }

    pub fn perimeter_m(&self) -> f64 {
        polygon_perimeter(&self.polygon())
    }

    pub fn sync_counts(&mut self) {
        self.points_num = Some(self.points.len() / 2);
        if let Some(pv) = &self.points_visual {
            self.extra
                .insert("visual_points_num".to_string(), Value::from(pv.len() / 2));
        }
    }
}

/// Lossless representation of `zones.json`, `inner_boundary.json`, `no_go_zones.json`,
/// `manual_no_go_zones.json`, `manual_virtual_walls.json`, `manual_visual_safe_zones.json`,
/// and `svg_polygon.json`.
#[derive(Debug, Clone, Default)]
pub struct ElementsFile {
    pub version: Option<String>,
    pub elements: Vec<ElementEntry>,
    pub extra: BTreeMap<String, Value>,
}

impl ElementsFile {
    pub fn ensure_visual_hashes(&mut self) {
        for (idx, el) in self.elements.iter_mut().enumerate() {
            if el.hash == 0 {
                let mut h: u64 = 0xcbf2_9ce4_8422_2325;
                let seed = format!("{}:{}:{}", idx, el.id, el.points.len());
                for b in seed.bytes() {
                    h ^= b as u64;
                    h = h.wrapping_mul(0x0100_0000_01b3);
                }
                for &coord in el.points.iter().take(64) {
                    for b in coord.to_bits().to_le_bytes() {
                        h ^= b as u64;
                        h = h.wrapping_mul(0x0100_0000_01b3);
                    }
                }
                let masked = h & 0x7fff_ffff_ffff_ffff;
                el.hash = if masked == 0 { 1 } else { masked };
            }
            if el.hash_visual == 0 && el.points_visual.is_none() {
                el.hash_visual = el.hash;
            }
            el.sync_counts();
        }
    }
}

impl Serialize for ElementsFile {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let mut map = serde_json::Map::new();
        if let Some(ref v) = self.version {
            map.insert("version".to_string(), Value::String(v.clone()));
        }
        map.insert("num".to_string(), Value::from(self.elements.len()));
        for (i, el) in self.elements.iter().enumerate() {
            let mut val = serde_json::to_value(el).map_err(serde::ser::Error::custom)?;
            if let Some(obj) = val.as_object_mut() {
                obj.insert("points_num".to_string(), Value::from(el.points.len() / 2));
            }
            map.insert(format!("element_{}", i), val);
        }
        for (k, v) in &self.extra {
            map.entry(k.clone()).or_insert_with(|| v.clone());
        }
        map.serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for ElementsFile {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let raw = serde_json::Map::<String, Value>::deserialize(deserializer)?;
        let version = raw
            .get("version")
            .and_then(|v| v.as_str())
            .map(|s| s.to_string());

        let mut indexed: Vec<(usize, ElementEntry)> = Vec::new();
        let mut extra = BTreeMap::new();
        for (k, v) in raw {
            if k == "version" || k == "num" {
                continue;
            }
            if let Some(suffix) = k.strip_prefix("element_") {
                if let Ok(idx) = suffix.parse::<usize>() {
                    let entry: ElementEntry =
                        serde_json::from_value(v).map_err(serde::de::Error::custom)?;
                    indexed.push((idx, entry));
                    continue;
                }
            }
            extra.insert(k, v);
        }
        indexed.sort_by_key(|(idx, _)| *idx);
        Ok(Self {
            version,
            elements: indexed.into_iter().map(|(_, e)| e).collect(),
            extra,
        })
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ConnectRoad {
    #[serde(default)]
    pub id_pair1: i64,
    #[serde(default)]
    pub id_pair2: i64,
    #[serde(default)]
    pub is_iso_lawn: bool,
    #[serde(default)]
    pub origin_points: Vec<f64>,
    #[serde(default)]
    pub points: Vec<f64>,
    #[serde(default)]
    pub road_hash: u64,
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

impl ConnectRoad {
    pub fn polyline(&self) -> Vec<Point2> {
        flat_to_points(&self.points)
    }
}

#[derive(Debug, Clone, Default)]
pub struct ConnectRoadFile {
    pub origin_connect_roads_num: usize,
    pub roads: Vec<ConnectRoad>,
    pub extra: BTreeMap<String, Value>,
}

impl Serialize for ConnectRoadFile {
    fn serialize<S: serde::Serializer>(&self, serializer: S) -> Result<S::Ok, S::Error> {
        let mut map = serde_json::Map::new();
        map.insert("connect_roads_num".to_string(), Value::from(self.roads.len()));
        map.insert(
            "origin_connect_roads_num".to_string(),
            Value::from(self.origin_connect_roads_num.max(self.roads.len())),
        );
        for (i, r) in self.roads.iter().enumerate() {
            let mut val = serde_json::to_value(r).map_err(serde::ser::Error::custom)?;
            if let Some(obj) = val.as_object_mut() {
                obj.insert("point_num".to_string(), Value::from(r.points.len() / 2));
                if !r.origin_points.is_empty() {
                    obj.insert(
                        "origin_point_num".to_string(),
                        Value::from(r.origin_points.len() / 2),
                    );
                }
            }
            map.insert(format!("connected_road{}", i), val);
        }
        for (k, v) in &self.extra {
            map.entry(k.clone()).or_insert_with(|| v.clone());
        }
        map.serialize(serializer)
    }
}

impl<'de> Deserialize<'de> for ConnectRoadFile {
    fn deserialize<D: serde::Deserializer<'de>>(deserializer: D) -> Result<Self, D::Error> {
        let raw = serde_json::Map::<String, Value>::deserialize(deserializer)?;
        let origin_connect_roads_num = raw
            .get("origin_connect_roads_num")
            .and_then(|v| v.as_u64())
            .unwrap_or(0) as usize;
        let mut indexed: Vec<(usize, ConnectRoad)> = Vec::new();
        let mut extra = BTreeMap::new();
        for (k, v) in raw {
            if k == "connect_roads_num" || k == "origin_connect_roads_num" {
                continue;
            }
            if let Some(suffix) = k.strip_prefix("connected_road") {
                if let Ok(idx) = suffix.parse::<usize>() {
                    let r: ConnectRoad =
                        serde_json::from_value(v).map_err(serde::de::Error::custom)?;
                    indexed.push((idx, r));
                    continue;
                }
            }
            extra.insert(k, v);
        }
        indexed.sort_by_key(|(idx, _)| *idx);
        Ok(Self {
            origin_connect_roads_num,
            roads: indexed.into_iter().map(|(_, r)| r).collect(),
            extra,
        })
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct CorridorFile {
    #[serde(default)]
    pub hash: u64,
    #[serde(default)]
    pub num: usize,
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct ElementsHashMapping {
    #[serde(default)]
    pub elements_num: usize,
    #[serde(flatten)]
    pub entries: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct MaskInfo {
    #[serde(default)]
    pub created_timestamp: u64,
    #[serde(default)]
    pub map_hash: u64,
    #[serde(default)]
    pub mask_valid: bool,
    #[serde(default)]
    pub origin_x: f64,
    #[serde(default)]
    pub origin_y: f64,
    #[serde(default)]
    pub path: String,
    #[serde(default)]
    pub resolution: f64,
    #[serde(default)]
    pub updated_timestamp: u64,
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct ExtendedMapMeta {
    #[serde(default)]
    pub width: u32,
    #[serde(default)]
    pub height: u32,
    #[serde(default)]
    pub origin: Vec<f64>,
    #[serde(default)]
    pub resolution: f64,
    #[serde(default)]
    pub transform: Vec<f64>,
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct RasterMap {
    pub meta: ExtendedMapMeta,
    #[serde(skip)]
    pub png_path: PathBuf,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct LocalizationPose {
    #[serde(default)]
    pub pos_x: f64,
    #[serde(default)]
    pub pos_y: f64,
    #[serde(default)]
    pub yaw: f64,
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct LocalizationFile {
    #[serde(default)]
    pub last_good_localization: LocalizationPose,
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct TaskScheduleFile {
    #[serde(rename = "maxScheduleIndex", default)]
    pub max_schedule_index: usize,
    #[serde(rename = "scheduleOccupyArray", default)]
    pub schedule_occupy_array: Vec<bool>,
    #[serde(rename = "totalScheduleNum", default)]
    pub total_schedule_num: usize,
    #[serde(flatten)]
    pub subtasks: BTreeMap<String, Value>,
}

/// Stock Mammotion schedule active check (`agilex_navigation` `0x7879ec`, `0x808a38`, `0x5135d4`):
/// `validFlag` marks an occupied slot (`true` even when deactivated in the Mammotion App),
/// while `requestCoverageParam.planSwitch` controls the toggle (`0` = enabled, `!= 0` = deactivated).
pub fn is_subtask_schedule_enabled(val: &Value) -> bool {
    let slot_valid = val
        .get("validFlag")
        .map(|v| v.as_bool().unwrap_or_else(|| v.as_i64().unwrap_or(0) != 0))
        .unwrap_or(false);
    if !slot_valid {
        return false;
    }
    match val
        .get("requestCoverageParam")
        .and_then(|c| c.get("planSwitch"))
        .and_then(|x| x.as_i64().or_else(|| x.as_bool().map(|b| if b { 1 } else { 0 })))
    {
        Some(ps) => ps == 0,
        None => true,
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct NoMowerPeriodFile {
    #[serde(rename = "totalNoTaskTimeNum", default)]
    pub total_no_task_time_num: usize,
    #[serde(flatten)]
    pub extra: BTreeMap<String, Value>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct UserParamEntry {
    #[serde(rename = "modified time", default)]
    pub modified_time: Value,
    #[serde(default)]
    pub value: Value,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct UserSystemParamFile {
    #[serde(flatten)]
    pub params: BTreeMap<String, UserParamEntry>,
}

impl UserSystemParamFile {
    pub fn get_bool(&self, key: &str) -> bool {
        self.params
            .get(key)
            .and_then(|e| e.value.as_i64())
            .map(|v| v != 0)
            .unwrap_or(false)
    }

    pub fn get_i64(&self, key: &str) -> Option<i64> {
        self.params.get(key).and_then(|e| e.value.as_i64())
    }

    pub fn set_i64(&mut self, key: &str, val: i64) {
        let now = unix_secs();
        self.params.insert(
            key.to_string(),
            UserParamEntry {
                modified_time: Value::from(now),
                value: Value::from(val),
            },
        );
    }
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MapDataTrajectory {
    pub key: String,
    pub boundary_type: String,
    pub hash_id: u64,
    pub point_size: usize,
    /// Decoded `[x, y, z]` trajectory samples extracted from `points_0.data`.
    pub points_xyz: Vec<[f64; 3]>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct MapDataFile {
    pub map_num: usize,
    pub charge_pos: Option<ChargerPose>,
    pub trajectories: Vec<MapDataTrajectory>,
    #[serde(skip)]
    pub raw: Value,
}

impl MapDataFile {
    pub fn from_json(v: Value) -> Self {
        let map_num = v.get("MAP_NUM").and_then(|x| x.as_u64()).unwrap_or(0) as usize;
        let charge_pos = v
            .get("charge_pos")
            .and_then(|x| serde_json::from_value(x.clone()).ok());
        let mut trajectories = Vec::new();
        if let Some(obj) = v.as_object() {
            let mut map_keys: Vec<&String> = obj
                .keys()
                .filter(|k| k.starts_with("MAP_") && *k != "MAP_NUM")
                .collect();
            map_keys.sort();
            for key in map_keys {
                let entry = &obj[key];
                let boundary_type = entry
                    .get("boundary_type")
                    .and_then(|x| x.as_str())
                    .unwrap_or("")
                    .to_string();
                let hash_id = entry.get("hash_id").and_then(|x| x.as_u64()).unwrap_or(0);
                let point_size =
                    entry.get("point_size").and_then(|x| x.as_u64()).unwrap_or(0) as usize;
                let mut points_xyz = Vec::new();
                if let Some(data_str) = entry
                    .get("points_0")
                    .and_then(|p| p.get("data"))
                    .and_then(|d| d.as_str())
                {
                    // `data` is a JSON array string of 8-tuples:
                    // [timestamp, x, y, z, qw, qx, qy, qz, ...]
                    if let Ok(nums) = serde_json::from_str::<Vec<f64>>(data_str) {
                        for chunk in nums.chunks_exact(8) {
                            points_xyz.push([chunk[1], chunk[2], chunk[3]]);
                        }
                    }
                }
                trajectories.push(MapDataTrajectory {
                    key: key.clone(),
                    boundary_type,
                    hash_id,
                    point_size,
                    points_xyz,
                });
            }
        }
        Self {
            map_num,
            charge_pos,
            trajectories,
            raw: v,
        }
    }
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct CoverPathSegment {
    #[serde(default)]
    pub hash: u64,
    #[serde(default)]
    pub points: Vec<f64>,
}

#[derive(Debug, Clone, Serialize, Deserialize, Default)]
pub struct WorkReportSummary {
    pub id: String,
    pub start_work_time: Option<u64>,
    pub end_work_time: Option<u64>,
    pub energy_consume: Option<f64>,
    pub height_of_knife: Option<i64>,
    pub paths: Vec<Vec<Point2>>,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct BackupBundle {
    pub schema_version: u32,
    pub exported_at_unix: u64,
    pub files: BTreeMap<String, Value>,
}

#[derive(Debug, Clone)]
pub struct GardenMap {
    pub data_dir: PathBuf,
    pub map_dir: PathBuf,
    pub nav_dir: PathBuf,
    pub global_map: Option<PointCloud>,
    pub ground_cloud: Option<PointCloud>,
    pub map_data: Option<MapDataFile>,
    pub charger_pose: ChargerPoseFile,
    pub zones: ElementsFile,
    pub inner_boundary: ElementsFile,
    pub no_go_zones: ElementsFile,
    pub manual_no_go_zones: ElementsFile,
    pub manual_virtual_walls: ElementsFile,
    pub manual_visual_safe_zones: ElementsFile,
    pub svg_polygon: ElementsFile,
    pub connect_road: ConnectRoadFile,
    pub corridor: CorridorFile,
    pub elements_hash_mapping: ElementsHashMapping,
    pub mask_info: Option<MaskInfo>,
    pub mask_png_path: Option<PathBuf>,
    pub extended_map_neg1: Option<RasterMap>,
    pub extended_map_pos1: Option<RasterMap>,
    pub localization_pos: LocalizationFile,
    pub task_schedule: TaskScheduleFile,
    pub no_mower_period: NoMowerPeriodFile,
    pub user_system_param: UserSystemParamFile,
    pub upload_texture_hash: Option<String>,
    pub latest_work_report: Option<WorkReportSummary>,
    pub gps_anchor: GpsAnchor,
}

impl GardenMap {
    pub fn load_from_data_dir(data_dir: impl AsRef<Path>) -> Result<Self, MapError> {
        let data_dir = data_dir.as_ref();
        let map_dir = data_dir.join("usr/colmap_data/host/map");
        let nav_dir = data_dir.join("usr/config/nav");
        Self::load_with_dirs(data_dir, &map_dir, &nav_dir)
    }

    pub fn empty_with_dirs(
        data_dir: impl AsRef<Path>,
        map_dir: impl AsRef<Path>,
        nav_dir: impl AsRef<Path>,
    ) -> Self {
        Self {
            data_dir: data_dir.as_ref().to_path_buf(),
            map_dir: map_dir.as_ref().to_path_buf(),
            nav_dir: nav_dir.as_ref().to_path_buf(),
            global_map: None,
            ground_cloud: None,
            map_data: None,
            charger_pose: ChargerPoseFile::default(),
            zones: ElementsFile::default(),
            inner_boundary: ElementsFile::default(),
            no_go_zones: ElementsFile::default(),
            manual_no_go_zones: ElementsFile::default(),
            manual_virtual_walls: ElementsFile::default(),
            manual_visual_safe_zones: ElementsFile::default(),
            svg_polygon: ElementsFile::default(),
            connect_road: ConnectRoadFile::default(),
            corridor: CorridorFile::default(),
            elements_hash_mapping: ElementsHashMapping::default(),
            mask_info: None,
            mask_png_path: None,
            extended_map_neg1: None,
            extended_map_pos1: None,
            localization_pos: LocalizationFile::default(),
            task_schedule: TaskScheduleFile::default(),
            no_mower_period: NoMowerPeriodFile::default(),
            user_system_param: UserSystemParamFile::default(),
            upload_texture_hash: None,
            latest_work_report: None,
            gps_anchor: GpsAnchor::default(),
        }
    }

    pub fn load_with_dirs(
        data_dir: impl AsRef<Path>,
        map_dir: impl AsRef<Path>,
        nav_dir: impl AsRef<Path>,
    ) -> Result<Self, MapError> {
        let data_dir = data_dir.as_ref().to_path_buf();
        let map_dir = map_dir.as_ref().to_path_buf();
        let nav_dir = nav_dir.as_ref().to_path_buf();
        let elements_dir = nav_dir.join("elements");

        let global_map = load_optional_pcd(&map_dir.join("global_map.pcd")).map(|mut c| {
            c.transform_mn260_w_imu_to_w_body();
            c
        });
        let ground_cloud = load_optional_pcd(&map_dir.join("ground_cloud.pcd")).map(|mut c| {
            c.transform_mn260_w_imu_to_w_body();
            c
        });
        let map_data = load_optional_json_value(&map_dir.join("map_data.json"))
            .map(MapDataFile::from_json);

        let charger_pose = read_json_or_default(&elements_dir.join("charger_pose.json"));
        let zones = read_json_or_default(&elements_dir.join("zones.json"));
        let inner_boundary = read_json_or_default(&elements_dir.join("inner_boundary.json"));
        let no_go_zones = read_json_or_default(&elements_dir.join("no_go_zones.json"));
        let manual_no_go_zones =
            read_json_or_default(&elements_dir.join("manual_no_go_zones.json"));
        let manual_virtual_walls =
            read_json_or_default(&elements_dir.join("manual_virtual_walls.json"));
        let manual_visual_safe_zones =
            read_json_or_default(&elements_dir.join("manual_visual_safe_zones.json"));
        let svg_polygon = read_json_or_default(&elements_dir.join("svg_polygon.json"));
        let connect_road = read_json_or_default(&elements_dir.join("connect_road.json"));
        let corridor = read_json_or_default(&elements_dir.join("corridor.json"));
        let elements_hash_mapping =
            read_json_or_default(&elements_dir.join("elements_hash_mapping.json"));

        let mask_info_path = elements_dir.join("mask_info/mask_info.json");
        let mask_info = load_optional_json::<MaskInfo>(&mask_info_path);
        let mask_png_candidate = elements_dir.join("mask_info/mask.png");
        let mask_png_path = mask_png_candidate.exists().then_some(mask_png_candidate);

        let extended_map_neg1 = load_extended_map(&nav_dir.join("extended_map_-1"));
        let extended_map_pos1 = load_extended_map(&nav_dir.join("extended_map_1"));

        let localization_pos = read_json_or_default(&nav_dir.join("localization_pos.json"));
        let task_schedule = read_json_or_default(&nav_dir.join("task_schedule.json"));
        let no_mower_period = read_json_or_default(&nav_dir.join("no_mower_period.json"));
        let user_system_param = read_json_or_default(&nav_dir.join("user_system_param.json"));
        let upload_texture_hash = nav_dir
            .parent()
            .map(|p| p.join("upload_texture_hash.txt"))
            .and_then(|p| fs::read_to_string(p).ok())
            .map(|s| s.trim().to_string())
            .filter(|s| !s.is_empty());

        let latest_work_report = load_latest_work_report(&nav_dir.join("work_reports"));
        let gps_anchor = load_optional_json::<GpsAnchor>(&data_dir.join("libremotion-gps-anchor.json"))
            .filter(|a| a.is_valid())
            .or_else(|| {
                load_optional_json::<GpsAnchor>(&nav_dir.join("gps_anchor.json"))
                    .filter(|a| a.is_valid())
            })
            .unwrap_or_default();

        Ok(Self {
            data_dir,
            map_dir,
            nav_dir,
            global_map,
            ground_cloud,
            map_data,
            charger_pose,
            zones,
            inner_boundary,
            no_go_zones,
            manual_no_go_zones,
            manual_virtual_walls,
            manual_visual_safe_zones,
            svg_polygon,
            connect_road,
            corridor,
            elements_hash_mapping,
            mask_info,
            mask_png_path,
            extended_map_neg1,
            extended_map_pos1,
            localization_pos,
            task_schedule,
            no_mower_period,
            user_system_param,
            upload_texture_hash,
            latest_work_report,
            gps_anchor,
        })
    }

    pub fn elements_dir(&self) -> PathBuf {
        self.nav_dir.join("elements")
    }

    pub fn backup_root(&self) -> PathBuf {
        self.data_dir.join(".libremotion-backups")
    }

    pub fn total_lawn_area_m2(&self) -> f64 {
        let outer: f64 = self.zones.elements.iter().map(|z| z.area_m2()).sum();
        let holes: f64 = self
            .inner_boundary
            .elements
            .iter()
            .chain(self.manual_no_go_zones.elements.iter())
            .chain(self.no_go_zones.elements.iter())
            .map(|h| h.area_m2())
            .sum();
        (outer - holes).max(0.0)
    }

    pub fn lidar_point_count(&self) -> usize {
        self.global_map.as_ref().map(|c| c.points.len()).unwrap_or(0)
    }

    pub fn zone_holes(&self, zone_id: i64) -> Vec<Vec<Point2>> {
        self.inner_boundary
            .elements
            .iter()
            .chain(self.no_go_zones.elements.iter())
            .chain(self.manual_no_go_zones.elements.iter())
            .filter(|h| h.belong_to == -1 || h.belong_to == zone_id)
            .map(|h| h.polygon())
            .filter(|p| p.len() >= 3)
            .collect()
    }

    pub fn virtual_wall_polylines(&self) -> Vec<Vec<Point2>> {
        self.manual_virtual_walls
            .elements
            .iter()
            .map(|w| w.polygon())
            .filter(|p| p.len() >= 2)
            .collect()
    }

    pub fn save_zones(&self) -> Result<(), MapError> {
        atomic_write_json(
            &self.backup_root(),
            &self.nav_dir,
            &self.elements_dir().join("zones.json"),
            &self.zones,
        )
    }

    pub fn save_inner_boundary(&self) -> Result<(), MapError> {
        atomic_write_json(
            &self.backup_root(),
            &self.nav_dir,
            &self.elements_dir().join("inner_boundary.json"),
            &self.inner_boundary,
        )
    }

    pub fn save_no_go_zones(&self) -> Result<(), MapError> {
        atomic_write_json(
            &self.backup_root(),
            &self.nav_dir,
            &self.elements_dir().join("manual_no_go_zones.json"),
            &self.manual_no_go_zones,
        )
    }

    pub fn save_virtual_walls(&self) -> Result<(), MapError> {
        atomic_write_json(
            &self.backup_root(),
            &self.nav_dir,
            &self.elements_dir().join("manual_virtual_walls.json"),
            &self.manual_virtual_walls,
        )
    }

    pub fn save_connect_road(&self) -> Result<(), MapError> {
        atomic_write_json(
            &self.backup_root(),
            &self.nav_dir,
            &self.elements_dir().join("connect_road.json"),
            &self.connect_road,
        )
    }

    pub fn save_user_params(&self) -> Result<(), MapError> {
        atomic_write_json(
            &self.backup_root(),
            &self.nav_dir,
            &self.nav_dir.join("user_system_param.json"),
            &self.user_system_param,
        )
    }

    pub fn save_schedules(&self) -> Result<(), MapError> {
        atomic_write_json(
            &self.backup_root(),
            &self.nav_dir,
            &self.nav_dir.join("task_schedule.json"),
            &self.task_schedule,
        )
    }

    pub fn save_quiet_hours(&self) -> Result<(), MapError> {
        atomic_write_json(
            &self.backup_root(),
            &self.nav_dir,
            &self.nav_dir.join("no_mower_period.json"),
            &self.no_mower_period,
        )
    }

    pub fn save_localization_pos(&self) -> Result<(), MapError> {
        atomic_write_json(
            &self.backup_root(),
            &self.nav_dir,
            &self.nav_dir.join("localization_pos.json"),
            &self.localization_pos,
        )
    }

    pub fn save_charger_pose(&self) -> Result<(), MapError> {
        atomic_write_json(
            &self.backup_root(),
            &self.nav_dir,
            &self.elements_dir().join("charger_pose.json"),
            &self.charger_pose,
        )
    }

    pub fn save_gps_anchor(&self) -> Result<(), MapError> {
        atomic_write_json(
            &self.backup_root(),
            &self.data_dir,
            &self.data_dir.join("libremotion-gps-anchor.json"),
            &self.gps_anchor,
        )
    }

    pub fn wgs84_for_local(&self, x: f64, y: f64) -> (f64, f64) {
        let ch = &self.charger_pose.charge_pos_0;
        self.gps_anchor.local_to_wgs84(x, y, ch.x, ch.y)
    }

    /// Export all nav JSON configuration files into a single JSON bundle.
    pub fn export_bundle(&self) -> Result<BackupBundle, MapError> {
        let mut files = BTreeMap::new();
        let rel_paths = [
            "elements/charger_pose.json",
            "elements/zones.json",
            "elements/inner_boundary.json",
            "elements/no_go_zones.json",
            "elements/manual_no_go_zones.json",
            "elements/manual_virtual_walls.json",
            "elements/manual_visual_safe_zones.json",
            "elements/connect_road.json",
            "elements/corridor.json",
            "elements/elements_hash_mapping.json",
            "elements/svg_polygon.json",
            "localization_pos.json",
            "task_schedule.json",
            "no_mower_period.json",
            "user_system_param.json",
        ];
        for rel in rel_paths {
            let p = self.nav_dir.join(rel);
            if let Some(val) = load_optional_json_value(&p) {
                files.insert(rel.to_string(), val);
            }
        }
        Ok(BackupBundle {
            schema_version: 1,
            exported_at_unix: unix_secs(),
            files,
        })
    }

    /// Restore nav JSON configuration files from a bundle and reload in memory.
    pub fn import_bundle(&mut self, bundle: &BackupBundle) -> Result<usize, MapError> {
        let mut count = 0usize;
        for (rel, val) in &bundle.files {
            if !is_safe_rel_json(rel) {
                return Err(MapError(format!("rejected unsafe bundle path: {}", rel)));
            }
            let target = self.nav_dir.join(rel);
            atomic_write_json(&self.backup_root(), &self.nav_dir, &target, val)?;
            count += 1;
        }
        let reloaded = Self::load_with_dirs(&self.data_dir, &self.map_dir, &self.nav_dir)?;
        *self = reloaded;
        Ok(count)
    }
}

fn is_safe_rel_json(rel: &str) -> bool {
    if !rel.ends_with(".json") {
        return false;
    }
    let path = Path::new(rel);
    !path.is_absolute()
        && path
            .components()
            .all(|c| matches!(c, Component::Normal(_)))
}

fn load_optional_pcd(path: &Path) -> Option<PointCloud> {
    if !path.exists() {
        return None;
    }
    PointCloud::from_file(path).ok()
}

fn load_optional_json_value(path: &Path) -> Option<Value> {
    let text = fs::read_to_string(path).ok()?;
    if text.trim().is_empty() {
        return None;
    }
    serde_json::from_str(&text).ok()
}

fn load_optional_json<T: for<'de> Deserialize<'de>>(path: &Path) -> Option<T> {
    let text = fs::read_to_string(path).ok()?;
    if text.trim().is_empty() {
        return None;
    }
    serde_json::from_str(&text).ok()
}

fn read_json_or_default<T: for<'de> Deserialize<'de> + Default>(path: &Path) -> T {
    load_optional_json(path).unwrap_or_default()
}

fn load_extended_map(dir: &Path) -> Option<RasterMap> {
    let meta_path = dir.join("map.json");
    let png_path = dir.join("map.png");
    if !meta_path.exists() || !png_path.exists() {
        return None;
    }
    let meta = load_optional_json::<ExtendedMapMeta>(&meta_path)?;
    Some(RasterMap { meta, png_path })
}

fn load_latest_work_report(work_reports_dir: &Path) -> Option<WorkReportSummary> {
    let entries = fs::read_dir(work_reports_dir).ok()?;
    let mut dirs: Vec<(String, PathBuf)> = entries
        .filter_map(|e| e.ok())
        .filter_map(|e| {
            let path = e.path();
            if path.is_dir() {
                let name = e.file_name().to_string_lossy().to_string();
                let cp = path
                    .join(format!("{}_data", name))
                    .join("cover_path_data.json");
                if cp.exists() {
                    return Some((name, path));
                }
            }
            None
        })
        .collect();
    dirs.sort_by(|a, b| a.0.cmp(&b.0));
    let (id, dir) = dirs.pop()?;
    let cp_path = dir.join(format!("{}_data", id)).join("cover_path_data.json");
    let cp_val = load_optional_json_value(&cp_path)?;
    let mut paths = Vec::new();
    if let Some(arr) = cp_val.get("paths").and_then(|p| p.as_array()) {
        for item in arr {
            if let Some(pts) = item.get("points").and_then(|p| p.as_array()) {
                let mut flat = Vec::with_capacity(pts.len());
                for x in pts {
                    if let Some(f) = x.as_f64() {
                        flat.push(f);
                    }
                }
                let poly = flat_to_points(&flat);
                if poly.len() >= 2 {
                    paths.push(poly);
                }
            }
        }
    }
    let wd = load_optional_json_value(&dir.join("work_data.json"));
    Some(WorkReportSummary {
        id,
        start_work_time: wd
            .as_ref()
            .and_then(|w| w.get("start_work_time"))
            .and_then(|v| v.as_u64()),
        end_work_time: wd
            .as_ref()
            .and_then(|w| w.get("end_work_time"))
            .and_then(|v| v.as_u64()),
        energy_consume: wd
            .as_ref()
            .and_then(|w| w.get("energy_consume"))
            .and_then(|v| v.as_f64()),
        height_of_knife: wd
            .as_ref()
            .and_then(|w| w.get("height_of_knife"))
            .and_then(|v| v.as_i64()),
        paths,
    })
}

/// Atomically serialize JSON to `target_path`, backing up any existing file first
/// into `<backup_root>/<unix_ms>/<relative_path>`.
pub fn atomic_write_json<T: Serialize>(
    backup_root: &Path,
    base_dir: &Path,
    target_path: &Path,
    value: &T,
) -> Result<(), MapError> {
    if let Some(parent) = target_path.parent() {
        fs::create_dir_all(parent)?;
    }

    if target_path.exists() {
        let rel = target_path
            .strip_prefix(base_dir)
            .unwrap_or_else(|_| Path::new(target_path.file_name().unwrap_or_default()));
        let backup_dest = backup_root.join(unix_millis().to_string()).join(rel);
        if let Some(parent) = backup_dest.parent() {
            fs::create_dir_all(parent)?;
        }
        fs::copy(target_path, &backup_dest)?;
    }

    let bytes = serde_json::to_vec_pretty(value)?;
    let tmp_name = format!(
        ".{}.tmp.{}.{}",
        target_path
            .file_name()
            .map(|n| n.to_string_lossy())
            .unwrap_or_default(),
        std::process::id(),
        unix_nanos()
    );
    let tmp_path = target_path.with_file_name(tmp_name);
    {
        let mut f = fs::File::create(&tmp_path)?;
        f.write_all(&bytes)?;
        f.write_all(b"\n")?;
        f.sync_all()?;
    }
    fs::rename(&tmp_path, target_path)?;
    Ok(())
}

fn unix_secs() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0)
}

fn unix_millis() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis())
        .unwrap_or(0)
}

fn unix_nanos() -> u128 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_nanos())
        .unwrap_or(0)
}
