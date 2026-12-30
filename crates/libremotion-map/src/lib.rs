pub mod garden;
pub mod geometry;
pub mod pcd;
pub mod render;

pub use garden::{
    atomic_write_json, BackupBundle, ChargerPose, ConnectRoad, ConnectRoadFile, CorridorFile,
    ElementEntry, ElementsFile, ElementsHashMapping, ExtendedMapMeta, GardenMap, LocalizationFile,
    LocalizationPose, MapDataFile, MapDataTrajectory, MapError, MaskInfo, NoMowerPeriodFile,
    RasterMap, TaskScheduleFile, UserParamEntry, UserSystemParamFile, WorkReportSummary,
};
pub use geometry::{
    bbox, normalize_ccw, plan_coverage, point_in_polygon, polygon_area, polygon_perimeter,
    polygon_signed_area, polyline_length, BBox, CoveragePlan, PlanOptions, Point2,
};
pub use pcd::{PcdHeader, PointCloud};
pub use render::{render_map_png, RenderOptions, RobotMarker};
