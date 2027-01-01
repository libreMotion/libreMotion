pub mod automap;
pub mod garden;
pub mod geometry;
pub mod pcd;
pub mod render;

pub use automap::{
    build_bev_analysis, compile_proposed_map_diff, default_margin_for_edge_type,
    optimize_garden_boundaries, AutoMapVlmDecision, BevAnalysis, BevEdgeCandidate,
    BevObstacleCandidate, BoundaryOptimizationResult, EdgeMarginSummary, ProjectedGroundPatch,
    ProposedMapDiff, VlmEdgeDecision, VlmObstacleDecision, ZoneOptimizationMetrics,
};
pub use garden::{
    atomic_write_json, is_subtask_schedule_enabled, BackupBundle, ChargerPose, ChargerPoseFile,
    ConnectRoad, ConnectRoadFile, CorridorFile, ElementEntry, ElementsFile, ElementsHashMapping,
    ExtendedMapMeta, GardenMap, GpsAnchor, LocalizationFile, LocalizationPose, MapDataFile,
    MapDataTrajectory, MapError, MaskInfo, NoMowerPeriodFile, RasterMap, TaskScheduleFile,
    UserParamEntry, UserSystemParamFile, WorkReportSummary, DEFAULT_GPS_ANCHOR_HEADING_DEG,
    DEFAULT_GPS_ANCHOR_LAT, DEFAULT_GPS_ANCHOR_LON,
};
pub use geometry::{
    bbox, inset_polygon_per_edge, normalize_ccw, plan_corridor_path, plan_coverage,
    plan_coverage_with_edge_margins, point_in_polygon, point_in_region, polygon_area,
    polygon_is_simple, polygon_perimeter, polygon_signed_area, polyline_length, BBox,
    CoveragePlan, PlanOptions, Point2,
};
pub use pcd::{PcdHeader, PointCloud};
pub use render::{
    blend_rgba_px, draw_line_rgba, draw_rect_outline_rgba, draw_text_5x7, encode_rgba_png,
    fill_rect_rgba, render_map_png, RenderOptions, RobotMarker,
};
