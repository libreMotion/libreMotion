use crate::types::{
    HardwareError, MowerCommand, MowerState, ParamUpdate, Pose2D, TriageCaptureContext,
    TriageDirective,
};
use libremotion_map::{CoveragePlan, GardenMap, PlanOptions, Point2};

pub trait HardwareBackend: Send {
    fn get_state(&self) -> MowerState;
    fn send_command(&mut self, cmd: MowerCommand) -> Result<(), HardwareError>;
    fn set_param(&mut self, update: ParamUpdate) -> Result<(), HardwareError>;
    fn tick(&mut self, dt_secs: f64);
    fn snapshot_pose(&self) -> Pose2D;

    fn garden(&self) -> &GardenMap;
    fn garden_mut(&mut self) -> &mut GardenMap;

    fn active_plan(&self) -> Option<&CoveragePlan>;
    fn completed_trail(&self) -> &[Point2];

    fn compute_plan(&self, zone_id: Option<i64>, options: &PlanOptions) -> CoveragePlan;
    fn on_garden_mutated(&mut self);

    fn localization_summary(&self) -> serde_json::Value {
        serde_json::json!({
            "available": false,
            "reason": "backend does not expose localization telemetry"
        })
    }

    fn relocalize(&mut self) -> Result<serde_json::Value, HardwareError> {
        Err(HardwareError(
            "relocalization not supported by this backend".to_string(),
        ))
    }

    fn take_hardware_reset_request(&mut self) -> bool {
        false
    }

    fn pending_obstacle_triage(&mut self) -> Option<TriageCaptureContext> {
        None
    }

    fn prepare_triage_capture(&self) -> TriageCaptureContext {
        let pose = self.snapshot_pose();
        let cluster = libremotion_nav::ObstacleCluster {
            min_xyz: [0.55, -0.18, 0.08],
            max_xyz: [0.85, 0.18, 0.34],
            centroid_body: [0.70, 0.0, 0.21],
            approx_radius_m: 0.22,
            height_above_ground_m: 0.34,
            edge_distance_m: 0.35,
            point_count: 12,
        };
        let (sy, cy) = pose.yaw.sin_cos();
        let world_xy = [
            pose.x + cluster.centroid_body[0] * cy - cluster.centroid_body[1] * sy,
            pose.y + cluster.centroid_body[0] * sy + cluster.centroid_body[1] * cy,
        ];
        TriageCaptureContext {
            pose,
            cluster,
            world_xy,
            body_scan: Vec::new(),
            cam_calib: None,
            cam0_device: None,
            nav_phase: self.get_state().nav_phase,
            cached_gray: None,
        }
    }

    fn latest_camera_png(&self) -> Option<(Vec<u8>, String)> {
        None
    }

    fn trigger_ai_triage_requested(&mut self) -> bool {
        false
    }

    fn apply_triage_directive(&mut self, _directive: &TriageDirective) -> Result<String, HardwareError> {
        Ok("no-op".to_string())
    }

    fn set_ai_status_summary(
        &mut self,
        _enabled: bool,
        _triage_enabled: bool,
        _last_verdict: &str,
        _events_count: usize,
    ) {
    }
}
