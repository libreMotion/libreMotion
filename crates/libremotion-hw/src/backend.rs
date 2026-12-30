use crate::types::{HardwareError, MowerCommand, MowerState, ParamUpdate, Pose2D};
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
}
