use crate::backend::HardwareBackend;
use crate::types::{
    HardwareError, ManualDriveCmd, MowerCommand, MowerMode, MowerSettings, MowerState,
    ParamUpdate, Pose2D, RainTactics, TriageCaptureContext, TriageDirective, TriageVerdictKind,
    ZoneSummary,
};
use libremotion_map::{plan_coverage_with_edge_margins, CoveragePlan, GardenMap, PlanOptions, Point2};
use libremotion_nav::{
    extract_local_body_scan, yaw_error_rad, AutonomousNavigator, DynamicAvoidZone,
    EkfPoseEstimator, MultiResNdtMap, NavPhase, NavigatorConfig, ObstacleCluster, ObstacleShield,
    ObstacleShieldConfig, PassThroughCell, Pose3D, SafetyDirective, SafetyInputs, ScanContextDb,
};
use std::time::Instant;

pub struct SimulationBackend {
    garden: GardenMap,
    mode: MowerMode,
    previous_mode: Option<MowerMode>,
    pose: Pose2D,
    battery_pct: f32,
    blade_rpm: f32,
    ground_speed_mps: f32,
    error_code: i32,
    error_message: String,
    active_zone_name: String,
    settings: MowerSettings,
    plan: Option<CoveragePlan>,
    navigator: AutonomousNavigator,
    ekf: EkfPoseEstimator,
    shield: ObstacleShield,
    ndt_map: Option<MultiResNdtMap>,
    sc_db: Option<ScanContextDb>,
    last_cte_m: f32,
    last_nearest_obstacle_m: f32,
    last_nav_phase: NavPhase,
    completed_trail: Vec<Point2>,
    manual_drive: Option<ManualDriveCmd>,
    manual_ttl: f64,
    trail_accum_m: f64,
    prev_trail_xy: Point2,
    sim_time_s: f64,
    ai_enabled: bool,
    ai_triage_enabled: bool,
    ai_last_verdict: String,
    ai_events_count: usize,
    pass_cells: Vec<PassThroughCell>,
    avoid_zones: Vec<DynamicAvoidZone>,
}

impl SimulationBackend {
    pub fn new(garden: GardenMap) -> Self {
        let ch = &garden.charger_pose.charge_pos_0;
        let pose = Pose2D {
            x: ch.x,
            y: ch.y,
            yaw: ch.yaw,
        };
        let pose3 = Pose3D::from_xyz_rpy(ch.x, ch.y, 0.0, 0.0, 0.0, ch.yaw);

        let mut settings = MowerSettings::default();
        settings.animal_friendly_mode = garden.user_system_param.get_bool("animal_friendly_mode");
        settings.rain_protection = garden.user_system_param.get_bool("rainProtectionMode");
        if let Some(code) = garden.user_system_param.get_i64("rain_tactics") {
            settings.rain_tactics = RainTactics::from_code(code);
        }
        if let Some(v) = garden.user_system_param.get_i64("reverse_safety_mode") {
            settings.reverse_safety_mode = v != 0;
        }
        if let Some(v) = garden.user_system_param.get_i64("child_safety") {
            settings.child_protection = v != 0;
        }
        settings.auto_headlights = garden
            .user_system_param
            .get_i64("auto_headlights")
            .map_or(true, |v| v != 0);

        if let Some(sub0) = garden.task_schedule.subtasks.get("subtask0") {
            if let Some(rcp) = sub0.get("requestCoverageParam") {
                if let Some(kh) = rcp.get("knifeHeight").and_then(|v| v.as_u64()) {
                    settings.cutting_height_mm = (kh as u8).clamp(20, 70);
                }
                if let Some(sp) = rcp.get("speed").and_then(|v| v.as_f64()) {
                    if sp > 0.05 {
                        settings.mowing_speed_mps = sp.clamp(0.2, 0.6);
                    }
                }
                if let Some(cw) = rcp.get("channelWidth").and_then(|v| v.as_u64()) {
                    settings.path_spacing_cm = (cw as u8).clamp(8, 25);
                }
                if let Some(ang) = rcp.get("towardIncludedAngle").and_then(|v| v.as_f64()) {
                    settings.mowing_angle_deg = ang.clamp(-180.0, 180.0);
                }
            }
        }

        let nav_cfg = NavigatorConfig {
            mowing_speed_mps: settings.mowing_speed_mps,
            cutting_height_mm: settings.cutting_height_mm,
            ..NavigatorConfig::default()
        };

        let mut sim = Self {
            garden,
            mode: MowerMode::Docked,
            previous_mode: None,
            pose,
            battery_pct: 94.0,
            blade_rpm: 0.0,
            ground_speed_mps: 0.0,
            error_code: 0,
            error_message: String::new(),
            active_zone_name: "None".to_string(),
            settings,
            plan: None,
            navigator: AutonomousNavigator::new(nav_cfg),
            ekf: EkfPoseEstimator::new(pose3),
            shield: ObstacleShield::new(ObstacleShieldConfig::default()),
            ndt_map: None,
            sc_db: None,
            last_cte_m: 0.0,
            last_nearest_obstacle_m: f32::INFINITY,
            last_nav_phase: NavPhase::Idle,
            completed_trail: Vec::new(),
            manual_drive: None,
            manual_ttl: 0.0,
            trail_accum_m: 0.0,
            prev_trail_xy: [pose.x, pose.y],
            sim_time_s: 0.0,
            ai_enabled: false,
            ai_triage_enabled: false,
            ai_last_verdict: String::new(),
            ai_events_count: 0,
            pass_cells: Vec::new(),
            avoid_zones: Vec::new(),
        };
        sim.rebuild_plan(None);
        sim
    }

    fn plan_options(&self) -> PlanOptions {
        PlanOptions {
            angle_deg: self.settings.mowing_angle_deg,
            spacing_m: (self.settings.path_spacing_cm as f64) / 100.0,
            border_laps: self.settings.border_laps,
            speed_mps: self.settings.mowing_speed_mps,
        }
    }

    fn resolve_target_zone_id(&self) -> Option<i64> {
        let target = self.settings.target_zone.trim();
        if target.is_empty() || target.eq_ignore_ascii_case("All Zones") {
            return None;
        }
        for z in &self.garden.zones.elements {
            if zone_display_name(z.id) == target || z.id.to_string() == target {
                return Some(z.id);
            }
        }
        None
    }

    fn rebuild_plan(&mut self, zone_id: Option<i64>) {
        let opts = self.plan_options();
        let plan = self.compute_plan(zone_id, &opts);
        self.plan = Some(plan);
    }

    fn ensure_ndt_ready(&mut self) -> Result<(), HardwareError> {
        if self.ndt_map.is_none() {
            let Some(cloud) = self.garden.global_map.as_ref() else {
                return Err(HardwareError(
                    "global_map.pcd is not loaded for NDT localization".to_string(),
                ));
            };
            let ndt = MultiResNdtMap::from_point_cloud(cloud);
            let sc = ScanContextDb::build_from_point_cloud(cloud, &[]);
            self.ndt_map = Some(ndt);
            self.sc_db = Some(sc);
        }
        Ok(())
    }

    fn zone_summaries(&self) -> Vec<ZoneSummary> {
        self.garden
            .zones
            .elements
            .iter()
            .map(|z| ZoneSummary {
                id: z.id,
                name: zone_display_name(z.id),
                area_m2: z.area_m2(),
                perimeter_m: z.perimeter_m(),
                vertex_count: z.points.len() / 2,
            })
            .collect()
    }

    fn start_mowing_zone(&mut self, zone_id: Option<i64>) {
        self.manual_drive = None;
        let selected = zone_id.or_else(|| self.resolve_target_zone_id());
        self.rebuild_plan(selected);
        if let Some(id) = selected {
            self.active_zone_name = zone_display_name(id);
        } else if let Some(first) = self.garden.zones.elements.first() {
            self.active_zone_name = zone_display_name(first.id);
        } else {
            self.active_zone_name = "Default Lawn".to_string();
        }
        self.mode = MowerMode::Mowing;
        self.previous_mode = None;
        self.error_code = 0;
        self.error_message.clear();
        self.completed_trail.clear();
        self.completed_trail.push([self.pose.x, self.pose.y]);
        self.prev_trail_xy = [self.pose.x, self.pose.y];
        self.trail_accum_m = 0.0;

        if let Some(plan) = &self.plan {
            let charger = Some(&self.garden.charger_pose.charge_pos_0);
            self.navigator
                .start_plan(plan, &self.garden.connect_road.roads, charger);
            self.last_nav_phase = self.navigator.phase();
        }
    }

    fn charger_xy(&self) -> Point2 {
        let ch = &self.garden.charger_pose.charge_pos_0;
        [ch.x, ch.y]
    }

    fn clear_safety(&self) -> SafetyInputs {
        SafetyInputs {
            bumper_active: false,
            lifted: false,
            tilt_exceeded: false,
            estop_active: false,
            obstacle: self.shield.evaluate(&[]),
            obstacle_sectors_m: [99.9; 4],
            ir_sensor_pair: [0, 0],
            charging: false,
            roll_rad: 0.0,
            pitch_rad: 0.0,
        }
    }

    pub fn last_nav_phase(&self) -> NavPhase {
        self.last_nav_phase
    }

    pub fn last_cte_m(&self) -> f32 {
        self.last_cte_m
    }

    pub fn last_nearest_obstacle_m(&self) -> f32 {
        self.last_nearest_obstacle_m
    }

    pub fn ekf_pose(&self) -> Pose3D {
        self.ekf.pose()
    }

    pub fn ekf_confidence(&self) -> f32 {
        self.ekf.confidence()
    }

    pub fn ekf_gyro_z_bias(&self) -> f64 {
        self.ekf.gyro_z_bias()
    }

    pub fn sync_external_battery_pct(&mut self, battery_pct: f32) {
        if battery_pct.is_finite() {
            self.battery_pct = battery_pct.clamp(0.0, 100.0);
        }
    }

    pub fn sync_external_pose(&mut self, pose: Pose2D, physically_charging: Option<bool>) {
        self.pose = pose;
        self.ekf
            .reset(Pose3D::from_xyz_rpy(pose.x, pose.y, 0.0, 0.0, 0.0, pose.yaw));
        if let Some(chg) = physically_charging {
            if !chg && self.mode == MowerMode::Docked {
                self.mode = MowerMode::Paused;
            } else if chg && self.mode == MowerMode::Paused && self.manual_drive.is_none() {
                self.mode = MowerMode::Docked;
            }
        }
    }

    pub fn force_returning_to_dock(&mut self) {
        self.manual_drive = None;
        self.previous_mode = None;
        let cur = Pose3D::from_xyz_rpy(self.pose.x, self.pose.y, 0.0, 0.0, 0.0, self.pose.yaw);
        self.navigator.start_return_to_dock(
            cur,
            &self.garden.charger_pose.charge_pos_0,
            &self.garden.connect_road.roads,
        );
        self.last_nav_phase = self.navigator.phase();
        self.mode = MowerMode::Returning;
        self.blade_rpm = 0.0;
    }
}

impl HardwareBackend for SimulationBackend {
    fn get_state(&self) -> MowerState {
        let docked = self.mode == MowerMode::Docked;
        let charging = docked && self.battery_pct < 99.8;
        let mowing_active = self.mode == MowerMode::Mowing;
        let progress_pct = self.navigator.progress_pct();
        let voltage = 18.0 + (self.battery_pct / 100.0) * 3.6;

        let trail_step = (self.completed_trail.len() / 500).max(1);
        let completed_trail_sample = self
            .completed_trail
            .iter()
            .step_by(trail_step)
            .copied()
            .collect();

        let nearest = if self.last_nearest_obstacle_m.is_finite() {
            (self.last_nearest_obstacle_m * 100.0).round() / 100.0
        } else {
            99.9
        };
        let (gps_lat, gps_lon) = self.garden.wgs84_for_local(self.pose.x, self.pose.y);

        MowerState {
            mode: self.mode,
            docked,
            charging,
            mowing_active,
            rain_protection_active: self.settings.rain_protection,
            error_present: self.error_code != 0,
            error_code: self.error_code,
            error_message: self.error_message.clone(),
            battery_pct: (self.battery_pct * 10.0).round() / 10.0,
            battery_voltage: (voltage * 100.0).round() / 100.0,
            blade_rpm: self.blade_rpm.round(),
            ground_speed_mps: (self.ground_speed_mps * 100.0).round() / 100.0,
            progress_pct: (progress_pct * 10.0).round() / 10.0,
            total_lawn_area_m2: (self.garden.total_lawn_area_m2() * 10.0).round() / 10.0,
            active_zone_count: self.garden.zones.elements.len(),
            active_zone_name: self.active_zone_name.clone(),
            lidar_map_points: self.garden.lidar_point_count(),
            pose: self.pose,
            settings: self.settings.clone(),
            zones: self.zone_summaries(),
            has_interrupted_task: self.previous_mode == Some(MowerMode::Mowing)
                && self.mode == MowerMode::Paused,
            backend_name: "sim".to_string(),
            completed_trail_sample,
            localization_confidence: (self.ekf.confidence() * 1000.0).round() / 1000.0,
            cross_track_error_m: (self.last_cte_m * 1000.0).round() / 1000.0,
            nearest_obstacle_m: nearest,
            nav_phase: format!("{:?}", self.last_nav_phase),
            bumper_active: false,
            lifted: false,
            camera_ready: false,
            headlights_active: self.settings.headlights,
            ai_enabled: self.ai_enabled,
            ai_triage_enabled: self.ai_triage_enabled,
            ai_last_verdict: self.ai_last_verdict.clone(),
            ai_events_count: self.ai_events_count,
            gps_lat,
            gps_lon,
            gps_anchor_heading_deg: self.garden.gps_anchor.heading_deg,
            wifi_rssi_dbm: -55,
        }
    }

    fn send_command(&mut self, cmd: MowerCommand) -> Result<(), HardwareError> {
        match cmd {
            MowerCommand::StartMowing => {
                self.start_mowing_zone(None);
            }
            MowerCommand::MowZone { zone_id } => {
                self.start_mowing_zone(Some(zone_id));
            }
            MowerCommand::Pause => {
                if self.mode == MowerMode::Mowing || self.mode == MowerMode::Returning {
                    self.previous_mode = Some(self.mode);
                    self.mode = MowerMode::Paused;
                    self.navigator.pause();
                    self.last_nav_phase = self.navigator.phase();
                    self.ground_speed_mps = 0.0;
                    self.blade_rpm = 0.0;
                    self.manual_drive = None;
                }
            }
            MowerCommand::Stop => {
                self.navigator.stop();
                self.navigator.clear_emergency();
                self.last_nav_phase = self.navigator.phase();
                self.mode = if self.is_near_charger(0.35) {
                    MowerMode::Docked
                } else {
                    MowerMode::Paused
                };
                self.previous_mode = None;
                self.ground_speed_mps = 0.0;
                self.blade_rpm = 0.0;
                self.manual_drive = None;
            }
            MowerCommand::ReturnToDock => {
                self.manual_drive = None;
                self.previous_mode = None;
                if self.is_near_charger(0.18) {
                    let ch = &self.garden.charger_pose.charge_pos_0;
                    self.pose = Pose2D {
                        x: ch.x,
                        y: ch.y,
                        yaw: ch.yaw,
                    };
                    self.ekf
                        .reset(Pose3D::from_xyz_rpy(ch.x, ch.y, 0.0, 0.0, 0.0, ch.yaw));
                    self.navigator.stop();
                    self.last_nav_phase = self.navigator.phase();
                    self.mode = MowerMode::Docked;
                    self.ground_speed_mps = 0.0;
                    self.blade_rpm = 0.0;
                } else {
                    let cur = Pose3D::from_xyz_rpy(self.pose.x, self.pose.y, 0.0, 0.0, 0.0, self.pose.yaw);
                    let zone = self.garden.zones.elements.first();
                    let outer = zone.map(|z| z.polygon());
                    let holes = zone
                        .map(|z| self.garden.zone_holes(z.id))
                        .unwrap_or_default();
                    self.navigator.start_return_to_dock_routed(
                        cur,
                        &self.garden.charger_pose.charge_pos_0,
                        &self.garden.connect_road.roads,
                        outer.as_deref(),
                        &holes,
                        &[],
                    );
                    self.last_nav_phase = self.navigator.phase();
                    self.mode = MowerMode::Returning;
                    self.blade_rpm = 0.0;
                }
            }
            MowerCommand::ResumeInterrupted => {
                if let Some(prev) = self.previous_mode.take() {
                    self.mode = prev;
                    self.navigator.resume();
                    self.last_nav_phase = self.navigator.phase();
                } else if self.mode == MowerMode::Paused || self.mode == MowerMode::Docked {
                    self.start_mowing_zone(None);
                }
            }
            MowerCommand::ManualDrive {
                linear,
                angular,
                blades,
            } => {
                self.navigator.pause();
                self.manual_drive = Some(ManualDriveCmd {
                    linear: linear.clamp(-0.6, 0.6),
                    angular: angular.clamp(-1.8, 1.8),
                    blades: blades && linear >= 0.0,
                });
                self.manual_ttl = 0.6;
                self.mode = MowerMode::Paused;
                self.ground_speed_mps = linear.abs() as f32;
                self.blade_rpm = if blades && linear >= 0.0 {
                    2800.0
                } else {
                    0.0
                };
            }
        }
        Ok(())
    }

    fn set_param(&mut self, update: ParamUpdate) -> Result<(), HardwareError> {
        let mut persist_user_params = false;
        let mut replan = false;
        match update {
            ParamUpdate::CuttingHeightMm(v) => {
                self.settings.cutting_height_mm = v.clamp(20, 70);
            }
            ParamUpdate::MowingSpeedMps(v) => {
                self.settings.mowing_speed_mps = v.clamp(0.2, 0.6);
                replan = true;
            }
            ParamUpdate::PathSpacingCm(v) => {
                self.settings.path_spacing_cm = v.clamp(8, 25);
                replan = true;
            }
            ParamUpdate::MowingAngleDeg(v) => {
                self.settings.mowing_angle_deg = v.clamp(-180.0, 180.0);
                replan = true;
            }
            ParamUpdate::BorderLaps(v) => {
                self.settings.border_laps = v.min(8);
                replan = true;
            }
            ParamUpdate::AnimalFriendlyMode(v) => {
                self.settings.animal_friendly_mode = v;
                self.garden
                    .user_system_param
                    .set_i64("animal_friendly_mode", if v { 1 } else { 0 });
                persist_user_params = true;
            }
            ParamUpdate::RainProtection(v) => {
                self.settings.rain_protection = v;
                self.garden
                    .user_system_param
                    .set_i64("rainProtectionMode", if v { 1 } else { 0 });
                persist_user_params = true;
            }
            ParamUpdate::RainTactics(v) => {
                self.settings.rain_tactics = v;
                self.garden
                    .user_system_param
                    .set_i64("rain_tactics", v.to_code());
                persist_user_params = true;
            }
            ParamUpdate::Headlights(v) => {
                self.settings.headlights = v;
            }
            ParamUpdate::AutoHeadlights(v) => {
                self.settings.auto_headlights = v;
                self.garden
                    .user_system_param
                    .set_i64("auto_headlights", i64::from(v));
                persist_user_params = true;
            }
            ParamUpdate::TargetZone(v) => {
                self.settings.target_zone = v;
                replan = true;
            }
            ParamUpdate::BladesArmed(v) => {
                self.settings.blades_armed = v;
            }
            ParamUpdate::ReverseSafetyMode(v) => {
                self.settings.reverse_safety_mode = v;
                self.garden
                    .user_system_param
                    .set_i64("reverse_safety_mode", if v { 1 } else { 0 });
                persist_user_params = true;
            }
            ParamUpdate::ChildProtection(v) => {
                self.settings.child_protection = v;
                self.garden
                    .user_system_param
                    .set_i64("child_safety", if v { 1 } else { 0 });
                persist_user_params = true;
            }
        }
        if replan {
            let zone_id = self.resolve_target_zone_id();
            self.rebuild_plan(zone_id);
        }
        if persist_user_params && self.garden.nav_dir.exists() {
            let _ = self.garden.save_user_params();
        }
        Ok(())
    }

    fn tick(&mut self, dt_secs: f64) {
        let dt = dt_secs.clamp(0.0, 0.25);
        if dt <= 0.0 {
            return;
        }
        self.sim_time_s += dt;

        // Handle transient manual drive command.
        if let Some(cmd) = self.manual_drive.clone() {
            self.manual_ttl -= dt;
            let yaw_mid = self.pose.yaw + 0.5 * cmd.angular * dt;
            self.pose.x += cmd.linear * yaw_mid.cos() * dt;
            self.pose.y += cmd.linear * yaw_mid.sin() * dt;
            self.pose.yaw += cmd.angular * dt;
            self.ekf.update_wheel_odom(dt, cmd.linear, cmd.angular);
            self.ground_speed_mps = cmd.linear.abs() as f32;
            self.blade_rpm = if cmd.blades && cmd.linear >= 0.0 {
                2800.0
            } else {
                0.0
            };
            if self.manual_ttl <= 0.0 {
                self.manual_drive = None;
                self.ground_speed_mps = 0.0;
                self.blade_rpm = 0.0;
            }
            return;
        }

        match self.mode {
            MowerMode::Docked => {
                self.blade_rpm = (self.blade_rpm - 1200.0 * dt as f32).max(0.0);
                self.ground_speed_mps = 0.0;
                self.last_cte_m = 0.0;
                self.last_nav_phase = NavPhase::Idle;
                self.battery_pct = (self.battery_pct + 0.8 * dt as f32).min(100.0);
            }
            MowerMode::Paused | MowerMode::Error => {
                self.blade_rpm = (self.blade_rpm - 1500.0 * dt as f32).max(0.0);
                self.ground_speed_mps = 0.0;
                self.last_nav_phase = self.navigator.phase();
            }
            MowerMode::Mowing | MowerMode::Returning => {
                if self.mode == MowerMode::Mowing && self.battery_pct < 15.0 {
                    self.previous_mode = Some(MowerMode::Mowing);
                    let cur = Pose3D::from_xyz_rpy(
                        self.pose.x,
                        self.pose.y,
                        0.0,
                        0.0,
                        0.0,
                        self.pose.yaw,
                    );
                    let zone = self.garden.zones.elements.first();
                    let outer = zone.map(|z| z.polygon());
                    let holes = zone
                        .map(|z| self.garden.zone_holes(z.id))
                        .unwrap_or_default();
                    self.navigator.start_return_to_dock_routed(
                        cur,
                        &self.garden.charger_pose.charge_pos_0,
                        &self.garden.connect_road.roads,
                        outer.as_deref(),
                        &holes,
                        &[],
                    );
                    self.mode = MowerMode::Returning;
                    self.blade_rpm = 0.0;
                }

                // Sub-step closed-loop differential drive kinematics at <= 25 ms for tight tracking.
                let sub_steps = ((dt / 0.025).ceil() as usize).clamp(1, 10);
                let sub_dt = dt / (sub_steps as f64);
                let safety = self.clear_safety();
                self.last_nearest_obstacle_m = safety.obstacle.nearest_obstacle_m;

                let mut last_cmd = None;
                for _ in 0..sub_steps {
                    let pose3 = Pose3D::from_xyz_rpy(
                        self.pose.x,
                        self.pose.y,
                        0.0,
                        0.0,
                        0.0,
                        self.pose.yaw,
                    );
                    let cmd = self.navigator.step(sub_dt, pose3, safety);
                    let yaw_mid = self.pose.yaw + 0.5 * cmd.angular_vel_radps * sub_dt;
                    self.pose.x += cmd.linear_vel_mps * yaw_mid.cos() * sub_dt;
                    self.pose.y += cmd.linear_vel_mps * yaw_mid.sin() * sub_dt;
                    self.pose.yaw += cmd.angular_vel_radps * sub_dt;
                    self.ekf
                        .update_wheel_odom(sub_dt, cmd.linear_vel_mps, cmd.angular_vel_radps);
                    last_cmd = Some(cmd);
                    if self.navigator.is_finished() {
                        break;
                    }
                }

                if let Some(cmd) = last_cmd {
                    self.ground_speed_mps = cmd.linear_vel_mps.abs() as f32;
                    self.blade_rpm = cmd.blade_rpm_cmd as f32;
                    self.last_cte_m = cmd.cross_track_error_m as f32;
                    self.last_nav_phase = cmd.phase;
                }

                let dx = self.pose.x - self.prev_trail_xy[0];
                let dy = self.pose.y - self.prev_trail_xy[1];
                let moved = (dx * dx + dy * dy).sqrt();
                self.trail_accum_m += moved;
                self.prev_trail_xy = [self.pose.x, self.pose.y];
                if self.trail_accum_m >= 0.25 {
                    self.completed_trail.push([self.pose.x, self.pose.y]);
                    self.trail_accum_m = 0.0;
                    if self.completed_trail.len() > 8000 {
                        self.completed_trail.drain(0..2000);
                    }
                }

                let drain = if self.mode == MowerMode::Mowing {
                    0.04
                } else {
                    0.015
                };
                self.battery_pct = (self.battery_pct - drain * dt as f32).max(0.0);

                if self.navigator.is_finished() {
                    if self.mode == MowerMode::Mowing {
                        let cur = Pose3D::from_xyz_rpy(
                            self.pose.x,
                            self.pose.y,
                            0.0,
                            0.0,
                            0.0,
                            self.pose.yaw,
                        );
                        self.navigator.start_return_to_dock(
                            cur,
                            &self.garden.charger_pose.charge_pos_0,
                            &self.garden.connect_road.roads,
                        );
                        self.mode = MowerMode::Returning;
                        self.blade_rpm = 0.0;
                        self.last_nav_phase = self.navigator.phase();
                    } else {
                        let ch = &self.garden.charger_pose.charge_pos_0;
                        self.pose = Pose2D {
                            x: ch.x,
                            y: ch.y,
                            yaw: ch.yaw,
                        };
                        self.ekf.reset(Pose3D::from_xyz_rpy(
                            ch.x, ch.y, 0.0, 0.0, 0.0, ch.yaw,
                        ));
                        self.mode = MowerMode::Docked;
                        self.ground_speed_mps = 0.0;
                        self.blade_rpm = 0.0;
                        self.last_nav_phase = NavPhase::Idle;
                    }
                }
            }
        }
    }

    fn snapshot_pose(&self) -> Pose2D {
        self.pose
    }

    fn garden(&self) -> &GardenMap {
        &self.garden
    }

    fn garden_mut(&mut self) -> &mut GardenMap {
        &mut self.garden
    }

    fn active_plan(&self) -> Option<&CoveragePlan> {
        self.plan.as_ref()
    }

    fn completed_trail(&self) -> &[Point2] {
        &self.completed_trail
    }

    fn compute_plan(&self, zone_id: Option<i64>, options: &PlanOptions) -> CoveragePlan {
        let target = match zone_id {
            Some(id) => self.garden.zones.elements.iter().find(|z| z.id == id),
            None => self.garden.zones.elements.first(),
        };
        if let Some(zone) = target {
            let outer = zone.polygon();
            let edge_margins: Option<Vec<f64>> = zone
                .extra
                .get("edge_margins_m")
                .and_then(|v| v.as_array())
                .map(|arr| arr.iter().filter_map(|x| x.as_f64()).collect())
                .filter(|v: &Vec<f64>| v.len() == outer.len());
            let holes = self.garden.zone_holes(zone.id);
            let walls = self.garden.virtual_wall_polylines();
            plan_coverage_with_edge_margins(
                Some(zone.id),
                &outer,
                edge_margins.as_deref(),
                &holes,
                &walls,
                options,
            )
        } else {
            plan_coverage_with_edge_margins(None, &[], None, &[], &[], options)
        }
    }

    fn on_garden_mutated(&mut self) {
        let selected = self.resolve_target_zone_id();
        self.rebuild_plan(selected);
        self.ndt_map = None;
        self.sc_db = None;
    }

    fn localization_summary(&self) -> serde_json::Value {
        let ep = self.ekf.pose();
        let grid_stats: Vec<serde_json::Value> = self
            .ndt_map
            .as_ref()
            .map(|m| {
                m.grids()
                    .iter()
                    .map(|g| {
                        serde_json::json!({
                            "resolution_m": g.resolution(),
                            "voxels": g.len(),
                            "points": g.total_points(),
                        })
                    })
                    .collect()
            })
            .unwrap_or_default();
        serde_json::json!({
            "available": self.garden.global_map.is_some(),
            "ndt_loaded": self.ndt_map.is_some(),
            "lidar_map_points": self.garden.lidar_point_count(),
            "scan_context_entries": self.sc_db.as_ref().map(|d| d.len()).unwrap_or(0),
            "ndt_grids": grid_stats,
            "nav_phase": format!("{:?}", self.last_nav_phase),
            "cross_track_error_m": self.last_cte_m,
            "nearest_obstacle_m": if self.last_nearest_obstacle_m.is_finite() {
                self.last_nearest_obstacle_m
            } else {
                99.9
            },
            "ekf": {
                "x": ep.x,
                "y": ep.y,
                "z": ep.z,
                "roll_deg": ep.roll.to_degrees(),
                "pitch_deg": ep.pitch.to_degrees(),
                "yaw_deg": ep.yaw.to_degrees(),
                "gyro_z_bias_radps": self.ekf.gyro_z_bias(),
                "confidence": self.ekf.confidence(),
            },
            "camera_ready": false,
        })
    }

    fn relocalize(&mut self) -> Result<serde_json::Value, HardwareError> {
        let t0 = Instant::now();
        self.ensure_ndt_ready()?;
        let truth = Pose3D::from_xyz_rpy(self.pose.x, self.pose.y, 0.0, 0.0, 0.0, self.pose.yaw);
        let cloud = self
            .garden
            .global_map
            .as_ref()
            .ok_or_else(|| HardwareError("global_map.pcd missing".to_string()))?;
        let body_scan = extract_local_body_scan(cloud, truth, 18.0);
        if body_scan.len() < 20 {
            return Err(HardwareError(
                "too few LiDAR points near current pose for ScanContext relocalization"
                    .to_string(),
            ));
        }

        let ndt = self.ndt_map.as_ref().unwrap();
        let sc = self.sc_db.as_ref().unwrap();
        let res = sc
            .relocalize_global(ndt, &body_scan)
            .ok_or_else(|| HardwareError("ScanContext relocalization returned no match".to_string()))?;
        let accepted = self.ekf.update_ndt(&res);
        let xy_err = ((res.pose.x - truth.x).powi(2) + (res.pose.y - truth.y).powi(2)).sqrt();
        let yaw_err_deg = yaw_error_rad(&res.pose, &truth).to_degrees().abs();
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;

        Ok(serde_json::json!({
            "ok": true,
            "mode": "global_scan_context_plus_ndt",
            "converged": res.converged,
            "ekf_accepted": accepted,
            "scan_points": body_scan.len(),
            "pose": {
                "x": res.pose.x,
                "y": res.pose.y,
                "z": res.pose.z,
                "yaw_deg": res.pose.yaw.to_degrees(),
            },
            "xy_err_m": xy_err,
            "yaw_err_deg": yaw_err_deg,
            "score": res.score,
            "correspondence_ratio": res.correspondence_ratio,
            "iterations": res.iterations,
            "elapsed_ms": elapsed_ms,
            "confidence": self.ekf.confidence(),
        }))
    }

    fn prepare_triage_capture(&self) -> TriageCaptureContext {
        let body_scan = self
            .garden
            .global_map
            .as_ref()
            .map(|c| {
                let pose3 = Pose3D::from_xyz_rpy(self.pose.x, self.pose.y, 0.0, 0.0, 0.0, self.pose.yaw);
                extract_local_body_scan(c, pose3, 4.5)
            })
            .unwrap_or_default();
        let cluster = self
            .shield
            .extract_front_cluster(&body_scan)
            .unwrap_or(ObstacleCluster {
                min_xyz: [0.55, -0.18, 0.08],
                max_xyz: [0.85, 0.18, 0.34],
                centroid_body: [0.70, 0.0, 0.21],
                approx_radius_m: 0.22,
                height_above_ground_m: 0.34,
                edge_distance_m: 0.35,
                point_count: body_scan.len().max(12),
            });
        let (sy, cy) = self.pose.yaw.sin_cos();
        let world_xy = [
            self.pose.x + cluster.centroid_body[0] * cy - cluster.centroid_body[1] * sy,
            self.pose.y + cluster.centroid_body[0] * sy + cluster.centroid_body[1] * cy,
        ];
        TriageCaptureContext {
            pose: self.pose,
            cluster,
            world_xy,
            body_scan,
            cam_calib: None,
            cam0_device: None,
            nav_phase: format!("{:?}", self.last_nav_phase),
            cached_gray: None,
        }
    }

    fn apply_triage_directive(&mut self, directive: &TriageDirective) -> Result<String, HardwareError> {
        let now_s = self.sim_time_s;
        self.pass_cells.retain(|c| now_s < c.expires_at_s);
        self.avoid_zones.retain(|z| now_s < z.expires_at_s);
        let action = match directive.verdict {
            TriageVerdictKind::TallWeedOrGrass => {
                let r = directive.approx_radius_m.clamp(0.30, 0.55);
                self.pass_cells.push(PassThroughCell {
                    cx: directive.world_xy[0],
                    cy: directive.world_xy[1],
                    radius_m: r,
                    max_clear_height_m: 0.45,
                    expires_at_s: now_s + 120.0,
                });
                "pass_through_cell_120s".to_string()
            }
            TriageVerdictKind::AnimalOrPerson => {
                self.navigator.pause();
                self.blade_rpm = 0.0;
                self.ground_speed_mps = 0.0;
                let r = (directive.approx_radius_m + 0.65).clamp(0.80, 2.00);
                self.avoid_zones.push(DynamicAvoidZone {
                    cx: directive.world_xy[0],
                    cy: directive.world_xy[1],
                    radius_m: r,
                    stop_blades: true,
                    expires_at_s: now_s + 7200.0,
                });
                "animal_avoid_zone_2h_blades_off".to_string()
            }
            TriageVerdictKind::BypassableClutter => {
                let r = directive.approx_radius_m + directive.safety_margin_m.clamp(0.15, 0.50);
                self.avoid_zones.push(DynamicAvoidZone {
                    cx: directive.world_xy[0],
                    cy: directive.world_xy[1],
                    radius_m: r,
                    stop_blades: false,
                    expires_at_s: now_s + 1800.0,
                });
                let pose3 = Pose3D::from_xyz_rpy(self.pose.x, self.pose.y, 0.0, 0.0, 0.0, self.pose.yaw);
                let zone = self.garden.zones.elements.first();
                let outer = zone.map(|z| z.polygon());
                let holes = zone
                    .map(|z| self.garden.zone_holes(z.id))
                    .unwrap_or_default();
                let bypassed = self.navigator.splice_local_bypass(
                    pose3,
                    directive.world_xy,
                    r,
                    outer.as_deref(),
                    &holes,
                );
                if bypassed {
                    self.last_nav_phase = self.navigator.phase();
                    "bypass_arc_spliced".to_string()
                } else {
                    "avoid_zone_logged".to_string()
                }
            }
            TriageVerdictKind::EntanglementOrTrap => {
                self.navigator.pause();
                self.blade_rpm = 0.0;
                self.ground_speed_mps = 0.0;
                if matches!(self.mode, MowerMode::Mowing | MowerMode::Returning) {
                    self.previous_mode = Some(self.mode);
                    self.mode = MowerMode::Paused;
                }
                self.error_code = 9001;
                self.error_message = format!("AI hazard pause: {}", directive.label);
                "hard_pause_hazard".to_string()
            }
        };
        Ok(action)
    }

    fn set_ai_status_summary(
        &mut self,
        enabled: bool,
        triage_enabled: bool,
        last_verdict: &str,
        events_count: usize,
    ) {
        self.ai_enabled = enabled;
        self.ai_triage_enabled = triage_enabled;
        self.ai_last_verdict = last_verdict.to_string();
        self.ai_events_count = events_count;
    }
}

impl SimulationBackend {
    fn is_near_charger(&self, tol_m: f64) -> bool {
        let [cx, cy] = self.charger_xy();
        let dx = self.pose.x - cx;
        let dy = self.pose.y - cy;
        (dx * dx + dy * dy).sqrt() <= tol_m
    }
}

pub fn zone_display_name(id: i64) -> String {
    format!("Zone {}", id)
}

#[allow(dead_code)]
fn _assert_directive_used(_: SafetyDirective) {}
