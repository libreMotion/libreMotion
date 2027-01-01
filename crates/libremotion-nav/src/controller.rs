use crate::math::{normalize_angle, Pose3D};
use crate::obstacle::SafetyDirective;
use libremotion_map::{ChargerPose, ConnectRoad, CoveragePlan, Point2};
use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum NavPhase {
    Idle,
    Undocking,
    TransitingChannel,
    MowingStripe,
    TurningToNextStripe,
    ObstacleHold,
    ReturningToDock,
    DockingCreep,
    EmergencyLatched,
}

#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
pub struct ControlCommand {
    pub linear_vel_mps: f64,
    pub angular_vel_radps: f64,
    pub blade_rpm_cmd: u16,
    pub cutting_height_mm: u8,
    pub phase: NavPhase,
    pub cross_track_error_m: f64,
}

#[derive(Debug, Clone, Copy, Default, Serialize, Deserialize)]
pub struct SafetyInputs {
    pub bumper_active: bool,
    pub lifted: bool,
    pub tilt_exceeded: bool,
    pub estop_active: bool,
    pub obstacle: SafetyDirective,
    #[serde(default)]
    pub obstacle_sectors_m: [f32; 4],
    #[serde(default)]
    pub ir_sensor_pair: [u8; 2],
    #[serde(default)]
    pub charging: bool,
    #[serde(default)]
    pub roll_rad: f64,
    #[serde(default)]
    pub pitch_rad: f64,
}

/// Persistent mid-job breakpoint matching stock `InterruptDynamicCoverage`.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NavigatorCheckpoint {
    pub zone_id: Option<i64>,
    pub total_mow_len_m: f64,
    pub completed_mow_len_m: f64,
    pub interrupted_xy: Point2,
    pub reason: String,
    pub auto_resume_on_charge: bool,
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NavigatorConfig {
    pub mowing_speed_mps: f64,
    pub transit_speed_mps: f64,
    pub docking_speed_mps: f64,
    pub max_angular_vel_radps: f64,
    pub blade_rpm: u16,
    pub cutting_height_mm: u8,
    pub lookahead_m: f64,
    pub stanley_gain: f64,
    pub stanley_softening: f64,
    pub heading_gain: f64,
    pub stanley_rate_gain: f64,
    pub pure_pursuit_weight: f64,
    pub turn_in_place_deg: f64,
    pub turn_exit_deg: f64,
    pub waypoint_tolerance_m: f64,
    pub dock_arrival_tolerance_m: f64,
    pub undock_distance_m: f64,
    pub dock_approach_distance_m: f64,
    pub blade_on_turn: bool,
    pub bumper_backoff_speed_mps: f64,
    pub bumper_backoff_distance_m: f64,
    pub max_bumper_retries: u32,
}

impl Default for NavigatorConfig {
    fn default() -> Self {
        Self {
            mowing_speed_mps: 0.40,
            transit_speed_mps: 0.55,
            // Verified 2.3.35.18 MN26002_LIDAR.cfg values:
            // leaveDockDis=1.3, leaveDockSpeed=-0.2, angularVelocityNorm=1.0,
            // lookForwardDis=0.60, chargeFrontDisMin=1.3, bumperReleaseBackVel=0.16.
            docking_speed_mps: 0.20,
            max_angular_vel_radps: 1.00,
            blade_rpm: 3000,
            cutting_height_mm: 45,
            lookahead_m: 0.60,
            stanley_gain: 3.5,
            stanley_softening: 0.12,
            heading_gain: 2.6,
            stanley_rate_gain: 2.8,
            pure_pursuit_weight: 0.40,
            turn_in_place_deg: 25.0,
            turn_exit_deg: 6.0,
            waypoint_tolerance_m: 0.04,
            dock_arrival_tolerance_m: 0.05,
            undock_distance_m: 1.30,
            dock_approach_distance_m: 1.30,
            blade_on_turn: false,
            bumper_backoff_speed_mps: 0.16,
            bumper_backoff_distance_m: 0.25,
            max_bumper_retries: 3,
        }
    }
}

#[derive(Debug, Clone)]
struct Leg {
    phase: NavPhase,
    points: Vec<Point2>,
    cum_len: Vec<f64>,
    total_len: f64,
    speed_mps: f64,
    reverse: bool,
    seg_idx: usize,
    progress_m: f64,
}

impl Leg {
    fn new(phase: NavPhase, raw_points: Vec<Point2>, speed_mps: f64, reverse: bool) -> Option<Self> {
        let mut points: Vec<Point2> = Vec::with_capacity(raw_points.len());
        for p in raw_points {
            if let Some(&last) = points.last() {
                if dist2(last, p) < 1e-3 {
                    continue;
                }
            }
            points.push(p);
        }
        if points.len() < 2 {
            return None;
        }
        let mut cum_len = Vec::with_capacity(points.len());
        cum_len.push(0.0);
        let mut total = 0.0;
        for w in points.windows(2) {
            total += dist2(w[0], w[1]);
            cum_len.push(total);
        }
        if total < 1e-3 {
            return None;
        }
        Some(Self {
            phase,
            points,
            cum_len,
            total_len: total,
            speed_mps,
            reverse,
            seg_idx: 0,
            progress_m: 0.0,
        })
    }

    fn is_mowing(&self) -> bool {
        matches!(self.phase, NavPhase::MowingStripe)
    }
}

/// Exact transcription of stock `CActionDockIR::run()` (VA `0x6b87ec..0x6b8850`,
/// `robot_type == 4` `yukaMini`) for inner IR center beams (`0x2` or `0x4`).
/// Returns `None` when only outer beams (`0x1` or `0x8`) or no IR signal are present.
pub fn stock_yukamini_caction_dock_ir(ir: [u8; 2]) -> Option<(f64, f64)> {
    let ir0 = ir[0];
    let ir1 = ir[1];
    if ((ir0 | ir1) & 0x6) == 0 {
        return None;
    }
    let w26 = ir0 & 0x6;
    let w21 = ir1 & 0x6;
    let step: i32 = if w26 == 6 {
        if w21 == 6 {
            0
        } else if (ir1 & 2) != 0 {
            -4
        } else if (ir1 & 4) != 0 {
            -3
        } else {
            -5
        }
    } else if (ir0 & 4) != 0 {
        if w21 == 6 {
            4
        } else if (ir1 & 2) != 0 {
            0
        } else if (ir1 & 4) != 0 {
            4
        } else {
            -2
        }
    } else if (ir0 & 2) != 0 {
        if w21 == 6 {
            3
        } else if (ir1 & 2) != 0 {
            -4
        } else if (ir1 & 4) != 0 {
            0
        } else {
            -6
        }
    } else if w21 == 6 {
        5
    } else if (ir1 & 2) != 0 {
        2
    } else if (ir1 & 4) != 0 {
        6
    } else {
        0
    };
    // Rodata 0x892068 (-0.06 m/s) and 0x892060 (0.078 rad/s per step).
    Some((-0.06, (step as f64) * 0.078))
}

#[derive(Debug, Clone, Copy, PartialEq)]
enum DockIrState {
    SearchSignal,
    RotateToMiddleL {
        cleared_beam: bool,
        post_clear_rad: f64,
    },
    BackwardToMiddleL {
        remaining_m: f64,
    },
    RotateToMiddleR {
        cleared_beam: bool,
        post_clear_rad: f64,
    },
    BackwardToMiddleR {
        remaining_m: f64,
    },
    RealignToDock,
    AlignInner,
}

/// Autonomous mower path tracker combining Pure-Pursuit and Stanley cross-track control
/// with strict safety latching and `BackwardCloseBlade` enforcement.
#[derive(Debug, Clone)]
pub struct AutonomousNavigator {
    config: NavigatorConfig,
    phase: NavPhase,
    pre_hold_phase: NavPhase,
    legs: Vec<Leg>,
    leg_idx: usize,
    turning_in_place: bool,
    finished: bool,
    total_mow_len_m: f64,
    orig_total_mow_len_m: f64,
    base_completed_mow_len_m: f64,
    active_zone_id: Option<i64>,
    last_cte_m: f64,
    charger_xy: Option<Point2>,
    charger_yaw: Option<f64>,
    dock_ir_seen: bool,
    dock_ir_aligned_once: bool,
    dock_creep_elapsed_s: f64,
    dock_ir_lost_s: f64,
    dock_outer_only_s: f64,
    dock_stall_timer_s: f64,
    dock_stall_anchor: Option<Point2>,
    dock_ir_state: DockIrState,
    dock_retry_fwd_m: f64,
    dock_retries: u8,
    dock_search_dir: f64,
    dock_search_timer_s: f64,
    turn_dir_override: Option<f64>,
    hold_enter_ticks: u8,
    hold_clear_ticks: u8,
    stuck_anchor_xy: Option<Point2>,
    stuck_elapsed_s: f64,
    stuck_retries: u32,
    progress_since_stuck_m: f64,
    bumper_active_prev: bool,
    bumper_held_s: f64,
    front_bump_count: u32,
    rear_bump_count: u32,
    backoff_remaining_m: f64,
    backoff_elapsed_s: f64,
    progress_since_bump_m: f64,
    last_step_xy: Option<Point2>,
}

impl Default for AutonomousNavigator {
    fn default() -> Self {
        Self::new(NavigatorConfig::default())
    }
}

impl AutonomousNavigator {
    pub fn new(config: NavigatorConfig) -> Self {
        Self {
            config,
            phase: NavPhase::Idle,
            pre_hold_phase: NavPhase::Idle,
            legs: Vec::new(),
            leg_idx: 0,
            turning_in_place: false,
            finished: false,
            total_mow_len_m: 0.0,
            orig_total_mow_len_m: 0.0,
            base_completed_mow_len_m: 0.0,
            active_zone_id: None,
            last_cte_m: 0.0,
            charger_xy: None,
            charger_yaw: None,
            dock_ir_seen: false,
            dock_ir_aligned_once: false,
            dock_creep_elapsed_s: 0.0,
            dock_ir_lost_s: 0.0,
            dock_outer_only_s: 0.0,
            dock_stall_timer_s: 0.0,
            dock_stall_anchor: None,
            dock_ir_state: DockIrState::SearchSignal,
            dock_retry_fwd_m: 0.0,
            dock_retries: 0,
            dock_search_dir: 1.0,
            dock_search_timer_s: 0.0,
            turn_dir_override: None,
            hold_enter_ticks: 0,
            hold_clear_ticks: 0,
            stuck_anchor_xy: None,
            stuck_elapsed_s: 0.0,
            stuck_retries: 0,
            progress_since_stuck_m: 0.0,
            bumper_active_prev: false,
            bumper_held_s: 0.0,
            front_bump_count: 0,
            rear_bump_count: 0,
            backoff_remaining_m: 0.0,
            backoff_elapsed_s: 0.0,
            progress_since_bump_m: 0.0,
            last_step_xy: None,
        }
    }

    pub fn is_reversing(&self) -> bool {
        if self.backoff_remaining_m > 0.0 {
            return true;
        }
        self.legs
            .get(self.leg_idx)
            .map_or(false, |l| l.reverse && !self.turning_in_place)
    }

    fn reset_bumper_state(&mut self) {
        self.bumper_active_prev = false;
        self.bumper_held_s = 0.0;
        self.front_bump_count = 0;
        self.rear_bump_count = 0;
        self.backoff_remaining_m = 0.0;
        self.backoff_elapsed_s = 0.0;
        self.progress_since_bump_m = 0.0;
        self.last_step_xy = None;
        self.hold_enter_ticks = 0;
        self.hold_clear_ticks = 0;
        self.stuck_anchor_xy = None;
        self.stuck_elapsed_s = 0.0;
        self.stuck_retries = 0;
        self.progress_since_stuck_m = 0.0;
    }

    /// Initiate a blades-off reverse recovery backoff (`CMotionRecoveryStuck`).
    pub fn request_recovery_backoff(&mut self, dist_m: f64) {
        if matches!(self.phase, NavPhase::EmergencyLatched) {
            return;
        }
        self.backoff_remaining_m = dist_m.clamp(0.10, 0.45);
        self.backoff_elapsed_s = 0.0;
        self.hold_enter_ticks = 0;
        self.hold_clear_ticks = 0;
        self.stuck_anchor_xy = None;
        self.stuck_elapsed_s = 0.0;
    }

    pub fn backoff_remaining_m(&self) -> f64 {
        self.backoff_remaining_m
    }

    pub fn completed_mow_len_m(&self) -> f64 {
        let mut done = self.base_completed_mow_len_m;
        for (i, leg) in self.legs.iter().enumerate() {
            if !leg.is_mowing() {
                continue;
            }
            if i < self.leg_idx {
                done += leg.total_len;
            } else if i == self.leg_idx {
                done += leg.progress_m.clamp(0.0, leg.total_len);
            }
        }
        done.clamp(0.0, self.orig_total_mow_len_m.max(self.total_mow_len_m))
    }

    pub fn capture_checkpoint(
        &self,
        pose: Pose3D,
        reason: &str,
        auto_resume_on_charge: bool,
    ) -> Option<NavigatorCheckpoint> {
        let has_mow = self.legs.iter().any(|l| l.is_mowing());
        if !has_mow || self.finished {
            return None;
        }
        let total = self.orig_total_mow_len_m.max(self.total_mow_len_m);
        if total <= 1e-3 {
            return None;
        }
        Some(NavigatorCheckpoint {
            zone_id: self.active_zone_id,
            total_mow_len_m: total,
            completed_mow_len_m: self.completed_mow_len_m(),
            interrupted_xy: [pose.x, pose.y],
            reason: reason.to_string(),
            auto_resume_on_charge,
        })
    }

    fn reset_dock_ir_state(&mut self) {
        self.dock_ir_seen = false;
        self.dock_ir_aligned_once = false;
        self.dock_creep_elapsed_s = 0.0;
        self.dock_ir_lost_s = 0.0;
        self.dock_outer_only_s = 0.0;
        self.dock_stall_timer_s = 0.0;
        self.dock_stall_anchor = None;
        self.dock_ir_state = DockIrState::SearchSignal;
        self.dock_retry_fwd_m = 0.0;
        self.dock_retries = 0;
        self.dock_search_dir = 1.0;
        self.dock_search_timer_s = 0.0;
        self.turn_dir_override = None;
    }

    pub fn config(&self) -> &NavigatorConfig {
        &self.config
    }

    pub fn phase(&self) -> NavPhase {
        self.phase
    }

    pub fn is_finished(&self) -> bool {
        self.finished
    }

    pub fn start_plan(
        &mut self,
        plan: &CoveragePlan,
        channels: &[ConnectRoad],
        charger: Option<&ChargerPose>,
    ) {
        if matches!(self.phase, NavPhase::EmergencyLatched) {
            return;
        }
        self.legs.clear();
        self.leg_idx = 0;
        self.turning_in_place = false;
        self.finished = false;
        self.last_cte_m = 0.0;
        self.reset_bumper_state();
        self.reset_dock_ir_state();
        self.charger_xy = charger.map(|c| [c.x, c.y]);
        self.charger_yaw = charger.map(|c| c.yaw);

        // Select only ConnectRoad(s) targeting plan.zone_id when specified.
        let selected_roads: Vec<&ConnectRoad> = match plan.zone_id {
            Some(zid) => channels
                .iter()
                .filter(|r| r.id_pair1 == zid || r.id_pair2 == zid)
                .collect(),
            None => channels.iter().collect(),
        };

        let mut oriented_roads: Vec<Vec<Point2>> = Vec::with_capacity(selected_roads.len());
        let mut cursor_xy = charger.map(|c| {
            let (sy, cy) = c.yaw.sin_cos();
            [
                c.x + cy * self.config.undock_distance_m,
                c.y + sy * self.config.undock_distance_m,
            ]
        });
        for road in selected_roads {
            let mut pts = road.polyline();
            if pts.len() < 2 {
                continue;
            }
            if let Some(prev) = cursor_xy {
                if dist2(*pts.last().unwrap(), prev) < dist2(pts[0], prev) {
                    pts.reverse();
                }
            } else if let Some(&plan_start) = plan.execution_path.first() {
                if dist2(*pts.last().unwrap(), plan_start) < dist2(pts[0], plan_start) {
                    pts.reverse();
                }
            }
            cursor_xy = pts.last().copied();
            oriented_roads.push(pts);
        }

        if let Some(ch) = charger {
            let (sy, cy) = ch.yaw.sin_cos();
            let start = [ch.x, ch.y];
            let mut end = [
                ch.x + cy * self.config.undock_distance_m,
                ch.y + sy * self.config.undock_distance_m,
            ];
            if let Some(first_pt) = oriented_roads.first().and_then(|r| r.first().copied()) {
                if dist2(end, first_pt) <= 0.35 {
                    end = first_pt;
                }
            }
            if let Some(leg) = Leg::new(
                NavPhase::Undocking,
                vec![start, end],
                self.config.docking_speed_mps,
                false,
            ) {
                self.legs.push(leg);
            }
        }

        for pts in oriented_roads {
            if let Some(leg) = Leg::new(
                NavPhase::TransitingChannel,
                pts,
                self.config.transit_speed_mps,
                false,
            ) {
                self.legs.push(leg);
            }
        }

        // If we have a preceding leg and a gap to the plan start, transit with blades off.
        if let (Some(prev_end), Some(&plan_start)) = (
            self.legs.last().and_then(|l| l.points.last().copied()),
            plan.execution_path.first(),
        ) {
            if dist2(prev_end, plan_start) > 0.15 {
                if let Some(leg) = Leg::new(
                    NavPhase::TransitingChannel,
                    vec![prev_end, plan_start],
                    self.config.transit_speed_mps,
                    false,
                ) {
                    self.legs.push(leg);
                }
            }
        }

        let mow_speed = plan.speed_mps.max(0.10).min(self.config.mowing_speed_mps);
        if let Some(leg) = Leg::new(
            NavPhase::MowingStripe,
            plan.execution_path.clone(),
            mow_speed,
            false,
        ) {
            self.total_mow_len_m = leg.total_len;
            self.orig_total_mow_len_m = leg.total_len;
            self.legs.push(leg);
        } else {
            self.total_mow_len_m = 0.0;
            self.orig_total_mow_len_m = 0.0;
        }
        self.base_completed_mow_len_m = 0.0;
        self.active_zone_id = plan.zone_id;

        if let Some(first) = self.legs.first() {
            self.phase = first.phase;
            self.pre_hold_phase = first.phase;
        } else {
            self.phase = NavPhase::Idle;
            self.finished = true;
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub fn start_plan_from_checkpoint(
        &mut self,
        plan: &CoveragePlan,
        channels: &[ConnectRoad],
        charger: Option<&ChargerPose>,
        current_pose: Pose3D,
        docked: bool,
        outer_zone: Option<&[Point2]>,
        holes: &[Vec<Point2>],
        avoid_circles: &[([f64; 2], f64)],
        ckpt: &NavigatorCheckpoint,
    ) {
        if matches!(self.phase, NavPhase::EmergencyLatched) {
            return;
        }
        let orig_total = polyline_total_len(&plan.execution_path).max(ckpt.total_mow_len_m);
        let resume_s = (ckpt.completed_mow_len_m - 0.35).clamp(0.0, orig_total);
        let rem_path = slice_path_from_len(&plan.execution_path, resume_s);
        if rem_path.len() < 2 {
            self.start_plan(plan, channels, charger);
            return;
        }

        self.legs.clear();
        self.leg_idx = 0;
        self.turning_in_place = false;
        self.finished = false;
        self.last_cte_m = 0.0;
        self.reset_bumper_state();
        self.reset_dock_ir_state();
        self.charger_xy = charger.map(|c| [c.x, c.y]);
        self.charger_yaw = charger.map(|c| c.yaw);
        self.active_zone_id = plan.zone_id;
        self.orig_total_mow_len_m = orig_total;
        self.base_completed_mow_len_m = resume_s;

        let resume_pt = rem_path[0];
        let outer = outer_zone.unwrap_or(&[]);

        if docked {
            if let Some(ch) = charger {
                let selected_roads: Vec<&ConnectRoad> = match plan.zone_id {
                    Some(zid) => channels
                        .iter()
                        .filter(|r| r.id_pair1 == zid || r.id_pair2 == zid)
                        .collect(),
                    None => channels.iter().collect(),
                };
                let (sy, cy) = ch.yaw.sin_cos();
                let mut undock_end = [
                    ch.x + cy * self.config.undock_distance_m,
                    ch.y + sy * self.config.undock_distance_m,
                ];
                let mut oriented_roads: Vec<Vec<Point2>> = Vec::with_capacity(selected_roads.len());
                let mut cursor_xy = undock_end;
                for road in selected_roads {
                    let mut pts = road.polyline();
                    if pts.len() < 2 {
                        continue;
                    }
                    if dist2(*pts.last().unwrap(), cursor_xy) < dist2(pts[0], cursor_xy) {
                        pts.reverse();
                    }
                    cursor_xy = *pts.last().unwrap();
                    oriented_roads.push(pts);
                }
                if let Some(first_pt) = oriented_roads.first().and_then(|r| r.first().copied()) {
                    if dist2(undock_end, first_pt) <= 0.35 {
                        undock_end = first_pt;
                    }
                }
                if let Some(leg) = Leg::new(
                    NavPhase::Undocking,
                    vec![[ch.x, ch.y], undock_end],
                    self.config.docking_speed_mps,
                    false,
                ) {
                    self.legs.push(leg);
                }
                for pts in oriented_roads {
                    if let Some(leg) = Leg::new(
                        NavPhase::TransitingChannel,
                        pts,
                        self.config.transit_speed_mps,
                        false,
                    ) {
                        self.legs.push(leg);
                    }
                }
            }
        }

        let transit_start = self
            .legs
            .last()
            .and_then(|l| l.points.last().copied())
            .unwrap_or([current_pose.x, current_pose.y]);
        if dist2(transit_start, resume_pt) > 0.15 {
            let route = libremotion_map::geometry::plan_corridor_path(
                transit_start,
                resume_pt,
                outer,
                holes,
                avoid_circles,
                0.42,
            )
            .unwrap_or_else(|| vec![transit_start, resume_pt]);
            if let Some(leg) = Leg::new(
                NavPhase::TransitingChannel,
                route,
                self.config.transit_speed_mps,
                false,
            ) {
                self.legs.push(leg);
            }
        }

        let mow_speed = plan.speed_mps.max(0.10).min(self.config.mowing_speed_mps);
        if let Some(leg) = Leg::new(NavPhase::MowingStripe, rem_path, mow_speed, false) {
            self.total_mow_len_m = leg.total_len;
            self.legs.push(leg);
        } else {
            self.total_mow_len_m = 0.0;
        }

        if let Some(first) = self.legs.first() {
            self.phase = first.phase;
            self.pre_hold_phase = first.phase;
        } else {
            self.phase = NavPhase::Idle;
            self.finished = true;
        }
    }

    pub fn start_return_to_dock(
        &mut self,
        current_pose: Pose3D,
        charger: &ChargerPose,
        channels: &[ConnectRoad],
    ) {
        self.start_return_to_dock_routed(current_pose, charger, channels, None, &[], &[]);
    }

    #[allow(clippy::too_many_arguments)]
    pub fn start_return_to_dock_routed(
        &mut self,
        current_pose: Pose3D,
        charger: &ChargerPose,
        channels: &[ConnectRoad],
        outer_zone: Option<&[Point2]>,
        holes: &[Vec<Point2>],
        avoid_circles: &[([f64; 2], f64)],
    ) {
        if matches!(self.phase, NavPhase::EmergencyLatched) {
            return;
        }
        let preserve_hold =
            matches!(self.phase, NavPhase::ObstacleHold) || self.hold_enter_ticks >= 2;
        self.legs.clear();
        self.leg_idx = 0;
        self.turning_in_place = false;
        self.finished = false;
        self.last_cte_m = 0.0;
        self.reset_bumper_state();
        if preserve_hold {
            self.hold_enter_ticks = 2;
        }
        self.reset_dock_ir_state();
        self.charger_xy = Some([charger.x, charger.y]);
        self.charger_yaw = Some(charger.yaw);

        let (sy, cy) = charger.yaw.sin_cos();
        let approach = [
            charger.x + cy * self.config.dock_approach_distance_m,
            charger.y + sy * self.config.dock_approach_distance_m,
        ];
        let dock = [charger.x, charger.y];

        // If already aligned inside the dock approach corridor, creep straight backward into dock.
        let rel_x = current_pose.x - charger.x;
        let rel_y = current_pose.y - charger.y;
        let forward_proj = rel_x * cy + rel_y * sy;
        let lateral_off = (-rel_x * sy + rel_y * cy).abs();
        let in_dock_corridor =
            forward_proj >= 0.02 && forward_proj <= self.config.dock_approach_distance_m && lateral_off <= 0.20;

        if in_dock_corridor {
            if let Some(leg) = Leg::new(
                NavPhase::DockingCreep,
                vec![[current_pose.x, current_pose.y], dock],
                self.config.docking_speed_mps,
                true,
            ) {
                self.legs.push(leg);
            }
        } else {
            let cur_xy = [current_pose.x, current_pose.y];
            let cur_to_approach = dist2(cur_xy, approach);
            let mut road_tail: Vec<Point2> = Vec::new();
            let mut transit_goal = approach;
            for road in channels.iter().rev() {
                let mut pts = road.polyline();
                if pts.len() < 2 {
                    continue;
                }
                // Orient road toward the dock boarding point (`*last` nearest `approach`).
                if dist2(pts[0], approach) < dist2(*pts.last().unwrap(), approach) {
                    pts.reverse();
                }
                if dist2(*pts.last().unwrap(), approach) <= 0.60
                    && dist2(pts[0], cur_xy) < cur_to_approach + 0.35
                {
                    transit_goal = pts[0];
                    road_tail.extend(pts);
                    break;
                }
            }
            let outer = outer_zone.unwrap_or(&[]);
            let mut transit_pts = libremotion_map::geometry::plan_corridor_path(
                cur_xy,
                transit_goal,
                outer,
                holes,
                avoid_circles,
                0.42,
            )
            .unwrap_or_else(|| vec![cur_xy, transit_goal]);
            if !road_tail.is_empty() {
                transit_pts.extend(road_tail);
            }
            transit_pts.push(approach);
            if let Some(leg) = Leg::new(
                NavPhase::ReturningToDock,
                transit_pts,
                self.config.transit_speed_mps,
                false,
            ) {
                self.legs.push(leg);
            }

            if let Some(leg) = Leg::new(
                NavPhase::DockingCreep,
                vec![approach, dock],
                self.config.docking_speed_mps,
                true,
            ) {
                self.legs.push(leg);
            }
        }

        if let Some(first) = self.legs.first() {
            self.phase = first.phase;
            self.pre_hold_phase = first.phase;
        } else {
            self.phase = NavPhase::Idle;
            self.finished = true;
        }
    }

    pub fn pause(&mut self) {
        if !matches!(self.phase, NavPhase::EmergencyLatched) {
            self.pre_hold_phase = self.phase;
            self.phase = NavPhase::Idle;
        }
    }

    pub fn resume(&mut self) {
        if matches!(self.phase, NavPhase::Idle) && self.leg_idx < self.legs.len() && !self.finished {
            self.phase = if matches!(self.pre_hold_phase, NavPhase::Idle | NavPhase::ObstacleHold) {
                self.legs[self.leg_idx].phase
            } else {
                self.pre_hold_phase
            };
        }
    }

    pub fn stop(&mut self) {
        self.legs.clear();
        self.leg_idx = 0;
        self.turning_in_place = false;
        self.finished = false;
        self.last_cte_m = 0.0;
        self.reset_bumper_state();
        self.reset_dock_ir_state();
        if !matches!(self.phase, NavPhase::EmergencyLatched) {
            self.phase = NavPhase::Idle;
            self.pre_hold_phase = NavPhase::Idle;
        }
    }

    pub fn clear_emergency(&mut self) {
        if matches!(self.phase, NavPhase::EmergencyLatched) {
            self.phase = NavPhase::Idle;
            self.pre_hold_phase = NavPhase::Idle;
            self.turning_in_place = false;
            self.reset_bumper_state();
        }
    }

    /// Splice a blades-off lateral bypass arc around a detected world-frame obstacle.
    /// Returns `true` if a valid detour was inserted into the active leg list.
    pub fn splice_local_bypass(
        &mut self,
        pose: Pose3D,
        obstacle_world: Point2,
        clear_radius_m: f64,
        outer_zone: Option<&[Point2]>,
        holes: &[Vec<Point2>],
    ) -> bool {
        if matches!(self.phase, NavPhase::EmergencyLatched | NavPhase::Idle)
            || self.finished
            || self.leg_idx >= self.legs.len()
        {
            return false;
        }
        let preserve_hold =
            matches!(self.phase, NavPhase::ObstacleHold) || self.hold_enter_ticks >= 2;
        let radius = (clear_radius_m + 0.32).clamp(0.42, 1.50);
        let cur = [pose.x, pose.y];
        let to_obs_x = obstacle_world[0] - cur[0];
        let to_obs_y = obstacle_world[1] - cur[1];
        let base_len = to_obs_x.hypot(to_obs_y);
        let (fwd_x, fwd_y) = if base_len > 1e-3 {
            (to_obs_x / base_len, to_obs_y / base_len)
        } else {
            (pose.yaw.cos(), pose.yaw.sin())
        };
        let left_n = [-fwd_y, fwd_x];

        // Choose a side whose 5-point bypass arc stays inside the zone and outside holes.
        let mut chosen_arc: Option<Vec<Point2>> = None;
        let mut rejoin_pt = cur;
        for side in [1.0f64, -1.0f64] {
            let nx = left_n[0] * side;
            let ny = left_n[1] * side;
            let p0 = cur;
            let p1 = [
                obstacle_world[0] - fwd_x * (radius * 0.65) + nx * (radius * 0.72),
                obstacle_world[1] - fwd_y * (radius * 0.65) + ny * (radius * 0.72),
            ];
            let p2 = [
                obstacle_world[0] + nx * radius,
                obstacle_world[1] + ny * radius,
            ];
            let p3 = [
                obstacle_world[0] + fwd_x * (radius * 0.65) + nx * (radius * 0.72),
                obstacle_world[1] + fwd_y * (radius * 0.65) + ny * (radius * 0.72),
            ];
            let p4 = [
                obstacle_world[0] + fwd_x * (radius + 0.15),
                obstacle_world[1] + fwd_y * (radius + 0.15),
            ];
            let arc = vec![p0, p1, p2, p3, p4];
            let valid = if let Some(outer) = outer_zone {
                outer.len() < 3
                    || arc
                        .iter()
                        .skip(1)
                        .all(|&pt| libremotion_map::geometry::point_in_region(pt, outer, holes))
            } else {
                true
            };
            if valid {
                rejoin_pt = p4;
                chosen_arc = Some(arc);
                break;
            }
        }

        let Some(arc) = chosen_arc else {
            // Fallback to polygon-constrained A* corridor detour around the obstacle circle.
            let leg = &self.legs[self.leg_idx];
            let outer = outer_zone.unwrap_or(&[]);
            let avoid = [(obstacle_world, radius.min(0.95))];
            let resume_start_idx = (leg.seg_idx + 1).min(leg.points.len());
            let target_idx = leg.points[resume_start_idx..]
                .iter()
                .position(|&pt| dist2(pt, obstacle_world) >= (clear_radius_m + 0.18).max(0.35))
                .map(|off| resume_start_idx + off)
                .unwrap_or_else(|| leg.points.len() - 1);
            let target_pt = leg.points[target_idx];
            let Some(astar_arc) = libremotion_map::geometry::plan_corridor_path(
                cur,
                target_pt,
                outer,
                holes,
                &avoid,
                0.42,
            ) else {
                return false;
            };
            if astar_arc.len() < 2 {
                return false;
            }
            let orig_phase = leg.phase;
            let orig_speed = leg.speed_mps;
            let orig_reverse = leg.reverse;
            let remaining_pts: Vec<Point2> = leg.points[target_idx..].to_vec();
            let Some(detour_leg) = Leg::new(
                NavPhase::TransitingChannel,
                astar_arc,
                self.config.transit_speed_mps.min(0.45),
                false,
            ) else {
                return false;
            };
            let tail_leg = Leg::new(orig_phase, remaining_pts, orig_speed, orig_reverse);
            self.legs.remove(self.leg_idx);
            if let Some(tail) = tail_leg {
                self.legs.insert(self.leg_idx, tail);
            }
            self.legs.insert(self.leg_idx, detour_leg);
            self.turning_in_place = false;
            self.hold_enter_ticks = if preserve_hold { 2 } else { 0 };
            self.hold_clear_ticks = 0;
            self.phase = NavPhase::TransitingChannel;
            self.pre_hold_phase = NavPhase::TransitingChannel;
            return true;
        };

        let leg = &self.legs[self.leg_idx];
        let orig_phase = leg.phase;
        let orig_speed = leg.speed_mps;
        let orig_reverse = leg.reverse;
        let resume_start_idx = (leg.seg_idx + 1).min(leg.points.len());
        let mut remaining_pts: Vec<Point2> = vec![rejoin_pt];
        let rejoin_clear = (clear_radius_m + 0.12).max(0.25);
        for &pt in &leg.points[resume_start_idx..] {
            if remaining_pts.len() == 1 && dist2(pt, obstacle_world) < rejoin_clear {
                continue;
            }
            remaining_pts.push(pt);
        }

        let Some(detour_leg) = Leg::new(
            NavPhase::TransitingChannel,
            arc,
            self.config.transit_speed_mps.min(0.45),
            false,
        ) else {
            return false;
        };

        let tail_leg = Leg::new(orig_phase, remaining_pts, orig_speed, orig_reverse);
        self.legs.remove(self.leg_idx);
        if let Some(tail) = tail_leg {
            self.legs.insert(self.leg_idx, tail);
        }
        self.legs.insert(self.leg_idx, detour_leg);
        self.turning_in_place = false;
        self.hold_enter_ticks = if preserve_hold { 2 } else { 0 };
        self.hold_clear_ticks = 0;
        self.phase = NavPhase::TransitingChannel;
        self.pre_hold_phase = NavPhase::TransitingChannel;
        true
    }

    pub fn progress_pct(&self) -> f32 {
        if self.finished {
            return 100.0;
        }
        let denom = self.orig_total_mow_len_m.max(self.total_mow_len_m);
        if denom <= 1e-6 {
            return 0.0;
        }
        ((self.completed_mow_len_m() / denom) * 100.0).clamp(0.0, 100.0) as f32
    }

    pub fn step(&mut self, dt: f64, pose: Pose3D, safety: SafetyInputs) -> ControlCommand {
        let dt = dt.clamp(0.0, 0.25);
        // Immediate hard safety faults latch emergency state unconditionally.
        let hard_fault = safety.lifted || safety.tilt_exceeded || safety.estop_active;
        if hard_fault || matches!(self.phase, NavPhase::EmergencyLatched) {
            self.phase = NavPhase::EmergencyLatched;
            return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
        }

        if matches!(self.phase, NavPhase::Idle) || self.finished {
            return self.make_cmd(0.0, 0.0, 0, 0.0, safety);
        }

        let pos = [pose.x, pose.y];
        let step_dist = self
            .last_step_xy
            .map_or(0.0, |prev| dist2(prev, pos));
        self.last_step_xy = Some(pos);
        if !safety.bumper_active && self.backoff_remaining_m <= 0.0 {
            self.progress_since_bump_m += step_dist;
            self.progress_since_stuck_m += step_dist;
            if self.progress_since_bump_m >= 1.5 {
                self.rear_bump_count = 0;
            }
            if self.progress_since_bump_m >= 2.0 {
                self.front_bump_count = 0;
            }
            if self.progress_since_stuck_m >= 1.5 {
                self.stuck_retries = 0;
            }
        }

        // Controlled bumper backoff & 2.3.35.18 rear-collision debounce.
        if safety.bumper_active {
            // Contact with charging dock contacts during DockingCreep completes docking.
            if matches!(self.phase, NavPhase::DockingCreep) {
                if let Some(ch_xy) = self.charger_xy {
                    if dist2(pos, ch_xy) <= 0.25 {
                        self.finished = true;
                        self.phase = NavPhase::Idle;
                        self.reset_bumper_state();
                        return self.make_cmd(0.0, 0.0, 0, 0.0, safety);
                    }
                }
            }

            let rising_edge = !self.bumper_active_prev;
            self.bumper_active_prev = true;
            self.bumper_held_s += dt;
            self.progress_since_bump_m = 0.0;

            if self.bumper_held_s > 2.0 {
                self.phase = NavPhase::EmergencyLatched;
                self.backoff_remaining_m = 0.0;
                return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
            }

            // Only classify as a rear collision when executing a reverse leg (e.g. DockingCreep),
            // not when the front bumper re-triggers during a forward-motion recovery backoff.
            let reversing_leg = self
                .legs
                .get(self.leg_idx)
                .map_or(false, |l| l.reverse && !self.turning_in_place);
            if reversing_leg {
                if rising_edge {
                    self.rear_bump_count = self.rear_bump_count.saturating_add(1);
                }
                self.backoff_remaining_m = 0.0;
                if self.rear_bump_count >= self.config.max_bumper_retries {
                    self.phase = NavPhase::EmergencyLatched;
                }
                return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
            }

            if rising_edge {
                self.front_bump_count = self.front_bump_count.saturating_add(1);
                if self.front_bump_count > self.config.max_bumper_retries {
                    self.phase = NavPhase::EmergencyLatched;
                    self.backoff_remaining_m = 0.0;
                    return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
                }
                self.backoff_remaining_m = self.config.bumper_backoff_distance_m;
                self.backoff_elapsed_s = 0.0;
            }
        } else {
            self.bumper_active_prev = false;
            self.bumper_held_s = 0.0;
        }

        if self.backoff_remaining_m > 0.0 {
            if safety.obstacle.emergency_stop {
                // Cancel backoff immediately on rear obstacle so forward detour proceeds.
                self.backoff_remaining_m = 0.0;
                self.backoff_elapsed_s = 0.0;
                return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
            }
            let backoff_v = self.config.bumper_backoff_speed_mps.max(0.05);
            self.backoff_remaining_m -= backoff_v * dt;
            self.backoff_elapsed_s += dt;
            if self.backoff_remaining_m <= 0.0 || self.backoff_elapsed_s >= 2.0 {
                self.backoff_remaining_m = 0.0;
                self.backoff_elapsed_s = 0.0;
            }
            return self.make_cmd(-backoff_v, 0.0, 0, self.last_cte_m, safety);
        }

        // Native 50 Hz stock `CMotionDockIR` + `CActionDockIR` guidance during DockingCreep.
        let in_dock_creep = matches!(
            self.legs.get(self.leg_idx).map(|l| l.phase),
            Some(NavPhase::DockingCreep)
        );
        if in_dock_creep {
            if safety.charging {
                self.finished = true;
                self.phase = NavPhase::Idle;
                self.last_cte_m = 0.0;
                self.reset_bumper_state();
                self.reset_dock_ir_state();
                return self.make_cmd(0.0, 0.0, 0, 0.0, safety);
            }
            let dock_yaw = self.charger_yaw.unwrap_or(pose.yaw);
            let yaw_err = normalize_angle(dock_yaw - pose.yaw);
            let rel_yaw = normalize_angle(pose.yaw - dock_yaw);
            let forward_proj = self.charger_xy.map_or(f64::INFINITY, |ch| {
                let (sy, cy) = dock_yaw.sin_cos();
                (pos[0] - ch[0]) * cy + (pos[1] - ch[1]) * sy
            });
            if safety.ir_sensor_pair != [0, 0] {
                self.dock_ir_seen = true;
            }
            if !self.dock_ir_seen && forward_proj <= 0.12 {
                self.dock_ir_seen = true;
                if self.dock_retries < 3 {
                    self.dock_retries = self.dock_retries.saturating_add(1);
                    self.dock_retry_fwd_m = 0.50;
                    self.dock_ir_lost_s = 0.0;
                    self.dock_outer_only_s = 0.0;
                    self.dock_stall_timer_s = 0.0;
                    self.dock_stall_anchor = None;
                    self.dock_ir_state = DockIrState::SearchSignal;
                    return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
                }
                self.finished = true;
                self.phase = NavPhase::Idle;
                self.reset_dock_ir_state();
                return self.make_cmd(0.0, 0.0, 0, 0.0, safety);
            }
            if self.dock_ir_seen {
                self.phase = NavPhase::DockingCreep;
                self.dock_creep_elapsed_s += dt;
                if self.dock_creep_elapsed_s >= 45.0 {
                    self.finished = true;
                    self.phase = NavPhase::Idle;
                    self.reset_dock_ir_state();
                    return self.make_cmd(0.0, 0.0, 0, 0.0, safety);
                }
                // Pull-forward retry when IR drops, stall occurs, or outer lobe is seen close-in.
                if self.dock_retry_fwd_m > 0.0 {
                    let front_clear = !safety.obstacle_sectors_m[0].is_finite()
                        || safety.obstacle_sectors_m[0] > 0.25;
                    if front_clear {
                        let w = (1.0 * yaw_err).clamp(-0.22, 0.22);
                        self.dock_retry_fwd_m -= 0.11 * dt;
                        if self.dock_retry_fwd_m <= 0.0 {
                            self.dock_retry_fwd_m = 0.0;
                            self.dock_ir_aligned_once = false;
                            self.dock_ir_lost_s = 0.0;
                            self.dock_outer_only_s = 0.0;
                            self.dock_stall_timer_s = 0.0;
                            self.dock_stall_anchor = None;
                            self.dock_ir_state = DockIrState::SearchSignal;
                        }
                        return self.make_cmd(0.11, w, 0, self.last_cte_m, safety);
                    }
                    self.dock_retry_fwd_m = 0.0;
                    self.dock_ir_aligned_once = false;
                    self.dock_ir_lost_s = 0.0;
                    self.dock_outer_only_s = 0.0;
                    self.dock_stall_timer_s = 0.0;
                    self.dock_stall_anchor = None;
                    self.dock_ir_state = DockIrState::SearchSignal;
                    return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
                }
                if !self.dock_ir_aligned_once {
                    if yaw_err.abs() > 14.0_f64.to_radians() {
                        let w = (1.1 * yaw_err).clamp(-0.30, 0.30);
                        return self.make_cmd(0.0, w, 0, self.last_cte_m, safety);
                    }
                    self.dock_ir_aligned_once = true;
                }

                let ir = safety.ir_sensor_pair;
                if let Some((v, w_raw)) = stock_yukamini_caction_dock_ir(ir) {
                    self.dock_ir_state = DockIrState::AlignInner;
                    self.dock_ir_lost_s = 0.0;
                    self.dock_outer_only_s = 0.0;
                    self.dock_search_timer_s = 0.0;
                    // Butting stall detection matching CActionDockIR 0x6b85bc.
                    match self.dock_stall_anchor {
                        Some(anchor) if dist2(pos, anchor) < 0.05 => {
                            self.dock_stall_timer_s += dt;
                        }
                        _ => {
                            self.dock_stall_anchor = Some(pos);
                            self.dock_stall_timer_s = 0.0;
                        }
                    }
                    if self.dock_stall_timer_s >= 3.5 && forward_proj < 0.35 {
                        if self.dock_retries < 3 {
                            self.dock_retries = self.dock_retries.saturating_add(1);
                            self.dock_retry_fwd_m = 0.45;
                            self.dock_stall_timer_s = 0.0;
                            self.dock_stall_anchor = None;
                            return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
                        }
                        self.finished = true;
                        self.phase = NavPhase::Idle;
                        self.reset_dock_ir_state();
                        return self.make_cmd(0.0, 0.0, 0, 0.0, safety);
                    }
                    let w_guarded = if yaw_err > 42.0_f64.to_radians() {
                        w_raw.max(0.0)
                    } else if yaw_err < -42.0_f64.to_radians() {
                        w_raw.min(0.0)
                    } else {
                        w_raw
                    };
                    return self.make_cmd(v, w_guarded, 0, self.last_cte_m, safety);
                }

                // Active outer-beam recovery maneuvers (`DIR_rotate_to_middle` -> `backward` -> `realign`).
                match self.dock_ir_state {
                    DockIrState::RotateToMiddleL {
                        mut cleared_beam,
                        mut post_clear_rad,
                    } => {
                        if ir == [0, 0] || rel_yaw >= 20.0_f64.to_radians() {
                            cleared_beam = true;
                        }
                        if cleared_beam {
                            post_clear_rad += 0.35 * dt;
                        }
                        if post_clear_rad >= 35.0_f64.to_radians()
                            || rel_yaw >= 42.0_f64.to_radians()
                        {
                            self.dock_ir_state = DockIrState::BackwardToMiddleL {
                                remaining_m: 0.22,
                            };
                            return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
                        }
                        self.dock_ir_state = DockIrState::RotateToMiddleL {
                            cleared_beam,
                            post_clear_rad,
                        };
                        return self.make_cmd(0.0, 0.35, 0, self.last_cte_m, safety);
                    }
                    DockIrState::BackwardToMiddleL { mut remaining_m } => {
                        remaining_m -= 0.10 * dt;
                        if remaining_m <= 0.0 {
                            self.dock_ir_state = DockIrState::RealignToDock;
                        } else {
                            self.dock_ir_state = DockIrState::BackwardToMiddleL { remaining_m };
                        }
                        return self.make_cmd(-0.10, 0.0, 0, self.last_cte_m, safety);
                    }
                    DockIrState::RotateToMiddleR {
                        mut cleared_beam,
                        mut post_clear_rad,
                    } => {
                        if ir == [0, 0] || rel_yaw <= -20.0_f64.to_radians() {
                            cleared_beam = true;
                        }
                        if cleared_beam {
                            post_clear_rad += 0.35 * dt;
                        }
                        if post_clear_rad >= 35.0_f64.to_radians()
                            || rel_yaw <= -42.0_f64.to_radians()
                        {
                            self.dock_ir_state = DockIrState::BackwardToMiddleR {
                                remaining_m: 0.22,
                            };
                            return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
                        }
                        self.dock_ir_state = DockIrState::RotateToMiddleR {
                            cleared_beam,
                            post_clear_rad,
                        };
                        return self.make_cmd(0.0, -0.35, 0, self.last_cte_m, safety);
                    }
                    DockIrState::BackwardToMiddleR { mut remaining_m } => {
                        remaining_m -= 0.10 * dt;
                        if remaining_m <= 0.0 {
                            self.dock_ir_state = DockIrState::RealignToDock;
                        } else {
                            self.dock_ir_state = DockIrState::BackwardToMiddleR { remaining_m };
                        }
                        return self.make_cmd(-0.10, 0.0, 0, self.last_cte_m, safety);
                    }
                    DockIrState::RealignToDock => {
                        if yaw_err.abs() <= 3.0_f64.to_radians() {
                            self.dock_ir_state = DockIrState::SearchSignal;
                            return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
                        }
                        let w = (1.5 * yaw_err).clamp(-0.32, 0.32);
                        let w_min = if yaw_err >= 0.0 {
                            w.max(0.14)
                        } else {
                            w.min(-0.14)
                        };
                        return self.make_cmd(0.0, w_min, 0, self.last_cte_m, safety);
                    }
                    DockIrState::SearchSignal | DockIrState::AlignInner => {}
                }

                // Outer-beam (`0x8` North/left, `0x1` South/right) or signal loss (`[0, 0]`).
                if ((ir[0] | ir[1]) & 0x8) != 0 {
                    self.dock_outer_only_s += dt;
                    self.dock_ir_lost_s = 0.0;
                    if forward_proj >= 0.55 {
                        self.dock_ir_state = DockIrState::RotateToMiddleL {
                            cleared_beam: false,
                            post_clear_rad: 0.0,
                        };
                        return self.make_cmd(0.0, 0.35, 0, self.last_cte_m, safety);
                    }
                    if self.dock_outer_only_s >= 0.50 {
                        if self.dock_retries < 3 {
                            self.dock_retries = self.dock_retries.saturating_add(1);
                            self.dock_retry_fwd_m = (0.85 - forward_proj).clamp(0.45, 0.80);
                            self.dock_outer_only_s = 0.0;
                            self.dock_ir_lost_s = 0.0;
                            self.dock_ir_state = DockIrState::SearchSignal;
                            return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
                        }
                        self.finished = true;
                        self.phase = NavPhase::Idle;
                        self.reset_dock_ir_state();
                        return self.make_cmd(0.0, 0.0, 0, 0.0, safety);
                    }
                    return self.make_cmd(-0.04, 0.22, 0, self.last_cte_m, safety);
                }
                if ((ir[0] | ir[1]) & 0x1) != 0 {
                    self.dock_outer_only_s += dt;
                    self.dock_ir_lost_s = 0.0;
                    if forward_proj >= 0.55 {
                        self.dock_ir_state = DockIrState::RotateToMiddleR {
                            cleared_beam: false,
                            post_clear_rad: 0.0,
                        };
                        return self.make_cmd(0.0, -0.35, 0, self.last_cte_m, safety);
                    }
                    if self.dock_outer_only_s >= 0.50 {
                        if self.dock_retries < 3 {
                            self.dock_retries = self.dock_retries.saturating_add(1);
                            self.dock_retry_fwd_m = (0.85 - forward_proj).clamp(0.45, 0.80);
                            self.dock_outer_only_s = 0.0;
                            self.dock_ir_lost_s = 0.0;
                            self.dock_ir_state = DockIrState::SearchSignal;
                            return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
                        }
                        self.finished = true;
                        self.phase = NavPhase::Idle;
                        self.reset_dock_ir_state();
                        return self.make_cmd(0.0, 0.0, 0, 0.0, safety);
                    }
                    return self.make_cmd(-0.04, -0.22, 0, self.last_cte_m, safety);
                }

                self.dock_ir_lost_s += dt;
                if self.dock_ir_lost_s >= 1.5 || forward_proj <= -0.03 {
                    if self.dock_retries < 3 {
                        self.dock_retries = self.dock_retries.saturating_add(1);
                        self.dock_retry_fwd_m = 0.45;
                        self.dock_ir_lost_s = 0.0;
                        self.dock_outer_only_s = 0.0;
                        self.dock_ir_state = DockIrState::SearchSignal;
                        return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
                    }
                    self.finished = true;
                    self.phase = NavPhase::Idle;
                    self.reset_dock_ir_state();
                    return self.make_cmd(0.0, 0.0, 0, 0.0, safety);
                }
                let w = (0.9 * yaw_err).clamp(-0.14, 0.14);
                return self.make_cmd(-0.05, w, 0, self.last_cte_m, safety);
            }
        }

        // Obstacle shield hold / auto-resume with entry/exit hysteresis.
        let active_sector_dist = if self.is_reversing() {
            safety.obstacle_sectors_m[3]
        } else {
            safety.obstacle_sectors_m[0]
        };
        let allow_turn_away_from_front = !self.is_reversing()
            && safety.obstacle.blocked_sector == Some(crate::obstacle::Sector::Front)
            && safety.obstacle_sectors_m[0].is_finite()
            && safety.obstacle_sectors_m[0] >= 0.16
            && safety.obstacle_sectors_m[1].min(safety.obstacle_sectors_m[2]) >= 0.16
            && self.legs.get(self.leg_idx).is_some_and(|leg| {
                let a = leg.points[leg.seg_idx];
                let b = leg.points[leg.seg_idx + 1];
                let seg_h = (b[1] - a[1]).atan2(b[0] - a[0]);
                let des_h = if leg.reverse {
                    normalize_angle(seg_h + std::f64::consts::PI)
                } else {
                    seg_h
                };
                let h_err = normalize_angle(des_h - pose.yaw);
                self.turning_in_place || h_err.abs() > self.config.turn_in_place_deg.to_radians()
            });
        if safety.obstacle.emergency_stop && !allow_turn_away_from_front {
            self.hold_clear_ticks = 0;
            let immediate = !active_sector_dist.is_finite() || active_sector_dist < 0.22;
            self.hold_enter_ticks = self.hold_enter_ticks.saturating_add(1);
            if matches!(self.phase, NavPhase::ObstacleHold) || immediate || self.hold_enter_ticks >= 2
            {
                if !matches!(self.phase, NavPhase::ObstacleHold) {
                    self.pre_hold_phase = self.phase;
                    self.phase = NavPhase::ObstacleHold;
                }
                self.stuck_anchor_xy = None;
                self.stuck_elapsed_s = 0.0;
                return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
            }
        } else if allow_turn_away_from_front {
            self.hold_enter_ticks = 0;
            self.hold_clear_ticks = 0;
            if matches!(self.phase, NavPhase::ObstacleHold) {
                self.phase = self.legs.get(self.leg_idx).map_or(NavPhase::Idle, |l| l.phase);
            }
        } else {
            self.hold_enter_ticks = 0;
            if matches!(self.phase, NavPhase::ObstacleHold) {
                let clear_ok = !active_sector_dist.is_finite()
                    || active_sector_dist >= 0.40
                    || active_sector_dist == 0.0;
                if clear_ok {
                    self.hold_clear_ticks = self.hold_clear_ticks.saturating_add(1);
                } else {
                    self.hold_clear_ticks = 0;
                }
                if self.hold_clear_ticks >= 3 {
                    self.hold_clear_ticks = 0;
                    self.phase = if self.leg_idx < self.legs.len() {
                        self.legs[self.leg_idx].phase
                    } else {
                        NavPhase::Idle
                    };
                } else {
                    return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
                }
            }
        }

        // Advance past completed legs.
        while self.leg_idx < self.legs.len() {
            let tol = match self.legs[self.leg_idx].phase {
                NavPhase::DockingCreep => self.config.dock_arrival_tolerance_m,
                NavPhase::Undocking | NavPhase::TransitingChannel | NavPhase::ReturningToDock => {
                    self.config.waypoint_tolerance_m.max(0.14)
                }
                _ => self.config.waypoint_tolerance_m,
            };
            let leg = &mut self.legs[self.leg_idx];
            advance_segments(leg, pos, tol);
            let last_pt = *leg.points.last().unwrap();
            let at_end =
                leg.seg_idx + 1 >= leg.points.len() - 1 && dist2(pos, last_pt) <= tol.max(0.03);
            let passed_end = leg.seg_idx + 1 >= leg.points.len() - 1 && {
                let a = leg.points[leg.seg_idx];
                let b = leg.points[leg.seg_idx + 1];
                let dx = b[0] - a[0];
                let dy = b[1] - a[1];
                let len_sq = dx * dx + dy * dy;
                if len_sq > 1e-8 {
                    let t = ((pos[0] - a[0]) * dx + (pos[1] - a[1]) * dy) / len_sq;
                    t >= 1.0 && dist2(pos, b) <= tol * 3.0
                } else {
                    true
                }
            };
            if at_end || passed_end {
                leg.progress_m = leg.total_len;
                self.leg_idx += 1;
                self.turning_in_place = false;
            } else {
                break;
            }
        }

        if self.leg_idx >= self.legs.len() {
            self.finished = true;
            self.phase = NavPhase::Idle;
            self.last_cte_m = 0.0;
            return self.make_cmd(0.0, 0.0, 0, 0.0, safety);
        }

        let leg = &self.legs[self.leg_idx];
        let a = leg.points[leg.seg_idx];
        let b = leg.points[leg.seg_idx + 1];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let seg_len = (dx * dx + dy * dy).sqrt().max(1e-6);
        let tx = dx / seg_len;
        let ty = dy / seg_len;
        // Left normal for cross-track error (> 0 when robot is left of directed segment).
        let nx = -ty;
        let ny = tx;
        let cte = (pos[0] - a[0]) * nx + (pos[1] - a[1]) * ny;
        self.last_cte_m = cte;

        let seg_heading = ty.atan2(tx);
        let desired_heading = if leg.reverse {
            normalize_angle(seg_heading + std::f64::consts::PI)
        } else {
            seg_heading
        };
        let heading_err = normalize_angle(desired_heading - pose.yaw);

        let enter_turn = self.config.turn_in_place_deg.to_radians();
        let exit_turn = self.config.turn_exit_deg.to_radians();
        if self.turning_in_place {
            if heading_err.abs() <= exit_turn {
                self.turning_in_place = false;
                self.turn_dir_override = None;
            } else if heading_err.abs() <= 45.0_f64.to_radians() {
                self.turn_dir_override = None;
            }
        } else if heading_err.abs() > enter_turn {
            self.turning_in_place = true;
            if heading_err.abs() > 125.0_f64.to_radians() {
                let left_c = safety.obstacle_sectors_m[1];
                let right_c = safety.obstacle_sectors_m[2];
                if left_c.is_finite()
                    && right_c.is_finite()
                    && (left_c > 0.0 || right_c > 0.0)
                    && (left_c - right_c).abs() > 0.25
                {
                    self.turn_dir_override = Some(if left_c > right_c { 1.0 } else { -1.0 });
                }
            }
        }

        let (linear_vel, angular_vel, phase) = if self.turning_in_place {
            let phase = if matches!(leg.phase, NavPhase::MowingStripe) {
                NavPhase::TurningToNextStripe
            } else {
                leg.phase
            };
            self.stuck_anchor_xy = None;
            self.stuck_elapsed_s = 0.0;
            let turn_err = match self.turn_dir_override {
                Some(dir) if dir * heading_err < 0.0 => {
                    heading_err + dir * std::f64::consts::TAU
                }
                _ => heading_err,
            };
            let turn_rate_cap = self.config.max_angular_vel_radps.min(0.42);
            let w = (self.config.heading_gain * turn_err).clamp(-turn_rate_cap, turn_rate_cap);
            // Turf-saving rolling teardrop finish (`CMultiPointTriangleController`).
            let v_roll = if matches!(phase, NavPhase::TurningToNextStripe)
                && heading_err.abs() < 70.0_f64.to_radians()
                && safety.obstacle_sectors_m[0] > 0.65
                && safety.obstacle_sectors_m[1].min(safety.obstacle_sectors_m[2]) > 0.35
                && !safety.obstacle.emergency_stop
            {
                0.07
            } else {
                0.0
            };
            (v_roll, w, phase)
        } else {
            let speed_scale = safety.obstacle.speed_scale.clamp(0.0, 1.0);
            // Slope speed scaling (`CMotionAvoidSlope`: 10 deg -> 1.0, 22 deg -> 0.60).
            let slope_deg = safety.roll_rad.hypot(safety.pitch_rad).to_degrees();
            let slope_scale = if slope_deg <= 10.0 {
                1.0
            } else {
                (1.0 - ((slope_deg - 10.0) / 12.0) * 0.40).clamp(0.60, 1.0)
            };
            let v_mag = leg.speed_mps * speed_scale * slope_scale;
            let linear = if leg.reverse { -v_mag } else { v_mag };

            // Wheel-slip / chassis-stuck recovery (`CMotionAvoidSlip` / `SaMachineStuck`).
            if !matches!(leg.phase, NavPhase::DockingCreep)
                && leg.speed_mps >= 0.12
                && speed_scale >= 0.5
                && !safety.obstacle.emergency_stop
            {
                match self.stuck_anchor_xy {
                    None => {
                        self.stuck_anchor_xy = Some(pos);
                        self.stuck_elapsed_s = 0.0;
                    }
                    Some(anchor) if dist2(pos, anchor) >= 0.05 => {
                        self.stuck_anchor_xy = Some(pos);
                        self.stuck_elapsed_s = 0.0;
                    }
                    Some(_) => {
                        self.stuck_elapsed_s += dt;
                        if self.stuck_elapsed_s >= 3.2 {
                            self.stuck_retries = self.stuck_retries.saturating_add(1);
                            self.stuck_anchor_xy = None;
                            self.stuck_elapsed_s = 0.0;
                            if self.stuck_retries > self.config.max_bumper_retries {
                                self.phase = NavPhase::EmergencyLatched;
                                return self.make_cmd(0.0, 0.0, 0, self.last_cte_m, safety);
                            }
                            self.backoff_remaining_m = 0.24;
                            self.backoff_elapsed_s = 0.0;
                            let bv = self.config.bumper_backoff_speed_mps.max(0.05);
                            return self.make_cmd(-bv, 0.0, 0, self.last_cte_m, safety);
                        }
                    }
                }
            } else {
                self.stuck_anchor_xy = None;
                self.stuck_elapsed_s = 0.0;
            }

            // Stanley steering law: `a -> b` already points backward on reverse legs, so `(nx, ny)`
            // and `dy/dt = (-v_mag) * sin(yaw)` both invert and cancel (`effective_cte = cte`).
            let effective_cte = cte;
            let stanley_ct =
                (self.config.stanley_gain * effective_cte).atan2(v_mag + self.config.stanley_softening);
            let omega_stanley =
                self.config.heading_gain * heading_err - self.config.stanley_rate_gain * stanley_ct;

            // Pure-Pursuit curvature steering toward lookahead point on polyline.
            let look_pt = sample_lookahead(leg, pos, self.config.lookahead_m);
            let target_angle = if leg.reverse {
                normalize_angle((look_pt[1] - pos[1]).atan2(look_pt[0] - pos[0]) + std::f64::consts::PI)
            } else {
                (look_pt[1] - pos[1]).atan2(look_pt[0] - pos[0])
            };
            let alpha = normalize_angle(target_angle - pose.yaw);
            let ld = dist2(pos, look_pt).max(0.15);
            let omega_pp = v_mag * (2.0 * alpha.sin() / ld);

            let wp = self.config.pure_pursuit_weight.clamp(0.0, 1.0);
            let omega = (wp * omega_pp + (1.0 - wp) * omega_stanley)
                .clamp(-self.config.max_angular_vel_radps, self.config.max_angular_vel_radps);
            (linear, omega, leg.phase)
        };

        self.phase = phase;
        let blade_allowed = matches!(phase, NavPhase::MowingStripe)
            || (matches!(phase, NavPhase::TurningToNextStripe) && self.config.blade_on_turn);
        let blade_rpm = if blade_allowed {
            self.config.blade_rpm
        } else {
            0
        };
        self.make_cmd(linear_vel, angular_vel, blade_rpm, cte, safety)
    }

    /// Single exit point enforcing `BackwardCloseBlade` and all safety interlocks.
    fn make_cmd(
        &self,
        linear_vel_mps: f64,
        angular_vel_radps: f64,
        requested_blade_rpm: u16,
        cross_track_error_m: f64,
        safety: SafetyInputs,
    ) -> ControlCommand {
        let phase_allows_blade = matches!(self.phase, NavPhase::MowingStripe)
            || (matches!(self.phase, NavPhase::TurningToNextStripe) && self.config.blade_on_turn);
        let blade_rpm_cmd = if !phase_allows_blade
            || linear_vel_mps < 0.0
            || safety.bumper_active
            || safety.lifted
            || safety.tilt_exceeded
            || safety.estop_active
            || safety.obstacle.emergency_stop
        {
            0
        } else {
            requested_blade_rpm
        };

        ControlCommand {
            linear_vel_mps,
            angular_vel_radps,
            blade_rpm_cmd,
            cutting_height_mm: self.config.cutting_height_mm,
            phase: self.phase,
            cross_track_error_m,
        }
    }
}

fn advance_segments(leg: &mut Leg, pos: Point2, tol: f64) {
    while leg.seg_idx + 1 < leg.points.len() - 1 {
        let a = leg.points[leg.seg_idx];
        let b = leg.points[leg.seg_idx + 1];
        let dx = b[0] - a[0];
        let dy = b[1] - a[1];
        let len_sq = dx * dx + dy * dy;
        let t = if len_sq > 1e-8 {
            ((pos[0] - a[0]) * dx + (pos[1] - a[1]) * dy) / len_sq
        } else {
            1.0
        };
        if t >= 1.0 || dist2(pos, b) <= tol {
            leg.seg_idx += 1;
        } else {
            break;
        }
    }
    let a = leg.points[leg.seg_idx];
    let b = leg.points[leg.seg_idx + 1];
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let seg_len = (dx * dx + dy * dy).sqrt();
    let proj = if seg_len > 1e-6 {
        (((pos[0] - a[0]) * dx + (pos[1] - a[1]) * dy) / seg_len).clamp(0.0, seg_len)
    } else {
        0.0
    };
    leg.progress_m = leg.cum_len[leg.seg_idx] + proj;
}

fn sample_lookahead(leg: &Leg, pos: Point2, lookahead_m: f64) -> Point2 {
    let mut idx = leg.seg_idx;
    let a = leg.points[idx];
    let b = leg.points[idx + 1];
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    let seg_len = (dx * dx + dy * dy).sqrt();
    let proj = if seg_len > 1e-6 {
        (((pos[0] - a[0]) * dx + (pos[1] - a[1]) * dy) / seg_len).clamp(0.0, seg_len)
    } else {
        0.0
    };
    let target_s = (leg.cum_len[idx] + proj + lookahead_m).min(leg.total_len);
    while idx + 1 < leg.points.len() - 1 && leg.cum_len[idx + 1] < target_s {
        idx += 1;
    }
    let p0 = leg.points[idx];
    let p1 = leg.points[idx + 1];
    let seg_l = (leg.cum_len[idx + 1] - leg.cum_len[idx]).max(1e-6);
    let f = ((target_s - leg.cum_len[idx]) / seg_l).clamp(0.0, 1.0);
    [p0[0] + (p1[0] - p0[0]) * f, p0[1] + (p1[1] - p0[1]) * f]
}

#[inline]
fn dist2(a: Point2, b: Point2) -> f64 {
    let dx = b[0] - a[0];
    let dy = b[1] - a[1];
    (dx * dx + dy * dy).sqrt()
}

fn polyline_total_len(pts: &[Point2]) -> f64 {
    pts.windows(2).map(|w| dist2(w[0], w[1])).sum()
}

fn slice_path_from_len(pts: &[Point2], start_s: f64) -> Vec<Point2> {
    if pts.len() < 2 {
        return Vec::new();
    }
    let target = start_s.max(0.0);
    let mut acc = 0.0;
    for (i, w) in pts.windows(2).enumerate() {
        let seg = dist2(w[0], w[1]);
        if acc + seg >= target {
            let mut out = Vec::with_capacity(pts.len() - i);
            let f = if seg > 1e-6 {
                ((target - acc) / seg).clamp(0.0, 1.0)
            } else {
                0.0
            };
            let p_start = [
                w[0][0] + (w[1][0] - w[0][0]) * f,
                w[0][1] + (w[1][1] - w[0][1]) * f,
            ];
            out.push(p_start);
            for &p in &pts[i + 1..] {
                if dist2(*out.last().unwrap(), p) > 1e-4 {
                    out.push(p);
                }
            }
            return out;
        }
        acc += seg;
    }
    Vec::new()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::obstacle::ObstacleShield;
    use libremotion_map::{plan_coverage, GardenMap, PlanOptions};
    use std::path::PathBuf;

    fn garden_dir() -> PathBuf {
        PathBuf::from(env!("CARGO_MANIFEST_DIR"))
            .join("../../firmware/stock/2.3.30.39/garden-backup")
    }

    #[test]
    fn real_zones_coverage_tracking_and_obstacle_stop() {
        let garden = GardenMap::load_from_data_dir(garden_dir()).expect("load garden backup");
        let zone = garden.zones.elements.first().expect("at least one zone");
        let outer = zone.polygon();
        let holes = garden.zone_holes(zone.id);
        let walls = garden.virtual_wall_polylines();
        let plan = plan_coverage(
            Some(zone.id),
            &outer,
            &holes,
            &walls,
            &PlanOptions {
                angle_deg: 90.0,
                spacing_m: 0.25,
                border_laps: 1,
                speed_mps: 0.40,
            },
        );
        assert!(plan.execution_path.len() > 20);

        let mut nav = AutonomousNavigator::default();
        nav.start_plan(&plan, &[], None);

        // Spawn aligned on the first mowing segment.
        let p0 = plan.execution_path[0];
        let p1 = plan.execution_path[1];
        let mut pose = Pose3D::from_xyz_rpy(
            p0[0],
            p0[1],
            0.0,
            0.0,
            0.0,
            (p1[1] - p0[1]).atan2(p1[0] - p0[0]),
        );

        let dt = 0.05;
        let shield = ObstacleShield::default();
        let clear_safety = SafetyInputs::default();

        let mut cte_sq_sum = 0.0f64;
        let mut cte_count = 0usize;
        let mut saw_mow_blade = false;

        for _ in 0..1000 {
            let cmd = nav.step(dt, pose, clear_safety);
            if cmd.phase == NavPhase::MowingStripe && cmd.blade_rpm_cmd > 0 {
                saw_mow_blade = true;
            }
            if cmd.phase == NavPhase::MowingStripe {
                cte_sq_sum += cmd.cross_track_error_m * cmd.cross_track_error_m;
                cte_count += 1;
            }
            // Integrate unicycle kinematics.
            let yaw_mid = pose.yaw + 0.5 * cmd.angular_vel_radps * dt;
            pose.x += cmd.linear_vel_mps * yaw_mid.cos() * dt;
            pose.y += cmd.linear_vel_mps * yaw_mid.sin() * dt;
            pose.yaw = normalize_angle(pose.yaw + cmd.angular_vel_radps * dt);
            if nav.is_finished() {
                break;
            }
        }

        assert!(saw_mow_blade);
        assert!(cte_count > 100);
        let rms_cte = (cte_sq_sum / cte_count as f64).sqrt();
        eprintln!(
            "Controller real zone: samples={} rms_cte={:.4}m progress={:.2}%",
            cte_count,
            rms_cte,
            nav.progress_pct()
        );
        assert!(
            rms_cte < 0.03,
            "RMS cross-track error {:.4}m exceeds 0.03m",
            rms_cte
        );

        // Place synthetic 3D obstacle cluster 0.25 m ahead of the bumper.
        let front_x = (shield.config.robot_length_m * 0.5 + 0.25) as f32;
        let obstacle_scan = [
            [front_x, -0.05, 0.25],
            [front_x, 0.0, 0.30],
            [front_x, 0.05, 0.35],
        ];
        let dir = shield.evaluate(&obstacle_scan);
        assert!(dir.emergency_stop);
        let stop_cmd = nav.step(
            dt,
            pose,
            SafetyInputs {
                obstacle: dir,
                ..SafetyInputs::default()
            },
        );
        assert_eq!(stop_cmd.phase, NavPhase::ObstacleHold);
        assert_eq!(stop_cmd.linear_vel_mps, 0.0);
        assert_eq!(stop_cmd.angular_vel_radps, 0.0);
        assert_eq!(stop_cmd.blade_rpm_cmd, 0);
    }

    #[test]
    fn turn_in_place_and_backward_close_blade() {
        let plan = CoveragePlan {
            zone_id: Some(1),
            angle_deg: 0.0,
            spacing_m: 0.25,
            border_laps: 0,
            speed_mps: 0.4,
            border_paths: Vec::new(),
            stripes: vec![[[0.0, 0.0], [5.0, 0.0]]],
            execution_path: vec![[0.0, 0.0], [5.0, 0.0]],
            total_length_m: 5.0,
            estimated_minutes: 0.2,
            area_m2: 1.0,
        };
        let mut nav = AutonomousNavigator::default();
        nav.start_plan(&plan, &[], None);

        // 40 deg heading error triggers turn-in-place with blades off.
        let cmd = nav.step(
            0.05,
            Pose3D::from_xyz_rpy(0.0, 0.0, 0.0, 0.0, 0.0, 40.0_f64.to_radians()),
            SafetyInputs::default(),
        );
        assert_eq!(cmd.phase, NavPhase::TurningToNextStripe);
        assert_eq!(cmd.linear_vel_mps, 0.0);
        assert_eq!(cmd.blade_rpm_cmd, 0);

        // Reverse docking creep enforces linear_vel < 0 and blade_rpm == 0.
        let charger = ChargerPose {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
            ..ChargerPose::default()
        };
        nav.start_return_to_dock(Pose3D::from_xyz_rpy(0.4, 0.0, 0.0, 0.0, 0.0, 0.0), &charger, &[]);
        let mut saw_reverse = false;
        let mut pose = Pose3D::from_xyz_rpy(0.4, 0.0, 0.0, 0.0, 0.0, 0.0);
        for _ in 0..80 {
            let c = nav.step(0.05, pose, SafetyInputs::default());
            assert_eq!(c.blade_rpm_cmd, 0);
            if c.linear_vel_mps < 0.0 {
                saw_reverse = true;
            }
            pose.x += c.linear_vel_mps * pose.yaw.cos() * 0.05;
            pose.y += c.linear_vel_mps * pose.yaw.sin() * 0.05;
            pose.yaw = normalize_angle(pose.yaw + c.angular_vel_radps * 0.05);
            if nav.is_finished() {
                break;
            }
        }
        assert!(saw_reverse);

        // Hard fault latches emergency until clear_emergency().
        nav.start_plan(&plan, &[], None);
        let fault_cmd = nav.step(
            0.05,
            Pose3D::identity(),
            SafetyInputs {
                lifted: true,
                ..SafetyInputs::default()
            },
        );
        assert_eq!(fault_cmd.phase, NavPhase::EmergencyLatched);
        assert_eq!(fault_cmd.blade_rpm_cmd, 0);
        let latched = nav.step(0.05, Pose3D::identity(), SafetyInputs::default());
        assert_eq!(latched.phase, NavPhase::EmergencyLatched);
        nav.clear_emergency();
        assert_eq!(nav.phase(), NavPhase::Idle);
    }

    #[test]
    fn splice_local_bypass_disables_blades_and_keeps_tail() {
        let plan = CoveragePlan {
            zone_id: Some(1),
            angle_deg: 0.0,
            spacing_m: 0.25,
            border_laps: 0,
            speed_mps: 0.4,
            border_paths: Vec::new(),
            stripes: vec![[[0.0, 0.0], [6.0, 0.0]]],
            execution_path: vec![[0.0, 0.0], [6.0, 0.0]],
            total_length_m: 6.0,
            estimated_minutes: 0.25,
            area_m2: 2.0,
        };
        let outer = vec![[-1.0, -3.0], [7.0, -3.0], [7.0, 3.0], [-1.0, 3.0]];
        let mut nav = AutonomousNavigator::default();
        nav.start_plan(&plan, &[], None);
        let pose = Pose3D::from_xyz_rpy(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        assert!(nav.splice_local_bypass(pose, [1.6, 0.0], 0.30, Some(&outer), &[]));
        assert_eq!(nav.phase(), NavPhase::TransitingChannel);
        let cmd = nav.step(0.05, pose, SafetyInputs::default());
        assert_eq!(cmd.blade_rpm_cmd, 0);
        // Should still have a mowing tail after the detour leg.
        assert!(nav.legs.len() >= 2);
        assert_eq!(nav.legs[1].phase, NavPhase::MowingStripe);
    }

    #[test]
    fn bumper_backoff_debounce_and_zone_channel_selection() {
        let plan = CoveragePlan {
            zone_id: Some(2),
            angle_deg: 0.0,
            spacing_m: 0.25,
            border_laps: 0,
            speed_mps: 0.4,
            border_paths: Vec::new(),
            stripes: vec![[[2.0, 0.0], [6.0, 0.0]]],
            execution_path: vec![[2.0, 0.0], [6.0, 0.0]],
            total_length_m: 4.0,
            estimated_minutes: 0.2,
            area_m2: 1.0,
        };
        let road_z1 = ConnectRoad {
            id_pair1: 0,
            id_pair2: 1,
            is_iso_lawn: false,
            origin_points: vec![],
            points: vec![1.3, 0.0, 10.0, 10.0],
            road_hash: 1,
            extra: Default::default(),
        };
        let road_z2 = ConnectRoad {
            id_pair1: 0,
            id_pair2: 2,
            is_iso_lawn: false,
            origin_points: vec![],
            points: vec![1.31, -0.01, 2.0, 0.0],
            road_hash: 2,
            extra: Default::default(),
        };
        let garden = GardenMap::load_from_data_dir(garden_dir()).expect("load garden backup");
        let ch = &garden.charger_pose.charge_pos_0;
        let mut nav = AutonomousNavigator::default();
        nav.start_plan(&plan, &[road_z1, road_z2], Some(ch));

        // Only road matching zone_id=2 should be included (undock + road_z2 + mow).
        assert_eq!(nav.legs.len(), 3);
        let undock_end = *nav.legs[0].points.last().unwrap();
        assert!(
            dist2(undock_end, [1.31, -0.01]) < 0.02,
            "undock end {:?} should snap to road_z2 start",
            undock_end
        );

        // Front bumper tap triggers blades-off reverse backoff at -0.16 m/s, then resumes.
        let mut nav2 = AutonomousNavigator::default();
        nav2.start_plan(&plan, &[], None);
        let p = Pose3D::from_xyz_rpy(2.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        let b1 = nav2.step(
            0.05,
            p,
            SafetyInputs {
                bumper_active: true,
                ..SafetyInputs::default()
            },
        );
        assert_eq!(b1.blade_rpm_cmd, 0);
        assert!((b1.linear_vel_mps - (-0.16)).abs() < 1e-6);
        assert_ne!(b1.phase, NavPhase::EmergencyLatched);

        // Stuck bumper > 2.0 s latches emergency.
        for _ in 0..45 {
            nav2.step(
                0.05,
                p,
                SafetyInputs {
                    bumper_active: true,
                    ..SafetyInputs::default()
                },
            );
        }
        assert_eq!(nav2.phase(), NavPhase::EmergencyLatched);
        nav2.clear_emergency();

        // Repeated bumper taps > max_bumper_retries (3) latch emergency.
        nav2.start_plan(&plan, &[], None);
        for _ in 0..4 {
            nav2.step(
                0.05,
                p,
                SafetyInputs {
                    bumper_active: true,
                    ..SafetyInputs::default()
                },
            );
            nav2.step(0.05, p, SafetyInputs::default());
        }
        assert_eq!(nav2.phase(), NavPhase::EmergencyLatched);
        nav2.clear_emergency();

        // Rear-leg bump debounce during DockingCreep latches at max_bumper_retries (3).
        nav2.start_return_to_dock(
            Pose3D::from_xyz_rpy(1.0, 0.0, 0.0, 0.0, 0.0, 0.0),
            &ChargerPose {
                x: 0.0,
                y: 0.0,
                yaw: 0.0,
                ..ChargerPose::default()
            },
            &[],
        );
        assert_eq!(nav2.phase(), NavPhase::DockingCreep);
        let rp = Pose3D::from_xyz_rpy(1.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        for i in 0..3 {
            nav2.step(
                0.05,
                rp,
                SafetyInputs {
                    bumper_active: true,
                    ..SafetyInputs::default()
                },
            );
            if i < 2 {
                assert_ne!(nav2.phase(), NavPhase::EmergencyLatched);
                nav2.step(0.05, rp, SafetyInputs::default());
            }
        }
        assert_eq!(nav2.phase(), NavPhase::EmergencyLatched);
    }

    #[test]
    fn cmotion_dock_ir_guides_offset_approach_to_charging_contact() {
        let mut nav = AutonomousNavigator::default();
        let charger = ChargerPose {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
            ..ChargerPose::default()
        };
        let road = ConnectRoad {
            id_pair1: 0,
            id_pair2: 1,
            is_iso_lawn: false,
            origin_points: vec![],
            points: vec![1.31, -0.01, 1.45, -0.05],
            road_hash: 7,
            extra: Default::default(),
        };
        nav.start_return_to_dock(
            Pose3D::from_xyz_rpy(2.4, 0.5, 0.0, 0.0, 0.0, 0.0),
            &charger,
            &[road],
        );
        let transit_last = *nav.legs[0].points.last().unwrap();
        assert!(
            dist2(transit_last, [1.3, 0.0]) < 0.05,
            "return road should be oriented toward dock approach, got {:?}",
            transit_last
        );

        // Start directly inside DockingCreep with EKF offset +0.35 m North and active IR codes.
        nav.start_return_to_dock(
            Pose3D::from_xyz_rpy(0.8, 0.15, 0.0, 0.0, 0.0, 0.0),
            &charger,
            &[],
        );
        assert_eq!(nav.phase(), NavPhase::DockingCreep);
        let offset_pose = Pose3D::from_xyz_rpy(0.05, 0.35, 0.0, 0.0, 0.0, 0.0);
        let c1 = nav.step(
            0.05,
            offset_pose,
            SafetyInputs {
                ir_sensor_pair: [0, 8],
                obstacle: SafetyDirective {
                    emergency_stop: true,
                    ..SafetyDirective::default()
                },
                ..SafetyInputs::default()
            },
        );
        assert!(c1.linear_vel_mps < 0.0);
        assert!(c1.angular_vel_radps > 0.0);
        assert_eq!(c1.blade_rpm_cmd, 0);

        let c2 = nav.step(
            0.05,
            offset_pose,
            SafetyInputs {
                ir_sensor_pair: [4, 6],
                ..SafetyInputs::default()
            },
        );
        assert!((c2.linear_vel_mps - (-0.06)).abs() < 1e-6);
        assert!((c2.angular_vel_radps - 4.0 * 0.078).abs() < 1e-6);

        let c3 = nav.step(
            0.05,
            offset_pose,
            SafetyInputs {
                ir_sensor_pair: [6, 6],
                ..SafetyInputs::default()
            },
        );
        assert!((c3.linear_vel_mps - (-0.06)).abs() < 1e-6);
        assert_eq!(c3.angular_vel_radps, 0.0);

        let c4 = nav.step(
            0.05,
            offset_pose,
            SafetyInputs {
                ir_sensor_pair: [4, 2],
                charging: true,
                ..SafetyInputs::default()
            },
        );
        assert!(nav.is_finished());
        assert_eq!(c4.phase, NavPhase::Idle);
        assert_eq!(c4.linear_vel_mps, 0.0);
    }

    #[test]
    fn batch7_routed_return_hysteresis_checkpoint_slope_and_rolling_turn() {
        let outer = vec![
            [4.18, -0.94],
            [3.99, 0.07],
            [3.78, 0.69],
            [3.74, 1.53],
            [1.32, 1.49],
            [1.41, 1.04],
            [1.41, 0.28],
            [0.49, -0.26],
            [0.49, -0.94],
        ];
        let charger = ChargerPose {
            x: 0.01,
            y: -0.01,
            yaw: 0.0,
            ..ChargerPose::default()
        };
        let road = ConnectRoad {
            id_pair1: 0,
            id_pair2: 1,
            is_iso_lawn: false,
            origin_points: vec![],
            points: vec![1.31, -0.01, 1.45, -0.057],
            road_hash: 7,
            extra: Default::default(),
        };
        let mut nav = AutonomousNavigator::default();
        nav.start_return_to_dock_routed(
            Pose3D::from_xyz_rpy(2.98, 0.80, 0.0, 0.0, 0.0, -170.0_f64.to_radians()),
            &charger,
            &[road.clone()],
            Some(&outer),
            &[],
            &[([2.26, 0.67], 0.45)],
        );
        assert!(nav.legs[0].points.len() >= 3);
        for w in nav.legs[0].points.windows(2) {
            let mid = [(w[0][0] + w[1][0]) * 0.5, (w[0][1] + w[1][1]) * 0.5];
            assert!(dist2(mid, [2.26, 0.67]) >= 0.44, "cut Yucca at {:?}", mid);
        }

        // ObstacleHold hysteresis: 1 tick at 0.28 m does not hold; 2 ticks holds;
        // 2 clear ticks stay held; 3rd clear tick resumes.
        let plan = CoveragePlan {
            zone_id: Some(1),
            angle_deg: 0.0,
            spacing_m: 0.25,
            border_laps: 0,
            speed_mps: 0.4,
            border_paths: Vec::new(),
            stripes: vec![[[0.0, 0.0], [10.0, 0.0]]],
            execution_path: vec![[0.0, 0.0], [10.0, 0.0]],
            total_length_m: 10.0,
            estimated_minutes: 0.4,
            area_m2: 2.0,
        };
        nav.start_plan(&plan, &[], None);
        let p = Pose3D::from_xyz_rpy(0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        let stop_028 = SafetyInputs {
            obstacle: SafetyDirective {
                emergency_stop: true,
                speed_scale: 0.0,
                nearest_obstacle_m: 0.28,
                blocked_sector: Some(crate::obstacle::Sector::Front),
            },
            obstacle_sectors_m: [0.28, 9.9, 9.9, 9.9],
            ..SafetyInputs::default()
        };
        let clear_050 = SafetyInputs {
            obstacle_sectors_m: [0.50, 9.9, 9.9, 9.9],
            ..SafetyInputs::default()
        };
        assert_ne!(nav.step(0.05, p, stop_028).phase, NavPhase::ObstacleHold);
        assert_eq!(nav.step(0.05, p, stop_028).phase, NavPhase::ObstacleHold);
        assert_eq!(nav.step(0.05, p, clear_050).phase, NavPhase::ObstacleHold);
        assert_eq!(nav.step(0.05, p, clear_050).phase, NavPhase::ObstacleHold);
        assert_eq!(nav.step(0.05, p, clear_050).phase, NavPhase::MowingStripe);

        // Slope speed scaling (> 10 deg reduces speed toward 0.60 at 22 deg).
        let flat = nav.step(0.05, p, clear_050);
        let steep = nav.step(
            0.05,
            p,
            SafetyInputs {
                pitch_rad: 22.0_f64.to_radians(),
                ..clear_050
            },
        );
        assert!(steep.linear_vel_mps < flat.linear_vel_mps * 0.65);

        // Rolling teardrop turn on TurningToNextStripe with heading_err < 70 deg and clear sectors.
        let turn_cmd = nav.step(
            0.05,
            Pose3D::from_xyz_rpy(0.0, 0.0, 0.0, 0.0, 0.0, 40.0_f64.to_radians()),
            SafetyInputs {
                obstacle_sectors_m: [1.5, 1.0, 1.0, 1.5],
                ..SafetyInputs::default()
            },
        );
        assert_eq!(turn_cmd.phase, NavPhase::TurningToNextStripe);
        assert!((turn_cmd.linear_vel_mps - 0.07).abs() < 1e-6);
        assert_eq!(turn_cmd.blade_rpm_cmd, 0);

        // Checkpoint resume preserves 50% progress and starts 0.35 m before interrupted mark.
        let ckpt = NavigatorCheckpoint {
            zone_id: Some(1),
            total_mow_len_m: 10.0,
            completed_mow_len_m: 5.0,
            interrupted_xy: [5.0, 0.0],
            reason: "low_battery".to_string(),
            auto_resume_on_charge: true,
        };
        nav.start_plan_from_checkpoint(
            &plan,
            &[],
            Some(&charger),
            Pose3D::from_xyz_rpy(0.01, -0.01, 0.0, 0.0, 0.0, 0.0),
            false,
            None,
            &[],
            &[],
            &ckpt,
        );
        assert!(
            (nav.progress_pct() - 46.5).abs() < 0.2,
            "expected ~46.5%, got {}",
            nav.progress_pct()
        );
        let mow_leg = nav.legs.iter().find(|l| l.is_mowing()).expect("mow leg");
        assert!((mow_leg.points[0][0] - 4.65).abs() < 1e-3);
    }

    #[test]
    fn backoff_terminates_cleanly_on_rear_obstacle_without_deadlock() {
        let charger = ChargerPose {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
            ..ChargerPose::default()
        };
        let mut nav = AutonomousNavigator::default();
        nav.start_return_to_dock(
            Pose3D::from_xyz_rpy(3.4, 0.8, 0.0, 0.0, 0.0, -156.0_f64.to_radians()),
            &charger,
            &[],
        );
        nav.request_recovery_backoff(0.24);
        assert!(nav.is_reversing());
        let p = Pose3D::from_xyz_rpy(3.4, 0.8, 0.0, 0.0, 0.0, -156.0_f64.to_radians());
        let rear_blocked = SafetyInputs {
            obstacle: SafetyDirective {
                emergency_stop: true,
                speed_scale: 0.0,
                nearest_obstacle_m: 0.28,
                blocked_sector: Some(crate::obstacle::Sector::Rear),
            },
            obstacle_sectors_m: [1.74, 0.65, 1.0, 0.28],
            ..SafetyInputs::default()
        };
        let c1 = nav.step(0.05, p, rear_blocked);
        assert_eq!(c1.linear_vel_mps, 0.0);
        assert_eq!(nav.backoff_remaining_m(), 0.0);
        assert!(!nav.is_reversing());

        // Next tick with clear front proceeds forward instead of staying deadlocked.
        let c2 = nav.step(
            0.05,
            p,
            SafetyInputs {
                obstacle_sectors_m: [1.74, 0.65, 1.0, 0.28],
                ..SafetyInputs::default()
            },
        );
        assert_ne!(c2.phase, NavPhase::ObstacleHold);
        assert!(c2.angular_vel_radps.abs() > 0.0 || c2.linear_vel_mps > 0.0);
    }

    #[test]
    fn cmotion_dock_ir_matches_stock_yukamini_table_and_outer_recovery() {
        // Verify all 16 inner-beam cells and exact mirror anti-symmetry (swap sensors & 2<->4 bits).
        let expected: [([u8; 2], i32); 16] = [
            ([0, 2], 2),
            ([0, 4], 6),
            ([0, 6], 5),
            ([2, 0], -6),
            ([2, 2], -4),
            ([2, 4], 0),
            ([2, 6], 3),
            ([4, 0], -2),
            ([4, 2], 0),
            ([4, 4], 4),
            ([4, 6], 4),
            ([6, 0], -5),
            ([6, 2], -4),
            ([6, 4], -3),
            ([6, 6], 0),
            ([8, 2], 2),
        ];
        for (ir, step) in expected {
            let (v, w) = stock_yukamini_caction_dock_ir(ir).expect("inner beam");
            assert!((v - (-0.06)).abs() < 1e-9, "ir {:?}", ir);
            assert!(
                (w - (step as f64) * 0.078).abs() < 1e-9,
                "ir {:?} expected step {}",
                ir,
                step
            );
        }
        let swap24 = |x: u8| ((x & 0x2) << 1) | ((x & 0x4) >> 1) | (x & !0x6);
        for a in [0u8, 2, 4, 6] {
            for b in [0u8, 2, 4, 6] {
                if a == 0 && b == 0 {
                    assert!(stock_yukamini_caction_dock_ir([a, b]).is_none());
                    continue;
                }
                let (_, w1) = stock_yukamini_caction_dock_ir([a, b]).unwrap();
                let (_, w2) = stock_yukamini_caction_dock_ir([swap24(b), swap24(a)]).unwrap();
                assert!((w1 + w2).abs() < 1e-9, "asymmetry for [{a},{b}]");
            }
        }
        assert!(stock_yukamini_caction_dock_ir([8, 8]).is_none());
        assert!(stock_yukamini_caction_dock_ir([0, 1]).is_none());

        let charger = ChargerPose {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
            ..ChargerPose::default()
        };
        let mut nav = AutonomousNavigator::default();
        nav.start_return_to_dock(
            Pose3D::from_xyz_rpy(1.1, 0.0, 0.0, 0.0, 0.0, 0.0),
            &charger,
            &[],
        );

        // Outer [8, 8] at x=0.90 triggers RotateToMiddleL -> BackwardToMiddleL -> RealignToDock.
        let p_far = Pose3D::from_xyz_rpy(0.90, 0.0, 0.0, 0.0, 0.0, 0.0);
        let c_rot = nav.step(
            0.05,
            p_far,
            SafetyInputs {
                ir_sensor_pair: [8, 8],
                obstacle_sectors_m: [2.0, 0.5, 0.5, 0.5],
                ..SafetyInputs::default()
            },
        );
        assert_eq!(c_rot.linear_vel_mps, 0.0);
        assert!((c_rot.angular_vel_radps - 0.35).abs() < 1e-6);

        let mut saw_back = false;
        let mut saw_realign = false;
        let mut yaw = 0.0_f64;
        for _ in 0..160 {
            let p = Pose3D::from_xyz_rpy(0.90, 0.0, 0.0, 0.0, 0.0, yaw);
            let c = nav.step(
                0.05,
                p,
                SafetyInputs {
                    ir_sensor_pair: if yaw < 0.2 { [8, 8] } else { [0, 0] },
                    obstacle_sectors_m: [2.0, 0.5, 0.5, 0.5],
                    ..SafetyInputs::default()
                },
            );
            yaw += c.angular_vel_radps * 0.05;
            if c.linear_vel_mps < -0.09 {
                saw_back = true;
            }
            if saw_back && c.angular_vel_radps < -0.2 {
                saw_realign = true;
                break;
            }
        }
        assert!(saw_back, "expected BackwardToMiddleL reverse step");
        assert!(saw_realign, "expected RealignToDock CW return");

        // Close-in outer [8, 8] at x=0.20 triggers pull-forward retry instead of twisting blind.
        let mut nav2 = AutonomousNavigator::default();
        nav2.start_return_to_dock(
            Pose3D::from_xyz_rpy(0.8, 0.0, 0.0, 0.0, 0.0, 0.0),
            &charger,
            &[],
        );
        let p_close = Pose3D::from_xyz_rpy(0.20, 0.0, 0.0, 0.0, 0.0, 0.0);
        let mut saw_retry_outer = false;
        for _ in 0..20 {
            let c = nav2.step(
                0.05,
                p_close,
                SafetyInputs {
                    ir_sensor_pair: [8, 8],
                    obstacle_sectors_m: [2.0, 0.2, 0.2, 0.2],
                    ..SafetyInputs::default()
                },
            );
            if c.linear_vel_mps > 0.05 {
                saw_retry_outer = true;
                assert_eq!(c.blade_rpm_cmd, 0);
                break;
            }
        }
        assert!(saw_retry_outer, "expected pull-forward retry on close outer [8, 8]");

        // Prolonged IR loss (> 1.5 s) triggers stock pull-forward retry instead of blind reversing.
        let mut nav3 = AutonomousNavigator::default();
        nav3.start_return_to_dock(
            Pose3D::from_xyz_rpy(0.8, 0.0, 0.0, 0.0, 0.0, 0.0),
            &charger,
            &[],
        );
        nav3.step(
            0.05,
            p_close,
            SafetyInputs {
                ir_sensor_pair: [4, 2],
                obstacle_sectors_m: [2.0, 0.2, 0.2, 0.2],
                ..SafetyInputs::default()
            },
        );
        let mut saw_retry_fwd = false;
        for _ in 0..40 {
            let c = nav3.step(
                0.05,
                p_close,
                SafetyInputs {
                    ir_sensor_pair: [0, 0],
                    obstacle_sectors_m: [2.0, 0.2, 0.2, 0.2],
                    ..SafetyInputs::default()
                },
            );
            if c.linear_vel_mps > 0.05 {
                saw_retry_fwd = true;
                assert_eq!(c.blade_rpm_cmd, 0);
                break;
            }
        }
        assert!(saw_retry_fwd, "expected pull-forward retry on IR loss");
    }

    #[test]
    fn turn_in_place_pivots_away_from_front_obstacle_after_return_to_dock_replan() {
        let charger = ChargerPose {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
            ..ChargerPose::default()
        };
        let outer = vec![[0.0, -1.5], [4.2, -1.5], [4.2, 2.0], [0.0, 2.0]];
        let pose = Pose3D::from_xyz_rpy(2.98, 0.80, 0.0, 0.0, 0.0, -170.0_f64.to_radians());
        let mut nav = AutonomousNavigator::default();
        nav.start_return_to_dock_routed(
            pose,
            &charger,
            &[],
            Some(&outer),
            &[],
            &[([2.30, 0.65], 0.62)],
        );
        let front_blocked = SafetyInputs {
            obstacle: SafetyDirective {
                emergency_stop: true,
                speed_scale: 0.0,
                nearest_obstacle_m: 0.28,
                blocked_sector: Some(crate::obstacle::Sector::Front),
            },
            obstacle_sectors_m: [0.28, 0.74, 0.95, 0.66],
            ..SafetyInputs::default()
        };
        let cmd = nav.step(0.05, pose, front_blocked);
        assert_eq!(cmd.phase, NavPhase::ReturningToDock);
        assert_eq!(cmd.linear_vel_mps, 0.0);
        assert!(cmd.angular_vel_radps.abs() > 0.0);
    }

    #[test]
    fn reverse_docking_creep_steers_back_to_centerline_from_north_offset() {
        let charger = ChargerPose {
            x: 0.009,
            y: -0.011,
            yaw: 0.0,
            ..ChargerPose::default()
        };
        let mut nav = AutonomousNavigator::default();
        nav.start_return_to_dock(
            Pose3D::from_xyz_rpy(1.25, -0.011, 0.0, 0.0, 0.0, 0.0),
            &charger,
            &[],
        );
        assert_eq!(nav.phase(), NavPhase::DockingCreep);

        // Perturb +0.121 m North of the dock centerline leg (cte < 0).
        let mut x = 1.25_f64;
        let mut y = 0.11_f64;
        let mut yaw = 0.0_f64;
        let dt = 0.05_f64;
        let mut first_w = None;
        for _ in 0..220 {
            let pose = Pose3D::from_xyz_rpy(x, y, 0.0, 0.0, 0.0, yaw);
            let cmd = nav.step(dt, pose, SafetyInputs::default());
            if first_w.is_none() {
                first_w = Some(cmd.angular_vel_radps);
            }
            x += cmd.linear_vel_mps * yaw.cos() * dt;
            y += cmd.linear_vel_mps * yaw.sin() * dt;
            yaw = normalize_angle(yaw + cmd.angular_vel_radps * dt);
        }
        assert!(
            first_w.unwrap_or(0.0) > 0.0,
            "expected +yaw (tail South) on reverse leg from North offset, got {:?}",
            first_w
        );
        assert!(
            (y - (-0.011)).abs() < 0.04,
            "expected convergence toward y=-0.011, got x={:.3} y={:.3} yaw_deg={:.2}",
            x,
            y,
            yaw.to_degrees()
        );
    }

    #[test]
    fn replan_while_obstacle_held_does_not_leak_forward_tick() {
        let charger = ChargerPose {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
            ..ChargerPose::default()
        };
        let pose = Pose3D::from_xyz_rpy(2.5, 0.0, 0.0, 0.0, 0.0, std::f64::consts::PI);
        let mut nav = AutonomousNavigator::default();
        nav.start_return_to_dock_routed(pose, &charger, &[], None, &[], &[]);
        let front_blocked = SafetyInputs {
            obstacle: SafetyDirective {
                emergency_stop: true,
                speed_scale: 0.0,
                nearest_obstacle_m: 0.28,
                blocked_sector: Some(crate::obstacle::Sector::Front),
            },
            obstacle_sectors_m: [0.28, 0.80, 0.80, 0.80],
            ..SafetyInputs::default()
        };
        let _ = nav.step(0.05, pose, front_blocked);
        let held = nav.step(0.05, pose, front_blocked);
        assert_eq!(held.phase, NavPhase::ObstacleHold);
        assert_eq!(held.linear_vel_mps, 0.0);

        nav.start_return_to_dock_routed(pose, &charger, &[], None, &[], &[]);
        let cmd = nav.step(0.05, pose, front_blocked);
        assert_eq!(cmd.phase, NavPhase::ObstacleHold);
        assert_eq!(cmd.linear_vel_mps, 0.0);
    }
}
