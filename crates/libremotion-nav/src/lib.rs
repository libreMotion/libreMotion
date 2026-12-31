//! Pure-source 3D NDT SLAM, ScanContext relocalization, EKF sensor fusion,
//! obstacle shield, and Pure-Pursuit / Stanley autonomous mower controller.

pub mod controller;
pub mod fusion;
pub mod math;
pub mod ndt;
pub mod obstacle;
pub mod scan_context;

pub use controller::{
    stock_yukamini_caction_dock_ir, AutonomousNavigator, ControlCommand, NavPhase,
    NavigatorCheckpoint, NavigatorConfig, SafetyInputs,
};
pub use fusion::{EkfConfig, EkfPoseEstimator};
pub use math::{
    euler_to_mat3, invert_matrix, mat3_to_euler, normalize_angle, rot_x, rot_y, rot_z,
    rotation_geodesic_angle, skew, so3_exp, so3_log, solve_6x6, solve_linear, Mat3, Pose2D,
    Pose3D, Vec3,
};
pub use ndt::{
    extract_local_body_scan, yaw_error_rad, MultiResNdtMap, NdtAlignOptions, NdtAlignmentResult,
    NdtGrid, NdtVoxel, DEFAULT_MIN_EIGENVALUE, DEFAULT_MIN_POINTS, DEFAULT_OUTLIER_RATIO,
    DEFAULT_RESOLUTIONS,
};
pub use obstacle::{
    DynamicAvoidZone, ObstacleCluster, ObstacleShield, ObstacleShieldConfig, PassThroughCell,
    SafetyDirective, Sector,
};
pub use scan_context::{
    filter_occluded_points, relocalize_in_dock_ir_cone, relocalize_on_dock,
    relocalize_pinned_on_dock, ScanContextDb, ScanContextDescriptor, ScanContextEntry,
    ScanContextMatch, SC_MAX_RANGE_M, SC_NUM_RINGS, SC_NUM_SECTORS,
};
