pub mod ab_slot;
pub mod backend;
pub mod camera_v4l2;
pub mod camera_x5_vpf;
pub mod chassis;
pub mod health_probe;
pub mod imu_icm42688;
pub mod lidar_ak1;
pub mod lidar_calib;
pub mod mcu_uart;
pub mod models;
pub mod msgbus;
pub mod native;
pub mod sim;
pub mod types;
pub mod wifi_config;

pub use ab_slot::{
    detect_slot_from_cmdline, is_slot_confirmed, mark_current_slot_good, read_misc,
    rollback_to_other_slot, set_active_slot, BootSlot, BootloaderControl, HobotExpectedSlot,
    MiscState, SlotMetadata, DEFAULT_MISC_DEVICE,
};
pub use health_probe::{
    parse_proc_net_arp_completed_mac, parse_proc_net_route_default_gw, run_linux_health_probe,
    verify_http_status_ok, verify_ssh_banner, verify_tcp_listen, HealthProbeConfig,
    HealthProbeReport,
};
pub use backend::HardwareBackend;
pub use camera_v4l2::{
    capture_single_cam0_gray, frame_to_gray8, render_triage_snapshot_png, v4l2_fourcc,
    KannalaBrandtCamera, Sc132GsSensorInit, StereoCameraCalibration, V4l2Capability, V4l2Config,
    V4l2Frame, V4l2MmapCapture, DEFAULT_DEV_CAM0, DEFAULT_DEV_CAM1, SC132GS_I2C_ADDR_LEFT,
    SC132GS_I2C_ADDR_RIGHT, SC132GS_I2C_BUS, SC132GS_LINEAR_INIT_1088X1280_60FPS_MASTER,
    SC132GS_STREAM_OFF, SC132GS_STREAM_ON, V4L2_PIX_FMT_GREY, V4L2_PIX_FMT_NV12,
    V4L2_PIX_FMT_SBGGR10,
};
pub use camera_x5_vpf::{
    compute_ambient_luma_score, decode_raw10_to_gray8, encode_gray8_png, CameraOrientation,
    LiveCameraFrame, X5CameraSlot, X5SensorKind, DEFAULT_CAM_ORIENT_PATH,
    SC132GS_1LANE_INIT_1088X1280_MASTER, YUKA_MINI2_CAMERA_SLOTS,
};
pub use chassis::{
    decode_mcu_frame, encode_mcu_frame, ChassisBumperFlags, ChassisCtrlCmd, ChassisLockFlags,
    ChassisMessage, ChassisState, DrvChargeDiag, MaintainData, Sc8815ChargerInfo, WheelOdomSample,
    CHASSIS_CTRL_CMD_LEN, CHASSIS_PARAM_27_MAX, CHASSIS_STATE_LEN, DRV_CHARGE_DIAG_LEN,
    MAINTAIN_DATA_LEN, MSG_TYPE_CHASSIS_CTRL_CMD, MSG_TYPE_CHASSIS_STATE,
    MSG_TYPE_DRV_CHARGE_DIAG, MSG_TYPE_MAINTAIN_DATA, MSG_TYPE_SC8815_CHARGER_INFO,
    MSG_TYPE_WHEEL_ODOM_DATA, SC8815_CHARGER_INFO_LEN, WHEEL_ODOM_LEN,
};
pub use imu_icm42688::{AgilexImuSample, ImuCalibration, ImuReading, ICM42688_INIT_TABLE};
pub use lidar_ak1::{
    cmd_set_gap_angle, cmd_set_mode, crc16_x25, encode_ak1_command, Ak1ChannelAngles,
    Ak1ChannelSample, Ak1MsopPacket, Ak1ScanAssembler, Ak1StreamParser, AK1_AZIMUTH_UNITS_PER_REV,
    AK1_BLOCK_DURATION_S, AK1_CHANNEL_TIME_OFFSET_US, AK1_DIFOP_LEN, AK1_DISTANCE_MAX_M,
    AK1_DISTANCE_MIN_M, AK1_DISTANCE_RES_M, AK1_RX_M, AK1_RY_M, AK1_RZ_M, AK1_R_OFF_M,
    AK1_VERT_ANGLE_CORRECTION_CDEG, AK1_VERT_ANGLE_CORRECTION_DEG,
};
pub use lidar_calib::{LidarCalibration, Mat4};
pub use mcu_uart::{
    build_dev_info_get_frame, build_mcu_pong_frame, build_mcu_poweroff_ack, crc16_modbus,
    parse_dev_info_response, McuFrame, McuFrameDecoder, ModuleId, DEV_INFO_CHIP_UID,
    DEV_INFO_IOT_DEVICE_NAME, DEV_INFO_IOT_DEVICE_SECRET, DEV_INFO_IOT_PRODUCT_KEY,
    DEV_INFO_IOT_PRODUCT_SECRET, HEADLAMP_GPIO_NUM, MCU_PING_MAGIC_BYTE, MSG_TYPE_DEV_INFO_GET,
    MSG_TYPE_HEADLAMP_CTRL_MULTIMODE, MSG_TYPE_MCU_PING, MSG_TYPE_MCU_POWEROFF_INFORM,
    MSG_TYPE_MCU_RESET_NOTICE, SUB_CMD_MCU_PING,
};
pub use models::{
    all_mower_models, all_rtk_models, default_mower_model, find_mower_model, find_rtk_model,
    MowerModelProfile, NavSensorStack, RtkStationProfile, SocFamily, SupportTier, LUBA2_AWD_LIDAR,
    LUBA2_AWD_X3, LUBA3_AWD, LUBA4_AWD, LUBA_MINI2_AWD_LIDAR, RTK0001_LUBA1, RTK310_MN320,
    RTK3_RBS03, YUKA_LIDAR, YUKA_MINI2_800_LIDAR, YUKA_MINI_VISION,
};
pub use msgbus::{MsgbusConfig, MsgbusFraming, MsgbusSocketBackend};
pub use native::{
    local_ymdhms_weekday, NativeHardwareBackend, NativeHardwareConfig, LOW_BATTERY_RETURN_PCT,
    MIN_DOCK_START_BATTERY_PCT,
};
pub use sim::SimulationBackend;
pub use types::{
    HardwareError, ManualDriveCmd, MowerCommand, MowerMode, MowerSettings, MowerState,
    ObstacleTriageSnapshot, ParamUpdate, Pose2D, RainTactics, TriageCaptureContext,
    TriageDirective, TriageVerdictKind, ZoneSummary,
};
pub use wifi_config::{
    build_wpa_supplicant_conf, build_wpa_supplicant_conf_with_declarative,
    write_wpa_supplicant_conf, DeclarativeWifiNetwork,
};
