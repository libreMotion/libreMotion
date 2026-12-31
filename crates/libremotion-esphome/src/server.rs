use crate::entities::{
    entity_key, EntityCatalog, OID_BTN_AI_TRIAGE_NOW, OID_BTN_DOCK, OID_BTN_PAUSE,
    OID_BTN_RELOCALIZE, OID_BTN_RESUME, OID_BTN_START, OID_BTN_STOP, OID_CAMERA_FRONT,
    OID_CAMERA_MAP, OID_NUM_ANGLE, OID_NUM_BORDER_LAPS, OID_NUM_HEIGHT, OID_NUM_SPACING,
    OID_NUM_SPEED, OID_SEL_RAIN_TACTICS, OID_SEL_ZONE, OID_SW_AI_TRIAGE, OID_SW_ANIMAL,
    OID_SW_AUTO_HEADLIGHTS, OID_SW_BLADES_ARMED, OID_SW_CHILD_PROT, OID_SW_HEADLIGHTS,
    OID_SW_MAMMOTION_BLE,
    OID_SW_MAMMOTION_CLOUD, OID_SW_MAMMOTION_PAIRING, OID_SW_RAIN_PROT, OID_SW_REVERSE_SAFETY,
    SVC_GET_FULL_STATE, SVC_MANUAL_DRIVE, SVC_MOW_ZONE, SVC_PREVIEW_PLAN, SVC_SAVE_MAP_LAYER,
    SVC_SAVE_SCHEDULES, SVC_SET_GPS_ANCHOR,
};
use crate::proto::{
    read_frame, write_frame, zigzag_decode_i32, FieldValue, ProtoReader, ProtoWriter,
    MSG_BUTTON_COMMAND_REQUEST, MSG_CAMERA_IMAGE_REQUEST, MSG_CAMERA_IMAGE_RESPONSE,
    MSG_CONNECT_REQUEST, MSG_CONNECT_RESPONSE, MSG_DEVICE_CAPABILITIES_REQUEST,
    MSG_DEVICE_CAPABILITIES_RESPONSE, MSG_DEVICE_INFO_REQUEST, MSG_DEVICE_INFO_RESPONSE,
    MSG_DISCONNECT_REQUEST, MSG_DISCONNECT_RESPONSE, MSG_EXECUTE_SERVICE_REQUEST,
    MSG_EXECUTE_SERVICE_RESPONSE, MSG_GET_TIME_REQUEST, MSG_GET_TIME_RESPONSE, MSG_HELLO_REQUEST,
    MSG_HELLO_RESPONSE, MSG_LIST_ENTITIES_DONE_RESPONSE, MSG_LIST_ENTITIES_REQUEST,
    MSG_NUMBER_COMMAND_REQUEST, MSG_PING_REQUEST, MSG_PING_RESPONSE, MSG_SELECT_COMMAND_REQUEST,
    MSG_SUBSCRIBE_HA_SERVICES_REQUEST, MSG_SUBSCRIBE_HA_STATES_REQUEST,
    MSG_SUBSCRIBE_LOGS_REQUEST, MSG_SUBSCRIBE_STATES_REQUEST, MSG_SWITCH_COMMAND_REQUEST,
};
use libremotion_hw::{
    render_triage_snapshot_png, HardwareBackend, MowerCommand, ParamUpdate, RainTactics,
};
use libremotion_map::{
    render_map_png, ChargerPoseFile, ConnectRoadFile, ElementsFile, GpsAnchor, NoMowerPeriodFile,
    PlanOptions, RenderOptions, RobotMarker, TaskScheduleFile,
};
use serde_json::{json, Value};
use std::fmt;
use std::net::SocketAddr;
use std::sync::Arc;
use std::time::{Duration, SystemTime, UNIX_EPOCH};
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::Mutex;

pub type SharedBackend = Arc<Mutex<Box<dyn HardwareBackend>>>;

pub trait CompatBridgeHook: Send + Sync {
    fn cloud_enabled(&self) -> bool;
    fn ble_enabled(&self) -> bool;
    fn pairing_enabled(&self) -> bool {
        false
    }
    fn status_summary(&self) -> String;
    fn set_cloud_enabled(&self, enabled: bool);
    fn set_ble_enabled(&self, enabled: bool);
    fn set_pairing_enabled(&self, _enabled: bool) {}
}

pub trait AiBridgeHook: Send + Sync {
    fn triage_enabled(&self) -> bool;
    fn last_verdict(&self) -> String;
    fn set_triage_enabled(&self, enabled: bool);
    fn request_triage_now(&self) {}
}

#[derive(Clone)]
pub struct EspHomeConfig {
    pub bind_addr: SocketAddr,
    pub node_name: String,
    pub friendly_name: String,
    pub mac_address: String,
    pub version: String,
    pub webserver_port: u32,
    pub compat_hook: Option<Arc<dyn CompatBridgeHook>>,
    pub ai_hook: Option<Arc<dyn AiBridgeHook>>,
}

impl fmt::Debug for EspHomeConfig {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("EspHomeConfig")
            .field("bind_addr", &self.bind_addr)
            .field("node_name", &self.node_name)
            .field("friendly_name", &self.friendly_name)
            .field("mac_address", &self.mac_address)
            .field("version", &self.version)
            .field("webserver_port", &self.webserver_port)
            .field("compat_hook", &self.compat_hook.is_some())
            .field("ai_hook", &self.ai_hook.is_some())
            .finish()
    }
}

impl Default for EspHomeConfig {
    fn default() -> Self {
        Self {
            bind_addr: "0.0.0.0:6053".parse().unwrap(),
            node_name: "libremotion".to_string(),
            friendly_name: "libreMotion".to_string(),
            mac_address: "02:4C:4D:00:00:01".to_string(),
            version: "2026.12.0".to_string(),
            webserver_port: 8080,
            compat_hook: None,
            ai_hook: None,
        }
    }
}

pub async fn run_esphome_server(
    listener: TcpListener,
    config: EspHomeConfig,
    backend: SharedBackend,
) -> std::io::Result<()> {
    let config = Arc::new(config);
    loop {
        let (stream, peer) = listener.accept().await?;
        let cfg = Arc::clone(&config);
        let be = Arc::clone(&backend);
        tokio::spawn(async move {
            if let Err(e) = handle_client(stream, cfg, be).await {
                eprintln!("esphome client {} closed: {}", peer, e);
            }
        });
    }
}

async fn handle_client(
    stream: TcpStream,
    config: Arc<EspHomeConfig>,
    backend: SharedBackend,
) -> Result<(), String> {
    let _ = stream.set_nodelay(true);
    let (mut reader, mut writer) = stream.into_split();
    let mut subscribed = false;
    let mut streaming_camera = false;
    let mut push_tick = tokio::time::interval(Duration::from_secs(1));
    push_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

    loop {
        tokio::select! {
            frame_res = read_frame(&mut reader) => {
                let Some(frame) = frame_res.map_err(|e| e.to_string())? else {
                    return Ok(());
                };
                match frame.msg_type {
                    MSG_HELLO_REQUEST => {
                        let mut w = ProtoWriter::new();
                        w.uint32(1, 1); // api_version_major
                        w.uint32(2, 14); // api_version_minor
                        w.string(3, &config.version);
                        w.string(4, &config.node_name);
                        write_frame(&mut writer, MSG_HELLO_RESPONSE, &w.into_bytes())
                            .await
                            .map_err(|e| e.to_string())?;
                    }
                    MSG_CONNECT_REQUEST => {
                        let mut w = ProtoWriter::new();
                        w.bool_field(1, false); // invalid_password = false
                        write_frame(&mut writer, MSG_CONNECT_RESPONSE, &w.into_bytes())
                            .await
                            .map_err(|e| e.to_string())?;
                    }
                    MSG_DISCONNECT_REQUEST => {
                        let _ = write_frame(&mut writer, MSG_DISCONNECT_RESPONSE, &[]).await;
                        return Ok(());
                    }
                    MSG_PING_REQUEST => {
                        write_frame(&mut writer, MSG_PING_RESPONSE, &[])
                            .await
                            .map_err(|e| e.to_string())?;
                    }
                    MSG_DEVICE_INFO_REQUEST => {
                        let mut w = ProtoWriter::new();
                        w.bool_field(1, false); // uses_password
                        w.string(2, &config.node_name);
                        w.string(3, &config.mac_address);
                        w.string(4, &config.version);
                        w.string(5, "Dec 30 2026, 16:00:00");
                        w.string(6, "YUKA mini 2");
                        w.bool_field(7, false); // has_deep_sleep
                        w.uint32(10, config.webserver_port);
                        w.string(12, "libreMotion");
                        w.string(13, &config.friendly_name);
                        w.bool_field(19, false); // api_encryption_supported
                        write_frame(&mut writer, MSG_DEVICE_INFO_RESPONSE, &w.into_bytes())
                            .await
                            .map_err(|e| e.to_string())?;
                    }
                    MSG_DEVICE_CAPABILITIES_REQUEST => {
                        write_frame(&mut writer, MSG_DEVICE_CAPABILITIES_RESPONSE, &[])
                            .await
                            .map_err(|e| e.to_string())?;
                    }
                    MSG_GET_TIME_REQUEST => {
                        let secs = SystemTime::now()
                            .duration_since(UNIX_EPOCH)
                            .map(|d| d.as_secs() as u32)
                            .unwrap_or(0);
                        let mut w = ProtoWriter::new();
                        w.fixed32(1, secs);
                        write_frame(&mut writer, MSG_GET_TIME_RESPONSE, &w.into_bytes())
                            .await
                            .map_err(|e| e.to_string())?;
                    }
                    MSG_LIST_ENTITIES_REQUEST => {
                        let st = backend.lock().await.get_state();
                        for (msg_type, payload) in EntityCatalog::list_entities_frames_with_hooks(
                            &st,
                            config.compat_hook.as_deref(),
                            config.ai_hook.as_deref(),
                        ) {
                            write_frame(&mut writer, msg_type, &payload)
                                .await
                                .map_err(|e| e.to_string())?;
                        }
                        write_frame(&mut writer, MSG_LIST_ENTITIES_DONE_RESPONSE, &[])
                            .await
                            .map_err(|e| e.to_string())?;
                    }
                    MSG_SUBSCRIBE_STATES_REQUEST => {
                        subscribed = true;
                        let st = backend.lock().await.get_state();
                        for (msg_type, payload) in EntityCatalog::state_frames_with_hooks(
                            &st,
                            config.compat_hook.as_deref(),
                            config.ai_hook.as_deref(),
                        ) {
                            write_frame(&mut writer, msg_type, &payload)
                                .await
                                .map_err(|e| e.to_string())?;
                        }
                    }
                    MSG_SUBSCRIBE_LOGS_REQUEST
                    | MSG_SUBSCRIBE_HA_SERVICES_REQUEST
                    | MSG_SUBSCRIBE_HA_STATES_REQUEST => {}
                    MSG_BUTTON_COMMAND_REQUEST => {
                        let (key, _) = decode_key_cmd(&frame.payload);
                        let mut changed = false;
                        if key == entity_key(OID_BTN_RELOCALIZE) {
                            let mut guard = backend.lock().await;
                            let _ = guard.relocalize();
                            changed = true;
                        } else if key == entity_key(OID_BTN_AI_TRIAGE_NOW) {
                            if let Some(hook) = config.ai_hook.as_deref() {
                                hook.request_triage_now();
                                changed = true;
                            }
                        } else {
                            let cmd = if key == entity_key(OID_BTN_START) {
                                Some(MowerCommand::StartMowing)
                            } else if key == entity_key(OID_BTN_PAUSE) {
                                Some(MowerCommand::Pause)
                            } else if key == entity_key(OID_BTN_STOP) {
                                Some(MowerCommand::Stop)
                            } else if key == entity_key(OID_BTN_DOCK) {
                                Some(MowerCommand::ReturnToDock)
                            } else if key == entity_key(OID_BTN_RESUME) {
                                Some(MowerCommand::ResumeInterrupted)
                            } else {
                                None
                            };
                            if let Some(c) = cmd {
                                let mut guard = backend.lock().await;
                                let _ = guard.send_command(c);
                                changed = true;
                            }
                        }
                        if changed && subscribed {
                            let st = backend.lock().await.get_state();
                            for (msg_type, payload) in EntityCatalog::state_frames_with_hooks(
                                &st,
                                config.compat_hook.as_deref(),
                                config.ai_hook.as_deref(),
                            ) {
                                write_frame(&mut writer, msg_type, &payload)
                                    .await
                                    .map_err(|e| e.to_string())?;
                            }
                        }
                    }
                    MSG_SWITCH_COMMAND_REQUEST => {
                        let (key, val) = decode_key_bool(&frame.payload);
                        let mut changed = false;
                        if key == entity_key(OID_SW_MAMMOTION_CLOUD) {
                            if let Some(hook) = config.compat_hook.as_deref() {
                                hook.set_cloud_enabled(val);
                                changed = true;
                            }
                        } else if key == entity_key(OID_SW_MAMMOTION_BLE) {
                            if let Some(hook) = config.compat_hook.as_deref() {
                                hook.set_ble_enabled(val);
                                changed = true;
                            }
                        } else if key == entity_key(OID_SW_MAMMOTION_PAIRING) {
                            if let Some(hook) = config.compat_hook.as_deref() {
                                hook.set_pairing_enabled(val);
                                changed = true;
                            }
                        } else if key == entity_key(OID_SW_AI_TRIAGE) {
                            if let Some(hook) = config.ai_hook.as_deref() {
                                hook.set_triage_enabled(val);
                                changed = true;
                            }
                        } else {
                            let param = if key == entity_key(OID_SW_ANIMAL) {
                                Some(ParamUpdate::AnimalFriendlyMode(val))
                            } else if key == entity_key(OID_SW_RAIN_PROT) {
                                Some(ParamUpdate::RainProtection(val))
                            } else if key == entity_key(OID_SW_HEADLIGHTS) {
                                Some(ParamUpdate::Headlights(val))
                            } else if key == entity_key(OID_SW_AUTO_HEADLIGHTS) {
                                Some(ParamUpdate::AutoHeadlights(val))
                            } else if key == entity_key(OID_SW_BLADES_ARMED) {
                                Some(ParamUpdate::BladesArmed(val))
                            } else if key == entity_key(OID_SW_REVERSE_SAFETY) {
                                Some(ParamUpdate::ReverseSafetyMode(val))
                            } else if key == entity_key(OID_SW_CHILD_PROT) {
                                Some(ParamUpdate::ChildProtection(val))
                            } else {
                                None
                            };
                            if let Some(p) = param {
                                let mut guard = backend.lock().await;
                                let _ = guard.set_param(p);
                                changed = true;
                            }
                        }
                        if changed && subscribed {
                            let st = backend.lock().await.get_state();
                            for (msg_type, payload) in EntityCatalog::state_frames_with_hooks(
                                &st,
                                config.compat_hook.as_deref(),
                                config.ai_hook.as_deref(),
                            ) {
                                write_frame(&mut writer, msg_type, &payload)
                                    .await
                                    .map_err(|e| e.to_string())?;
                            }
                        }
                    }
                    MSG_NUMBER_COMMAND_REQUEST => {
                        let (key, val) = decode_key_float(&frame.payload);
                        let param = if key == entity_key(OID_NUM_HEIGHT) {
                            Some(ParamUpdate::CuttingHeightMm(val.round().clamp(20.0, 70.0) as u8))
                        } else if key == entity_key(OID_NUM_SPEED) {
                            Some(ParamUpdate::MowingSpeedMps(val as f64))
                        } else if key == entity_key(OID_NUM_SPACING) {
                            Some(ParamUpdate::PathSpacingCm(val.round().clamp(8.0, 25.0) as u8))
                        } else if key == entity_key(OID_NUM_ANGLE) {
                            Some(ParamUpdate::MowingAngleDeg(val as f64))
                        } else if key == entity_key(OID_NUM_BORDER_LAPS) {
                            Some(ParamUpdate::BorderLaps(val.round().clamp(0.0, 8.0) as u8))
                        } else {
                            None
                        };
                        if let Some(p) = param {
                            let st = {
                                let mut guard = backend.lock().await;
                                let _ = guard.set_param(p);
                                guard.get_state()
                            };
                            if subscribed {
                                for (msg_type, payload) in EntityCatalog::state_frames_with_hooks(
                                    &st,
                                    config.compat_hook.as_deref(),
                                    config.ai_hook.as_deref(),
                                ) {
                                    write_frame(&mut writer, msg_type, &payload)
                                        .await
                                        .map_err(|e| e.to_string())?;
                                }
                            }
                        }
                    }
                    MSG_SELECT_COMMAND_REQUEST => {
                        let (key, val) = decode_key_string(&frame.payload);
                        let param = if key == entity_key(OID_SEL_ZONE) {
                            Some(ParamUpdate::TargetZone(val))
                        } else if key == entity_key(OID_SEL_RAIN_TACTICS) {
                            Some(ParamUpdate::RainTactics(RainTactics::from_label(&val)))
                        } else {
                            None
                        };
                        if let Some(p) = param {
                            let st = {
                                let mut guard = backend.lock().await;
                                let _ = guard.set_param(p);
                                guard.get_state()
                            };
                            if subscribed {
                                for (msg_type, payload) in EntityCatalog::state_frames_with_hooks(
                                    &st,
                                    config.compat_hook.as_deref(),
                                    config.ai_hook.as_deref(),
                                ) {
                                    write_frame(&mut writer, msg_type, &payload)
                                        .await
                                        .map_err(|e| e.to_string())?;
                                }
                            }
                        }
                    }
                    MSG_EXECUTE_SERVICE_REQUEST => {
                        let req = decode_execute_service_req(&frame.payload);
                        let (ok, err_msg, resp_val) = execute_user_service(&req, &backend).await;
                        if req.return_response || req.call_id != 0 {
                            let mut w = ProtoWriter::new();
                            w.uint32(1, req.call_id);
                            w.bool_field(2, ok);
                            if !err_msg.is_empty() {
                                w.string(3, &err_msg);
                            }
                            if req.return_response {
                                if let Some(val) = resp_val {
                                    if let Ok(bytes) = serde_json::to_vec(&val) {
                                        w.bytes(4, &bytes);
                                    }
                                }
                            }
                            write_frame(&mut writer, MSG_EXECUTE_SERVICE_RESPONSE, &w.into_bytes())
                                .await
                                .map_err(|e| e.to_string())?;
                        }
                        if ok && subscribed && req.key != entity_key(SVC_GET_FULL_STATE) && req.key != entity_key(SVC_PREVIEW_PLAN) {
                            let st = backend.lock().await.get_state();
                            for (msg_type, payload) in EntityCatalog::state_frames_with_hooks(
                                &st,
                                config.compat_hook.as_deref(),
                                config.ai_hook.as_deref(),
                            ) {
                                write_frame(&mut writer, msg_type, &payload)
                                    .await
                                    .map_err(|e| e.to_string())?;
                            }
                        }
                    }
                    MSG_CAMERA_IMAGE_REQUEST => {
                        let (single, stream_flag) = decode_camera_req(&frame.payload);
                        streaming_camera = stream_flag;
                        if single || stream_flag {
                            send_camera_frames(&mut writer, &backend).await?;
                        }
                    }
                    _ => {}
                }
            }
            _ = push_tick.tick() => {
                if subscribed {
                    let st = backend.lock().await.get_state();
                    for (msg_type, payload) in EntityCatalog::state_frames_with_hooks(
                        &st,
                        config.compat_hook.as_deref(),
                        config.ai_hook.as_deref(),
                    ) {
                        write_frame(&mut writer, msg_type, &payload)
                            .await
                            .map_err(|e| e.to_string())?;
                    }
                }
                if streaming_camera {
                    send_camera_frames(&mut writer, &backend).await?;
                }
            }
        }
    }
}

async fn send_camera_frames<W: tokio::io::AsyncWrite + Unpin>(
    writer: &mut W,
    backend: &SharedBackend,
) -> Result<(), String> {
    let (map_png, front_png) = {
        let guard = backend.lock().await;
        let st = guard.get_state();
        let robot = RobotMarker {
            x: st.pose.x,
            y: st.pose.y,
            yaw_rad: st.pose.yaw,
            blades_on: st.blade_rpm > 100.0,
        };
        let map = render_map_png(
            guard.garden(),
            guard.active_plan(),
            guard.completed_trail(),
            Some(robot),
            &RenderOptions::default(),
        );
        let front = if let Some((png, _)) = guard.latest_camera_png() {
            png
        } else {
            let ctx = guard.prepare_triage_capture();
            render_triage_snapshot_png(
                &ctx,
                ctx.cached_gray
                    .as_ref()
                    .map(|(w, h, g)| (*w, *h, g.as_slice())),
            )
            .0
        };
        (map, front)
    };
    send_chunked_camera(writer, entity_key(OID_CAMERA_FRONT), &front_png).await?;
    send_chunked_camera(writer, entity_key(OID_CAMERA_MAP), &map_png).await
}

async fn send_chunked_camera<W: tokio::io::AsyncWrite + Unpin>(
    writer: &mut W,
    cam_key: u32,
    png_bytes: &[u8],
) -> Result<(), String> {
    let chunk_size = 16_384;
    if png_bytes.is_empty() {
        let mut w = ProtoWriter::new();
        w.fixed32(1, cam_key);
        w.bytes(2, &[]);
        w.bool_field(3, true);
        write_frame(writer, MSG_CAMERA_IMAGE_RESPONSE, &w.into_bytes())
            .await
            .map_err(|e| e.to_string())?;
        return Ok(());
    }
    let chunks: Vec<&[u8]> = png_bytes.chunks(chunk_size).collect();
    let last_idx = chunks.len() - 1;
    for (i, chunk) in chunks.into_iter().enumerate() {
        let mut w = ProtoWriter::new();
        w.fixed32(1, cam_key);
        w.bytes(2, chunk);
        w.bool_field(3, i == last_idx);
        write_frame(writer, MSG_CAMERA_IMAGE_RESPONSE, &w.into_bytes())
            .await
            .map_err(|e| e.to_string())?;
    }
    Ok(())
}

#[derive(Debug, Default)]
struct ServiceArgVal {
    bool_: bool,
    int_: i32,
    float_: f32,
    string_: String,
}

#[derive(Debug, Default)]
struct ExecuteServiceReq {
    key: u32,
    args: Vec<ServiceArgVal>,
    call_id: u32,
    return_response: bool,
}

fn decode_execute_service_req(payload: &[u8]) -> ExecuteServiceReq {
    let mut req = ExecuteServiceReq::default();
    let mut r = ProtoReader::new(payload);
    while let Ok(Some((field, val))) = r.next_field() {
        match (field, val) {
            (1, FieldValue::Fixed32(b)) => req.key = u32::from_le_bytes(b),
            (2, FieldValue::Bytes(raw)) => {
                let mut a = ServiceArgVal::default();
                let mut ar = ProtoReader::new(raw);
                while let Ok(Some((af, av))) = ar.next_field() {
                    match (af, av) {
                        (1, FieldValue::Varint(v)) => a.bool_ = v != 0,
                        (2, FieldValue::Varint(v)) => a.int_ = v as i32,
                        (3, FieldValue::Fixed32(b)) => a.float_ = f32::from_le_bytes(b),
                        (4, FieldValue::Bytes(b)) => {
                            a.string_ = String::from_utf8_lossy(b).into_owned()
                        }
                        (5, FieldValue::Varint(v)) => a.int_ = zigzag_decode_i32(v),
                        _ => {}
                    }
                }
                req.args.push(a);
            }
            (3, FieldValue::Varint(v)) => req.call_id = v as u32,
            (4, FieldValue::Varint(v)) => req.return_response = v != 0,
            _ => {}
        }
    }
    req
}

async fn execute_user_service(
    req: &ExecuteServiceReq,
    backend: &SharedBackend,
) -> (bool, String, Option<Value>) {
    if req.key == entity_key(SVC_GET_FULL_STATE) {
        let guard = backend.lock().await;
        let st = guard.get_state();
        let g = guard.garden();
        let ch = &g.charger_pose.charge_pos_0;
        let zones: Vec<Value> = g
            .zones
            .elements
            .iter()
            .enumerate()
            .map(|(i, el)| {
                let pts: Vec<[f64; 2]> = el.polygon().into_iter().map(|p| [round3(p[0]), round3(p[1])]).collect();
                json!({
                    "key": format!("element_{i}"),
                    "id": el.id,
                    "name": format!("Zone {}", el.id),
                    "area_m2": (el.area_m2() * 10.0).round() / 10.0,
                    "points": pts,
                })
            })
            .collect();
        let nogo: Vec<Value> = g
            .inner_boundary
            .elements
            .iter()
            .chain(g.manual_no_go_zones.elements.iter())
            .enumerate()
            .map(|(i, el)| {
                let pts: Vec<[f64; 2]> = el.polygon().into_iter().map(|p| [round3(p[0]), round3(p[1])]).collect();
                json!({
                    "key": format!("element_{i}"),
                    "id": el.id,
                    "belong_to": el.belong_to,
                    "points": pts,
                })
            })
            .collect();
        let walls: Vec<Value> = g
            .manual_virtual_walls
            .elements
            .iter()
            .enumerate()
            .map(|(i, el)| {
                let pts: Vec<[f64; 2]> = el.polygon().into_iter().map(|p| [round3(p[0]), round3(p[1])]).collect();
                json!({
                    "key": format!("element_{i}"),
                    "id": el.id,
                    "points": pts,
                })
            })
            .collect();
        let roads: Vec<Value> = g
            .connect_road
            .roads
            .iter()
            .enumerate()
            .map(|(i, rd)| {
                let pts: Vec<[f64; 2]> = rd.polyline().into_iter().map(|p| [round3(p[0]), round3(p[1])]).collect();
                json!({
                    "key": format!("connected_road{i}"),
                    "zone_a": rd.id_pair1,
                    "zone_b": rd.id_pair2,
                    "points": pts,
                })
            })
            .collect();
        let stripes: Vec<[[f64; 2]; 2]> = guard
            .active_plan()
            .map(|pl| {
                let step = (pl.stripes.len() / 240).max(1);
                pl.stripes
                    .iter()
                    .step_by(step)
                    .map(|s| [[round3(s[0][0]), round3(s[0][1])], [round3(s[1][0]), round3(s[1][1])]])
                    .collect()
            })
            .unwrap_or_default();
        let raw_trail = guard.completed_trail();
        let tstep = (raw_trail.len() / 250).max(1);
        let trail: Vec<[f64; 2]> = raw_trail
            .iter()
            .step_by(tstep)
            .map(|p| [round3(p[0]), round3(p[1])])
            .collect();
        let val = json!({
            "state": st,
            "gps_anchor": g.gps_anchor,
            "charger_pose": { "x": round3(ch.x), "y": round3(ch.y), "yaw": round3(ch.yaw) },
            "zones": zones,
            "nogo_zones": nogo,
            "virtual_walls": walls,
            "connect_roads": roads,
            "plan_stripes": stripes,
            "trail": trail,
            "schedules": g.task_schedule.subtasks,
            "quiet_hours": g.no_mower_period.extra,
            "localization": guard.localization_summary(),
        });
        return (true, String::new(), Some(val));
    }

    if req.key == entity_key(SVC_MOW_ZONE) {
        let zone_id = req.args.first().map(|a| a.int_ as i64).unwrap_or(0);
        let mut guard = backend.lock().await;
        let cmd = if zone_id <= 0 {
            MowerCommand::StartMowing
        } else {
            MowerCommand::MowZone { zone_id }
        };
        return match guard.send_command(cmd) {
            Ok(()) => (
                true,
                String::new(),
                Some(json!({ "ok": true, "mode": guard.get_state().mode })),
            ),
            Err(e) => (false, e.to_string(), None),
        };
    }

    if req.key == entity_key(SVC_MANUAL_DRIVE) {
        let linear = req.args.first().map(|a| a.float_ as f64).unwrap_or(0.0);
        let angular = req.args.get(1).map(|a| a.float_ as f64).unwrap_or(0.0);
        let blades = req.args.get(2).map(|a| a.bool_).unwrap_or(false);
        let mut guard = backend.lock().await;
        return match guard.send_command(MowerCommand::ManualDrive {
            linear,
            angular,
            blades,
        }) {
            Ok(()) => (true, String::new(), Some(json!({ "ok": true }))),
            Err(e) => (false, e.to_string(), None),
        };
    }

    if req.key == entity_key(SVC_SAVE_MAP_LAYER) {
        let layer = req
            .args
            .first()
            .map(|a| a.string_.trim().to_ascii_lowercase())
            .unwrap_or_default();
        let raw_json = req.args.get(1).map(|a| a.string_.as_str()).unwrap_or("");
        let mut guard = backend.lock().await;
        let res: Result<(), String> = match layer.as_str() {
            "zones" => serde_json::from_str::<ElementsFile>(raw_json)
                .map_err(|e| e.to_string())
                .and_then(|mut f| {
                    f.ensure_visual_hashes();
                    guard.garden_mut().zones = f;
                    guard.garden().save_zones().map_err(|e| e.to_string())
                }),
            "inner_boundary" => serde_json::from_str::<ElementsFile>(raw_json)
                .map_err(|e| e.to_string())
                .and_then(|mut f| {
                    f.ensure_visual_hashes();
                    guard.garden_mut().inner_boundary = f;
                    guard.garden().save_inner_boundary().map_err(|e| e.to_string())
                }),
            "no_go_zones" => serde_json::from_str::<ElementsFile>(raw_json)
                .map_err(|e| e.to_string())
                .and_then(|mut f| {
                    f.ensure_visual_hashes();
                    guard.garden_mut().manual_no_go_zones = f;
                    guard.garden().save_no_go_zones().map_err(|e| e.to_string())
                }),
            "virtual_walls" => serde_json::from_str::<ElementsFile>(raw_json)
                .map_err(|e| e.to_string())
                .and_then(|mut f| {
                    f.ensure_visual_hashes();
                    guard.garden_mut().manual_virtual_walls = f;
                    guard.garden().save_virtual_walls().map_err(|e| e.to_string())
                }),
            "connect_road" => serde_json::from_str::<ConnectRoadFile>(raw_json)
                .map_err(|e| e.to_string())
                .and_then(|f| {
                    guard.garden_mut().connect_road = f;
                    guard.garden().save_connect_road().map_err(|e| e.to_string())
                }),
            "charger_pose" => serde_json::from_str::<ChargerPoseFile>(raw_json)
                .map_err(|e| e.to_string())
                .and_then(|f| {
                    guard.garden_mut().charger_pose = f;
                    guard.garden().save_charger_pose().map_err(|e| e.to_string())
                }),
            other => Err(format!("unknown map layer: {other}")),
        };
        if res.is_ok() {
            guard.on_garden_mutated();
        }
        return match res {
            Ok(()) => (
                true,
                String::new(),
                Some(json!({ "ok": true, "layer": layer, "total_lawn_area_m2": guard.garden().total_lawn_area_m2() })),
            ),
            Err(e) => (false, e, None),
        };
    }

    if req.key == entity_key(SVC_SAVE_SCHEDULES) {
        let kind = req
            .args
            .first()
            .map(|a| a.string_.trim().to_ascii_lowercase())
            .unwrap_or_default();
        let raw_json = req.args.get(1).map(|a| a.string_.as_str()).unwrap_or("");
        let mut guard = backend.lock().await;
        let res: Result<(), String> = match kind.as_str() {
            "schedules" | "task_schedule" => serde_json::from_str::<TaskScheduleFile>(raw_json)
                .map_err(|e| e.to_string())
                .and_then(|f| {
                    guard.garden_mut().task_schedule = f;
                    guard.garden().save_schedules().map_err(|e| e.to_string())
                }),
            "quiet_hours" | "no_mower_period" => {
                serde_json::from_str::<NoMowerPeriodFile>(raw_json)
                    .map_err(|e| e.to_string())
                    .and_then(|f| {
                        guard.garden_mut().no_mower_period = f;
                        guard.garden().save_quiet_hours().map_err(|e| e.to_string())
                    })
            }
            other => Err(format!("unknown schedule kind: {other}")),
        };
        return match res {
            Ok(()) => (true, String::new(), Some(json!({ "ok": true, "kind": kind }))),
            Err(e) => (false, e, None),
        };
    }

    if req.key == entity_key(SVC_SET_GPS_ANCHOR) {
        let raw_json = req.args.first().map(|a| a.string_.as_str()).unwrap_or("");
        let anchor: GpsAnchor = match serde_json::from_str(raw_json) {
            Ok(a) => a,
            Err(e) => return (false, format!("invalid anchor JSON: {e}"), None),
        };
        if !anchor.is_valid() {
            return (false, "GPS anchor out of range".to_string(), None);
        }
        let mut guard = backend.lock().await;
        guard.garden_mut().gps_anchor = anchor;
        let save_res = guard.garden().save_gps_anchor();
        let st = guard.get_state();
        return match save_res {
            Ok(()) => (
                true,
                String::new(),
                Some(json!({
                    "ok": true,
                    "gps_anchor": anchor,
                    "gps_lat": st.gps_lat,
                    "gps_lon": st.gps_lon,
                })),
            ),
            Err(e) => (false, e.to_string(), None),
        };
    }

    if req.key == entity_key(SVC_PREVIEW_PLAN) {
        let zone_id = req
            .args
            .first()
            .map(|a| a.int_ as i64)
            .filter(|&id| id > 0);
        let spacing_cm = req
            .args
            .get(1)
            .map(|a| a.int_.clamp(8, 25))
            .unwrap_or(12);
        let angle_deg = req
            .args
            .get(2)
            .map(|a| (a.float_ as f64).clamp(-180.0, 180.0))
            .unwrap_or(90.0);
        let border_laps = req
            .args
            .get(3)
            .map(|a| a.int_.clamp(0, 8) as u8)
            .unwrap_or(2);
        let guard = backend.lock().await;
        let opts = PlanOptions {
            angle_deg,
            spacing_m: spacing_cm as f64 / 100.0,
            border_laps,
            speed_mps: guard.get_state().settings.mowing_speed_mps,
        };
        let plan = guard.compute_plan(zone_id, &opts);
        let step = (plan.stripes.len() / 240).max(1);
        let stripes: Vec<[[f64; 2]; 2]> = plan
            .stripes
            .iter()
            .step_by(step)
            .map(|s| [[round3(s[0][0]), round3(s[0][1])], [round3(s[1][0]), round3(s[1][1])]])
            .collect();
        return (
            true,
            String::new(),
            Some(json!({
                "ok": true,
                "stripe_count": plan.stripes.len(),
                "total_length_m": (plan.total_length_m * 10.0).round() / 10.0,
                "estimated_minutes": (plan.estimated_minutes * 10.0).round() / 10.0,
                "stripes": stripes,
            })),
        );
    }

    (false, format!("unknown service key 0x{:08x}", req.key), None)
}

fn round3(v: f64) -> f64 {
    (v * 1000.0).round() / 1000.0
}

fn decode_key_cmd(payload: &[u8]) -> (u32, u32) {
    let mut r = ProtoReader::new(payload);
    let mut key = 0u32;
    let mut dev = 0u32;
    while let Ok(Some((field, val))) = r.next_field() {
        match (field, val) {
            (1, FieldValue::Fixed32(b)) => key = u32::from_le_bytes(b),
            (2, FieldValue::Varint(v)) => dev = v as u32,
            _ => {}
        }
    }
    (key, dev)
}

fn decode_key_bool(payload: &[u8]) -> (u32, bool) {
    let mut r = ProtoReader::new(payload);
    let mut key = 0u32;
    let mut state = false;
    while let Ok(Some((field, val))) = r.next_field() {
        match (field, val) {
            (1, FieldValue::Fixed32(b)) => key = u32::from_le_bytes(b),
            (2, FieldValue::Varint(v)) => state = v != 0,
            _ => {}
        }
    }
    (key, state)
}

fn decode_key_float(payload: &[u8]) -> (u32, f32) {
    let mut r = ProtoReader::new(payload);
    let mut key = 0u32;
    let mut state = 0.0f32;
    while let Ok(Some((field, val))) = r.next_field() {
        match (field, val) {
            (1, FieldValue::Fixed32(b)) => key = u32::from_le_bytes(b),
            (2, FieldValue::Fixed32(b)) => state = f32::from_le_bytes(b),
            _ => {}
        }
    }
    (key, state)
}

fn decode_key_string(payload: &[u8]) -> (u32, String) {
    let mut r = ProtoReader::new(payload);
    let mut key = 0u32;
    let mut state = String::new();
    while let Ok(Some((field, val))) = r.next_field() {
        match (field, val) {
            (1, FieldValue::Fixed32(b)) => key = u32::from_le_bytes(b),
            (2, FieldValue::Bytes(b)) => state = String::from_utf8_lossy(b).into_owned(),
            _ => {}
        }
    }
    (key, state)
}

fn decode_camera_req(payload: &[u8]) -> (bool, bool) {
    let mut r = ProtoReader::new(payload);
    let mut single = false;
    let mut stream = false;
    while let Ok(Some((field, val))) = r.next_field() {
        match (field, val) {
            (1, FieldValue::Varint(v)) => single = v != 0,
            (2, FieldValue::Varint(v)) => stream = v != 0,
            _ => {}
        }
    }
    (single, stream)
}
