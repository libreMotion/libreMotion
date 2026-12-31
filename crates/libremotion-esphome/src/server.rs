use crate::entities::{
    entity_key, EntityCatalog, OID_BTN_DOCK, OID_BTN_PAUSE, OID_BTN_RESUME, OID_BTN_START,
    OID_BTN_STOP, OID_CAMERA_MAP, OID_NUM_ANGLE, OID_NUM_HEIGHT, OID_NUM_SPACING, OID_NUM_SPEED,
    OID_SEL_RAIN_TACTICS, OID_SEL_ZONE, OID_SW_AI_TRIAGE, OID_SW_ANIMAL, OID_SW_BLADES_ARMED,
    OID_SW_HEADLIGHTS, OID_SW_MAMMOTION_BLE, OID_SW_MAMMOTION_CLOUD, OID_SW_MAMMOTION_PAIRING,
    OID_SW_RAIN_PROT,
};
use crate::proto::{
    read_frame, write_frame, FieldValue, ProtoReader, ProtoWriter, MSG_BUTTON_COMMAND_REQUEST,
    MSG_CAMERA_IMAGE_REQUEST, MSG_CAMERA_IMAGE_RESPONSE, MSG_CONNECT_REQUEST, MSG_CONNECT_RESPONSE,
    MSG_DEVICE_CAPABILITIES_REQUEST, MSG_DEVICE_CAPABILITIES_RESPONSE, MSG_DEVICE_INFO_REQUEST,
    MSG_DEVICE_INFO_RESPONSE, MSG_DISCONNECT_REQUEST, MSG_DISCONNECT_RESPONSE,
    MSG_GET_TIME_REQUEST, MSG_GET_TIME_RESPONSE, MSG_HELLO_REQUEST, MSG_HELLO_RESPONSE,
    MSG_LIST_ENTITIES_DONE_RESPONSE, MSG_LIST_ENTITIES_REQUEST, MSG_NUMBER_COMMAND_REQUEST,
    MSG_PING_REQUEST, MSG_PING_RESPONSE, MSG_SELECT_COMMAND_REQUEST,
    MSG_SUBSCRIBE_HA_SERVICES_REQUEST, MSG_SUBSCRIBE_HA_STATES_REQUEST,
    MSG_SUBSCRIBE_LOGS_REQUEST, MSG_SUBSCRIBE_STATES_REQUEST, MSG_SWITCH_COMMAND_REQUEST,
};
use libremotion_hw::{HardwareBackend, MowerCommand, ParamUpdate, RainTactics};
use libremotion_map::{render_map_png, RenderOptions, RobotMarker};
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
            friendly_name: "LibreMotion".to_string(),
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
                        w.uint32(2, 10); // api_version_minor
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
                        w.string(12, "LibreMotion");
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
                            let st = {
                                let mut guard = backend.lock().await;
                                let _ = guard.send_command(c);
                                guard.get_state()
                            };
                            if subscribed {
                                for (msg_type, payload) in EntityCatalog::state_frames(&st) {
                                    write_frame(&mut writer, msg_type, &payload)
                                        .await
                                        .map_err(|e| e.to_string())?;
                                }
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
                            } else if key == entity_key(OID_SW_BLADES_ARMED) {
                                Some(ParamUpdate::BladesArmed(val))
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
                                for (msg_type, payload) in EntityCatalog::state_frames(&st) {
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
                                for (msg_type, payload) in EntityCatalog::state_frames(&st) {
                                    write_frame(&mut writer, msg_type, &payload)
                                        .await
                                        .map_err(|e| e.to_string())?;
                                }
                            }
                        }
                    }
                    MSG_CAMERA_IMAGE_REQUEST => {
                        let (single, stream_flag) = decode_camera_req(&frame.payload);
                        streaming_camera = stream_flag;
                        if single || stream_flag {
                            send_camera_frame(&mut writer, &backend).await?;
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
                    send_camera_frame(&mut writer, &backend).await?;
                }
            }
        }
    }
}

async fn send_camera_frame<W: tokio::io::AsyncWrite + Unpin>(
    writer: &mut W,
    backend: &SharedBackend,
) -> Result<(), String> {
    let png_bytes = {
        let guard = backend.lock().await;
        let st = guard.get_state();
        let robot = RobotMarker {
            x: st.pose.x,
            y: st.pose.y,
            yaw_rad: st.pose.yaw,
            blades_on: st.blade_rpm > 100.0,
        };
        render_map_png(
            guard.garden(),
            guard.active_plan(),
            guard.completed_trail(),
            Some(robot),
            &RenderOptions::default(),
        )
    };
    let cam_key = entity_key(OID_CAMERA_MAP);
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
