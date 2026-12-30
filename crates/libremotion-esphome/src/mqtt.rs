use crate::server::SharedBackend;
use libremotion_hw::{MowerCommand, MowerMode};
use serde_json::json;
use std::time::Duration;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;

#[derive(Debug, Clone)]
pub struct MqttConfig {
    pub host: String,
    pub port: u16,
    pub username: Option<String>,
    pub password: Option<String>,
    pub node_name: String,
}

impl MqttConfig {
    /// Parse `mqtt://[user:pass@]host[:port]`.
    pub fn parse_url(url: &str, node_name: &str) -> Result<Self, String> {
        let rest = url
            .strip_prefix("mqtt://")
            .ok_or_else(|| "mqtt url must start with mqtt://".to_string())?;
        let rest = rest.split('/').next().unwrap_or(rest);
        let (creds, hostport) = match rest.rsplit_once('@') {
            Some((c, hp)) => (Some(c), hp),
            None => (None, rest),
        };
        let (username, password) = match creds {
            Some(c) => match c.split_once(':') {
                Some((u, p)) => (Some(u.to_string()), Some(p.to_string())),
                None => (Some(c.to_string()), None),
            },
            None => (None, None),
        };
        let (host, port) = match hostport.rsplit_once(':') {
            Some((h, p)) => (
                h.to_string(),
                p.parse::<u16>()
                    .map_err(|_| format!("invalid mqtt port: {}", p))?,
            ),
            None => (hostport.to_string(), 1883),
        };
        if host.is_empty() {
            return Err("empty mqtt host".to_string());
        }
        Ok(Self {
            host,
            port,
            username,
            password,
            node_name: node_name.to_string(),
        })
    }
}

/// Optional lightweight MQTT 3.1.1 client publishing Home Assistant native
/// `lawn_mower` discovery and handling start/pause/dock commands.
pub async fn run_mqtt_bridge(config: MqttConfig, backend: SharedBackend) {
    loop {
        if let Err(e) = mqtt_session(&config, &backend).await {
            eprintln!("mqtt bridge disconnected ({}:{}): {}", config.host, config.port, e);
        }
        tokio::time::sleep(Duration::from_secs(5)).await;
    }
}

async fn mqtt_session(cfg: &MqttConfig, backend: &SharedBackend) -> Result<(), String> {
    let mut stream = TcpStream::connect((cfg.host.as_str(), cfg.port))
        .await
        .map_err(|e| e.to_string())?;
    let client_id = format!("libremotion-{}", cfg.node_name);
    let connect_pkt = build_connect(
        &client_id,
        cfg.username.as_deref(),
        cfg.password.as_deref(),
    );
    stream
        .write_all(&connect_pkt)
        .await
        .map_err(|e| e.to_string())?;
    let mut connack = [0u8; 4];
    stream
        .read_exact(&mut connack)
        .await
        .map_err(|e| e.to_string())?;
    if connack[0] != 0x20 || connack[3] != 0x00 {
        return Err(format!("CONNACK rejected: {:?}", connack));
    }

    let base = format!("libremotion/{}", cfg.node_name);
    let cmd_topic = format!("{}/command", base);
    let state_topic = format!("{}/state", base);
    let disc_topic = format!("homeassistant/lawn_mower/{}/config", cfg.node_name);

    let disc_payload = json!({
        "name": "LibreMotion",
        "unique_id": format!("{}_lawn_mower", cfg.node_name),
        "activity_state_topic": state_topic,
        "activity_value_template": "{{ value_json.activity }}",
        "command_topic": cmd_topic,
        "start_mowing_command_topic": cmd_topic,
        "pause_command_topic": cmd_topic,
        "dock_command_topic": cmd_topic,
        "payload_start_mowing": "start_mowing",
        "payload_pause": "pause",
        "payload_dock": "dock",
        "device": {
            "identifiers": [cfg.node_name],
            "name": "LibreMotion",
            "manufacturer": "LibreMotion",
            "model": "YUKA mini 2"
        }
    });
    stream
        .write_all(&build_publish(&disc_topic, disc_payload.to_string().as_bytes(), true))
        .await
        .map_err(|e| e.to_string())?;
    stream
        .write_all(&build_subscribe(1, &cmd_topic))
        .await
        .map_err(|e| e.to_string())?;

    let mut pub_tick = tokio::time::interval(Duration::from_secs(2));
    let mut ping_tick = tokio::time::interval(Duration::from_secs(30));
    let mut buf = vec![0u8; 2048];

    loop {
        tokio::select! {
            _ = pub_tick.tick() => {
                let st = backend.lock().await.get_state();
                let activity = match st.mode {
                    MowerMode::Docked => "docked",
                    MowerMode::Mowing => "mowing",
                    MowerMode::Paused => "paused",
                    MowerMode::Returning => "returning",
                    MowerMode::Error => "error",
                };
                let body = json!({
                    "activity": activity,
                    "battery": st.battery_pct,
                    "blade_rpm": st.blade_rpm,
                    "progress": st.progress_pct,
                    "x": st.pose.x,
                    "y": st.pose.y,
                    "yaw_deg": st.pose.yaw_deg()
                });
                stream
                    .write_all(&build_publish(&state_topic, body.to_string().as_bytes(), false))
                    .await
                    .map_err(|e| e.to_string())?;
            }
            _ = ping_tick.tick() => {
                stream.write_all(&[0xC0, 0x00]).await.map_err(|e| e.to_string())?;
            }
            read_res = stream.read(&mut buf) => {
                let n = read_res.map_err(|e| e.to_string())?;
                if n == 0 {
                    return Err("EOF".to_string());
                }
                if buf[0] & 0xF0 == 0x30 {
                    if let Some((_topic, payload)) = parse_publish(&buf[..n]) {
                        let text = String::from_utf8_lossy(payload).trim().to_ascii_lowercase();
                        let cmd = match text.as_str() {
                            "start_mowing" | "start" => Some(MowerCommand::StartMowing),
                            "pause" => Some(MowerCommand::Pause),
                            "stop" => Some(MowerCommand::Stop),
                            "dock" | "return_to_dock" => Some(MowerCommand::ReturnToDock),
                            _ => None,
                        };
                        if let Some(c) = cmd {
                            let _ = backend.lock().await.send_command(c);
                        }
                    }
                }
            }
        }
    }
}

fn push_mqtt_str(s: &str, out: &mut Vec<u8>) {
    out.extend_from_slice(&(s.len() as u16).to_be_bytes());
    out.extend_from_slice(s.as_bytes());
}

fn encode_rem_len(mut len: usize, out: &mut Vec<u8>) {
    loop {
        let mut b = (len % 128) as u8;
        len /= 128;
        if len > 0 {
            b |= 0x80;
        }
        out.push(b);
        if len == 0 {
            break;
        }
    }
}

fn build_connect(client_id: &str, user: Option<&str>, pass: Option<&str>) -> Vec<u8> {
    let mut flags = 0x02u8; // clean session
    if user.is_some() {
        flags |= 0x80;
    }
    if pass.is_some() {
        flags |= 0x40;
    }
    let mut body = Vec::new();
    push_mqtt_str("MQTT", &mut body);
    body.push(4); // protocol level 3.1.1
    body.push(flags);
    body.extend_from_slice(&60u16.to_be_bytes()); // keepalive
    push_mqtt_str(client_id, &mut body);
    if let Some(u) = user {
        push_mqtt_str(u, &mut body);
    }
    if let Some(p) = pass {
        push_mqtt_str(p, &mut body);
    }
    let mut pkt = vec![0x10];
    encode_rem_len(body.len(), &mut pkt);
    pkt.extend_from_slice(&body);
    pkt
}

fn build_subscribe(packet_id: u16, topic: &str) -> Vec<u8> {
    let mut body = Vec::new();
    body.extend_from_slice(&packet_id.to_be_bytes());
    push_mqtt_str(topic, &mut body);
    body.push(0); // QoS 0
    let mut pkt = vec![0x82];
    encode_rem_len(body.len(), &mut pkt);
    pkt.extend_from_slice(&body);
    pkt
}

fn build_publish(topic: &str, payload: &[u8], retain: bool) -> Vec<u8> {
    let mut body = Vec::with_capacity(topic.len() + payload.len() + 2);
    push_mqtt_str(topic, &mut body);
    body.extend_from_slice(payload);
    let mut pkt = vec![if retain { 0x31 } else { 0x30 }];
    encode_rem_len(body.len(), &mut pkt);
    pkt.extend_from_slice(&body);
    pkt
}

fn parse_publish(pkt: &[u8]) -> Option<(&str, &[u8])> {
    if pkt.len() < 4 {
        return None;
    }
    let mut idx = 1usize;
    let mut rem_len = 0usize;
    let mut mult = 1usize;
    loop {
        let b = *pkt.get(idx)?;
        idx += 1;
        rem_len += ((b & 0x7f) as usize) * mult;
        if b & 0x80 == 0 {
            break;
        }
        mult *= 128;
    }
    let body = pkt.get(idx..idx + rem_len)?;
    if body.len() < 2 {
        return None;
    }
    let tlen = u16::from_be_bytes([body[0], body[1]]) as usize;
    let topic = std::str::from_utf8(body.get(2..2 + tlen)?).ok()?;
    let payload_start = 2 + tlen;
    let qos = (pkt[0] >> 1) & 0x03;
    let payload_start = if qos > 0 {
        payload_start + 2
    } else {
        payload_start
    };
    let payload = body.get(payload_start..)?;
    Some((topic, payload))
}
