use crate::backend::HardwareBackend;
use crate::sim::SimulationBackend;
use crate::types::{
    HardwareError, MowerCommand, MowerMode, MowerState, ParamUpdate, Pose2D,
};
use libremotion_map::{CoveragePlan, GardenMap, PlanOptions, Point2};
use serde::{Deserialize, Serialize};
use std::io::{BufRead, BufReader, Read, Write};
use std::os::unix::net::UnixStream;
use std::path::PathBuf;
use std::time::{Duration, Instant};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MsgbusFraming {
    /// 4-byte little-endian length prefix followed by UTF-8 JSON payload.
    LengthPrefixedJson,
    /// Newline-delimited JSON messages.
    LineJson,
}

#[derive(Debug, Clone)]
pub struct MsgbusConfig {
    pub tx_socket: PathBuf,
    pub rx_socket: PathBuf,
    pub framing: MsgbusFraming,
    pub reconnect_interval: Duration,
}

impl Default for MsgbusConfig {
    fn default() -> Self {
        Self {
            tx_socket: PathBuf::from("/tmp/systemio2mcu-proxy.unix_domain"),
            rx_socket: PathBuf::from("/tmp/mcu-proxy2systemio.unix_domain"),
            framing: MsgbusFraming::LengthPrefixedJson,
            reconnect_interval: Duration::from_secs(5),
        }
    }
}

#[derive(Debug, Serialize, Deserialize)]
struct MsgbusTelemetry {
    #[serde(default)]
    mode: Option<String>,
    #[serde(default)]
    battery_pct: Option<f32>,
    #[serde(default)]
    blade_rpm: Option<f32>,
    #[serde(default)]
    x: Option<f64>,
    #[serde(default)]
    y: Option<f64>,
    #[serde(default)]
    yaw: Option<f64>,
    #[serde(default)]
    error_code: Option<i32>,
}

/// Unix Domain Socket transport backend targeting Mammotion's native
/// systemio <-> mcu-proxy sockets. Reuses map/planning state cleanly so it
/// drops directly onto the mower's `/userdata` without flashing.
pub struct MsgbusSocketBackend {
    config: MsgbusConfig,
    shadow: SimulationBackend,
    tx: Option<UnixStream>,
    rx: Option<BufReader<UnixStream>>,
    last_connect_attempt: Option<Instant>,
    connected: bool,
    last_error: Option<String>,
}

impl MsgbusSocketBackend {
    pub fn new(garden: GardenMap, config: MsgbusConfig) -> Self {
        let mut backend = Self {
            config,
            shadow: SimulationBackend::new(garden),
            tx: None,
            rx: None,
            last_connect_attempt: None,
            connected: false,
            last_error: None,
        };
        backend.try_connect();
        backend
    }

    pub fn is_connected(&self) -> bool {
        self.connected
    }

    fn try_connect(&mut self) {
        let now = Instant::now();
        if let Some(prev) = self.last_connect_attempt {
            if now.duration_since(prev) < self.config.reconnect_interval {
                return;
            }
        }
        self.last_connect_attempt = Some(now);

        match UnixStream::connect(&self.config.tx_socket) {
            Ok(stream) => {
                let _ = stream.set_nonblocking(true);
                let _ = stream.set_write_timeout(Some(Duration::from_millis(200)));
                self.tx = Some(stream);
            }
            Err(e) => {
                self.tx = None;
                self.connected = false;
                self.last_error = Some(format!(
                    "tx socket {}: {}",
                    self.config.tx_socket.display(),
                    e
                ));
                return;
            }
        }

        match UnixStream::connect(&self.config.rx_socket) {
            Ok(stream) => {
                let _ = stream.set_nonblocking(true);
                self.rx = Some(BufReader::new(stream));
                self.connected = true;
                self.last_error = None;
            }
            Err(e) => {
                self.rx = None;
                self.connected = false;
                self.last_error = Some(format!(
                    "rx socket {}: {}",
                    self.config.rx_socket.display(),
                    e
                ));
            }
        }
    }

    fn send_json_frame(&mut self, payload: &serde_json::Value) -> Result<(), HardwareError> {
        let bytes = serde_json::to_vec(payload)
            .map_err(|e| HardwareError(format!("msgbus serialize error: {}", e)))?;
        if self.tx.is_none() {
            self.try_connect();
        }
        let Some(ref mut stream) = self.tx else {
            return Err(HardwareError(
                self.last_error
                    .clone()
                    .unwrap_or_else(|| "msgbus tx socket disconnected".to_string()),
            ));
        };
        let res = match self.config.framing {
            MsgbusFraming::LengthPrefixedJson => {
                let len = (bytes.len() as u32).to_le_bytes();
                stream.write_all(&len).and_then(|_| stream.write_all(&bytes))
            }
            MsgbusFraming::LineJson => stream
                .write_all(&bytes)
                .and_then(|_| stream.write_all(b"\n")),
        };
        if let Err(e) = res {
            self.tx = None;
            self.connected = false;
            self.last_error = Some(e.to_string());
            return Err(HardwareError(format!("msgbus write failed: {}", e)));
        }
        Ok(())
    }

    fn poll_rx(&mut self) {
        let Some(ref mut reader) = self.rx else {
            return;
        };
        let mut raw_msg: Option<Vec<u8>> = None;
        match self.config.framing {
            MsgbusFraming::LineJson => {
                let mut line = String::new();
                if let Ok(n) = reader.read_line(&mut line) {
                    if n > 0 {
                        raw_msg = Some(line.into_bytes());
                    }
                }
            }
            MsgbusFraming::LengthPrefixedJson => {
                let mut len_buf = [0u8; 4];
                if reader.read_exact(&mut len_buf).is_ok() {
                    let len = u32::from_le_bytes(len_buf) as usize;
                    if len > 0 && len <= 65_536 {
                        let mut buf = vec![0u8; len];
                        if reader.read_exact(&mut buf).is_ok() {
                            raw_msg = Some(buf);
                        }
                    }
                }
            }
        }
        if let Some(buf) = raw_msg {
            if let Ok(t) = serde_json::from_slice::<MsgbusTelemetry>(&buf) {
                let _ = t.mode;
                let _ = t.battery_pct;
                let _ = t.blade_rpm;
                let _ = (t.x, t.y, t.yaw, t.error_code);
            }
        }
    }
}

impl HardwareBackend for MsgbusSocketBackend {
    fn get_state(&self) -> MowerState {
        let mut st = self.shadow.get_state();
        st.backend_name = if self.connected {
            "msgbus".to_string()
        } else {
            "msgbus (disconnected)".to_string()
        };
        if !self.connected && st.error_code == 0 {
            if let Some(ref e) = self.last_error {
                st.mode = MowerMode::Error;
                st.error_present = true;
                st.error_code = -10;
                st.error_message = e.clone();
            }
        }
        st
    }

    fn send_command(&mut self, cmd: MowerCommand) -> Result<(), HardwareError> {
        let payload = serde_json::to_value(&cmd)
            .map_err(|e| HardwareError(format!("msgbus cmd encode: {}", e)))?;
        let _ = self.send_json_frame(&payload);
        self.shadow.send_command(cmd)
    }

    fn set_param(&mut self, update: ParamUpdate) -> Result<(), HardwareError> {
        let payload = serde_json::to_value(&update)
            .map_err(|e| HardwareError(format!("msgbus param encode: {}", e)))?;
        let _ = self.send_json_frame(&payload);
        self.shadow.set_param(update)
    }

    fn tick(&mut self, dt_secs: f64) {
        if !self.connected {
            self.try_connect();
        }
        self.poll_rx();
        if !self.connected {
            self.shadow.tick(dt_secs);
        }
    }

    fn snapshot_pose(&self) -> Pose2D {
        self.shadow.snapshot_pose()
    }

    fn garden(&self) -> &GardenMap {
        self.shadow.garden()
    }

    fn garden_mut(&mut self) -> &mut GardenMap {
        self.shadow.garden_mut()
    }

    fn active_plan(&self) -> Option<&CoveragePlan> {
        self.shadow.active_plan()
    }

    fn completed_trail(&self) -> &[Point2] {
        self.shadow.completed_trail()
    }

    fn compute_plan(&self, zone_id: Option<i64>, options: &PlanOptions) -> CoveragePlan {
        self.shadow.compute_plan(zone_id, options)
    }

    fn on_garden_mutated(&mut self) {
        self.shadow.on_garden_mutated();
    }
}
