use crate::crypto::hmac_sha256_hex_lower;
use crate::tls::VerifiedTlsStream;
use libremotion_esphome::CompatBridgeHook;
use serde::{Deserialize, Serialize};
use serde_json::Value;
use std::fmt;
use std::fs;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::sync::Mutex;
use std::time::{SystemTime, UNIX_EPOCH};
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::sync::Notify;

pub const DEFAULT_CREDS_PATH: &str = "/usr/config/systemio/devname";
pub const FALLBACK_CREDS_PATH: &str = "/userdata/devname";
pub const DEFAULT_MQTT_CONFIG_PATH: &str = "/usr/config/miot_mqtt_config.json";
pub const FALLBACK_MQTT_CONFIG_PATH: &str = "/userdata/miot_mqtt_config.json";
pub const DEFAULT_SOC_UID_PATH: &str = "/userdata/libremotion-mcu-uid";
pub const DEFAULT_BLE_RSA_KEY_PATH: &str = "/userdata/firmware/ble_rsa_key.pem";
pub const DEFAULT_STATE_FILE: &str = "/userdata/libremotion-compat.json";
pub const DEFAULT_MIOT_HOST: &str = "mqtt-eu.mammotion.com";
pub const DEFAULT_MIOT_PORT: u16 = 3083;
pub const DEFAULT_BOOTSTRAP_HOST: &str = "iot-auth.mammotion.com";
pub const DEFAULT_PAIRING_WINDOW_SEC: u64 = 600;

/// Only a 24-hex STM32H5 `DEV_INFO_CHIP_UID` is accepted as MIOT MQTT `cpuId`.
/// Passing the Horizon X5 `/sys/class/socinfo/soc_uid` (`0x3281...`) triggers `CONNACK rc=5`.
pub fn sanitize_mcu_chip_uid(raw: &str) -> String {
    let trimmed = raw.trim();
    if trimmed.len() == 24 && trimmed.bytes().all(|b| b.is_ascii_hexdigit()) {
        trimmed.to_ascii_lowercase()
    } else {
        String::new()
    }
}

#[derive(Clone)]
pub struct MammotionDeviceCreds {
    pub product_key: String,
    pub product_secret: String,
    pub device_name: String,
    pub device_secret: String,
    pub broker_host: String,
    pub broker_port: u16,
    pub soc_uid: String,
    pub soc_uid_path: PathBuf,
    pub ble_rsa_key_path: PathBuf,
    pub has_mqtt_config_file: bool,
}

impl fmt::Debug for MammotionDeviceCreds {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("MammotionDeviceCreds")
            .field("product_key", &self.product_key)
            .field("product_secret", &"<redacted>")
            .field("device_name", &self.device_name)
            .field("device_secret", &"<redacted>")
            .field("broker_host", &self.broker_host)
            .field("broker_port", &self.broker_port)
            .field("soc_uid", &if self.soc_uid.is_empty() { "" } else { "<redacted>" })
            .field("ble_rsa_key_path", &self.ble_rsa_key_path)
            .finish()
    }
}

#[derive(Clone)]
pub struct MiotMqttAuth {
    pub client_id: String,
    pub username: String,
    pub password: String,
}

impl fmt::Debug for MiotMqttAuth {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("MiotMqttAuth")
            .field("client_id", &self.client_id)
            .field("username", &"<redacted-cpuId>")
            .field("password", &"<redacted>")
            .finish()
    }
}

impl MammotionDeviceCreds {
    pub fn load(
        creds_path: &Path,
        mqtt_cfg_path: &Path,
        soc_uid_path: &Path,
    ) -> Result<Self, String> {
        Self::load_with_key(
            creds_path,
            mqtt_cfg_path,
            soc_uid_path,
            Path::new(DEFAULT_BLE_RSA_KEY_PATH),
        )
    }

    pub fn load_with_key(
        creds_path: &Path,
        mqtt_cfg_path: &Path,
        soc_uid_path: &Path,
        ble_rsa_key_path: &Path,
    ) -> Result<Self, String> {
        let raw = fs::read_to_string(creds_path)
            .or_else(|_| fs::read_to_string(FALLBACK_CREDS_PATH))
            .map_err(|e| format!("failed to read {}: {}", creds_path.display(), e))?;
        let mut dev_name = String::new();
        let mut dev_secret = String::new();
        let mut product_key = String::new();
        let mut product_secret = String::new();

        for line in raw.lines() {
            let trimmed = line.trim();
            if trimmed.is_empty() || trimmed.starts_with('#') {
                continue;
            }
            if let Some((k, v)) = trimmed.split_once('=') {
                let val = v.trim();
                match k.trim() {
                    "dev_name" | "device_name" => dev_name = val.to_string(),
                    "dev_secret" | "device_secret" => dev_secret = val.to_string(),
                    "product_key" => product_key = val.to_string(),
                    "product_secret" => product_secret = val.to_string(),
                    _ => {}
                }
            }
        }

        if dev_name.is_empty() || dev_secret.is_empty() || product_key.is_empty() {
            return Err("incomplete device identity (dev_name/dev_secret/product_key required)".to_string());
        }

        let cfg_res = load_mqtt_endpoint(mqtt_cfg_path)
            .or_else(|_| load_mqtt_endpoint(Path::new(FALLBACK_MQTT_CONFIG_PATH)));
        let has_mqtt_config_file = cfg_res.is_ok();
        let (broker_host, broker_port) =
            cfg_res.unwrap_or_else(|_| (DEFAULT_MIOT_HOST.to_string(), DEFAULT_MIOT_PORT));

        let soc_uid = fs::read_to_string(soc_uid_path)
            .map(|s| sanitize_mcu_chip_uid(&s))
            .unwrap_or_default();

        Ok(Self {
            product_key,
            product_secret,
            device_name: dev_name,
            device_secret: dev_secret,
            broker_host,
            broker_port,
            soc_uid,
            soc_uid_path: soc_uid_path.to_path_buf(),
            ble_rsa_key_path: ble_rsa_key_path.to_path_buf(),
            has_mqtt_config_file,
        })
    }

    pub fn refresh_soc_uid(&mut self) {
        if let Ok(raw) = fs::read_to_string(&self.soc_uid_path) {
            let clean = sanitize_mcu_chip_uid(&raw);
            if !clean.is_empty() {
                self.soc_uid = clean;
            }
        }
    }

    /// Build exact MIOT MQTT 3.1.1 CONNECT credentials matching `miot_cfg.c::set_mqtt_config`.
    /// Note the asymmetric ordering: client_id uses `product_key&dev_name`,
    /// whereas username uses `dev_name&product_key;timestamp=<sec>[;cpuId=<24-hex-mcu-uid>]`.
    pub fn build_miot_mqtt_auth(&self, timestamp_sec: u64) -> MiotMqttAuth {
        let client_id = format!("{}&{}", self.product_key, self.device_name);
        let clean_uid = sanitize_mcu_chip_uid(&self.soc_uid);
        let username = if clean_uid.is_empty() {
            format!("{}&{};timestamp={}", self.device_name, self.product_key, timestamp_sec)
        } else {
            format!(
                "{}&{};timestamp={};cpuId={}",
                self.device_name, self.product_key, timestamp_sec, clean_uid
            )
        };
        let mut string_to_sign = String::with_capacity(client_id.len() + username.len());
        string_to_sign.push_str(&client_id);
        string_to_sign.push_str(&username);
        let password = hmac_sha256_hex_lower(self.device_secret.as_bytes(), string_to_sign.as_bytes());
        MiotMqttAuth {
            client_id,
            username,
            password,
        }
    }
}

/// HTTPS broker bootstrap fallback (`POST https://iot-auth.mammotion.com/v1/auth/bootstrap`).
/// Used only when `miot_mqtt_config.json` is absent or repeated broker connections fail.
pub async fn bootstrap_miot_endpoint_https(
    product_key: &str,
    device_name: &str,
) -> Result<(String, u16), String> {
    let mut stream = VerifiedTlsStream::connect(DEFAULT_BOOTSTRAP_HOST, 443, None)
        .await
        .map_err(|e| format!("bootstrap TLS connect: {}", e))?;
    let body = serde_json::json!({
        "productKey": product_key,
        "deviceName": device_name,
    })
    .to_string();
    let req = format!(
        "POST /v1/auth/bootstrap HTTP/1.1\r\n\
         Host: {}\r\n\
         Content-Type: application/json\r\n\
         Content-Length: {}\r\n\
         Connection: close\r\n\r\n{}",
        DEFAULT_BOOTSTRAP_HOST,
        body.len(),
        body
    );
    stream
        .write_all(req.as_bytes())
        .await
        .map_err(|e| format!("bootstrap write: {}", e))?;
    stream.flush().await.map_err(|e| e.to_string())?;

    let mut resp = Vec::new();
    let mut tmp = [0u8; 2048];
    loop {
        match tokio::time::timeout(std::time::Duration::from_secs(10), stream.read(&mut tmp)).await {
            Ok(Ok(0)) => break,
            Ok(Ok(n)) => {
                resp.extend_from_slice(&tmp[..n]);
                if resp.len() > 65_536 {
                    break;
                }
            }
            Ok(Err(e)) => return Err(format!("bootstrap read: {}", e)),
            Err(_) => return Err("bootstrap read timeout".to_string()),
        }
    }

    let text = String::from_utf8_lossy(&resp);
    let (_hdr, json_body) = text
        .split_once("\r\n\r\n")
        .ok_or_else(|| "invalid bootstrap HTTP response".to_string())?;
    let val: Value = serde_json::from_str(json_body.trim())
        .map_err(|e| format!("bootstrap JSON parse: {}", e))?;
    let entry = val
        .get("data")
        .or_else(|| val.get("miot_mqtt_config").and_then(|v| v.as_array()).and_then(|a| a.first()))
        .unwrap_or(&val);
    let host = entry
        .get("miot_url")
        .or_else(|| entry.get("host"))
        .and_then(Value::as_str)
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .ok_or_else(|| "bootstrap response missing broker host".to_string())?
        .to_string();
    let port = match entry.get("miot_port").or_else(|| entry.get("port")) {
        Some(Value::Number(n)) => n.as_u64().unwrap_or(DEFAULT_MIOT_PORT as u64) as u16,
        Some(Value::String(s)) => s.trim().parse::<u16>().unwrap_or(DEFAULT_MIOT_PORT),
        _ => DEFAULT_MIOT_PORT,
    };
    let port = if port == 0 { DEFAULT_MIOT_PORT } else { port };
    let cache = serde_json::json!({
        "miot_mqtt_config": [{
            "miot_url": host,
            "miot_port": port,
        }]
    });
    let _ = write_json_private(Path::new(FALLBACK_MQTT_CONFIG_PATH), &cache);
    Ok((host, port))
}

fn load_mqtt_endpoint(path: &Path) -> Result<(String, u16), String> {
    let text = fs::read_to_string(path).map_err(|e| e.to_string())?;
    let val: Value = serde_json::from_str(&text).map_err(|e| e.to_string())?;
    let entry = val
        .get("miot_mqtt_config")
        .and_then(|v| v.as_array())
        .and_then(|a| a.first())
        .unwrap_or(&val);

    let host = entry
        .get("miot_url")
        .and_then(|v| v.as_str())
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .unwrap_or(DEFAULT_MIOT_HOST)
        .to_string();

    let port = match entry.get("miot_port") {
        Some(Value::Number(n)) => n.as_u64().unwrap_or(DEFAULT_MIOT_PORT as u64) as u16,
        Some(Value::String(s)) => s.trim().parse::<u16>().unwrap_or(DEFAULT_MIOT_PORT),
        _ => DEFAULT_MIOT_PORT,
    };

    Ok((host, if port == 0 { DEFAULT_MIOT_PORT } else { port }))
}

#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct MammotionCompatStatus {
    pub configured: bool,
    pub creds_loaded: bool,
    pub cloud_enabled: bool,
    pub ble_enabled: bool,
    pub cloud_connected: bool,
    pub ble_advertising: bool,
    pub ble_connected: bool,
    #[serde(default)]
    pub ble_pairing_open: bool,
    #[serde(default)]
    pub ble_pairing_remaining_sec: u64,
    pub device_name: String,
    pub product_key: String,
    pub broker_host: String,
    pub broker_port: u16,
    pub rx_messages: u64,
    pub tx_messages: u64,
    pub blocked_backdoor_attempts: u64,
    pub last_event: String,
}

#[derive(Debug, Serialize, Deserialize)]
struct PersistedToggles {
    cloud_enabled: bool,
    ble_enabled: bool,
}

struct InnerState {
    status: MammotionCompatStatus,
    pairing_deadline_unix: u64,
}

pub struct MammotionCompatController {
    inner: Mutex<InnerState>,
    state_file: PathBuf,
    cloud_notify: Notify,
    ble_notify: Notify,
}

impl MammotionCompatController {
    pub fn new(
        state_file: PathBuf,
        creds: Option<&MammotionDeviceCreds>,
        default_cloud_enabled: bool,
        default_ble_enabled: bool,
    ) -> Self {
        let (cloud_enabled, ble_enabled) = match read_persisted_toggles(&state_file) {
            Some(p) => (p.cloud_enabled, p.ble_enabled),
            None => {
                let initial = PersistedToggles {
                    cloud_enabled: default_cloud_enabled,
                    ble_enabled: default_ble_enabled,
                };
                let _ = write_persisted_toggles(&state_file, &initial);
                (initial.cloud_enabled, initial.ble_enabled)
            }
        };

        let status = MammotionCompatStatus {
            configured: true,
            creds_loaded: creds.is_some(),
            cloud_enabled,
            ble_enabled,
            cloud_connected: false,
            ble_advertising: false,
            ble_connected: false,
            ble_pairing_open: false,
            ble_pairing_remaining_sec: 0,
            device_name: creds
                .map(|c| c.device_name.clone())
                .unwrap_or_else(|| "LibreMotion".to_string()),
            product_key: creds.map(|c| c.product_key.clone()).unwrap_or_default(),
            broker_host: creds
                .map(|c| c.broker_host.clone())
                .unwrap_or_else(|| DEFAULT_MIOT_HOST.to_string()),
            broker_port: creds.map(|c| c.broker_port).unwrap_or(DEFAULT_MIOT_PORT),
            rx_messages: 0,
            tx_messages: 0,
            blocked_backdoor_attempts: 0,
            last_event: if creds.is_some() {
                "initialized".to_string()
            } else {
                "device credentials missing".to_string()
            },
        };

        Self {
            inner: Mutex::new(InnerState {
                status,
                pairing_deadline_unix: 0,
            }),
            state_file,
            cloud_notify: Notify::new(),
            ble_notify: Notify::new(),
        }
    }

    pub fn snapshot(&self) -> MammotionCompatStatus {
        let now = unix_timestamp_sec();
        let mut guard = self.inner.lock().unwrap();
        let rem = guard.pairing_deadline_unix.saturating_sub(now);
        guard.status.ble_pairing_open = rem > 0;
        guard.status.ble_pairing_remaining_sec = rem;
        guard.status.clone()
    }

    pub fn set_pairing_window(&self, open: bool, duration_sec: u64) {
        let now = unix_timestamp_sec();
        let mut guard = self.inner.lock().unwrap();
        if open {
            let secs = if duration_sec == 0 {
                DEFAULT_PAIRING_WINDOW_SEC
            } else {
                duration_sec
            };
            guard.pairing_deadline_unix = now.saturating_add(secs);
            guard.status.ble_pairing_open = true;
            guard.status.ble_pairing_remaining_sec = secs;
            guard.status.last_event = format!("BLE pairing window opened ({}s)", secs);
        } else {
            guard.pairing_deadline_unix = 0;
            guard.status.ble_pairing_open = false;
            guard.status.ble_pairing_remaining_sec = 0;
            guard.status.last_event = "BLE pairing window closed".to_string();
        }
    }

    pub fn is_pairing_open(&self) -> bool {
        self.snapshot().ble_pairing_open
    }

    pub fn ota_manifest_archive_dir(&self) -> PathBuf {
        self.state_file
            .parent()
            .filter(|p| !p.as_os_str().is_empty())
            .unwrap_or_else(|| Path::new("/userdata"))
            .join("ota-manifests")
    }

    pub fn set_cloud_enabled(&self, enabled: bool) {
        let toggles = {
            let mut guard = self.inner.lock().unwrap();
            guard.status.cloud_enabled = enabled;
            guard.status.last_event = if enabled {
                "cloud bridge enabled".to_string()
            } else {
                "cloud bridge disabled".to_string()
            };
            PersistedToggles {
                cloud_enabled: guard.status.cloud_enabled,
                ble_enabled: guard.status.ble_enabled,
            }
        };
        let _ = write_persisted_toggles(&self.state_file, &toggles);
        self.cloud_notify.notify_waiters();
    }

    pub fn set_ble_enabled(&self, enabled: bool) {
        let toggles = {
            let mut guard = self.inner.lock().unwrap();
            guard.status.ble_enabled = enabled;
            guard.status.last_event = if enabled {
                "BLE bridge enabled".to_string()
            } else {
                "BLE bridge disabled".to_string()
            };
            PersistedToggles {
                cloud_enabled: guard.status.cloud_enabled,
                ble_enabled: guard.status.ble_enabled,
            }
        };
        let _ = write_persisted_toggles(&self.state_file, &toggles);
        self.ble_notify.notify_waiters();
    }

    pub fn set_cloud_connected(&self, connected: bool, event: impl Into<String>) {
        let mut guard = self.inner.lock().unwrap();
        guard.status.cloud_connected = connected;
        guard.status.last_event = event.into();
    }

    pub fn set_broker_endpoint(&self, host: String, port: u16) {
        let mut guard = self.inner.lock().unwrap();
        guard.status.broker_host = host;
        guard.status.broker_port = port;
    }

    pub fn set_ble_state(&self, advertising: bool, connected: bool, event: impl Into<String>) {
        let mut guard = self.inner.lock().unwrap();
        guard.status.ble_advertising = advertising;
        guard.status.ble_connected = connected;
        guard.status.last_event = event.into();
    }

    pub fn set_last_event(&self, event: impl Into<String>) {
        self.inner.lock().unwrap().status.last_event = event.into();
    }

    pub fn record_rx(&self) {
        self.inner.lock().unwrap().status.rx_messages += 1;
    }

    pub fn record_tx(&self) {
        self.inner.lock().unwrap().status.tx_messages += 1;
    }

    pub fn record_blocked_backdoor(&self, reason: &str) {
        let mut guard = self.inner.lock().unwrap();
        guard.status.blocked_backdoor_attempts += 1;
        guard.status.last_event = format!("blocked: {}", reason);
    }

    pub async fn wait_cloud_change(&self) {
        self.cloud_notify.notified().await;
    }

    pub async fn wait_ble_change(&self) {
        self.ble_notify.notified().await;
    }
}

impl CompatBridgeHook for MammotionCompatController {
    fn cloud_enabled(&self) -> bool {
        self.inner.lock().unwrap().status.cloud_enabled
    }

    fn ble_enabled(&self) -> bool {
        self.inner.lock().unwrap().status.ble_enabled
    }

    fn pairing_enabled(&self) -> bool {
        self.is_pairing_open()
    }

    fn status_summary(&self) -> String {
        let st = self.snapshot();
        let cloud = if !st.cloud_enabled {
            "Off"
        } else if st.cloud_connected {
            "Connected"
        } else {
            "Connecting"
        };
        let ble = if !st.ble_enabled {
            "Off"
        } else if st.ble_connected {
            "Connected"
        } else if st.ble_advertising {
            "Advertising"
        } else {
            "Idle"
        };
        let pair = if st.ble_pairing_open {
            format!(" | Pair: {}s", st.ble_pairing_remaining_sec)
        } else {
            String::new()
        };
        format!(
            "Cloud: {} | BLE: {}{} | Blocked: {}",
            cloud, ble, pair, st.blocked_backdoor_attempts
        )
    }

    fn set_cloud_enabled(&self, enabled: bool) {
        MammotionCompatController::set_cloud_enabled(self, enabled);
    }

    fn set_ble_enabled(&self, enabled: bool) {
        MammotionCompatController::set_ble_enabled(self, enabled);
    }

    fn set_pairing_enabled(&self, enabled: bool) {
        self.set_pairing_window(enabled, DEFAULT_PAIRING_WINDOW_SEC);
    }
}

fn read_persisted_toggles(path: &Path) -> Option<PersistedToggles> {
    let text = fs::read_to_string(path).ok()?;
    serde_json::from_str(&text).ok()
}

fn write_persisted_toggles(path: &Path, toggles: &PersistedToggles) -> Result<(), String> {
    write_json_private(path, toggles)
}

pub fn write_json_private<T: Serialize>(path: &Path, val: &T) -> Result<(), String> {
    if let Some(parent) = path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent).map_err(|e| e.to_string())?;
        }
    }
    let tmp = path.with_extension("json.tmp");
    let body = serde_json::to_vec_pretty(val).map_err(|e| e.to_string())?;
    let mut f = fs::File::create(&tmp).map_err(|e| e.to_string())?;
    f.write_all(&body).map_err(|e| e.to_string())?;
    f.sync_all().map_err(|e| e.to_string())?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = fs::set_permissions(&tmp, fs::Permissions::from_mode(0o600));
    }
    fs::rename(&tmp, path).map_err(|e| e.to_string())?;
    Ok(())
}

pub const MAX_OTA_MANIFEST_BYTES: usize = 65_536;
pub const MAX_OTA_MANIFEST_FILES: usize = 32;

/// Passively archive a blocked `ota_upgrade_service` JSON manifest under `archive_dir` (`0600`)
/// without fetching, verifying, or executing any firmware update.
pub fn archive_blocked_ota_manifest(archive_dir: &Path, raw_payload: &[u8]) -> Result<PathBuf, String> {
    if raw_payload.len() > MAX_OTA_MANIFEST_BYTES {
        return Err(format!(
            "OTA manifest payload {} exceeds max {} bytes",
            raw_payload.len(),
            MAX_OTA_MANIFEST_BYTES
        ));
    }
    let val: Value = serde_json::from_slice(raw_payload).map_err(|e| e.to_string())?;
    let method = val.get("method").and_then(Value::as_str).unwrap_or("");
    if method != "thing.service.ota_upgrade_service" {
        return Err("not an ota_upgrade_service manifest".to_string());
    }

    let raw_ver = val
        .get("params")
        .and_then(|p| match p {
            Value::Object(m) => m
                .get("version")
                .or_else(|| m.get("fw_version"))
                .and_then(Value::as_str)
                .map(str::to_string),
            Value::String(s) => serde_json::from_str::<Value>(s).ok().and_then(|inner| {
                inner
                    .get("version")
                    .or_else(|| inner.get("fw_version"))
                    .and_then(Value::as_str)
                    .map(str::to_string)
            }),
            _ => None,
        })
        .unwrap_or_default();

    let sanitized: String = raw_ver
        .chars()
        .filter(|c| c.is_ascii_alphanumeric() || matches!(c, '.' | '_' | '-'))
        .take(48)
        .collect();
    let trimmed = sanitized.trim_matches('.').trim_matches('-').trim_matches('_');
    let filename = if !trimmed.is_empty() && !trimmed.eq_ignore_ascii_case("unknown") {
        format!("{}.json", trimmed)
    } else {
        // Stable FNV-1a 32-bit suffix avoids colliding unknown manifests.
        let mut h: u32 = 0x811c_9dc5;
        for &b in raw_payload {
            h ^= b as u32;
            h = h.wrapping_mul(0x0100_0193);
        }
        format!("unknown-{:08x}.json", h)
    };

    fs::create_dir_all(archive_dir).map_err(|e| e.to_string())?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        let _ = fs::set_permissions(archive_dir, fs::Permissions::from_mode(0o700));
    }

    let dest = archive_dir.join(&filename);
    if !dest.exists() {
        write_json_private(&dest, &val)?;
        prune_old_manifests(archive_dir, MAX_OTA_MANIFEST_FILES);
    }
    Ok(dest)
}

fn prune_old_manifests(dir: &Path, keep: usize) {
    let Ok(rd) = fs::read_dir(dir) else {
        return;
    };
    let mut entries: Vec<(std::time::SystemTime, PathBuf)> = rd
        .filter_map(|e| e.ok())
        .map(|e| e.path())
        .filter(|p| p.extension().and_then(|s| s.to_str()) == Some("json"))
        .filter_map(|p| {
            let mtime = fs::metadata(&p).ok()?.modified().ok()?;
            Some((mtime, p))
        })
        .collect();
    if entries.len() <= keep {
        return;
    }
    entries.sort_by(|a, b| b.0.cmp(&a.0));
    for (_, path) in entries.into_iter().skip(keep) {
        let _ = fs::remove_file(path);
    }
}

pub fn unix_timestamp_sec() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_secs())
        .unwrap_or(0)
}

pub fn unix_timestamp_ms() -> u64 {
    SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn miot_auth_ordering_sanitization_and_redaction() {
        let valid_uid = "0123456789ABCDEF01234567";
        let creds = MammotionDeviceCreds {
            product_key: "PK123".to_string(),
            product_secret: "TOP_SECRET_PS".to_string(),
            device_name: "Yuka-Test".to_string(),
            device_secret: "TOP_SECRET_DS".to_string(),
            broker_host: "mqtt-eu.mammotion.com".to_string(),
            broker_port: 3083,
            soc_uid: valid_uid.to_string(),
            soc_uid_path: PathBuf::from(DEFAULT_SOC_UID_PATH),
            ble_rsa_key_path: PathBuf::from(DEFAULT_BLE_RSA_KEY_PATH),
            has_mqtt_config_file: true,
        };
        let dbg = format!("{:?}", creds);
        assert!(!dbg.contains("TOP_SECRET_PS"));
        assert!(!dbg.contains("TOP_SECRET_DS"));
        assert!(!dbg.contains(valid_uid));

        let auth = creds.build_miot_mqtt_auth(1_700_000_000);
        assert_eq!(auth.client_id, "PK123&Yuka-Test");
        assert_eq!(
            auth.username,
            "Yuka-Test&PK123;timestamp=1700000000;cpuId=0123456789abcdef01234567"
        );
        let expected_sig = hmac_sha256_hex_lower(
            b"TOP_SECRET_DS",
            format!("{}{}", auth.client_id, auth.username).as_bytes(),
        );
        assert_eq!(auth.password, expected_sig);
        assert_eq!(auth.password.len(), 64);

        // Horizon X5 SoC UID (`0x3281...`) must be stripped so MQTT never returns rc=5.
        let mut bad_uid = creds.clone();
        bad_uid.soc_uid = "0x3281deadbeef0123456789abcdef0123".to_string();
        let bad_auth = bad_uid.build_miot_mqtt_auth(1_700_000_000);
        assert_eq!(bad_auth.username, "Yuka-Test&PK123;timestamp=1700000000");
    }

    #[test]
    fn parses_nested_miot_mqtt_config_array_and_rejects_bad_uid() {
        let dir = std::env::temp_dir().join(format!("lm-cfg-test-{}", std::process::id()));
        let _ = fs::create_dir_all(&dir);
        let devname = dir.join("devname");
        let mqtt_cfg = dir.join("miot_mqtt_config.json");
        let uid = dir.join("soc_uid");
        fs::write(
            &devname,
            "dev_name=Yuka-ABC\ndev_secret=s1\nproduct_key=pk1\nproduct_secret=ps1\n",
        )
        .unwrap();
        fs::write(
            &mqtt_cfg,
            r#"{"miot_mqtt_config":[{"miot_port":3083,"miot_url":"mqtt-eu.mammotion.com"}]}"#,
        )
        .unwrap();
        fs::write(&uid, "0xdeadbeef\n").unwrap();

        let creds = MammotionDeviceCreds::load(&devname, &mqtt_cfg, &uid).unwrap();
        assert_eq!(creds.device_name, "Yuka-ABC");
        assert_eq!(creds.product_key, "pk1");
        assert_eq!(creds.broker_host, "mqtt-eu.mammotion.com");
        assert_eq!(creds.broker_port, 3083);
        assert_eq!(creds.soc_uid, "");
        assert!(creds.has_mqtt_config_file);

        fs::write(&uid, "00112233445566778899AABB\n").unwrap();
        let creds2 = MammotionDeviceCreds::load(&devname, &mqtt_cfg, &uid).unwrap();
        assert_eq!(creds2.soc_uid, "00112233445566778899aabb");
        let _ = fs::remove_dir_all(&dir);
    }

    #[test]
    fn archives_blocked_ota_manifest_safely_and_enforces_limits() {
        let dir = std::env::temp_dir().join(format!("lm-ota-arch-test-{}", std::process::id()));
        let _ = fs::remove_dir_all(&dir);

        let ok_manifest = serde_json::json!({
            "method": "thing.service.ota_upgrade_service",
            "id": "123",
            "params": { "version": "2.3.35.18", "modules": [] }
        })
        .to_string();
        let saved = archive_blocked_ota_manifest(&dir, ok_manifest.as_bytes()).expect("archive");
        assert_eq!(saved.file_name().unwrap(), "2.3.35.18.json");
        assert!(saved.exists());
        #[cfg(unix)]
        {
            use std::os::unix::fs::PermissionsExt;
            let mode = fs::metadata(&saved).unwrap().permissions().mode() & 0o777;
            assert_eq!(mode, 0o600);
        }

        // Path traversal in version is flattened safely inside archive_dir.
        let evil = serde_json::json!({
            "method": "thing.service.ota_upgrade_service",
            "id": "124",
            "params": { "version": "../../etc/passwd" }
        })
        .to_string();
        let evil_saved = archive_blocked_ota_manifest(&dir, evil.as_bytes()).expect("sanitize");
        assert_eq!(evil_saved.parent(), Some(dir.as_path()));
        assert!(!evil_saved.to_string_lossy().contains(".."));

        // Oversized payload is rejected.
        let big = vec![b' '; MAX_OTA_MANIFEST_BYTES + 1];
        assert!(archive_blocked_ota_manifest(&dir, &big).is_err());

        // Non-OTA method is ignored.
        let other = serde_json::json!({"method": "thing.service.other", "params": {"version": "1.0"}}).to_string();
        assert!(archive_blocked_ota_manifest(&dir, other.as_bytes()).is_err());

        let _ = fs::remove_dir_all(&dir);
    }
}
