use crate::output::{CliError, ExitCode};
use serde::Serialize;
use serde_json::{Map, Value};
use std::fs;
use std::io::{Read, Write};
use std::net::{TcpStream, ToSocketAddrs};
use std::path::{Path, PathBuf};
use std::time::Duration;

pub const DEFAULT_HOST: &str = "127.0.0.1:8080";
const MAX_HEADER_BYTES: usize = 64 * 1024;
const MAX_BODY_BYTES: usize = 64 * 1024 * 1024;

#[derive(Debug, Clone, Serialize)]
pub struct ApiBinaryDownload {
    pub path: PathBuf,
    pub bytes: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub content_type: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub snapshot_source: Option<String>,
}

struct HttpResponse {
    status: u16,
    reason: String,
    headers: Vec<(String, String)>,
    body: Vec<u8>,
}

impl HttpResponse {
    fn header(&self, name: &str) -> Option<&str> {
        let lower = name.to_ascii_lowercase();
        self.headers
            .iter()
            .find(|(k, _)| k == &lower)
            .map(|(_, v)| v.as_str())
    }
}

/// Resolve the target API host from an explicit flag, `LIBREMOTION_HOST`, or `DEFAULT_HOST`.
pub fn resolve_host(explicit: Option<&str>) -> String {
    if let Some(h) = explicit.map(str::trim).filter(|s| !s.is_empty()) {
        return h.to_string();
    }
    if let Ok(env_host) = std::env::var("LIBREMOTION_HOST") {
        let trimmed = env_host.trim();
        if !trimmed.is_empty() {
            return trimmed.to_string();
        }
    }
    DEFAULT_HOST.to_string()
}

/// Pure-Rust HTTP/1.1 client for the `libremotiond` REST API.
#[derive(Debug, Clone)]
pub struct MowerApiClient {
    authority: String,
    timeout: Duration,
}

impl MowerApiClient {
    pub fn new(host: &str, timeout: Duration) -> Result<Self, CliError> {
        let authority = normalize_authority(host)?;
        let effective_timeout = if timeout.is_zero() {
            return Err(CliError::new(
                ExitCode::UsageError,
                "HTTP timeout must be greater than zero",
            ));
        } else {
            timeout
        };
        Ok(Self {
            authority,
            timeout: effective_timeout,
        })
    }

    pub fn from_env_or_default(timeout: Duration) -> Result<Self, CliError> {
        Self::new(&resolve_host(None), timeout)
    }

    pub fn host(&self) -> &str {
        &self.authority
    }

    pub fn get_status(&self) -> Result<Value, CliError> {
        self.request_json("GET", "/api/status", None)
    }

    pub fn get_state(&self) -> Result<Value, CliError> {
        self.request_json("GET", "/api/state", None)
    }

    pub fn get_localization(&self) -> Result<Value, CliError> {
        self.request_json("GET", "/api/localization", None)
    }

    pub fn get_models(&self) -> Result<Value, CliError> {
        self.request_json("GET", "/api/models", None)
    }

    pub fn post_relocalize(&self) -> Result<Value, CliError> {
        self.request_json("POST", "/api/relocalize", Some(Value::Object(Map::new())))
    }

    pub fn post_control(&self, action: &str, extra: Option<Value>) -> Result<Value, CliError> {
        let trimmed = action.trim();
        if trimmed.is_empty() {
            return Err(CliError::new(
                ExitCode::UsageError,
                "control action must not be empty",
            ));
        }
        let mut obj = Map::new();
        if let Some(extra_val) = extra {
            match extra_val {
                Value::Object(map) => {
                    for (k, v) in map {
                        obj.insert(k, v);
                    }
                }
                _ => {
                    return Err(CliError::new(
                        ExitCode::UsageError,
                        "control extra payload must be a JSON object",
                    ));
                }
            }
        }
        obj.insert("action".to_string(), Value::String(trimmed.to_string()));
        self.request_json("POST", "/api/control", Some(Value::Object(obj)))
    }

    pub fn put_settings(
        &self,
        payload: Value,
        confirm_arm_blades: bool,
    ) -> Result<Value, CliError> {
        let Some(obj) = payload.as_object() else {
            return Err(CliError::new(
                ExitCode::UsageError,
                "settings payload must be a JSON object",
            ));
        };
        if obj.get("blades_armed").and_then(Value::as_bool) == Some(true) && !confirm_arm_blades {
            return Err(CliError::new(
                ExitCode::SafetyGateBlocked,
                "refusing to send blades_armed=true without explicit confirmation",
            )
            .with_code("BLADES_ARM_GATE")
            .with_hint("Pass --confirm-arm-blades only after clearing the area around the mower."));
        }
        self.request_json("PUT", "/api/settings", Some(payload))
    }

    pub fn download_snapshot_png(&self, out_path: &Path) -> Result<ApiBinaryDownload, CliError> {
        self.download_binary("/api/snapshot.png", out_path)
    }

    pub fn download_map_png(
        &self,
        width: u32,
        height: u32,
        out_path: &Path,
    ) -> Result<ApiBinaryDownload, CliError> {
        let target = format!("/api/camera.png?w={}&h={}", width, height);
        self.download_binary(&target, out_path)
    }

    fn download_binary(&self, target: &str, out_path: &Path) -> Result<ApiBinaryDownload, CliError> {
        let resp = self.send_request("GET", target, None, "image/png, */*")?;
        ensure_success(&resp)?;
        if let Some(parent) = out_path.parent() {
            if !parent.as_os_str().is_empty() {
                fs::create_dir_all(parent).map_err(|e| {
                    CliError::new(
                        ExitCode::TransportError,
                        format!("create output directory {}: {}", parent.display(), e),
                    )
                })?;
            }
        }
        fs::write(out_path, &resp.body).map_err(|e| {
            CliError::new(
                ExitCode::TransportError,
                format!("write {}: {}", out_path.display(), e),
            )
        })?;
        Ok(ApiBinaryDownload {
            path: out_path.to_path_buf(),
            bytes: resp.body.len(),
            content_type: resp.header("content-type").map(str::to_string),
            snapshot_source: resp.header("x-snapshot-source").map(str::to_string),
        })
    }

    fn request_json(
        &self,
        method: &str,
        target: &str,
        body: Option<Value>,
    ) -> Result<Value, CliError> {
        let body_bytes = match body {
            Some(val) => Some(serde_json::to_vec(&val).map_err(|e| {
                CliError::new(ExitCode::UsageError, format!("serialize JSON body: {}", e))
            })?),
            None => None,
        };
        let resp = self.send_request(method, target, body_bytes.as_deref(), "application/json")?;
        ensure_success(&resp)?;
        serde_json::from_slice(&resp.body).map_err(|e| {
            CliError::new(
                ExitCode::ProtocolError,
                format!("invalid JSON response from {} {}: {}", method, target, e),
            )
        })
    }

    fn send_request(
        &self,
        method: &str,
        target: &str,
        body: Option<&[u8]>,
        accept: &str,
    ) -> Result<HttpResponse, CliError> {
        let addr = self
            .authority
            .to_socket_addrs()
            .map_err(|e| {
                CliError::new(
                    ExitCode::TransportError,
                    format!("resolve host '{}': {}", self.authority, e),
                )
            })?
            .next()
            .ok_or_else(|| {
                CliError::new(
                    ExitCode::TransportError,
                    format!("no address resolved for host '{}'", self.authority),
                )
            })?;

        let mut stream = TcpStream::connect_timeout(&addr, self.timeout).map_err(|e| {
            CliError::new(
                ExitCode::TransportError,
                format!("connect to {} failed: {}", self.authority, e),
            )
        })?;
        stream.set_read_timeout(Some(self.timeout)).map_err(|e| {
            CliError::new(
                ExitCode::TransportError,
                format!("set_read_timeout failed: {}", e),
            )
        })?;
        stream.set_write_timeout(Some(self.timeout)).map_err(|e| {
            CliError::new(
                ExitCode::TransportError,
                format!("set_write_timeout failed: {}", e),
            )
        })?;

        let mut head = format!(
            "{} {} HTTP/1.1\r\nHost: {}\r\nAccept: {}\r\nConnection: close\r\n",
            method, target, self.authority, accept
        );
        if let Some(payload) = body {
            head.push_str("Content-Type: application/json\r\n");
            head.push_str(&format!("Content-Length: {}\r\n", payload.len()));
        }
        head.push_str("\r\n");

        stream.write_all(head.as_bytes()).map_err(|e| {
            CliError::new(
                ExitCode::TransportError,
                format!("HTTP request header write failed: {}", e),
            )
        })?;
        if let Some(payload) = body {
            stream.write_all(payload).map_err(|e| {
                CliError::new(
                    ExitCode::TransportError,
                    format!("HTTP request body write failed: {}", e),
                )
            })?;
        }
        stream.flush().map_err(|e| {
            CliError::new(
                ExitCode::TransportError,
                format!("HTTP request flush failed: {}", e),
            )
        })?;

        read_http_response(&mut stream)
    }
}

fn normalize_authority(raw: &str) -> Result<String, CliError> {
    let trimmed = raw.trim();
    if trimmed.is_empty() {
        return Err(CliError::new(
            ExitCode::UsageError,
            "API host must not be empty",
        ));
    }

    let (had_http, rest) = if let Some(s) = trimmed.strip_prefix("http://") {
        (true, s)
    } else if let Some(s) = trimmed.strip_prefix("HTTP://") {
        (true, s)
    } else if trimmed.starts_with("https://") || trimmed.starts_with("HTTPS://") {
        return Err(CliError::new(
            ExitCode::UsageError,
            "https:// is not supported by the built-in HTTP/1.1 client; use http://",
        ));
    } else {
        (false, trimmed)
    };

    let authority = rest.trim_end_matches('/');
    if authority.is_empty() {
        return Err(CliError::new(
            ExitCode::UsageError,
            format!("invalid API host '{}'", raw),
        ));
    }
    if authority.contains('/') || authority.contains('?') || authority.contains('#') {
        return Err(CliError::new(
            ExitCode::UsageError,
            format!("API host must not contain a path or query: '{}'", raw),
        ));
    }

    let has_port = if authority.starts_with('[') {
        if let Some(close) = authority.find(']') {
            let after = &authority[close + 1..];
            if after.is_empty() {
                false
            } else if let Some(port_str) = after.strip_prefix(':') {
                port_str.parse::<u16>().is_ok()
            } else {
                return Err(CliError::new(
                    ExitCode::UsageError,
                    format!("invalid IPv6 API host '{}'", raw),
                ));
            }
        } else {
            return Err(CliError::new(
                ExitCode::UsageError,
                format!("unclosed IPv6 bracket in API host '{}'", raw),
            ));
        }
    } else if let Some((_, port_str)) = authority.rsplit_once(':') {
        if port_str.parse::<u16>().is_err() {
            return Err(CliError::new(
                ExitCode::UsageError,
                format!("invalid port in API host '{}'", raw),
            ));
        }
        true
    } else {
        false
    };

    if has_port {
        Ok(authority.to_string())
    } else {
        let default_port = if had_http { 80 } else { 8080 };
        Ok(format!("{}:{}", authority, default_port))
    }
}

fn ensure_success(resp: &HttpResponse) -> Result<(), CliError> {
    if (200..300).contains(&resp.status) {
        return Ok(());
    }
    let detail = serde_json::from_slice::<Value>(&resp.body)
        .ok()
        .and_then(|v| {
            v.get("error")
                .or_else(|| v.get("message"))
                .and_then(Value::as_str)
                .map(str::to_string)
        })
        .filter(|s| !s.is_empty())
        .unwrap_or_else(|| {
            let text = String::from_utf8_lossy(&resp.body);
            let trimmed = text.trim();
            if trimmed.is_empty() {
                resp.reason.clone()
            } else {
                trimmed.chars().take(200).collect()
            }
        });
    Err(CliError::new(
        ExitCode::ProtocolError,
        format!("HTTP {}: {}", resp.status, detail),
    )
    .with_code(format!("HTTP_{}", resp.status)))
}

fn read_http_response<R: Read>(reader: &mut R) -> Result<HttpResponse, CliError> {
    let mut buf = Vec::with_capacity(4096);
    let mut tmp = [0u8; 4096];
    let header_end = loop {
        if let Some(pos) = buf.windows(4).position(|w| w == b"\r\n\r\n") {
            break pos;
        }
        if buf.len() > MAX_HEADER_BYTES {
            return Err(CliError::new(
                ExitCode::ProtocolError,
                "HTTP response headers exceed maximum size",
            ));
        }
        let n = reader.read(&mut tmp).map_err(|e| {
            CliError::new(
                ExitCode::TransportError,
                format!("HTTP response read failed: {}", e),
            )
        })?;
        if n == 0 {
            return Err(CliError::new(
                ExitCode::ProtocolError,
                "connection closed before HTTP response headers finished",
            ));
        }
        buf.extend_from_slice(&tmp[..n]);
    };

    let header_text = String::from_utf8_lossy(&buf[..header_end]);
    let mut lines = header_text.split("\r\n");
    let status_line = lines.next().unwrap_or("");
    let mut parts = status_line.splitn(3, ' ');
    let version = parts.next().unwrap_or("");
    if !version.starts_with("HTTP/1.") {
        return Err(CliError::new(
            ExitCode::ProtocolError,
            format!("unsupported HTTP status line '{}'", status_line),
        ));
    }
    let status: u16 = parts
        .next()
        .and_then(|s| s.parse::<u16>().ok())
        .ok_or_else(|| {
            CliError::new(
                ExitCode::ProtocolError,
                format!("invalid HTTP status code in '{}'", status_line),
            )
        })?;
    let reason = parts.next().unwrap_or("").to_string();

    let mut headers = Vec::new();
    for line in lines {
        if let Some((k, v)) = line.split_once(':') {
            headers.push((k.trim().to_ascii_lowercase(), v.trim().to_string()));
        }
    }

    let mut body_buf = buf[header_end + 4..].to_vec();
    let is_chunked = headers
        .iter()
        .any(|(k, v)| k == "transfer-encoding" && v.to_ascii_lowercase().contains("chunked"));
    let content_length = headers
        .iter()
        .find(|(k, _)| k == "content-length")
        .map(|(_, v)| {
            v.parse::<usize>().map_err(|_| {
                CliError::new(
                    ExitCode::ProtocolError,
                    format!("invalid Content-Length header '{}'", v),
                )
            })
        })
        .transpose()?;

    let body = if status == 204 || status == 304 || (100..200).contains(&status) {
        Vec::new()
    } else if is_chunked {
        read_chunked_body(reader, &mut body_buf)?
    } else if let Some(expected_len) = content_length {
        if expected_len > MAX_BODY_BYTES {
            return Err(CliError::new(
                ExitCode::ProtocolError,
                format!("HTTP response body {} exceeds limit", expected_len),
            ));
        }
        while body_buf.len() < expected_len {
            let n = reader.read(&mut tmp).map_err(|e| {
                CliError::new(
                    ExitCode::TransportError,
                    format!("HTTP body read failed: {}", e),
                )
            })?;
            if n == 0 {
                return Err(CliError::new(
                    ExitCode::ProtocolError,
                    format!(
                        "truncated HTTP body: expected {} bytes, got {}",
                        expected_len,
                        body_buf.len()
                    ),
                ));
            }
            body_buf.extend_from_slice(&tmp[..n]);
        }
        body_buf.truncate(expected_len);
        body_buf
    } else {
        loop {
            let n = reader.read(&mut tmp).map_err(|e| {
                CliError::new(
                    ExitCode::TransportError,
                    format!("HTTP EOF body read failed: {}", e),
                )
            })?;
            if n == 0 {
                break;
            }
            body_buf.extend_from_slice(&tmp[..n]);
            if body_buf.len() > MAX_BODY_BYTES {
                return Err(CliError::new(
                    ExitCode::ProtocolError,
                    "HTTP response body exceeds maximum size",
                ));
            }
        }
        body_buf
    };

    Ok(HttpResponse {
        status,
        reason,
        headers,
        body,
    })
}

fn read_chunked_body<R: Read>(reader: &mut R, pending: &mut Vec<u8>) -> Result<Vec<u8>, CliError> {
    let mut out = Vec::new();
    let mut cursor = 0usize;
    let mut tmp = [0u8; 4096];

    loop {
        let line_end = loop {
            if let Some(rel) = pending[cursor..].windows(2).position(|w| w == b"\r\n") {
                break cursor + rel;
            }
            let n = reader.read(&mut tmp).map_err(|e| {
                CliError::new(
                    ExitCode::TransportError,
                    format!("chunked body read failed: {}", e),
                )
            })?;
            if n == 0 {
                return Err(CliError::new(
                    ExitCode::ProtocolError,
                    "unexpected EOF reading chunk size",
                ));
            }
            pending.extend_from_slice(&tmp[..n]);
        };

        let size_line = std::str::from_utf8(&pending[cursor..line_end]).map_err(|_| {
            CliError::new(ExitCode::ProtocolError, "non-UTF-8 chunk size line")
        })?;
        let hex_part = size_line.split(';').next().unwrap_or("").trim();
        let chunk_len = usize::from_str_radix(hex_part, 16).map_err(|_| {
            CliError::new(
                ExitCode::ProtocolError,
                format!("invalid chunk size '{}'", hex_part),
            )
        })?;
        cursor = line_end + 2;

        if chunk_len == 0 {
            break;
        }
        if out.len().saturating_add(chunk_len) > MAX_BODY_BYTES {
            return Err(CliError::new(
                ExitCode::ProtocolError,
                "chunked HTTP response body exceeds maximum size",
            ));
        }

        let needed = cursor + chunk_len + 2;
        while pending.len() < needed {
            let n = reader.read(&mut tmp).map_err(|e| {
                CliError::new(
                    ExitCode::TransportError,
                    format!("chunked body payload read failed: {}", e),
                )
            })?;
            if n == 0 {
                return Err(CliError::new(
                    ExitCode::ProtocolError,
                    "unexpected EOF inside HTTP chunk",
                ));
            }
            pending.extend_from_slice(&tmp[..n]);
        }

        out.extend_from_slice(&pending[cursor..cursor + chunk_len]);
        if &pending[cursor + chunk_len..cursor + chunk_len + 2] != b"\r\n" {
            return Err(CliError::new(
                ExitCode::ProtocolError,
                "missing CRLF after HTTP chunk",
            ));
        }
        cursor += chunk_len + 2;
        if cursor > 8192 {
            pending.drain(..cursor);
            cursor = 0;
        }
    }

    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;
    use std::net::TcpListener;
    use std::thread;

    fn spawn_stub(raw_response: Vec<u8>) -> (String, thread::JoinHandle<String>) {
        let listener = TcpListener::bind("127.0.0.1:0").expect("bind stub server");
        let addr = listener.local_addr().expect("stub addr").to_string();
        let handle = thread::spawn(move || {
            let (mut stream, _) = listener.accept().expect("accept");
            let mut req_buf = vec![0u8; 4096];
            let mut collected = Vec::new();
            let _ = stream.set_read_timeout(Some(Duration::from_millis(500)));
            loop {
                match stream.read(&mut req_buf) {
                    Ok(0) => break,
                    Ok(n) => {
                        collected.extend_from_slice(&req_buf[..n]);
                        if let Some(pos) = collected.windows(4).position(|w| w == b"\r\n\r\n") {
                            let hdr = String::from_utf8_lossy(&collected[..pos]);
                            let cl = hdr
                                .lines()
                                .find_map(|l| {
                                    let (k, v) = l.split_once(':')?;
                                    if k.trim().eq_ignore_ascii_case("content-length") {
                                        v.trim().parse::<usize>().ok()
                                    } else {
                                        None
                                    }
                                })
                                .unwrap_or(0);
                            if collected.len() >= pos + 4 + cl {
                                break;
                            }
                        }
                    }
                    Err(_) => break,
                }
            }
            stream.write_all(&raw_response).expect("write stub response");
            let _ = stream.flush();
            String::from_utf8_lossy(&collected).into_owned()
        });
        (addr, handle)
    }

    #[test]
    fn normalize_authority_handles_prefixes_and_rejects_tls() {
        assert_eq!(
            normalize_authority("http://198.51.100.10:8080/").expect("http with port"),
            "198.51.100.10:8080"
        );
        assert_eq!(
            normalize_authority("198.51.100.10:8080").expect("bare with port"),
            "198.51.100.10:8080"
        );
        assert_eq!(
            normalize_authority("http://198.51.100.10").expect("http default port"),
            "198.51.100.10:80"
        );
        assert_eq!(
            normalize_authority("[::1]:8080").expect("ipv6"),
            "[::1]:8080"
        );
        assert!(normalize_authority("https://198.51.100.10:8443").is_err());
        assert!(normalize_authority("198.51.100.10:8080/api").is_err());
    }

    #[test]
    fn get_status_handles_content_length_and_http_prefix() {
        let body = r#"{"ok":true,"model":"yuka-mini2-800-lidar","battery_pct":92}"#;
        let resp = format!(
            "HTTP/1.1 200 OK\r\nContent-Type: application/json\r\nContent-Length: {}\r\n\r\n{}",
            body.len(),
            body
        );
        let (addr, handle) = spawn_stub(resp.into_bytes());
        let client =
            MowerApiClient::new(&format!("http://{}", addr), Duration::from_secs(2)).expect("client");
        let val = client.get_status().expect("status");
        let req = handle.join().expect("stub thread");
        assert!(req.starts_with("GET /api/status HTTP/1.1\r\n"));
        assert_eq!(val["ok"], true);
        assert_eq!(val["battery_pct"], 92);
    }

    #[test]
    fn get_state_decodes_chunked_encoding() {
        let chunked = b"HTTP/1.1 200 OK\r\nTransfer-Encoding: chunked\r\nContent-Type: application/json\r\n\r\n\
            11;ext=1\r\n{\"state\":{\"mode\":\r\n\
            8\r\n\"idle\"}}\r\n\
            0\r\n\r\n";
        let (addr, handle) = spawn_stub(chunked.to_vec());
        let client = MowerApiClient::new(&addr, Duration::from_secs(2)).expect("client");
        let val = client.get_state().expect("state");
        let _ = handle.join();
        assert_eq!(val["state"]["mode"], "idle");
    }

    #[test]
    fn get_localization_supports_eof_terminated_body() {
        let resp = b"HTTP/1.1 200 OK\r\nContent-Type: application/json\r\n\r\n{\"localized\":true}";
        let (addr, handle) = spawn_stub(resp.to_vec());
        let client = MowerApiClient::new(&addr, Duration::from_secs(2)).expect("client");
        let val = client.get_localization().expect("localization");
        let _ = handle.join();
        assert_eq!(val["localized"], true);
    }

    #[test]
    fn post_control_and_relocalize_match_http_schema() {
        let resp = b"HTTP/1.1 200 OK\r\nContent-Length: 11\r\n\r\n{\"ok\":true}";
        let (addr, handle) = spawn_stub(resp.to_vec());
        let client = MowerApiClient::new(&addr, Duration::from_secs(2)).expect("client");
        let val = client
            .post_control("mow_zone", Some(json!({"zone_id": 2})))
            .expect("control");
        let req = handle.join().expect("stub");
        assert!(req.starts_with("POST /api/control HTTP/1.1\r\n"));
        assert!(req.contains("\"action\":\"mow_zone\""));
        assert!(req.contains("\"zone_id\":2"));
        assert_eq!(val["ok"], true);

        let (addr2, handle2) = spawn_stub(resp.to_vec());
        let client2 = MowerApiClient::new(&addr2, Duration::from_secs(2)).expect("client2");
        assert_eq!(client2.post_relocalize().expect("relocalize")["ok"], true);
        let req2 = handle2.join().expect("stub2");
        assert!(req2.starts_with("POST /api/relocalize HTTP/1.1\r\n"));
    }

    #[test]
    fn put_settings_blocks_arming_blades_without_confirm() {
        let client = MowerApiClient::new("198.51.100.10:8080", Duration::from_secs(1)).expect("client");
        let err = client
            .put_settings(json!({"blades_armed": true}), false)
            .expect_err("must block");
        assert_eq!(err.exit_code, ExitCode::SafetyGateBlocked);
        assert_eq!(err.code, "BLADES_ARM_GATE");

        let resp = b"HTTP/1.1 200 OK\r\nContent-Length: 11\r\n\r\n{\"ok\":true}";
        let (addr, handle) = spawn_stub(resp.to_vec());
        let client_ok = MowerApiClient::new(&addr, Duration::from_secs(2)).expect("client_ok");
        assert_eq!(
            client_ok
                .put_settings(json!({"blades_armed": true}), true)
                .expect("confirmed")["ok"],
            true
        );
        let req = handle.join().expect("stub");
        assert!(req.starts_with("PUT /api/settings HTTP/1.1\r\n"));
    }

    #[test]
    fn download_snapshot_and_map_png_capture_bytes_and_headers() {
        let fake_png: &[u8] = b"\x89PNG\r\n\x1a\nfake-bytes";
        let mut resp = format!(
            "HTTP/1.1 200 OK\r\nContent-Type: image/png\r\nX-Snapshot-Source: cached-gray\r\nContent-Length: {}\r\n\r\n",
            fake_png.len()
        )
        .into_bytes();
        resp.extend_from_slice(fake_png);

        let (addr, handle) = spawn_stub(resp.clone());
        let client = MowerApiClient::new(&addr, Duration::from_secs(2)).expect("client");
        let snap_path = std::env::temp_dir().join(format!(
            "lm-api-snap-{}.png",
            std::process::id()
        ));
        let dl = client.download_snapshot_png(&snap_path).expect("download snapshot");
        let req = handle.join().expect("stub");
        assert!(req.starts_with("GET /api/snapshot.png HTTP/1.1\r\n"));
        assert_eq!(dl.bytes, fake_png.len());
        assert_eq!(dl.snapshot_source.as_deref(), Some("cached-gray"));
        assert_eq!(fs::read(&snap_path).expect("read snap"), fake_png);
        let _ = fs::remove_file(&snap_path);

        let (addr2, handle2) = spawn_stub(resp);
        let client2 = MowerApiClient::new(&addr2, Duration::from_secs(2)).expect("client2");
        let map_path = std::env::temp_dir().join(format!(
            "lm-api-map-{}.png",
            std::process::id()
        ));
        let dl2 = client2.download_map_png(640, 480, &map_path).expect("download map");
        let req2 = handle2.join().expect("stub2");
        assert!(req2.starts_with("GET /api/camera.png?w=640&h=480 HTTP/1.1\r\n"));
        assert_eq!(dl2.bytes, fake_png.len());
        let _ = fs::remove_file(&map_path);
    }

    #[test]
    fn non_2xx_response_returns_protocol_error() {
        let resp = b"HTTP/1.1 404 Not Found\r\nContent-Type: application/json\r\nContent-Length: 21\r\n\r\n{\"error\":\"not found\"}";
        let (addr, handle) = spawn_stub(resp.to_vec());
        let client = MowerApiClient::new(&addr, Duration::from_secs(2)).expect("client");
        let err = client.get_models().expect_err("404 must error");
        let _ = handle.join();
        assert_eq!(err.exit_code, ExitCode::ProtocolError);
        assert_eq!(err.code, "HTTP_404");
        assert!(err.message.contains("not found"));
    }
}
