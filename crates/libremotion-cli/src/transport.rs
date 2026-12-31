use libremotion_hw::{McuFrame, McuFrameDecoder};
use serde_json::Value;
use std::collections::VecDeque;
use std::ffi::CString;
use std::fs;
use std::io::ErrorKind;
use std::net::{SocketAddr, ToSocketAddrs, UdpSocket};
use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

/// Unified diagnostic transport interface across serial, UDP bridge, replay, and mock backends.
pub trait DiagTransport {
    fn name(&self) -> &str;
    fn exchange(&mut self, request_payload: &[u8], timeout: Duration) -> Result<Vec<u8>, String>;
    fn send_mcu_frame(&mut self, frame: &McuFrame, timeout: Duration) -> Result<McuFrame, String>;
}

const SUPPORTED_BAUDS: &[u32] = &[
    9_600, 19_200, 38_400, 57_600, 115_200, 230_400, 460_800, 921_600, 1_152_000,
];

fn validate_baud(baud: u32) -> Result<(), String> {
    if baud == 0 || !SUPPORTED_BAUDS.contains(&baud) {
        return Err(format!(
            "unsupported baud rate {} (supported: {:?})",
            baud, SUPPORTED_BAUDS
        ));
    }
    Ok(())
}

#[cfg(target_os = "linux")]
#[repr(C)]
#[derive(Clone, Copy)]
struct LinuxTermios2 {
    c_iflag: u32,
    c_oflag: u32,
    c_cflag: u32,
    c_lflag: u32,
    c_line: u8,
    c_cc: [u8; 19],
    c_ispeed: u32,
    c_ospeed: u32,
}

#[cfg(target_os = "linux")]
fn set_linux_custom_baud(fd: libc::c_int, baud: u32) -> Result<(), String> {
    const CBAUD: u32 = 0x0000_100f;
    const BOTHER: u32 = 0x0000_1000;
    const TCGETS2: libc::c_ulong = 0x802c_542a;
    const TCSETS2: libc::c_ulong = 0x402c_542b;

    #[cfg(not(any(
        target_arch = "x86_64",
        target_arch = "aarch64",
        target_arch = "arm",
        target_arch = "riscv64"
    )))]
    {
        let _ = (fd, baud, CBAUD, BOTHER, TCGETS2, TCSETS2);
        return Err(format!(
            "custom termios2 baud {} is not implemented on this Linux architecture",
            baud
        ));
    }

    #[cfg(any(
        target_arch = "x86_64",
        target_arch = "aarch64",
        target_arch = "arm",
        target_arch = "riscv64"
    ))]
    unsafe {
        let mut tio2: LinuxTermios2 = std::mem::zeroed();
        if libc::ioctl(fd, TCGETS2 as _, &mut tio2) != 0 {
            return Err(format!(
                "TCGETS2 failed: {}",
                std::io::Error::last_os_error()
            ));
        }
        tio2.c_cflag &= !CBAUD;
        tio2.c_cflag |= BOTHER;
        tio2.c_ispeed = baud;
        tio2.c_ospeed = baud;
        if libc::ioctl(fd, TCSETS2 as _, &tio2) != 0 {
            return Err(format!(
                "TCSETS2 failed for baud {}: {}",
                baud,
                std::io::Error::last_os_error()
            ));
        }
        Ok(())
    }
}

fn configure_serial_fd(fd: libc::c_int, baud: u32) -> Result<(), String> {
    validate_baud(baud)?;

    unsafe {
        let mut tio: libc::termios = std::mem::zeroed();
        if libc::tcgetattr(fd, &mut tio) != 0 {
            return Err(format!(
                "tcgetattr failed: {}",
                std::io::Error::last_os_error()
            ));
        }
        libc::cfmakeraw(&mut tio);
        tio.c_cflag |= libc::CLOCAL | libc::CREAD;
        tio.c_cflag &= !(libc::PARENB | libc::CSTOPB | libc::CSIZE);
        tio.c_cflag |= libc::CS8;
        tio.c_cc[libc::VMIN] = 0;
        tio.c_cc[libc::VTIME] = 0;

        #[cfg(target_os = "linux")]
        let std_speed: Option<libc::speed_t> = match baud {
            9_600 => Some(libc::B9600),
            19_200 => Some(libc::B19200),
            38_400 => Some(libc::B38400),
            57_600 => Some(libc::B57600),
            115_200 => Some(libc::B115200),
            230_400 => Some(libc::B230400),
            460_800 => Some(libc::B460800),
            921_600 => Some(libc::B921600),
            1_152_000 => Some(libc::B1152000),
            _ => None,
        };

        #[cfg(target_os = "macos")]
        let std_speed: Option<libc::speed_t> = match baud {
            9_600 => Some(libc::B9600),
            19_200 => Some(libc::B19200),
            38_400 => Some(libc::B38400),
            57_600 => Some(libc::B57600),
            115_200 => Some(libc::B115200),
            230_400 => Some(libc::B230400),
            _ => None,
        };

        #[cfg(not(any(target_os = "linux", target_os = "macos")))]
        let std_speed: Option<libc::speed_t> = match baud {
            9_600 => Some(libc::B9600),
            19_200 => Some(libc::B19200),
            38_400 => Some(libc::B38400),
            57_600 => Some(libc::B57600),
            115_200 => Some(libc::B115200),
            230_400 => Some(libc::B230400),
            _ => None,
        };

        let base_speed = std_speed.unwrap_or(libc::B115200);
        if libc::cfsetspeed(&mut tio, base_speed) != 0 {
            return Err(format!(
                "cfsetspeed failed: {}",
                std::io::Error::last_os_error()
            ));
        }

        if libc::tcsetattr(fd, libc::TCSANOW, &tio) != 0 {
            return Err(format!(
                "tcsetattr failed: {}",
                std::io::Error::last_os_error()
            ));
        }

        #[cfg(target_os = "linux")]
        if std_speed.is_none() {
            set_linux_custom_baud(fd, baud)?;
        }

        #[cfg(target_os = "macos")]
        if std_speed.is_none() {
            // <IOKit/serial/ioss.h>: #define IOSSIOSPEED _IOW('T', 2, speed_t)
            // On 64-bit macOS speed_t is 8 bytes (0x80085402); on 32-bit it is 4 bytes (0x80045402).
            const IOSSIOSPEED: libc::c_ulong = 0x8000_0000
                | (((std::mem::size_of::<libc::speed_t>() as libc::c_ulong) & 0x1fff) << 16)
                | ((b'T' as libc::c_ulong) << 8)
                | 2;
            let custom_speed: libc::speed_t = baud as libc::speed_t;
            if libc::ioctl(fd, IOSSIOSPEED, &custom_speed) != 0 {
                return Err(format!(
                    "IOSSIOSPEED failed for baud {}: {}",
                    baud,
                    std::io::Error::last_os_error()
                ));
            }
        }

        #[cfg(not(any(target_os = "linux", target_os = "macos")))]
        if std_speed.is_none() {
            return Err(format!(
                "non-standard baud {} is unsupported on this OS",
                baud
            ));
        }
    }
    Ok(())
}

fn poll_fd(fd: libc::c_int, events: libc::c_short, timeout: Duration) -> Result<bool, String> {
    let ms = timeout.as_millis().min(i32::MAX as u128) as libc::c_int;
    let mut pfd = libc::pollfd {
        fd,
        events,
        revents: 0,
    };
    loop {
        let rc = unsafe { libc::poll(&mut pfd, 1, ms) };
        if rc > 0 {
            if (pfd.revents & (libc::POLLERR | libc::POLLHUP | libc::POLLNVAL)) != 0
                && (pfd.revents & events) == 0
            {
                return Err(format!("serial poll error revents=0x{:x}", pfd.revents));
            }
            return Ok(true);
        }
        if rc == 0 {
            return Ok(false);
        }
        let err = std::io::Error::last_os_error();
        if err.kind() == ErrorKind::Interrupted {
            continue;
        }
        return Err(format!("poll failed: {}", err));
    }
}

fn write_all_with_timeout(fd: libc::c_int, data: &[u8], deadline: Instant) -> Result<(), String> {
    let mut written = 0usize;
    while written < data.len() {
        let rc = unsafe {
            libc::write(
                fd,
                data[written..].as_ptr() as *const libc::c_void,
                data.len() - written,
            )
        };
        if rc > 0 {
            written += rc as usize;
            continue;
        }
        if rc == 0 {
            return Err("serial write returned 0 bytes".to_string());
        }
        let err = std::io::Error::last_os_error();
        if err.kind() == ErrorKind::Interrupted {
            continue;
        }
        if err.kind() == ErrorKind::WouldBlock {
            let now = Instant::now();
            if now >= deadline {
                return Err("serial write timed out".to_string());
            }
            if !poll_fd(fd, libc::POLLOUT, deadline - now)? {
                return Err("serial write timed out".to_string());
            }
            continue;
        }
        return Err(format!("serial write failed: {}", err));
    }
    Ok(())
}

fn read_some_with_timeout(
    fd: libc::c_int,
    buf: &mut [u8],
    timeout: Duration,
) -> Result<usize, String> {
    if !poll_fd(fd, libc::POLLIN, timeout)? {
        return Ok(0);
    }
    loop {
        let rc = unsafe { libc::read(fd, buf.as_mut_ptr() as *mut libc::c_void, buf.len()) };
        if rc >= 0 {
            return Ok(rc as usize);
        }
        let err = std::io::Error::last_os_error();
        if err.kind() == ErrorKind::Interrupted {
            continue;
        }
        if err.kind() == ErrorKind::WouldBlock {
            return Ok(0);
        }
        return Err(format!("serial read failed: {}", err));
    }
}

/// Pure POSIX serial transport using `libc` termios/ioctl and `poll` timeouts.
pub struct SerialTransport {
    fd: libc::c_int,
    path: PathBuf,
    baud: u32,
    label: String,
    decoder: McuFrameDecoder,
}

impl SerialTransport {
    pub fn open(path: impl AsRef<Path>, baud: u32) -> Result<Self, String> {
        let path_ref = path.as_ref();
        validate_baud(baud)?;
        let cpath = CString::new(path_ref.to_string_lossy().as_bytes())
            .map_err(|_| format!("serial path contains NUL byte: {}", path_ref.display()))?;

        let fd = unsafe {
            libc::open(
                cpath.as_ptr(),
                libc::O_RDWR | libc::O_NOCTTY | libc::O_NONBLOCK,
            )
        };
        if fd < 0 {
            return Err(format!(
                "open {} failed: {}",
                path_ref.display(),
                std::io::Error::last_os_error()
            ));
        }

        if let Err(err) = configure_serial_fd(fd, baud) {
            unsafe {
                libc::close(fd);
            }
            return Err(format!("configure {} failed: {}", path_ref.display(), err));
        }

        Ok(Self {
            fd,
            path: path_ref.to_path_buf(),
            baud,
            label: format!("serial:{}@{}", path_ref.display(), baud),
            decoder: McuFrameDecoder::default(),
        })
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    pub fn baud(&self) -> u32 {
        self.baud
    }

    pub fn decoder_stats(&self) -> (u64, u64) {
        (self.decoder.crc_errors, self.decoder.resync_bytes)
    }

    fn drain_stale_rx(&self) {
        let mut scratch = [0u8; 512];
        for _ in 0..8 {
            let rc = unsafe {
                libc::read(
                    self.fd,
                    scratch.as_mut_ptr() as *mut libc::c_void,
                    scratch.len(),
                )
            };
            if rc <= 0 {
                break;
            }
        }
    }
}

impl Drop for SerialTransport {
    fn drop(&mut self) {
        if self.fd >= 0 {
            unsafe {
                libc::close(self.fd);
            }
            self.fd = -1;
        }
    }
}

impl DiagTransport for SerialTransport {
    fn name(&self) -> &str {
        &self.label
    }

    fn exchange(&mut self, request_payload: &[u8], timeout: Duration) -> Result<Vec<u8>, String> {
        let deadline = Instant::now() + timeout;
        self.drain_stale_rx();
        if !request_payload.is_empty() {
            write_all_with_timeout(self.fd, request_payload, deadline)?;
        }

        let mut out = Vec::new();
        let mut tmp = [0u8; 1024];
        let idle_gap = Duration::from_millis(40);

        loop {
            let now = Instant::now();
            if now >= deadline {
                break;
            }
            let wait = if out.is_empty() {
                deadline - now
            } else {
                (deadline - now).min(idle_gap)
            };
            let n = read_some_with_timeout(self.fd, &mut tmp, wait)?;
            if n == 0 {
                break;
            }
            out.extend_from_slice(&tmp[..n]);
            if out.len() >= 65_536 {
                break;
            }
        }

        if out.is_empty() {
            Err(format!(
                "serial read timed out after {} ms on {}",
                timeout.as_millis(),
                self.label
            ))
        } else {
            Ok(out)
        }
    }

    fn send_mcu_frame(&mut self, frame: &McuFrame, timeout: Duration) -> Result<McuFrame, String> {
        let wire = frame.encode()?;
        let deadline = Instant::now() + timeout;
        write_all_with_timeout(self.fd, &wire, deadline)?;

        let mut tmp = [0u8; 1024];
        loop {
            let now = Instant::now();
            if now >= deadline {
                return Err(format!(
                    "MCU frame response timeout (msg_type=0x{:02x}) after {} ms on {}",
                    frame.msg_type,
                    timeout.as_millis(),
                    self.label
                ));
            }
            let n = read_some_with_timeout(self.fd, &mut tmp, deadline - now)?;
            if n == 0 {
                return Err(format!(
                    "MCU frame response timeout (msg_type=0x{:02x}) after {} ms on {}",
                    frame.msg_type,
                    timeout.as_millis(),
                    self.label
                ));
            }
            for rx in self.decoder.push(&tmp[..n]) {
                if rx.msg_type == frame.msg_type {
                    return Ok(rx);
                }
            }
        }
    }
}

/// UDP transport targeting a local LAN bridge endpoint.
pub struct UdpBridgeTransport {
    socket: UdpSocket,
    remote: SocketAddr,
    label: String,
    decoder: McuFrameDecoder,
}

impl UdpBridgeTransport {
    pub fn connect(remote_addr: &str) -> Result<Self, String> {
        let remote = remote_addr
            .to_socket_addrs()
            .map_err(|e| format!("resolve UDP address '{}': {}", remote_addr, e))?
            .next()
            .ok_or_else(|| format!("no socket address resolved for '{}'", remote_addr))?;
        let bind_addr = if remote.is_ipv6() {
            "[::]:0"
        } else {
            "0.0.0.0:0"
        };
        let socket =
            UdpSocket::bind(bind_addr).map_err(|e| format!("UDP bind {}: {}", bind_addr, e))?;
        socket
            .connect(remote)
            .map_err(|e| format!("UDP connect {}: {}", remote, e))?;
        Ok(Self {
            socket,
            remote,
            label: format!("udp:{}", remote),
            decoder: McuFrameDecoder::default(),
        })
    }

    pub fn local_addr(&self) -> Result<SocketAddr, String> {
        self.socket
            .local_addr()
            .map_err(|e| format!("UDP local_addr failed: {}", e))
    }

    pub fn remote_addr(&self) -> SocketAddr {
        self.remote
    }

    pub fn decoder_stats(&self) -> (u64, u64) {
        (self.decoder.crc_errors, self.decoder.resync_bytes)
    }

    fn apply_timeout(&self, timeout: Duration) -> Result<(), String> {
        let effective = if timeout.is_zero() {
            Duration::from_millis(1)
        } else {
            timeout
        };
        self.socket
            .set_read_timeout(Some(effective))
            .map_err(|e| format!("UDP set_read_timeout failed: {}", e))?;
        self.socket
            .set_write_timeout(Some(effective))
            .map_err(|e| format!("UDP set_write_timeout failed: {}", e))?;
        Ok(())
    }
}

impl DiagTransport for UdpBridgeTransport {
    fn name(&self) -> &str {
        &self.label
    }

    fn exchange(&mut self, request_payload: &[u8], timeout: Duration) -> Result<Vec<u8>, String> {
        self.apply_timeout(timeout)?;
        self.socket
            .send(request_payload)
            .map_err(|e| format!("UDP send failed on {}: {}", self.label, e))?;
        let mut buf = vec![0u8; 65_535];
        let n = self
            .socket
            .recv(&mut buf)
            .map_err(|e| format!("UDP recv failed on {}: {}", self.label, e))?;
        buf.truncate(n);
        Ok(buf)
    }

    fn send_mcu_frame(&mut self, frame: &McuFrame, timeout: Duration) -> Result<McuFrame, String> {
        let wire = frame.encode()?;
        let deadline = Instant::now() + timeout;
        self.apply_timeout(timeout)?;
        self.socket
            .send(&wire)
            .map_err(|e| format!("UDP send failed on {}: {}", self.label, e))?;

        let mut buf = vec![0u8; 65_535];
        loop {
            let now = Instant::now();
            if now >= deadline {
                return Err(format!(
                    "UDP MCU frame timeout (msg_type=0x{:02x}) on {}",
                    frame.msg_type, self.label
                ));
            }
            self.apply_timeout(deadline - now)?;
            let n = self
                .socket
                .recv(&mut buf)
                .map_err(|e| format!("UDP recv failed on {}: {}", self.label, e))?;
            for rx in self.decoder.push(&buf[..n]) {
                if rx.msg_type == frame.msg_type {
                    return Ok(rx);
                }
            }
        }
    }
}

#[derive(Debug, Clone)]
struct ReplayEntry {
    tx: Vec<u8>,
    rx: Vec<u8>,
}

/// Deterministic offline transport loaded from JSONL capture records.
/// Accepts either `{"tx_hex":"...","rx_hex":"..."}` or
/// `{"request_hex":"...","response_hex":"..."}` per line.
pub struct ReplayTransport {
    entries: Vec<ReplayEntry>,
    cursor: usize,
    label: String,
}

impl ReplayTransport {
    pub fn from_jsonl_str(source_name: &str, content: &str) -> Result<Self, String> {
        let mut entries = Vec::new();
        for (idx, raw_line) in content.lines().enumerate() {
            let line = raw_line.trim();
            if line.is_empty() || line.starts_with('#') {
                continue;
            }
            let val: Value = serde_json::from_str(line)
                .map_err(|e| format!("replay line {}: invalid JSON: {}", idx + 1, e))?;
            let tx_str = val
                .get("tx_hex")
                .or_else(|| val.get("request_hex"))
                .and_then(Value::as_str)
                .ok_or_else(|| {
                    format!(
                        "replay line {}: missing string field tx_hex or request_hex",
                        idx + 1
                    )
                })?;
            let rx_str = val
                .get("rx_hex")
                .or_else(|| val.get("response_hex"))
                .and_then(Value::as_str)
                .ok_or_else(|| {
                    format!(
                        "replay line {}: missing string field rx_hex or response_hex",
                        idx + 1
                    )
                })?;
            let tx = decode_hex(tx_str)
                .map_err(|e| format!("replay line {}: bad tx hex: {}", idx + 1, e))?;
            let rx = decode_hex(rx_str)
                .map_err(|e| format!("replay line {}: bad rx hex: {}", idx + 1, e))?;
            entries.push(ReplayEntry { tx, rx });
        }

        Ok(Self {
            entries,
            cursor: 0,
            label: format!("replay:{}", source_name),
        })
    }

    pub fn from_jsonl_file(path: impl AsRef<Path>) -> Result<Self, String> {
        let path_ref = path.as_ref();
        let text = fs::read_to_string(path_ref)
            .map_err(|e| format!("read replay file {}: {}", path_ref.display(), e))?;
        Self::from_jsonl_str(&path_ref.display().to_string(), &text)
    }

    pub fn remaining(&self) -> usize {
        self.entries.len().saturating_sub(self.cursor)
    }
}

impl DiagTransport for ReplayTransport {
    fn name(&self) -> &str {
        &self.label
    }

    fn exchange(&mut self, request_payload: &[u8], _timeout: Duration) -> Result<Vec<u8>, String> {
        let entry = self.entries.get(self.cursor).ok_or_else(|| {
            format!(
                "replay exhausted on {} at index {} (tx={})",
                self.label,
                self.cursor,
                encode_hex(request_payload)
            )
        })?;
        if entry.tx != request_payload {
            return Err(format!(
                "replay mismatch on {} at index {}: expected tx={}, got tx={}",
                self.label,
                self.cursor,
                encode_hex(&entry.tx),
                encode_hex(request_payload)
            ));
        }
        self.cursor += 1;
        Ok(entry.rx.clone())
    }

    fn send_mcu_frame(&mut self, frame: &McuFrame, timeout: Duration) -> Result<McuFrame, String> {
        let wire = frame.encode()?;
        let rx_bytes = self.exchange(&wire, timeout)?;
        McuFrame::decode(&rx_bytes)
    }
}

/// Programmatic mock transport recording every sent payload and frame for tests.
pub struct MockTransport {
    label: String,
    pub sent_payloads: Vec<Vec<u8>>,
    pub sent_frames: Vec<McuFrame>,
    responses: VecDeque<Result<Vec<u8>, String>>,
    frame_responses: VecDeque<Result<McuFrame, String>>,
}

impl MockTransport {
    pub fn new(name: impl Into<String>) -> Self {
        Self {
            label: name.into(),
            sent_payloads: Vec::new(),
            sent_frames: Vec::new(),
            responses: VecDeque::new(),
            frame_responses: VecDeque::new(),
        }
    }

    pub fn push_response(&mut self, response: Vec<u8>) {
        self.responses.push_back(Ok(response));
    }

    pub fn push_error(&mut self, error: impl Into<String>) {
        self.responses.push_back(Err(error.into()));
    }

    pub fn push_frame_response(&mut self, frame: McuFrame) {
        self.frame_responses.push_back(Ok(frame));
    }

    pub fn push_frame_error(&mut self, error: impl Into<String>) {
        self.frame_responses.push_back(Err(error.into()));
    }
}

impl DiagTransport for MockTransport {
    fn name(&self) -> &str {
        &self.label
    }

    fn exchange(&mut self, request_payload: &[u8], _timeout: Duration) -> Result<Vec<u8>, String> {
        self.sent_payloads.push(request_payload.to_vec());
        self.responses
            .pop_front()
            .unwrap_or_else(|| Err(format!("mock transport '{}' response queue empty", self.label)))
    }

    fn send_mcu_frame(&mut self, frame: &McuFrame, timeout: Duration) -> Result<McuFrame, String> {
        self.sent_frames.push(frame.clone());
        if let Some(next_frame) = self.frame_responses.pop_front() {
            return next_frame;
        }
        let wire = frame.encode()?;
        let rx_bytes = self.exchange(&wire, timeout)?;
        McuFrame::decode(&rx_bytes)
    }
}

fn decode_hex(raw: &str) -> Result<Vec<u8>, String> {
    let compact: String = raw
        .trim()
        .strip_prefix("0x")
        .or_else(|| raw.trim().strip_prefix("0X"))
        .unwrap_or_else(|| raw.trim())
        .chars()
        .filter(|c| !c.is_ascii_whitespace())
        .collect();
    if compact.len() % 2 != 0 {
        return Err("odd number of hex digits".to_string());
    }
    let mut out = Vec::with_capacity(compact.len() / 2);
    let bytes = compact.as_bytes();
    for pair in bytes.chunks_exact(2) {
        let s = std::str::from_utf8(pair).map_err(|_| "non-ascii hex character".to_string())?;
        let val = u8::from_str_radix(s, 16)
            .map_err(|_| format!("invalid hex byte '{}'", s))?;
        out.push(val);
    }
    Ok(out)
}

fn encode_hex(bytes: &[u8]) -> String {
    let mut out = String::with_capacity(bytes.len() * 2);
    for &b in bytes {
        out.push_str(&format!("{:02x}", b));
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;
    use libremotion_hw::{build_dev_info_get_frame, build_mcu_pong_frame, ModuleId, DEV_INFO_CHIP_UID};
    use std::thread;

    fn sample_reply(seq: u16) -> McuFrame {
        McuFrame {
            src: ModuleId::McMcu as u8,
            dst: ModuleId::SocEmbedSys as u8,
            msg_type: 0x26,
            sub_cmd: DEV_INFO_CHIP_UID,
            seq,
            payload: b"0123456789abcdef01234567".to_vec(),
        }
    }

    #[test]
    fn baud_validation_accepts_standard_and_high_rates() {
        for &b in SUPPORTED_BAUDS {
            assert!(validate_baud(b).is_ok(), "baud {b} should be supported");
        }
        assert!(validate_baud(0).is_err());
        assert!(validate_baud(12_345).is_err());
        assert!(SerialTransport::open("/dev/definitely-nonexistent-uart", 1_152_000).is_err());
    }

    #[cfg(unix)]
    #[test]
    fn serial_transport_exchanges_raw_bytes_and_skips_unrelated_frames() {
        let mut fds = [0 as libc::c_int; 2];
        let rc = unsafe { libc::socketpair(libc::AF_UNIX, libc::SOCK_STREAM, 0, fds.as_mut_ptr()) };
        assert_eq!(rc, 0, "socketpair failed");
        unsafe {
            let flags = libc::fcntl(fds[0], libc::F_GETFL);
            libc::fcntl(fds[0], libc::F_SETFL, flags | libc::O_NONBLOCK);
        }

        let mut transport = SerialTransport {
            fd: fds[0],
            path: PathBuf::from("/dev/mock-tty"),
            baud: 1_152_000,
            label: "serial:/dev/mock-tty@1152000".to_string(),
            decoder: McuFrameDecoder::default(),
        };

        let peer_fd = fds[1];
        let req = build_dev_info_get_frame(DEV_INFO_CHIP_UID, 7);
        let expected_reply = sample_reply(7);
        let expected_reply_clone = expected_reply.clone();

        let peer = thread::spawn(move || {
            let mut buf = [0u8; 64];
            let n = unsafe { libc::read(peer_fd, buf.as_mut_ptr() as *mut libc::c_void, buf.len()) };
            assert!(n > 0);
            let pong_wire = build_mcu_pong_frame(1).encode().expect("encode pong");
            let reply_wire = expected_reply_clone.encode().expect("encode reply");
            let mut stream = vec![0xFF, 0x00];
            stream.extend_from_slice(&pong_wire);
            stream.extend_from_slice(&reply_wire);
            unsafe {
                libc::write(
                    peer_fd,
                    stream.as_ptr() as *const libc::c_void,
                    stream.len(),
                );
                libc::close(peer_fd);
            }
        });

        let got = transport
            .send_mcu_frame(&req, Duration::from_secs(2))
            .expect("frame reply");
        peer.join().expect("peer thread");
        assert_eq!(got, expected_reply);
        assert!(transport.decoder_stats().1 >= 2);
        assert_eq!(transport.baud(), 1_152_000);
        assert_eq!(transport.path(), Path::new("/dev/mock-tty"));
    }

    #[test]
    fn udp_bridge_transport_roundtrips_frames() {
        let server = UdpSocket::bind("127.0.0.1:0").expect("bind loopback udp");
        let addr = server.local_addr().expect("local_addr");
        let expected = sample_reply(9);
        let expected_wire = expected.encode().expect("encode expected");
        let handle = thread::spawn(move || {
            let mut buf = [0u8; 256];
            let (n, peer) = server.recv_from(&mut buf).expect("recv_from");
            assert!(n > 0);
            server.send_to(&expected_wire, peer).expect("send_to");
        });

        let mut tx = UdpBridgeTransport::connect(&addr.to_string()).expect("connect udp");
        assert!(tx.local_addr().is_ok());
        assert_eq!(tx.remote_addr(), addr);
        let req = build_dev_info_get_frame(DEV_INFO_CHIP_UID, 9);
        let got = tx
            .send_mcu_frame(&req, Duration::from_secs(2))
            .expect("udp frame exchange");
        handle.join().expect("udp server");
        assert_eq!(got, expected);
    }

    #[test]
    fn replay_transport_supports_both_jsonl_schemas_and_detects_mismatch() {
        let req = build_dev_info_get_frame(DEV_INFO_CHIP_UID, 3);
        let req_wire = req.encode().expect("encode req");
        let resp = sample_reply(3);
        let resp_wire = resp.encode().expect("encode resp");

        let jsonl = format!(
            "# comment line\n{{\"tx_hex\":\"0x01 02\",\"rx_hex\":\"aa bb\"}}\n{{\"request_hex\":\"{}\",\"response_hex\":\"{}\"}}\n",
            encode_hex(&req_wire),
            encode_hex(&resp_wire)
        );
        let mut replay = ReplayTransport::from_jsonl_str("mem", &jsonl).expect("parse jsonl");
        assert_eq!(replay.remaining(), 2);
        assert_eq!(
            replay.exchange(&[0x01, 0x02], Duration::from_millis(50)).expect("first"),
            vec![0xAA, 0xBB]
        );
        assert_eq!(
            replay.send_mcu_frame(&req, Duration::from_millis(50)).expect("second"),
            resp
        );
        assert_eq!(replay.remaining(), 0);
        assert!(replay.exchange(&[0x00], Duration::from_millis(50)).is_err());

        let mut mismatch = ReplayTransport::from_jsonl_str("mem2", "{\"tx_hex\":\"01\",\"rx_hex\":\"02\"}")
            .expect("parse");
        assert!(mismatch.exchange(&[0xFF], Duration::from_millis(50)).is_err());
    }

    #[test]
    fn mock_transport_records_payloads_and_frames() {
        let mut mock = MockTransport::new("mock-bus");
        mock.push_response(vec![0xDE, 0xAD]);
        let req = build_dev_info_get_frame(DEV_INFO_CHIP_UID, 1);
        let resp = sample_reply(1);
        mock.push_frame_response(resp.clone());

        assert_eq!(mock.name(), "mock-bus");
        assert_eq!(
            mock.exchange(&[0x01, 0x03], Duration::from_millis(10))
                .expect("raw exchange"),
            vec![0xDE, 0xAD]
        );
        assert_eq!(
            mock.send_mcu_frame(&req, Duration::from_millis(10))
                .expect("frame exchange"),
            resp
        );
        assert_eq!(mock.sent_payloads, vec![vec![0x01, 0x03]]);
        assert_eq!(mock.sent_frames, vec![req]);
    }
}
