use std::fs::OpenOptions;
use std::io;
use std::os::unix::fs::OpenOptionsExt;
use std::os::unix::io::AsRawFd;
use std::path::Path;

pub const DEFAULT_MCU_DATA_UART: &str = "/dev/ttyS2";
pub const DEFAULT_MCU_LOG_UART: &str = "/dev/ttyS3";
pub const DEFAULT_MCU_BAUD: u32 = 1_152_000;

pub const FRAME_MAGIC: [u8; 2] = [0xA5, 0x5A]; // 0x5AA5 little-endian
pub const FRAME_HEADER_LEN: usize = 10;
pub const FRAME_CRC_LEN: usize = 2;
pub const FRAME_OVERHEAD: usize = FRAME_HEADER_LEN + FRAME_CRC_LEN;
pub const MAX_PAYLOAD_LEN: usize = 5120;

pub const MSG_TYPE_MCU_RESET_NOTICE: u8 = 0x03;
pub const MSG_TYPE_DEV_INFO_GET: u8 = 0x26;
pub const MSG_TYPE_MCU_PING: u8 = 0x2B;
/// STM32H5 power-off notification (`embed_service` `0x417378`, `1-MNGMcuH5.bin` `0x08027490`).
pub const MSG_TYPE_MCU_POWEROFF_INFORM: u8 = 0x4C;
/// Headlamp brightness command (`headlamp_ctrl_multimode`, DDS -> MCU, 1-byte `0..=100`).
pub const MSG_TYPE_HEADLAMP_CTRL_MULTIMODE: u8 = 0xAF;
/// Horizon X5 SoC GPIO controlling the headlamp (`multimedia/headlamp_server.c`, `0x163`).
pub const HEADLAMP_GPIO_NUM: u32 = 355;
pub const MSG_TYPE_MSGBUS_HEARTBEAT: u8 = 0xCE;
pub const SUB_CMD_MCU_PING: u8 = 0x01;
pub const SUB_CMD_HEARTBEAT_REQ: u8 = 0x00;
pub const SUB_CMD_HEARTBEAT_ACK: u8 = 0x01;
pub const MCU_PING_MAGIC_BYTE: u8 = 0x23;
/// Updated from 92 -> 94 in Mammotion `2.3.35.18` `io_map.json`.
pub const MSG_TYPE_PERCEPTION_PERSON_RESULT: u8 = 94;

pub const DEV_INFO_IOT_PRODUCT_KEY: u8 = 0x10;
pub const DEV_INFO_IOT_PRODUCT_SECRET: u8 = 0x11;
pub const DEV_INFO_IOT_DEVICE_NAME: u8 = 0x12;
pub const DEV_INFO_IOT_DEVICE_SECRET: u8 = 0x13;
pub const DEV_INFO_CHIP_UID: u8 = 0x32;

/// Verified module IDs from `libagl_capi.so` (`0x7cb20`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(u8)]
pub enum ModuleId {
    Esp32Device = 0x00,
    McMcu = 0x01,
    LeftMotor = 0x02,
    RightMotor = 0x03,
    BaseStationRtk = 0x04,
    DeviceRtk = 0x05,
    McuUsbHost = 0x06,
    MobileApp = 0x07,
    IotServer = 0x08,
    BmsDevice = 0x09,
    SocProxyLog = 0x0A,
    SocProxyData = 0x0B,
    SocFota = 0x0C,
    SocPdt = 0x0D,
    PcPdt = 0x0E,
    SocEmbedSys = 0x0F,
    SocBlackbox = 0x10,
    Navigation = 0x11,
    Localization = 0x12,
    Perception = 0x13,
    Stm32Lora = 0x14,
    Multimedia = 0x15,
    CollectorMotor = 0x16,
    Pmu = 0x17,
    Keyboard = 0x18,
    BmsBackup = 0x19,
    SocSensorSys = 0x1A,
    SocPdtLog = 0x1B,
    McuPdtLog = 0x1C,
    IotCtrl = 0x1D,
    LidarE1 = 0x1E,
    EmbedService = 0x1F,
    Mnet4g = 0x20,
    FourthMotor = 0x21,
    Lidar = 0x22,
}

/// Wire frame matching `libagl_capi.so::msg_frame_encap` (`0x46bb4`) and `decap` (`0x46f2c`):
/// `[0..2] = 0xA5 0x5A`, `[2] = src`, `[3] = dst`, `[4] = msg_type`, `[5] = sub_cmd`,
/// `[6..8] = len (LE)`, `[8..10] = seq (LE)`, `[10..10+len] = payload`, `[10+len..12+len] = crc16 (LE)`.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct McuFrame {
    pub src: u8,
    pub dst: u8,
    pub msg_type: u8,
    pub sub_cmd: u8,
    pub seq: u16,
    pub payload: Vec<u8>,
}

impl McuFrame {
    pub fn encode(&self) -> Result<Vec<u8>, String> {
        if self.payload.len() > MAX_PAYLOAD_LEN {
            return Err(format!(
                "MCU frame payload {} exceeds max {}",
                self.payload.len(),
                MAX_PAYLOAD_LEN
            ));
        }
        let len = self.payload.len() as u16;
        let mut out = Vec::with_capacity(FRAME_OVERHEAD + self.payload.len());
        out.extend_from_slice(&FRAME_MAGIC);
        out.push(self.src);
        out.push(self.dst);
        out.push(self.msg_type);
        out.push(self.sub_cmd);
        out.extend_from_slice(&len.to_le_bytes());
        out.extend_from_slice(&self.seq.to_le_bytes());
        out.extend_from_slice(&self.payload);
        let crc = crc16_modbus(&out);
        out.extend_from_slice(&crc.to_le_bytes());
        Ok(out)
    }

    pub fn decode(raw: &[u8]) -> Result<Self, String> {
        if raw.len() < FRAME_OVERHEAD {
            return Err("frame too short".to_string());
        }
        if raw[0..2] != FRAME_MAGIC {
            return Err("bad frame magic".to_string());
        }
        let len = u16::from_le_bytes([raw[6], raw[7]]) as usize;
        if raw.len() != FRAME_OVERHEAD + len {
            return Err(format!(
                "length mismatch: expected {}, got {}",
                FRAME_OVERHEAD + len,
                raw.len()
            ));
        }
        let crc_offset = FRAME_HEADER_LEN + len;
        let stored = u16::from_le_bytes([raw[crc_offset], raw[crc_offset + 1]]);
        let computed = crc16_modbus(&raw[..crc_offset]);
        if stored != computed {
            return Err(format!(
                "CRC-16/MODBUS mismatch: stored 0x{:04x}, computed 0x{:04x}",
                stored, computed
            ));
        }
        Ok(Self {
            src: raw[2],
            dst: raw[3],
            msg_type: raw[4],
            sub_cmd: raw[5],
            seq: u16::from_le_bytes([raw[8], raw[9]]),
            payload: raw[FRAME_HEADER_LEN..crc_offset].to_vec(),
        })
    }
}

/// Build a `DEV_INFO_GET` (`0x26`) request frame matching `system_io::_dev_info_get_self`.
pub fn build_dev_info_get_frame(sub_cmd: u8, seq: u16) -> McuFrame {
    McuFrame {
        src: ModuleId::SocEmbedSys as u8,
        dst: ModuleId::McMcu as u8,
        msg_type: MSG_TYPE_DEV_INFO_GET,
        sub_cmd,
        seq,
        payload: Vec::new(),
    }
}

/// Parse a `DEV_INFO_GET` (`0x26`) response payload matching `system_io::_dev_info_get_self` (`0x42a3a8`).
/// `DEV_INFO_CHIP_UID` (`0x32`) returns 24 ASCII hex characters directly without a length byte;
/// `0x10..=0x13` return `[len: i8, ascii_bytes...]`.
pub fn parse_dev_info_response(sub_cmd: u8, payload: &[u8]) -> Option<String> {
    if payload.is_empty() {
        return None;
    }
    if sub_cmd == DEV_INFO_CHIP_UID {
        let end = payload
            .iter()
            .position(|&b| b == 0)
            .unwrap_or(payload.len());
        let text = std::str::from_utf8(&payload[..end]).ok()?.trim();
        if text.len() == 24 && text.bytes().all(|b| b.is_ascii_hexdigit()) {
            return Some(text.to_ascii_lowercase());
        }
        return None;
    }
    let len = payload[0] as i8;
    if len <= 0 {
        return None;
    }
    let len_u = len as usize;
    if 1 + len_u > payload.len() {
        return None;
    }
    let text = std::str::from_utf8(&payload[1..1 + len_u]).ok()?.trim();
    if text.is_empty() {
        None
    } else {
        Some(text.to_string())
    }
}

/// Build an STM32H5 keepalive pong frame (`0x2B`, sub_cmd `0x01`, payload `[0x23]`) matching `mcuproxy`.
pub fn build_mcu_pong_frame(seq: u16) -> McuFrame {
    McuFrame {
        src: ModuleId::SocProxyData as u8,
        dst: ModuleId::McMcu as u8,
        msg_type: MSG_TYPE_MCU_PING,
        sub_cmd: SUB_CMD_MCU_PING,
        seq,
        payload: vec![MCU_PING_MAGIC_BYTE],
    }
}

/// Build an ack frame for `MSG_TYPE_MSGBUS_HEARTBEAT` (`0xCE`, sub_cmd `0x00` -> `0x01`),
/// matching `mcuproxy` handler at `0x4031a0`.
pub fn build_msgbus_heartbeat_ack(req: &McuFrame) -> McuFrame {
    McuFrame {
        src: req.dst,
        dst: req.src,
        msg_type: MSG_TYPE_MSGBUS_HEARTBEAT,
        sub_cmd: SUB_CMD_HEARTBEAT_ACK,
        seq: req.seq,
        payload: Vec::new(),
    }
}

/// Build an async ack frame for `MSG_TYPE_MCU_POWEROFF_INFORM` (`0x4C`),
/// matching `embed_service` `msgbus_async_ack` (`0x4174bc`) so STM32H5 logs
/// `[INFO] Inform poweroff OK` before cutting DC power.
pub fn build_mcu_poweroff_ack(req: &McuFrame) -> McuFrame {
    McuFrame {
        src: req.dst,
        dst: req.src,
        msg_type: MSG_TYPE_MCU_POWEROFF_INFORM,
        sub_cmd: req.sub_cmd,
        seq: req.seq,
        payload: Vec::new(),
    }
}

/// CRC-16/MODBUS (init 0xFFFF, reflected poly 0xA001, xorout 0x0000).
/// Matches `libagl_capi.so` at `0x45b50`.
pub fn crc16_modbus(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= b as u16;
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0xA001;
            } else {
                crc >>= 1;
            }
        }
    }
    crc
}

/// Streaming decoder that resynchronizes on magic bytes or CRC errors.
#[derive(Default)]
pub struct McuFrameDecoder {
    buf: Vec<u8>,
    pub crc_errors: u64,
    pub resync_bytes: u64,
}

impl McuFrameDecoder {
    pub fn push(&mut self, bytes: &[u8]) -> Vec<McuFrame> {
        self.buf.extend_from_slice(bytes);
        let mut frames = Vec::new();

        loop {
            let Some(pos) = self.buf.windows(2).position(|w| w == FRAME_MAGIC) else {
                let keep = usize::from(self.buf.last() == Some(&FRAME_MAGIC[0]));
                let drop_count = self.buf.len().saturating_sub(keep);
                if drop_count > 0 {
                    self.resync_bytes += drop_count as u64;
                    self.buf.drain(..drop_count);
                }
                break;
            };

            if pos > 0 {
                self.resync_bytes += pos as u64;
                self.buf.drain(..pos);
            }

            if self.buf.len() < FRAME_HEADER_LEN {
                break;
            }

            let len = u16::from_le_bytes([self.buf[6], self.buf[7]]) as usize;
            if len > MAX_PAYLOAD_LEN {
                self.crc_errors += 1;
                self.resync_bytes += 1;
                self.buf.drain(..1);
                continue;
            }

            let total = FRAME_OVERHEAD + len;
            if self.buf.len() < total {
                break;
            }

            match McuFrame::decode(&self.buf[..total]) {
                Ok(frame) => {
                    frames.push(frame);
                    self.buf.drain(..total);
                }
                Err(_) => {
                    self.crc_errors += 1;
                    self.resync_bytes += 1;
                    self.buf.drain(..1);
                }
            }
        }

        frames
    }
}

/// Open a raw 8N1 non-blocking UART file handle on Linux/macOS using termios.
pub fn open_raw_uart(path: &Path, baud: u32) -> io::Result<std::fs::File> {
    let file = OpenOptions::new()
        .read(true)
        .write(true)
        .custom_flags(libc::O_NONBLOCK | libc::O_NOCTTY)
        .open(path)?;
    let fd = file.as_raw_fd();
    configure_raw_uart(fd, baud)?;
    Ok(file)
}

fn configure_raw_uart(fd: libc::c_int, baud: u32) -> io::Result<()> {
    // Set O_NONBLOCK so the daemon never stalls when UART is silent.
    unsafe {
        let flags = libc::fcntl(fd, libc::F_GETFL);
        if flags >= 0 {
            let _ = libc::fcntl(fd, libc::F_SETFL, flags | libc::O_NONBLOCK);
        }

        let mut tio: libc::termios = std::mem::zeroed();
        if libc::tcgetattr(fd, &mut tio) != 0 {
            return Err(io::Error::last_os_error());
        }
        libc::cfmakeraw(&mut tio);
        tio.c_cflag |= libc::CLOCAL | libc::CREAD;
        tio.c_cflag &= !(libc::PARENB | libc::CSTOPB | libc::CSIZE);
        tio.c_cflag |= libc::CS8;
        tio.c_cc[libc::VMIN] = 0;
        tio.c_cc[libc::VTIME] = 0;

        #[cfg(target_os = "linux")]
        {
            let speed: libc::speed_t = match baud {
                115_200 => libc::B115200,
                921_600 => libc::B921600,
                1_152_000 => libc::B1152000,
                4_000_000 => libc::B4000000,
                _ => {
                    return Err(io::Error::new(
                        io::ErrorKind::InvalidInput,
                        format!("unsupported Linux UART baud {}", baud),
                    ));
                }
            };
            if libc::cfsetspeed(&mut tio, speed) != 0 {
                return Err(io::Error::last_os_error());
            }
        }

        #[cfg(not(target_os = "linux"))]
        {
            let _ = baud;
        }

        if libc::tcsetattr(fd, libc::TCSANOW, &tio) != 0 {
            return Err(io::Error::last_os_error());
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn modbus_crc_known_vector() {
        assert_eq!(crc16_modbus(b"123456789"), 0x4B37);
    }

    #[test]
    fn mcu_frame_roundtrip_and_resync() {
        let frame = McuFrame {
            src: ModuleId::SocEmbedSys as u8,
            dst: ModuleId::McMcu as u8,
            msg_type: 0x34,
            sub_cmd: 0x01,
            seq: 42,
            payload: vec![0x01, 0x02, 0x03, 0x04],
        };
        let encoded = frame.encode().expect("encode");
        assert_eq!(&encoded[0..6], &[0xA5, 0x5A, 0x0F, 0x01, 0x34, 0x01]);
        assert_eq!(encoded.len(), frame.payload.len() + FRAME_OVERHEAD);

        let mut dec = McuFrameDecoder::default();
        let mut noisy = vec![0xFF, 0x00, 0xA5, 0x11]; // garbage prefix
        noisy.extend_from_slice(&encoded[..5]);
        assert!(dec.push(&noisy).is_empty());
        let out = dec.push(&encoded[5..]);
        assert_eq!(out, vec![frame]);
        assert!(dec.resync_bytes >= 4);
    }

    #[test]
    fn dev_info_get_and_ping_pong_helpers() {
        let req = build_dev_info_get_frame(DEV_INFO_CHIP_UID, 9);
        let wire = req.encode().expect("encode dev_info_get");
        assert_eq!(&wire[2..6], &[ModuleId::SocEmbedSys as u8, ModuleId::McMcu as u8, 0x26, 0x32]);

        let uid_payload = b"0123456789ABCDEF01234567\0\0";
        assert_eq!(
            parse_dev_info_response(DEV_INFO_CHIP_UID, uid_payload).as_deref(),
            Some("0123456789abcdef01234567")
        );
        assert_eq!(parse_dev_info_response(DEV_INFO_CHIP_UID, b"0x3281deadbeef"), None);

        let mut pk_payload = vec![6u8];
        pk_payload.extend_from_slice(b"PK1234");
        assert_eq!(
            parse_dev_info_response(DEV_INFO_IOT_PRODUCT_KEY, &pk_payload).as_deref(),
            Some("PK1234")
        );
        assert_eq!(parse_dev_info_response(DEV_INFO_IOT_PRODUCT_KEY, &[0xFE]), None);

        let pong = build_mcu_pong_frame(12);
        let pong_wire = pong.encode().expect("encode pong");
        assert_eq!(&pong_wire[2..6], &[ModuleId::SocProxyData as u8, ModuleId::McMcu as u8, 0x2B, 0x01]);
        assert_eq!(pong.payload, vec![MCU_PING_MAGIC_BYTE]);

        let hb_req = McuFrame {
            src: ModuleId::McMcu as u8,
            dst: ModuleId::SocProxyData as u8,
            msg_type: MSG_TYPE_MSGBUS_HEARTBEAT,
            sub_cmd: SUB_CMD_HEARTBEAT_REQ,
            seq: 77,
            payload: vec![],
        };
        let hb_ack = build_msgbus_heartbeat_ack(&hb_req);
        assert_eq!(hb_ack.src, ModuleId::SocProxyData as u8);
        assert_eq!(hb_ack.dst, ModuleId::McMcu as u8);
        assert_eq!(hb_ack.msg_type, MSG_TYPE_MSGBUS_HEARTBEAT);
        assert_eq!(hb_ack.sub_cmd, SUB_CMD_HEARTBEAT_ACK);
        assert_eq!(hb_ack.seq, 77);
        assert!(hb_ack.payload.is_empty());

        let poff_req = McuFrame {
            src: ModuleId::McMcu as u8,
            dst: ModuleId::EmbedService as u8,
            msg_type: MSG_TYPE_MCU_POWEROFF_INFORM,
            sub_cmd: 0x00,
            seq: 99,
            payload: vec![],
        };
        let poff_ack = build_mcu_poweroff_ack(&poff_req);
        assert_eq!(poff_ack.src, ModuleId::EmbedService as u8);
        assert_eq!(poff_ack.dst, ModuleId::McMcu as u8);
        assert_eq!(poff_ack.msg_type, MSG_TYPE_MCU_POWEROFF_INFORM);
        assert_eq!(poff_ack.sub_cmd, 0x00);
        assert_eq!(poff_ack.seq, 99);
        assert!(poff_ack.payload.is_empty());
    }
}
