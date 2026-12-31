use crate::ota::descramble;
use crate::transport::DiagTransport;
use libremotion_mammotion::crypto::{hex_encode_lower, sha256};
use serde::Serialize;
use std::collections::BTreeMap;
use std::path::Path;
use std::time::Duration;

// LubaBaseStationUpgrade / msgbus protocol constants (verified from msgbus/__init__.pyc
// and client/worker.pyc bytecode in bmilleare/luba-rtk-linux).
pub const MSGBUS_SYNC: [u8; 2] = [0xA5, 0x5A];
pub const MSGBUS_HEADER_LEN: usize = 10;
pub const DEV_USB_HOST: u8 = 6;
pub const DEV_BASE_STATION: u8 = 4;
pub const CMD_LORA_BRIDGE: u8 = 0xC3;
pub const CMD_FW_UPGRADE: u8 = 0xC4;
pub const CMD_GET_VERSION: u8 = 0xC5;
pub const SERIAL_BAUD_PRIMARY: u32 = 230_400;
pub const SERIAL_BAUD_FALLBACK: u32 = 115_200;

// XMODEM-1K framing used inside the 0xC4 firmware transfer state machine.
pub const XMODEM_STX: u8 = 0x02;
pub const XMODEM_EOT: u8 = 0x04;
pub const XMODEM_ACK: u8 = 0x06;
pub const XMODEM_NAK: u8 = 0x15;
pub const XMODEM_READY_C: u8 = 0x43;
pub const XMODEM_CHUNK_SIZE: usize = 1024;
pub const XMODEM_PAD_BYTE: u8 = 0x00;
pub const MAX_CHUNK_RETRIES: usize = 10;
pub const MAX_EOT_RETRIES: usize = 3;

// STM32G0 memory layout for LUBA1 RTK base station application images.
pub const STM32G0_SRAM_START: u32 = 0x2000_0000;
pub const STM32G0_SRAM_END: u32 = 0x2000_9000;
pub const STM32G0_BOOTLOADER_START: u32 = 0x0800_0000;
pub const STM32G0_APP_START: u32 = 0x0800_2000;
pub const STM32G0_APP_END: u32 = 0x0802_0000;

// Ve2mrx/mammotion-rtk-lora physical & link constants (US 902-928 MHz RTK3 / RBS03).
pub const LORA_SF: u8 = 7;
pub const LORA_BW_HZ: u32 = 250_000;
pub const LORA_CR_DENOM: u8 = 5;
pub const LORA_SYNC_WORD: u8 = 0x12;
pub const LORA_PREAMBLE_LEN: u16 = 16;
pub const LORA_HOP_CHANNELS: usize = 25;
pub const LORA_CHANNEL_STEP_HZ: u32 = 1_000_000;
pub const LORA_DWELL_MS: u32 = 600;
pub const LORA_CYCLE_MS: u32 = 15_000;
pub const LORA_US_BASE_FREQ_HZ: u32 = 902_616_000;
pub const LORA_MAX_FRAME_LEN: usize = 231;
pub const LORA_ADDR_HDR_LEN: usize = 4;
pub const LORA_CRC_TRAILER_LEN: usize = 2;
pub const LORA_BEACON_MARKER: [u8; 4] = [0x55, 0x55, 0x00, 0x40];
pub const LORA_BEACON_LEN: usize = 21;
pub const LORA_CONTAINER_MAGIC: [u8; 2] = [0xA5, 0x5A];
pub const LORA_CONTAINER_HDR_LEN: usize = 10;
pub const LORA_TYPE_OTHER: u8 = 0x00;
pub const LORA_TYPE_RTCM3: u8 = 0x01;
pub const RTCM3_MAX_FRAME_LEN: usize = 1029;

/// CRC16/MODBUS (reflected poly 0xA001, init 0xFFFF, no final XOR).
///
/// Used by both Mammotion's msgbus framing (little-endian trailer) and the
/// RTK3 LoRa frame layer (little-endian trailer).
pub fn crc16_modbus(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= u16::from(b);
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

/// CRC16-CCITT/XMODEM (poly 0x1021, init 0x0000, non-reflected, no final XOR).
///
/// Used by `BaseMcuUpgradeWorker.transmit_file` for 1024-byte XMODEM-1K blocks
/// (emitted big-endian after the 1024 data bytes).
pub fn crc16_xmodem(data: &[u8]) -> u16 {
    let mut crc: u16 = 0x0000;
    for &b in data {
        crc ^= u16::from(b) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    crc
}

/// Qualcomm CRC-24Q (polynomial 0x1864CFB, init 0x000000) used by RTCM3 frames.
pub fn crc24q(data: &[u8]) -> u32 {
    let mut crc: u32 = 0;
    for &b in data {
        crc ^= u32::from(b) << 16;
        for _ in 0..8 {
            crc <<= 1;
            if (crc & 0x0100_0000) != 0 {
                crc ^= 0x0186_4CFB;
            }
        }
    }
    crc & 0x00FF_FFFF
}

/// Decoded Mammotion msgbus frame.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct MsgbusFrame {
    pub src: u8,
    pub dst: u8,
    pub cmd: u8,
    pub sub: u8,
    pub seq: u16,
    pub payload: Vec<u8>,
}

/// Encode a Mammotion msgbus frame with CRC16/MODBUS little-endian trailer.
pub fn encode_msgbus_frame(
    src: u8,
    dst: u8,
    cmd: u8,
    sub: u8,
    seq: u16,
    payload: &[u8],
) -> Vec<u8> {
    let len_bytes = (payload.len() as u16).to_le_bytes();
    let seq_bytes = seq.to_le_bytes();
    let mut frame = Vec::with_capacity(MSGBUS_HEADER_LEN + payload.len() + 2);
    frame.extend_from_slice(&MSGBUS_SYNC);
    frame.push(src);
    frame.push(dst);
    frame.push(cmd);
    frame.push(sub);
    frame.extend_from_slice(&len_bytes);
    frame.extend_from_slice(&seq_bytes);
    frame.extend_from_slice(payload);
    let crc = crc16_modbus(&frame);
    frame.extend_from_slice(&crc.to_le_bytes());
    frame
}

/// Decode and CRC-verify a Mammotion msgbus frame.
pub fn decode_msgbus_frame(data: &[u8]) -> Result<MsgbusFrame, String> {
    let start = data
        .windows(2)
        .position(|w| w == MSGBUS_SYNC)
        .ok_or_else(|| "msgbus sync A5 5A not found".to_string())?;
    let buf = &data[start..];
    if buf.len() < MSGBUS_HEADER_LEN + 2 {
        return Err("msgbus frame shorter than minimum header + CRC".to_string());
    }
    let payload_len = u16::from_le_bytes([buf[6], buf[7]]) as usize;
    let total = MSGBUS_HEADER_LEN + payload_len + 2;
    if buf.len() < total {
        return Err(format!(
            "truncated msgbus frame: need {total} bytes, got {}",
            buf.len()
        ));
    }
    let expected = u16::from_le_bytes([buf[total - 2], buf[total - 1]]);
    let actual = crc16_modbus(&buf[..total - 2]);
    if actual != expected {
        return Err(format!(
            "msgbus CRC16/MODBUS mismatch: expected 0x{expected:04x}, got 0x{actual:04x}"
        ));
    }
    Ok(MsgbusFrame {
        src: buf[2],
        dst: buf[3],
        cmd: buf[4],
        sub: buf[5],
        seq: u16::from_le_bytes([buf[8], buf[9]]),
        payload: buf[MSGBUS_HEADER_LEN..MSGBUS_HEADER_LEN + payload_len].to_vec(),
    })
}

/// Build one 1029-byte XMODEM-1K packet (`STX`, block, complement, 1024-byte
/// payload zero-padded as in the vendor updater, big-endian CRC16-XMODEM).
pub fn build_xmodem_1k_packet(block_num: u8, chunk: &[u8]) -> Vec<u8> {
    let mut pkt = Vec::with_capacity(3 + XMODEM_CHUNK_SIZE + 2);
    pkt.push(XMODEM_STX);
    pkt.push(block_num);
    pkt.push(!block_num);
    let mut data = [XMODEM_PAD_BYTE; XMODEM_CHUNK_SIZE];
    let take = chunk.len().min(XMODEM_CHUNK_SIZE);
    data[..take].copy_from_slice(&chunk[..take]);
    pkt.extend_from_slice(&data);
    let crc = crc16_xmodem(&data);
    pkt.extend_from_slice(&crc.to_be_bytes());
    pkt
}

/// Result of a safe read-only `0xC5` version probe.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct RtkProbeReport {
    pub transport: String,
    pub command_hex: String,
    pub raw_reply_hex: String,
    pub version: String,
}

fn extract_version_reply(raw: &[u8]) -> Result<String, String> {
    let payload = if let Ok(frame) = decode_msgbus_frame(raw) {
        frame.payload
    } else {
        raw.to_vec()
    };
    // Vendor data_handler ignores bare ACK (0x06) and strips one trailing byte.
    let mut slice = payload.as_slice();
    if slice == [XMODEM_ACK] || slice.is_empty() {
        return Err("station returned ACK or empty payload without version text".to_string());
    }
    if slice.len() > 1 && matches!(slice.last(), Some(0x00 | 0x06 | b'\n' | b'\r')) {
        slice = &slice[..slice.len() - 1];
    }
    let cleaned: Vec<u8> = slice
        .iter()
        .copied()
        .filter(|&b| b != 0x00 && b != XMODEM_ACK)
        .collect();
    if cleaned.is_empty() {
        return Err("version reply contained no printable bytes".to_string());
    }
    let text = String::from_utf8_lossy(&cleaned).trim().to_string();
    if text.is_empty() {
        return Err("version reply trimmed to empty string".to_string());
    }
    Ok(text)
}

/// Safe read-only RTK base-station probe (sends command `0xC5` only, never `0xC4`).
pub fn rtk_probe(
    transport: &mut dyn DiagTransport,
    timeout: Duration,
) -> Result<RtkProbeReport, String> {
    let req = encode_msgbus_frame(
        DEV_USB_HOST,
        DEV_BASE_STATION,
        CMD_GET_VERSION,
        0,
        0,
        &[0x00],
    );
    let reply = transport.exchange(&req, timeout)?;
    let version = extract_version_reply(&reply)?;
    Ok(RtkProbeReport {
        transport: transport.name().to_string(),
        command_hex: hex_encode_lower(&req),
        raw_reply_hex: hex_encode_lower(&reply),
        version,
    })
}

/// Validation result for an STM32G0 RTK base-station application image.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct RtkImageValidation {
    pub image_size: usize,
    pub sha256: String,
    pub was_descrambled: bool,
    pub initial_sp: u32,
    pub reset_handler: u32,
    pub reset_addr: u32,
    #[serde(skip)]
    pub image_bytes: Vec<u8>,
}

/// Validate an RTK base-station STM32G0 application image.
///
/// Automatically descrambles `ATO?` containers (stripping the 0x20-byte header)
/// before checking the Cortex-M vector table. Rejects images targeting the
/// bootloader range (`0x08000000..0x08002000`) or carrying an out-of-range SP.
pub fn validate_rtk_app_image(bytes: &[u8]) -> Result<RtkImageValidation, String> {
    let (image_bytes, was_descrambled) = if bytes.starts_with(b"ATO") {
        if bytes.len() <= 0x20 {
            return Err("ATO image too short to hold 0x20-byte header and vector table".to_string());
        }
        (descramble(bytes)[0x20..].to_vec(), true)
    } else {
        (bytes.to_vec(), false)
    };

    if image_bytes.len() < 16 {
        return Err(format!(
            "RTK image too small for Cortex-M vector table ({} bytes)",
            image_bytes.len()
        ));
    }

    let initial_sp = u32::from_le_bytes([
        image_bytes[0],
        image_bytes[1],
        image_bytes[2],
        image_bytes[3],
    ]);
    let reset_handler = u32::from_le_bytes([
        image_bytes[4],
        image_bytes[5],
        image_bytes[6],
        image_bytes[7],
    ]);

    if !(STM32G0_SRAM_START..=STM32G0_SRAM_END).contains(&initial_sp) || (initial_sp & 0x3) != 0 {
        return Err(format!(
            "invalid STM32G0 initial_sp 0x{initial_sp:08x} (expected 4-byte aligned in 0x{STM32G0_SRAM_START:08x}..=0x{STM32G0_SRAM_END:08x})"
        ));
    }
    if (reset_handler & 1) == 0 {
        return Err(format!(
            "invalid STM32G0 reset_handler 0x{reset_handler:08x} (Thumb bit 0 must be set)"
        ));
    }
    let reset_addr = reset_handler & !1;
    if (STM32G0_BOOTLOADER_START..STM32G0_APP_START).contains(&reset_addr) {
        return Err(format!(
            "refusing bootloader-range image: reset_handler 0x{reset_handler:08x} targets 0x08000000..0x08002000 instead of app slot 0x08002000..0x08020000"
        ));
    }
    if !(STM32G0_APP_START..STM32G0_APP_END).contains(&reset_addr) {
        return Err(format!(
            "invalid STM32G0 app reset_handler 0x{reset_handler:08x} (expected address in 0x{STM32G0_APP_START:08x}..0x{STM32G0_APP_END:08x})"
        ));
    }
    let digest = hex_encode_lower(&sha256(&image_bytes));
    Ok(RtkImageValidation {
        image_size: image_bytes.len(),
        sha256: digest,
        was_descrambled,
        initial_sp,
        reset_handler,
        reset_addr,
        image_bytes,
    })
}

/// Summary of an RTK `0xC4` + XMODEM-1K flash attempt or dry run.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct RtkFlashReport {
    pub transport: String,
    pub dry_run: bool,
    pub executed: bool,
    pub image_size: usize,
    pub sha256: String,
    pub was_descrambled: bool,
    pub initial_sp: u32,
    pub reset_handler: u32,
    pub total_chunks: usize,
    pub chunks_sent: usize,
    pub retries: usize,
    pub eot_acked: bool,
}

fn reply_contains_byte(reply: &[u8], target: u8) -> bool {
    if reply.contains(&target) {
        return true;
    }
    if let Ok(frame) = decode_msgbus_frame(reply) {
        return frame.payload.contains(&target);
    }
    false
}

/// Flash an STM32G0 RTK base-station firmware image using the verified `0xC4` +
/// XMODEM-1K state machine.
///
/// Always validates the vector table first. Refuses live writes when
/// `!dry_run && !confirmed_yes`.
pub fn rtk_flash(
    transport: &mut dyn DiagTransport,
    firmware_bytes: &[u8],
    dry_run: bool,
    confirmed_yes: bool,
) -> Result<RtkFlashReport, String> {
    let val = validate_rtk_app_image(firmware_bytes)?;
    let total_chunks = (val.image_bytes.len() + XMODEM_CHUNK_SIZE - 1) / XMODEM_CHUNK_SIZE;

    if dry_run {
        return Ok(RtkFlashReport {
            transport: transport.name().to_string(),
            dry_run: true,
            executed: false,
            image_size: val.image_size,
            sha256: val.sha256,
            was_descrambled: val.was_descrambled,
            initial_sp: val.initial_sp,
            reset_handler: val.reset_handler,
            total_chunks,
            chunks_sent: 0,
            retries: 0,
            eot_acked: false,
        });
    }

    if !confirmed_yes {
        return Err(
            "refusing live RTK flash without explicit confirmation (--yes); run with --dry-run first"
                .to_string(),
        );
    }

    // Step 1: send 0xC4 prepare command and wait for 'C' (0x43).
    let prepare = encode_msgbus_frame(
        DEV_USB_HOST,
        DEV_BASE_STATION,
        CMD_FW_UPGRADE,
        0,
        0,
        &[0x00],
    );
    let prep_reply = transport.exchange(&prepare, Duration::from_secs(10))?;
    if !reply_contains_byte(&prep_reply, XMODEM_READY_C) {
        return Err(format!(
            "RTK upgrade prepare (0xC4) did not return 'C' (0x43); got {}",
            hex_encode_lower(&prep_reply)
        ));
    }

    // Step 2: transmit 1024-byte zero-padded STX packets with big-endian CRC16-XMODEM.
    let mut blk: u8 = 0;
    let mut chunks_sent = 0usize;
    let mut retries = 0usize;
    for chunk in val.image_bytes.chunks(XMODEM_CHUNK_SIZE) {
        blk = blk.wrapping_add(1);
        let pkt = build_xmodem_1k_packet(blk, chunk);
        let mut acked = false;
        for attempt in 0..=MAX_CHUNK_RETRIES {
            let reply = transport.exchange(&pkt, Duration::from_secs(5))?;
            if reply_contains_byte(&reply, XMODEM_NAK) {
                retries += 1;
                if attempt == MAX_CHUNK_RETRIES {
                    return Err(format!(
                        "chunk {blk} exhausted {MAX_CHUNK_RETRIES} retries after NAK"
                    ));
                }
                continue;
            }
            if reply_contains_byte(&reply, XMODEM_ACK) {
                acked = true;
                break;
            }
            retries += 1;
            if attempt == MAX_CHUNK_RETRIES {
                return Err(format!(
                    "chunk {blk} unexpected reply: {}",
                    hex_encode_lower(&reply)
                ));
            }
        }
        if !acked {
            return Err(format!("chunk {blk} was not acknowledged"));
        }
        chunks_sent += 1;
    }

    // Step 3: send EOT (0x04), up to 3 attempts with 3s timeout.
    let mut eot_acked = false;
    for attempt in 0..MAX_EOT_RETRIES {
        let reply = transport.exchange(&[XMODEM_EOT], Duration::from_secs(3))?;
        if reply_contains_byte(&reply, XMODEM_ACK) {
            eot_acked = true;
            break;
        }
        if attempt + 1 < MAX_EOT_RETRIES {
            retries += 1;
        }
    }
    if !eot_acked {
        return Err("EOT (0x04) was not acknowledged after 3 attempts".to_string());
    }

    Ok(RtkFlashReport {
        transport: transport.name().to_string(),
        dry_run: false,
        executed: true,
        image_size: val.image_size,
        sha256: val.sha256,
        was_descrambled: val.was_descrambled,
        initial_sp: val.initial_sp,
        reset_handler: val.reset_handler,
        total_chunks,
        chunks_sent,
        retries,
        eot_acked,
    })
}

/// Serial device entry found by `check_rtk_serial_env`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct SerialPortStatus {
    pub path: String,
    pub exists: bool,
    pub readable: bool,
    pub writable: bool,
}

/// Serial environment diagnostic report for USB-connected RTK stations.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct RtkSerialEnvReport {
    pub platform: String,
    pub requested_port: Option<String>,
    pub detected_ports: Vec<SerialPortStatus>,
    pub brltty_active: bool,
    pub modem_manager_active: bool,
    pub warnings: Vec<String>,
    pub guidance: Vec<String>,
}

fn check_rw_access(path: &Path) -> SerialPortStatus {
    let exists = path.exists();
    if !exists {
        return SerialPortStatus {
            path: path.display().to_string(),
            exists: false,
            readable: false,
            writable: false,
        };
    }
    let c_path = std::ffi::CString::new(path.to_string_lossy().as_bytes()).ok();
    let (readable, writable) = match c_path {
        Some(cp) => unsafe {
            (
                libc::access(cp.as_ptr(), libc::R_OK) == 0,
                libc::access(cp.as_ptr(), libc::W_OK) == 0,
            )
        },
        None => (false, false),
    };
    SerialPortStatus {
        path: path.display().to_string(),
        exists: true,
        readable,
        writable,
    }
}

fn linux_proc_has_comm(needle: &str) -> bool {
    let Ok(entries) = std::fs::read_dir("/proc") else {
        return false;
    };
    let needle_lower = needle.to_ascii_lowercase();
    for entry in entries.flatten() {
        let name = entry.file_name();
        let Some(s) = name.to_str() else { continue };
        if !s.bytes().all(|b| b.is_ascii_digit()) {
            continue;
        }
        let comm_path = entry.path().join("comm");
        if let Ok(comm) = std::fs::read_to_string(comm_path) {
            if comm.trim().to_ascii_lowercase().contains(&needle_lower) {
                return true;
            }
        }
    }
    false
}

/// Inspect the local serial environment for RTK USB-serial access without opening the port.
pub fn check_rtk_serial_env(port: Option<&Path>) -> RtkSerialEnvReport {
    let platform = std::env::consts::OS.to_string();
    let mut detected_ports = Vec::new();
    let mut warnings = Vec::new();
    let mut guidance = vec![
        "Use a USB-A to USB-C data cable; charge-only cables never enumerate a serial device."
            .to_string(),
        format!(
            "Default serial settings: {SERIAL_BAUD_PRIMARY} baud 8N1 (fallback {SERIAL_BAUD_FALLBACK}), no flow control."
        ),
    ];

    if let Some(p) = port {
        let st = check_rw_access(p);
        if !st.exists {
            warnings.push(format!("requested port does not exist: {}", st.path));
        } else if !st.readable || !st.writable {
            warnings.push(format!("insufficient read/write permissions on {}", st.path));
            if platform == "linux" {
                guidance.push("Add your user to the dialout group and re-login.".to_string());
            }
        }
        detected_ports.push(st);
    }

    if let Ok(dev_entries) = std::fs::read_dir("/dev") {
        let mut cands = Vec::new();
        for entry in dev_entries.flatten() {
            let fname = entry.file_name();
            let Some(s) = fname.to_str() else { continue };
            let matches_port = s.starts_with("ttyUSB")
                || s.starts_with("ttyACM")
                || s.starts_with("cu.usbserial")
                || s.starts_with("cu.wchusbserial")
                || s.starts_with("cu.usbmodem");
            if matches_port {
                cands.push(entry.path());
            }
        }
        cands.sort();
        for cand in cands {
            if port == Some(cand.as_path()) {
                continue;
            }
            detected_ports.push(check_rw_access(&cand));
        }
    }

    if detected_ports.is_empty() {
        warnings.push("no USB-serial RTK ports detected under /dev".to_string());
    }

    let brltty_active = if platform == "linux" {
        linux_proc_has_comm("brltty")
    } else {
        false
    };
    let modem_manager_active = if platform == "linux" {
        linux_proc_has_comm("modemmanager")
    } else {
        false
    };

    if brltty_active {
        warnings.push(
            "brltty is running and may claim CH340/CH341 USB-serial adapters on Linux".to_string(),
        );
    }
    if modem_manager_active {
        warnings.push(
            "ModemManager is running and may probe /dev/ttyUSB* or /dev/ttyACM* devices"
                .to_string(),
        );
    }

    RtkSerialEnvReport {
        platform,
        requested_port: port.map(|p| p.display().to_string()),
        detected_ports,
        brltty_active,
        modem_manager_active,
        warnings,
        guidance,
    }
}

/// Summary of one decoded RTCM3 frame.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct RtcmFrameInfo {
    pub offset: usize,
    pub msg_type: u16,
    pub station_id: Option<u16>,
    pub length: usize,
}

/// WGS-84 base-station ARP coordinates decoded from RTCM 1005/1006.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct RtcmStationPosition {
    pub msg_type: u16,
    pub ecef_x_m: f64,
    pub ecef_y_m: f64,
    pub ecef_z_m: f64,
    pub lat_deg: f64,
    pub lon_deg: f64,
    pub height_m: f64,
}

/// Result of scanning a byte stream for CRC-24Q-validated RTCM3 frames.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct RtcmScanReport {
    pub input_bytes: usize,
    pub valid_frames: usize,
    pub crc_failures: usize,
    pub discarded_bytes: usize,
    pub message_counts: BTreeMap<u16, usize>,
    pub station_ids: Vec<u16>,
    pub msm3_count: usize,
    pub msm4_count: usize,
    pub arp_position: Option<RtcmStationPosition>,
    pub frames: Vec<RtcmFrameInfo>,
    #[serde(skip)]
    pub rtcm_bytes: Vec<u8>,
}

fn read_bits_be(buf: &[u8], bit_offset: usize, width: usize) -> Option<u64> {
    if width == 0 || width > 64 {
        return None;
    }
    let end_bit = bit_offset.checked_add(width)?;
    if end_bit > buf.len().checked_mul(8)? {
        return None;
    }
    let mut val = 0u64;
    for i in 0..width {
        let abs = bit_offset + i;
        let byte = buf[abs / 8];
        let bit = (byte >> (7 - (abs % 8))) & 1;
        val = (val << 1) | u64::from(bit);
    }
    Some(val)
}

fn sign_extend(val: u64, width: usize) -> i64 {
    let shift = 64 - width;
    ((val << shift) as i64) >> shift
}

/// Extract ECEF X/Y/Z metres from a validated RTCM3 1005 or 1006 frame.
pub fn decode_rtcm_1005_1006_ecef(frame: &[u8]) -> Option<[f64; 3]> {
    if frame.len() < 6 + 18 {
        return None;
    }
    let body = &frame[3..frame.len() - 3];
    let x = sign_extend(read_bits_be(body, 34, 38)?, 38) as f64 * 1e-4;
    let y = sign_extend(read_bits_be(body, 74, 38)?, 38) as f64 * 1e-4;
    let z = sign_extend(read_bits_be(body, 114, 38)?, 38) as f64 * 1e-4;
    Some([x, y, z])
}

/// Convert WGS-84 ECEF metres to `(lat_deg, lon_deg, height_m)` via Bowring's method.
pub fn ecef_to_lla(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let a = 6_378_137.0_f64;
    let f = 1.0 / 298.257_223_563_f64;
    let b = a * (1.0 - f);
    let e2 = f * (2.0 - f);
    let ep2 = (a * a - b * b) / (b * b);

    let p = x.hypot(y);
    if p < 1e-9 {
        let lat = if z >= 0.0 { 90.0 } else { -90.0 };
        return (lat, 0.0, z.abs() - b);
    }

    let theta = (z * a).atan2(p * b);
    let st = theta.sin();
    let ct = theta.cos();
    let lat = (z + ep2 * b * st * st * st).atan2(p - e2 * a * ct * ct * ct);
    let lon = y.atan2(x);
    let sl = lat.sin();
    let n = a / (1.0 - e2 * sl * sl).sqrt();
    let alt = p / lat.cos() - n;
    (lat.to_degrees(), lon.to_degrees(), alt)
}

fn extract_rtcm_station_id(msg_type: u16, body: &[u8]) -> Option<u16> {
    match msg_type {
        1005 | 1006 | 1007 | 1008 | 1033 | 1071..=1077 | 1081..=1087 | 1091..=1097
        | 1111..=1117 | 1121..=1127 => read_bits_be(body, 12, 12).map(|v| v as u16),
        _ => None,
    }
}

/// Scan raw bytes for RTCM3 frames and validate each with CRC-24Q (`0x1864CFB`).
pub fn scan_rtcm3(data: &[u8]) -> RtcmScanReport {
    let mut i = 0usize;
    let n = data.len();
    let mut valid_frames = 0usize;
    let mut crc_failures = 0usize;
    let mut discarded_bytes = 0usize;
    let mut message_counts = BTreeMap::new();
    let mut station_set = std::collections::BTreeSet::new();
    let mut msm3_count = 0usize;
    let mut msm4_count = 0usize;
    let mut arp_position = None;
    let mut frames = Vec::new();
    let mut rtcm_bytes = Vec::new();

    while i + 6 <= n {
        if data[i] != 0xD3 || (data[i + 1] & 0xFC) != 0 {
            i += 1;
            discarded_bytes += 1;
            continue;
        }
        let payload_len = (usize::from(data[i + 1] & 0x03) << 8) | usize::from(data[i + 2]);
        let end = i + 3 + payload_len + 3;
        if payload_len == 0 || end > n {
            i += 1;
            discarded_bytes += 1;
            continue;
        }
        let frame = &data[i..end];
        let expected_crc =
            (u32::from(frame[end - i - 3]) << 16)
                | (u32::from(frame[end - i - 2]) << 8)
                | u32::from(frame[end - i - 1]);
        let actual_crc = crc24q(&frame[..frame.len() - 3]);
        if actual_crc != expected_crc {
            crc_failures += 1;
            i += 1;
            discarded_bytes += 1;
            continue;
        }

        let body = &frame[3..frame.len() - 3];
        let msg_type = ((u16::from(body[0]) << 4) | (u16::from(body[1]) >> 4)) & 0x0FFF;
        let station_id = extract_rtcm_station_id(msg_type, body);
        if let Some(sid) = station_id {
            station_set.insert(sid);
        }
        *message_counts.entry(msg_type).or_insert(0) += 1;
        if matches!(msg_type, 1073 | 1083 | 1093 | 1123) {
            msm3_count += 1;
        }
        if matches!(msg_type, 1074 | 1084 | 1094 | 1124) {
            msm4_count += 1;
        }
        if arp_position.is_none() && matches!(msg_type, 1005 | 1006) {
            if let Some([x, y, z]) = decode_rtcm_1005_1006_ecef(frame) {
                let (lat_deg, lon_deg, height_m) = ecef_to_lla(x, y, z);
                arp_position = Some(RtcmStationPosition {
                    msg_type,
                    ecef_x_m: x,
                    ecef_y_m: y,
                    ecef_z_m: z,
                    lat_deg,
                    lon_deg,
                    height_m,
                });
            }
        }
        valid_frames += 1;
        frames.push(RtcmFrameInfo {
            offset: i,
            msg_type,
            station_id,
            length: frame.len(),
        });
        rtcm_bytes.extend_from_slice(frame);
        i = end;
    }

    discarded_bytes += n.saturating_sub(i);

    RtcmScanReport {
        input_bytes: n,
        valid_frames,
        crc_failures,
        discarded_bytes,
        message_counts,
        station_ids: station_set.into_iter().collect(),
        msm3_count,
        msm4_count,
        arp_position,
        frames,
        rtcm_bytes,
    }
}

/// Summary of one decoded `A5 5A` LoRa container record.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct LoraContainerInfo {
    pub offset: usize,
    pub container_type: u8,
    pub length: usize,
    pub seq: u16,
    pub complete: bool,
    pub missing_bytes: usize,
    pub rtcm_ok: Option<bool>,
    pub rtcm_msg_type: Option<u16>,
}

/// Result of decoding a Mammotion RTK3 LoRa frame stream.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct LoraDecodeReport {
    pub station_addr: Option<u16>,
    pub addr_crc_score: f64,
    pub hop_channels: usize,
    pub dwell_ms: u32,
    pub cycle_ms: u32,
    pub frames_total: usize,
    pub frames_valid_crc: usize,
    pub frames_bad_crc: usize,
    pub beacons: usize,
    pub beacon_ms_counters: Vec<u32>,
    pub reassembled_stream_bytes: usize,
    pub containers: Vec<LoraContainerInfo>,
    pub consecutive_seq_pairs: usize,
    pub seq_gaps: Vec<u16>,
    pub rtcm: RtcmScanReport,
    #[serde(skip)]
    pub rtcm_bytes: Vec<u8>,
}

fn find_marker_positions(data: &[u8], marker: &[u8; 4], max_positions: usize) -> Vec<usize> {
    let mut positions = Vec::new();
    let mut i = 0;
    while i + 4 <= data.len() && positions.len() < max_positions {
        if &data[i..i + 4] == marker {
            positions.push(i);
            i += 4;
        } else {
            i += 1;
        }
    }
    positions
}

/// Autodetect a unit-specific `00 00 XX XX` LoRa station address using CRC16/MODBUS as oracle.
pub fn detect_lora_station_addr(data: &[u8]) -> Option<(u16, usize, f64)> {
    let sample_end = data.len().min(400_000);
    if sample_end < 8 {
        return None;
    }
    let mut counts: BTreeMap<[u8; 4], usize> = BTreeMap::new();
    for i in 0..=sample_end - 4 {
        if data[i] == 0 && data[i + 1] == 0 {
            let key = [0, 0, data[i + 2], data[i + 3]];
            *counts.entry(key).or_insert(0) += 1;
        }
    }
    let mut candidates: Vec<([u8; 4], usize)> = counts.into_iter().collect();
    candidates.sort_by(|a, b| b.1.cmp(&a.1));
    candidates.truncate(12);

    let mut best: Option<(u16, usize, f64)> = None;
    for (marker, count) in candidates {
        if count < 2 {
            continue;
        }
        let mut starts = find_marker_positions(data, &marker, 400);
        if starts.len() < 2 {
            continue;
        }
        starts.push(data.len());
        let mut ok = 0usize;
        let mut total = 0usize;
        for pair in starts.windows(2) {
            let f = &data[pair[0]..pair[1]];
            if f.len() < LORA_ADDR_HDR_LEN + LORA_CRC_TRAILER_LEN + 2 {
                continue;
            }
            total += 1;
            let want = u16::from_le_bytes([f[f.len() - 2], f[f.len() - 1]]);
            if crc16_modbus(&f[..f.len() - 2]) == want {
                ok += 1;
            }
        }
        if total >= 2 {
            let score = ok as f64 / total as f64;
            if score >= 0.5 && ok >= 2 {
                let addr = u16::from_le_bytes([marker[2], marker[3]]);
                let replace = match best {
                    None => true,
                    Some((_, _, best_score)) => score > best_score,
                };
                if replace {
                    best = Some((addr, count, score));
                }
            }
        }
    }
    best
}

fn container_plausible(ctype: u8, length: usize, payload: &[u8]) -> bool {
    if ctype != LORA_TYPE_OTHER && ctype != LORA_TYPE_RTCM3 {
        return false;
    }
    if length == 0 || length > RTCM3_MAX_FRAME_LEN {
        return false;
    }
    if ctype == LORA_TYPE_RTCM3 && !payload.is_empty() && payload[0] != 0xD3 {
        return false;
    }
    true
}

/// Decode a Mammotion RTK3 LoRa byte stream with station-address autodetection.
pub fn decode_rtk3_lora(data: &[u8]) -> LoraDecodeReport {
    decode_rtk3_lora_with_addr(data, None)
}

/// Decode a Mammotion RTK3 LoRa byte stream using an explicit or autodetected station address.
pub fn decode_rtk3_lora_with_addr(data: &[u8], explicit_addr: Option<u16>) -> LoraDecodeReport {
    let (station_addr, addr_crc_score) = match explicit_addr {
        Some(addr) => (Some(addr), 1.0),
        None => match detect_lora_station_addr(data) {
            Some((addr, _n, score)) => (Some(addr), score),
            None => (None, 0.0),
        },
    };

    let Some(addr) = station_addr else {
        return LoraDecodeReport {
            station_addr: None,
            addr_crc_score: 0.0,
            hop_channels: LORA_HOP_CHANNELS,
            dwell_ms: LORA_DWELL_MS,
            cycle_ms: LORA_CYCLE_MS,
            frames_total: 0,
            frames_valid_crc: 0,
            frames_bad_crc: 0,
            beacons: 0,
            beacon_ms_counters: Vec::new(),
            reassembled_stream_bytes: 0,
            containers: Vec::new(),
            consecutive_seq_pairs: 0,
            seq_gaps: Vec::new(),
            rtcm: scan_rtcm3(&[]),
            rtcm_bytes: Vec::new(),
        };
    };

    let addr_le = addr.to_le_bytes();
    let marker = [0x00, 0x00, addr_le[0], addr_le[1]];
    let mut starts = find_marker_positions(data, &marker, usize::MAX);
    if starts.is_empty() {
        return LoraDecodeReport {
            station_addr: Some(addr),
            addr_crc_score: 0.0,
            hop_channels: LORA_HOP_CHANNELS,
            dwell_ms: LORA_DWELL_MS,
            cycle_ms: LORA_CYCLE_MS,
            frames_total: 0,
            frames_valid_crc: 0,
            frames_bad_crc: 0,
            beacons: 0,
            beacon_ms_counters: Vec::new(),
            reassembled_stream_bytes: 0,
            containers: Vec::new(),
            consecutive_seq_pairs: 0,
            seq_gaps: Vec::new(),
            rtcm: scan_rtcm3(&[]),
            rtcm_bytes: Vec::new(),
        };
    }
    starts.push(data.len());

    let mut frames_total = 0usize;
    let mut frames_valid_crc = 0usize;
    let mut frames_bad_crc = 0usize;
    let mut beacons = 0usize;
    let mut beacon_ms_counters = Vec::new();
    let mut stream = Vec::new();

    for pair in starts.windows(2) {
        let f = &data[pair[0]..pair[1]];
        if f.len() <= LORA_ADDR_HDR_LEN + LORA_CRC_TRAILER_LEN {
            continue;
        }
        frames_total += 1;
        let want = u16::from_le_bytes([f[f.len() - 2], f[f.len() - 1]]);
        let crc_ok = crc16_modbus(&f[..f.len() - 2]) == want;
        if f.len() >= 12 && f[4..6] == [0x55, 0x55] {
            beacons += 1;
            if crc_ok {
                frames_valid_crc += 1;
                let ms = u32::from_le_bytes([f[8], f[9], f[10], f[11]]);
                beacon_ms_counters.push(ms);
            } else {
                frames_bad_crc += 1;
            }
            continue;
        }
        if !crc_ok {
            frames_bad_crc += 1;
            continue;
        }
        frames_valid_crc += 1;
        stream.extend_from_slice(&f[LORA_ADDR_HDR_LEN..f.len() - LORA_CRC_TRAILER_LEN]);
    }

    let mut containers = Vec::new();
    let mut seqs = Vec::new();
    let mut extracted_rtcm_raw = Vec::new();
    let mut i = 0usize;
    let n = stream.len();
    while i + LORA_CONTAINER_HDR_LEN < n {
        if stream[i..i + 2] != LORA_CONTAINER_MAGIC {
            i += 1;
            continue;
        }
        let ctype = stream[i + 5];
        let length = usize::from(u16::from_le_bytes([stream[i + 6], stream[i + 7]]));
        let seq = u16::from_le_bytes([stream[i + 8], stream[i + 9]]);
        let start = i + LORA_CONTAINER_HDR_LEN;
        let end = start + length;
        let payload = &stream[start..end.min(n)];
        if !container_plausible(ctype, length, payload) {
            i += 1;
            continue;
        }
        let complete = end <= n;
        let missing_bytes = end.saturating_sub(n);
        let (rtcm_ok, rtcm_msg_type) = if complete && ctype == LORA_TYPE_RTCM3 {
            let scan = scan_rtcm3(payload);
            if scan.valid_frames == 1 && scan.rtcm_bytes.len() == payload.len() {
                extracted_rtcm_raw.extend_from_slice(&scan.rtcm_bytes);
                (Some(true), scan.frames.first().map(|fr| fr.msg_type))
            } else {
                (Some(false), None)
            }
        } else {
            (None, None)
        };
        seqs.push(seq);
        containers.push(LoraContainerInfo {
            offset: i,
            container_type: ctype,
            length,
            seq,
            complete,
            missing_bytes,
            rtcm_ok,
            rtcm_msg_type,
        });
        i = if complete { end } else { n };
    }

    let mut consecutive_seq_pairs = 0usize;
    let mut seq_gaps = Vec::new();
    for pair in seqs.windows(2) {
        let delta = pair[1].wrapping_sub(pair[0]);
        if delta == 1 {
            consecutive_seq_pairs += 1;
        } else if delta > 1 && delta < 1000 {
            seq_gaps.push(delta - 1);
        }
    }

    let rtcm = scan_rtcm3(&extracted_rtcm_raw);
    let rtcm_bytes = rtcm.rtcm_bytes.clone();

    LoraDecodeReport {
        station_addr: Some(addr),
        addr_crc_score,
        hop_channels: LORA_HOP_CHANNELS,
        dwell_ms: LORA_DWELL_MS,
        cycle_ms: LORA_CYCLE_MS,
        frames_total,
        frames_valid_crc,
        frames_bad_crc,
        beacons,
        beacon_ms_counters,
        reassembled_stream_bytes: stream.len(),
        containers,
        consecutive_seq_pairs,
        seq_gaps,
        rtcm,
        rtcm_bytes,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ota::scramble;
    use libremotion_hw::McuFrame;
    use std::collections::VecDeque;

    struct MockTransport {
        tx: Vec<Vec<u8>>,
        rx: VecDeque<Vec<u8>>,
    }

    impl MockTransport {
        fn new(responses: Vec<Vec<u8>>) -> Self {
            Self {
                tx: Vec::new(),
                rx: responses.into(),
            }
        }
    }

    impl DiagTransport for MockTransport {
        fn name(&self) -> &str {
            "mock-rtk"
        }

        fn exchange(&mut self, request_payload: &[u8], _timeout: Duration) -> Result<Vec<u8>, String> {
            self.tx.push(request_payload.to_vec());
            self.rx
                .pop_front()
                .ok_or_else(|| "mock transport ran out of responses".to_string())
        }

        fn send_mcu_frame(&mut self, _frame: &McuFrame, _timeout: Duration) -> Result<McuFrame, String> {
            Err("unused in RTK tests".to_string())
        }
    }

    fn make_valid_stm32g0_image(size: usize) -> Vec<u8> {
        let mut img = vec![0xFFu8; size.max(64)];
        img[0..4].copy_from_slice(&0x2000_8C50u32.to_le_bytes());
        img[4..8].copy_from_slice(&0x0800_2275u32.to_le_bytes());
        img
    }

    fn write_bits_be(buf: &mut [u8], bit_offset: usize, width: usize, value: u64) {
        for i in 0..width {
            let bit = ((value >> (width - 1 - i)) & 1) as u8;
            let abs = bit_offset + i;
            if bit == 1 {
                buf[abs / 8] |= 1 << (7 - (abs % 8));
            }
        }
    }

    fn build_rtcm3_frame(body: &[u8]) -> Vec<u8> {
        let mut frame = Vec::with_capacity(3 + body.len() + 3);
        frame.push(0xD3);
        let len = body.len() as u16;
        frame.push(((len >> 8) & 0x03) as u8);
        frame.push((len & 0xFF) as u8);
        frame.extend_from_slice(body);
        let crc = crc24q(&frame);
        frame.push(((crc >> 16) & 0xFF) as u8);
        frame.push(((crc >> 8) & 0xFF) as u8);
        frame.push((crc & 0xFF) as u8);
        frame
    }

    fn build_rtcm_1006(station_id: u16, x_m: f64, y_m: f64, z_m: f64) -> Vec<u8> {
        let mut body = vec![0u8; 21];
        write_bits_be(&mut body, 0, 12, 1006);
        write_bits_be(&mut body, 12, 12, u64::from(station_id));
        write_bits_be(&mut body, 24, 6, 0);
        let x = (x_m * 1e4).round() as i64;
        let y = (y_m * 1e4).round() as i64;
        let z = (z_m * 1e4).round() as i64;
        let mask38 = (1u64 << 38) - 1;
        write_bits_be(&mut body, 34, 38, (x as u64) & mask38);
        write_bits_be(&mut body, 74, 38, (y as u64) & mask38);
        write_bits_be(&mut body, 114, 38, (z as u64) & mask38);
        build_rtcm3_frame(&body)
    }

    fn build_rtcm_simple(msg_type: u16, station_id: u16, total_body_len: usize) -> Vec<u8> {
        let mut body = vec![0u8; total_body_len.max(4)];
        write_bits_be(&mut body, 0, 12, u64::from(msg_type));
        write_bits_be(&mut body, 12, 12, u64::from(station_id));
        build_rtcm3_frame(&body)
    }

    fn build_lora_data_frame(addr: u16, payload: &[u8]) -> Vec<u8> {
        let mut f = Vec::with_capacity(LORA_ADDR_HDR_LEN + payload.len() + LORA_CRC_TRAILER_LEN);
        f.extend_from_slice(&[0x00, 0x00]);
        f.extend_from_slice(&addr.to_le_bytes());
        f.extend_from_slice(payload);
        let crc = crc16_modbus(&f);
        f.extend_from_slice(&crc.to_le_bytes());
        f
    }

    fn build_lora_beacon(addr: u16, uptime_ms: u32) -> Vec<u8> {
        let mut f = Vec::with_capacity(LORA_BEACON_LEN);
        f.extend_from_slice(&[0x00, 0x00]);
        f.extend_from_slice(&addr.to_le_bytes());
        f.extend_from_slice(&LORA_BEACON_MARKER);
        f.extend_from_slice(&uptime_ms.to_le_bytes());
        f.extend_from_slice(&[0x00; 5]);
        f.extend_from_slice(&[0xAA, 0xAA]);
        let crc = crc16_modbus(&f);
        f.extend_from_slice(&crc.to_le_bytes());
        assert_eq!(f.len(), LORA_BEACON_LEN);
        f
    }

    fn build_lora_container(ctype: u8, seq: u16, payload: &[u8]) -> Vec<u8> {
        let mut c = Vec::with_capacity(LORA_CONTAINER_HDR_LEN + payload.len());
        c.extend_from_slice(&LORA_CONTAINER_MAGIC);
        c.extend_from_slice(&[0x04, 0x01, 0x04, ctype]);
        c.extend_from_slice(&(payload.len() as u16).to_le_bytes());
        c.extend_from_slice(&seq.to_le_bytes());
        c.extend_from_slice(payload);
        c
    }

    #[test]
    fn crc_known_vectors() {
        assert_eq!(crc16_modbus(b"123456789"), 0x4B37);
        assert_eq!(crc16_xmodem(b"123456789"), 0x31C3);
        assert_eq!(crc24q(b"123456789"), 0xCDE703);
    }

    #[test]
    fn msgbus_frame_roundtrip() {
        let enc = encode_msgbus_frame(DEV_USB_HOST, DEV_BASE_STATION, CMD_GET_VERSION, 0, 0, &[0]);
        assert_eq!(enc[..2], MSGBUS_SYNC);
        assert_eq!(enc.len(), 13);
        let dec = decode_msgbus_frame(&enc).unwrap();
        assert_eq!(dec.src, DEV_USB_HOST);
        assert_eq!(dec.dst, DEV_BASE_STATION);
        assert_eq!(dec.cmd, CMD_GET_VERSION);
        assert_eq!(dec.payload, vec![0]);

        let mut bad = enc.clone();
        bad[4] ^= 0x01;
        assert!(decode_msgbus_frame(&bad).is_err());
    }

    #[test]
    fn stm32g0_validator_accepts_app_and_rejects_bootloader_or_bad_sp() {
        let valid = make_valid_stm32g0_image(2048);
        let ok = validate_rtk_app_image(&valid).unwrap();
        assert!(!ok.was_descrambled);
        assert_eq!(ok.initial_sp, 0x2000_8C50);
        assert_eq!(ok.reset_handler, 0x0800_2275);

        // Wrapped in ATO container must auto-descramble cleanly.
        let mut ato = vec![0u8; 0x20 + valid.len()];
        ato[0..4].copy_from_slice(b"ATO6");
        ato[0x20..].copy_from_slice(&valid);
        let ato_scr = scramble(&ato);
        let ok_ato = validate_rtk_app_image(&ato_scr).unwrap();
        assert!(ok_ato.was_descrambled);
        assert_eq!(ok_ato.sha256, ok.sha256);

        // Bootloader-range image (0x08000101) must be rejected.
        let mut boot = valid.clone();
        boot[4..8].copy_from_slice(&0x0800_0101u32.to_le_bytes());
        assert!(validate_rtk_app_image(&boot).is_err());

        // Out-of-range SP must be rejected.
        let mut bad_sp = valid.clone();
        bad_sp[0..4].copy_from_slice(&0x2002_0000u32.to_le_bytes());
        assert!(validate_rtk_app_image(&bad_sp).is_err());

        // Non-Thumb reset handler (even address) must be rejected.
        let mut even_rst = valid;
        even_rst[4..8].copy_from_slice(&0x0800_2274u32.to_le_bytes());
        assert!(validate_rtk_app_image(&even_rst).is_err());
    }

    #[test]
    fn rtk_probe_sends_only_c5() {
        let mut mock = MockTransport::new(vec![b"1.1.0.87\x06".to_vec()]);
        let rep = rtk_probe(&mut mock, Duration::from_secs(2)).unwrap();
        assert_eq!(rep.version, "1.1.0.87");
        assert_eq!(mock.tx.len(), 1);
        let sent = decode_msgbus_frame(&mock.tx[0]).unwrap();
        assert_eq!(sent.cmd, CMD_GET_VERSION);
        assert_ne!(sent.cmd, CMD_FW_UPGRADE);
    }

    #[test]
    fn rtk_flash_dry_run_safety_gate_and_live_mock() {
        let img = make_valid_stm32g0_image(1500);

        // Dry run sends zero bytes.
        let mut dry_mock = MockTransport::new(vec![]);
        let dry = rtk_flash(&mut dry_mock, &img, true, false).unwrap();
        assert!(dry.dry_run);
        assert!(!dry.executed);
        assert_eq!(dry.total_chunks, 2);
        assert!(dry_mock.tx.is_empty());

        // Live flash without --yes must refuse and send zero bytes.
        let mut blocked_mock = MockTransport::new(vec![]);
        assert!(rtk_flash(&mut blocked_mock, &img, false, false).is_err());
        assert!(blocked_mock.tx.is_empty());

        // Live flash with --yes: prepare -> 'C', chunk1 -> NAK then ACK, chunk2 -> ACK, EOT -> ACK.
        let mut live_mock = MockTransport::new(vec![
            vec![XMODEM_READY_C],
            vec![XMODEM_NAK],
            vec![XMODEM_ACK],
            vec![XMODEM_ACK],
            vec![XMODEM_ACK],
        ]);
        let rep = rtk_flash(&mut live_mock, &img, false, true).unwrap();
        assert!(rep.executed);
        assert_eq!(rep.chunks_sent, 2);
        assert_eq!(rep.retries, 1);
        assert!(rep.eot_acked);
        assert_eq!(live_mock.tx.len(), 5);

        let prep = decode_msgbus_frame(&live_mock.tx[0]).unwrap();
        assert_eq!(prep.cmd, CMD_FW_UPGRADE);
        assert_eq!(live_mock.tx[1].len(), 1029);
        assert_eq!(live_mock.tx[1][0], XMODEM_STX);
        assert_eq!(live_mock.tx[1][1], 1);
        assert_eq!(live_mock.tx[1][2], 0xFE);
        assert_eq!(live_mock.tx[2], live_mock.tx[1]); // exact retry after NAK
        assert_eq!(live_mock.tx[3][1], 2);
        assert_eq!(live_mock.tx[3][2], 0xFD);
        // Zero-padded tail verified on packet 2 (bytes 476..1024 inside payload).
        assert!(live_mock.tx[3][3 + 476..3 + 1024].iter().all(|&b| b == 0));
        assert_eq!(live_mock.tx[4], vec![XMODEM_EOT]);
    }

    #[test]
    fn rtcm3_scanner_counts_and_rejects_bad_crc() {
        let f1006 = build_rtcm_1006(7, 4_000_000.0, 800_000.0, 4_900_000.0);
        let f1033 = build_rtcm_simple(1033, 7, 16);
        let f1073 = build_rtcm_simple(1073, 7, 18);
        let f1074 = build_rtcm_simple(1074, 7, 18);
        let mut corrupt = build_rtcm_simple(1084, 7, 14);
        let last = corrupt.len() - 1;
        corrupt[last] ^= 0xFF;

        let mut stream = Vec::new();
        stream.extend_from_slice(&[0x01, 0x02, 0x03]); // noise
        stream.extend_from_slice(&f1006);
        stream.extend_from_slice(&corrupt);
        stream.extend_from_slice(&f1033);
        stream.extend_from_slice(&f1073);
        stream.extend_from_slice(&f1074);

        let scan = scan_rtcm3(&stream);
        assert_eq!(scan.valid_frames, 4);
        assert_eq!(scan.crc_failures, 1);
        assert_eq!(scan.msm3_count, 1);
        assert_eq!(scan.msm4_count, 1);
        assert_eq!(scan.station_ids, vec![7]);
        let pos = scan.arp_position.unwrap();
        assert_eq!(pos.msg_type, 1006);
        assert!((pos.ecef_x_m - 4_000_000.0).abs() < 0.001);
        assert!((pos.ecef_y_m - 800_000.0).abs() < 0.001);
        assert!((pos.ecef_z_m - 4_900_000.0).abs() < 0.001);
    }

    #[test]
    fn lora_container_decoder_roundtrip_with_beacon_and_split() {
        let addr: u16 = 0x1234;
        let f1006 = build_rtcm_1006(12, 3_900_000.0, 750_000.0, 5_000_000.0);
        let f1074 = build_rtcm_simple(1074, 12, 30);
        let c1 = build_lora_container(LORA_TYPE_RTCM3, 100, &f1006);
        let c2 = build_lora_container(LORA_TYPE_RTCM3, 101, &f1074);
        // Intentionally span c2 across two LoRa data frames with a beacon in between.
        let mut concat = Vec::new();
        concat.extend_from_slice(&c1);
        concat.extend_from_slice(&c2);
        let split_at = c1.len() + 14;

        let mut air = Vec::new();
        air.extend_from_slice(&build_lora_beacon(addr, 15_000));
        air.extend_from_slice(&build_lora_data_frame(addr, &concat[..split_at]));
        air.extend_from_slice(&build_lora_beacon(addr, 30_000));
        air.extend_from_slice(&build_lora_data_frame(addr, &concat[split_at..]));

        let rep = decode_rtk3_lora(&air);
        assert_eq!(rep.station_addr, Some(addr));
        assert_eq!(rep.beacons, 2);
        assert_eq!(rep.beacon_ms_counters, vec![15_000, 30_000]);
        assert_eq!(rep.frames_total, 4);
        assert_eq!(rep.frames_valid_crc, 4);
        assert_eq!(rep.frames_bad_crc, 0);
        assert_eq!(rep.containers.len(), 2);
        assert_eq!(rep.consecutive_seq_pairs, 1);
        assert!(rep.seq_gaps.is_empty());
        assert_eq!(rep.rtcm.valid_frames, 2);
        assert_eq!(rep.rtcm.msm4_count, 1);
        assert_eq!(rep.rtcm_bytes.len(), f1006.len() + f1074.len());
    }
}
