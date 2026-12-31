//! Pure-Rust wire framing for Mammotion factory diagnostics over BluFi and UDP bridge.
//!
//! Field numbers verified against `proto/vendor/luba_nanopb.proto`, DumbyLuba's
//! `luba_msg.proto` / `mctrl_sys.proto` / `pdt.proto`, and static analysis of
//! Mammotion Kit 4.14.3.2 (`msgbus` and `SubModulePdt`).

use crate::transport::DiagTransport;
use libremotion_hw::McuFrame;
use libremotion_mammotion::blufi::blufi_crc16;
use libremotion_mammotion::crypto::{base64_decode, base64_encode};
use libremotion_mammotion::pb::{PbReader, PbWriter};
use serde::Serialize;
use std::collections::BTreeMap;
use std::time::Duration;

// LubaMsg envelope constants.
pub const LUBA_MSG_TYPE_EMBED_SYS: u32 = 244;
pub const LUBA_MSG_TYPE_PDT_PB: u32 = 252;

pub const DEV_MAINCTL: u32 = 1;
pub const DEV_MOBILEAPP: u32 = 7;
pub const DEV_SOC_PDT: u32 = 13;
pub const DEV_SOC_EMBED_SYS: u32 = 15;

pub const MSG_ATTR_REQ: u32 = 1;
pub const MSG_ATTR_RESP: u32 = 2;
pub const MSG_ATTR_REPORT: u32 = 3;

pub const LUBA_FIELD_SYS: u32 = 10;
pub const LUBA_FIELD_PDT: u32 = 19;
pub const LUBA_SUBTYPE_PDT: i32 = 19;

// MctlSys oneof field numbers.
pub const MCTL_SYS_TO_DEV_MSGBUS: u32 = 57;
pub const MCTL_SYS_TO_APP_MSGBUS: u32 = 58;

// MessageBus packet command types (from Mammotion Kit `msgbus` enum).
pub const MSGBUS_TYPE_PDT_MODE: i32 = 83; // SYS_CONFIG_MANAGEMENT
pub const MSGBUS_TYPE_IMU_DIAG: i32 = 128; // Overloaded with 128/4 -> target 13 IMU status
pub const MSGBUS_TYPE_PDT_CMD: i32 = 130; // Overloaded for PDT self-check dispatch

pub const PDT_CMD_OPEN: i32 = 1;
pub const PDT_CMD_QUERY: i32 = 2;
pub const PDT_CMD_CLOSE: i32 = 3;

// PdtMessage oneof field numbers and pdt_type enum values.
pub const PDT_FIELD_GET_INFO_REQ: u32 = 1;
pub const PDT_FIELD_GET_INFO_RSP: u32 = 2;
pub const PDT_FIELD_CTRL_TEST_REQ: u32 = 3;
pub const PDT_FIELD_CTRL_TEST_RSP: u32 = 4;

pub const PDT_MOD_2WHEEL_MOTOR: i32 = 50;
pub const PDT_MOD_4WHEEL_MOTOR: i32 = 51;
pub const PDT_MOD_DROPCOLLECT_MOTOR: i32 = 52;
pub const PDT_MOD_BATTERY: i32 = 53;
/// Connect-checking PDT info selector (unnamed in Kit `PDT_MOD_*` enum slice).
pub const PDT_MOD_CONNECT_CHECKING: i32 = 54;
pub const PDT_MOD_RTK_AGC: i32 = 60;

// BluFi GATT frame-control flags (0xFF01 write / 0xFF02 notify).
pub const BLUFI_PKG_DATA: u8 = 1;
pub const BLUFI_SUB_CUSTOM_DATA: u8 = 19;
pub const BLUFI_TYPE_DATA_CUSTOM: u8 = (BLUFI_SUB_CUSTOM_DATA << 2) | BLUFI_PKG_DATA;
pub const BLUFI_FC_ENCRYPTED: u8 = 1 << 0;
pub const BLUFI_FC_CHECKSUM: u8 = 1 << 1;
pub const BLUFI_FC_DIR_DEV_TO_APP: u8 = 1 << 2;
pub const BLUFI_FC_REQUIRE_ACK: u8 = 1 << 3;
pub const BLUFI_FC_FRAG: u8 = 1 << 4;

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct LubaMsgHeader {
    pub msgtype: u32,
    pub sender: u32,
    pub rcver: u32,
    pub msgattr: u32,
    pub seqs: i32,
    pub version: i32,
    pub subtype: i32,
    pub timestamp: u64,
}

impl Default for LubaMsgHeader {
    fn default() -> Self {
        Self {
            msgtype: LUBA_MSG_TYPE_EMBED_SYS,
            sender: DEV_MOBILEAPP,
            rcver: DEV_SOC_PDT,
            msgattr: MSG_ATTR_REQ,
            seqs: 0,
            version: 0,
            subtype: 0,
            timestamp: 0,
        }
    }
}

/// Wire representation of `mctrl_sys.msgbus_pkt` (fields 1..=9).
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct MsgbusPkt {
    pub msg_type: i32,
    pub type_command: i32,
    pub recv_device_id: i32,
    pub send_device_id: i32,
    pub data_length: i32,
    pub data: String,
    pub ctrl: i32,
    pub flag: i32,
    pub seqs: i32,
}

impl MsgbusPkt {
    /// Build a `msgbus_pkt` whose `data` carries Base64-encoded ASCII terminated with NUL.
    pub fn from_ascii_nul_payload(
        msg_type: i32,
        type_command: i32,
        recv_device_id: i32,
        send_device_id: i32,
        ascii_cmd: Option<&str>,
        seqs: i32,
    ) -> Self {
        let (data_length, data) = match ascii_cmd {
            Some(cmd) if !cmd.is_empty() => {
                let mut raw = cmd.as_bytes().to_vec();
                if raw.last() != Some(&0) {
                    raw.push(0);
                }
                let len = raw.len() as i32;
                (len, base64_encode(&raw))
            }
            _ => (0, String::new()),
        };
        Self {
            msg_type,
            type_command,
            recv_device_id,
            send_device_id,
            data_length,
            data,
            ctrl: 0,
            flag: 0,
            seqs,
        }
    }

    pub fn encode_pb(&self) -> PbWriter {
        let mut w = PbWriter::new();
        w.int32(1, self.msg_type);
        w.int32(2, self.type_command);
        w.int32(3, self.recv_device_id);
        w.int32(4, self.send_device_id);
        w.int32(5, self.data_length);
        w.string(6, &self.data);
        w.int32(7, self.ctrl);
        w.int32(8, self.flag);
        w.int32(9, self.seqs);
        w
    }

    pub fn decode_pb(bytes: &[u8]) -> Result<Self, String> {
        let mut r = PbReader::new(bytes);
        let mut pkt = Self {
            msg_type: 0,
            type_command: 0,
            recv_device_id: 0,
            send_device_id: 0,
            data_length: 0,
            data: String::new(),
            ctrl: 0,
            flag: 0,
            seqs: 0,
        };
        while let Some((field, val)) = r.next_field()? {
            match field {
                1 => pkt.msg_type = val.as_i32().ok_or("msgbus_pkt.type wrong wire type")?,
                2 => {
                    pkt.type_command = val
                        .as_i32()
                        .ok_or("msgbus_pkt.typeCommand wrong wire type")?
                }
                3 => {
                    pkt.recv_device_id = val
                        .as_i32()
                        .ok_or("msgbus_pkt.recvDeviceId wrong wire type")?
                }
                4 => {
                    pkt.send_device_id = val
                        .as_i32()
                        .ok_or("msgbus_pkt.sendDeviceId wrong wire type")?
                }
                5 => {
                    pkt.data_length = val
                        .as_i32()
                        .ok_or("msgbus_pkt.dataLength wrong wire type")?
                }
                6 => pkt.data = val.as_str().ok_or("msgbus_pkt.data not utf8")?.to_string(),
                7 => pkt.ctrl = val.as_i32().ok_or("msgbus_pkt.ctrl wrong wire type")?,
                8 => pkt.flag = val.as_i32().ok_or("msgbus_pkt.flag wrong wire type")?,
                9 => pkt.seqs = val.as_i32().ok_or("msgbus_pkt.seqs wrong wire type")?,
                _ => {}
            }
        }
        Ok(pkt)
    }

    /// Decode Base64 `data` field, stripping trailing NUL bytes. Falls back to raw text if not Base64.
    pub fn decode_data_text(&self) -> String {
        if self.data.is_empty() {
            return String::new();
        }
        match base64_decode(&self.data) {
            Ok(raw) => {
                let end = raw.iter().position(|&b| b == 0).unwrap_or(raw.len());
                String::from_utf8_lossy(&raw[..end]).trim().to_string()
            }
            Err(_) => self.data.trim().to_string(),
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub enum DecodedLubaMsg {
    Msgbus {
        header: LubaMsgHeader,
        is_request: bool,
        pkt: MsgbusPkt,
    },
    PdtInfoReq {
        header: LubaMsgHeader,
        session_id: String,
        pdt_type: i32,
    },
    PdtInfoRsp {
        header: LubaMsgHeader,
        session_id: String,
        data_lines: Vec<String>,
        data_state: i32,
        modules_name: Option<String>,
    },
    Other {
        header: LubaMsgHeader,
    },
}

fn write_luba_header(w: &mut PbWriter, hdr: &LubaMsgHeader) {
    w.uint32(1, hdr.msgtype);
    w.uint32(2, hdr.sender);
    w.uint32(3, hdr.rcver);
    w.uint32(4, hdr.msgattr);
    w.int32(5, hdr.seqs);
    w.int32(6, hdr.version);
    w.int32(7, hdr.subtype);
    w.uint64(15, hdr.timestamp);
}

/// Encode `LubaMsg` wrapping `MctlSys.to_dev_msgbus` (field 10 -> field 57).
pub fn encode_msgbus_request(pkt: &MsgbusPkt, seqs: i32, version: i32, timestamp: u64) -> Vec<u8> {
    let mut sys = PbWriter::new();
    sys.message(MCTL_SYS_TO_DEV_MSGBUS, &pkt.encode_pb());
    let mut msg = PbWriter::new();
    let hdr = LubaMsgHeader {
        msgtype: LUBA_MSG_TYPE_EMBED_SYS,
        sender: DEV_MOBILEAPP,
        rcver: DEV_SOC_PDT,
        msgattr: MSG_ATTR_REQ,
        seqs,
        version,
        subtype: 0,
        timestamp,
    };
    write_luba_header(&mut msg, &hdr);
    msg.message(LUBA_FIELD_SYS, &sys);
    msg.into_bytes()
}

/// Encode `type = 83` (`SYS_CONFIG_MANAGEMENT`) PDT mode control request (`recvDeviceId = 15`).
pub fn encode_pdt_mode_cmd(type_command: i32, seqs: i32) -> Vec<u8> {
    let pkt = MsgbusPkt::from_ascii_nul_payload(
        MSGBUS_TYPE_PDT_MODE,
        type_command,
        DEV_SOC_EMBED_SYS as i32,
        DEV_MOBILEAPP as i32,
        None,
        seqs,
    );
    encode_msgbus_request(&pkt, seqs, 0, 0)
}

pub fn encode_pdt_open(seqs: i32) -> Vec<u8> {
    encode_pdt_mode_cmd(PDT_CMD_OPEN, seqs)
}

pub fn encode_pdt_query(seqs: i32) -> Vec<u8> {
    encode_pdt_mode_cmd(PDT_CMD_QUERY, seqs)
}

pub fn encode_pdt_close(seqs: i32) -> Vec<u8> {
    encode_pdt_mode_cmd(PDT_CMD_CLOSE, seqs)
}

/// Encode `PdtMessage.to_dev_get_pdt_info_req` (`msgtype = 252`, `subtype = 19`, field `pdt = 19`).
pub fn encode_pdt_info_request(session_id: &str, pdt_type: i32, seqs: i32) -> Vec<u8> {
    let mut req = PbWriter::new();
    req.string(1, session_id);
    req.int32(2, pdt_type);

    let mut pdt = PbWriter::new();
    pdt.message(PDT_FIELD_GET_INFO_REQ, &req);

    let mut msg = PbWriter::new();
    let hdr = LubaMsgHeader {
        msgtype: LUBA_MSG_TYPE_PDT_PB,
        sender: DEV_MOBILEAPP,
        rcver: DEV_SOC_PDT,
        msgattr: MSG_ATTR_REQ,
        seqs,
        version: 0,
        subtype: LUBA_SUBTYPE_PDT,
        timestamp: 0,
    };
    write_luba_header(&mut msg, &hdr);
    msg.message(LUBA_FIELD_PDT, &pdt);
    msg.into_bytes()
}

/// Encode a synthetic `PdtMessage.to_app_get_pdt_info_rsp` frame (useful for tests/replay fixtures).
pub fn encode_pdt_info_response(
    session_id: &str,
    data_lines: &[&str],
    data_state: i32,
    seqs: i32,
) -> Vec<u8> {
    let mut item = PbWriter::new();
    for line in data_lines {
        item.string(1, line);
    }
    item.int32(2, data_state);

    let mut rsp = PbWriter::new();
    rsp.string(1, session_id);
    rsp.message(3, &item);

    let mut pdt = PbWriter::new();
    pdt.message(PDT_FIELD_GET_INFO_RSP, &rsp);

    let mut msg = PbWriter::new();
    let hdr = LubaMsgHeader {
        msgtype: LUBA_MSG_TYPE_PDT_PB,
        sender: DEV_SOC_PDT,
        rcver: DEV_MOBILEAPP,
        msgattr: MSG_ATTR_RESP,
        seqs,
        version: 0,
        subtype: LUBA_SUBTYPE_PDT,
        timestamp: 0,
    };
    write_luba_header(&mut msg, &hdr);
    msg.message(LUBA_FIELD_PDT, &pdt);
    msg.into_bytes()
}

/// Decode a `LubaMsg` focusing on `MctlSys.{to_dev_msgbus,to_app_msgbus}` and `PdtMessage`.
///
/// Accepts both `repeated string data_msg = 1` (`luba_nanopb.proto`) and single
/// newline-delimited `string data_msg = 1` (`pdt.proto`) because both use wire tag 0x0A.
pub fn decode_luba_msg(bytes: &[u8]) -> Result<DecodedLubaMsg, String> {
    let mut r = PbReader::new(bytes);
    let mut header = LubaMsgHeader::default();
    let mut sys_bytes: Option<&[u8]> = None;
    let mut pdt_bytes: Option<&[u8]> = None;

    while let Some((field, val)) = r.next_field()? {
        match field {
            1 => header.msgtype = val.as_u32().ok_or("LubaMsg.msgtype wrong wire type")?,
            2 => header.sender = val.as_u32().ok_or("LubaMsg.sender wrong wire type")?,
            3 => header.rcver = val.as_u32().ok_or("LubaMsg.rcver wrong wire type")?,
            4 => header.msgattr = val.as_u32().ok_or("LubaMsg.msgattr wrong wire type")?,
            5 => header.seqs = val.as_i32().ok_or("LubaMsg.seqs wrong wire type")?,
            6 => header.version = val.as_i32().ok_or("LubaMsg.version wrong wire type")?,
            7 => header.subtype = val.as_i32().ok_or("LubaMsg.subtype wrong wire type")?,
            10 => sys_bytes = Some(val.as_bytes().ok_or("LubaMsg.sys not length-delimited")?),
            15 => header.timestamp = val.as_u64().ok_or("LubaMsg.timestamp wrong wire type")?,
            19 => pdt_bytes = Some(val.as_bytes().ok_or("LubaMsg.pdt not length-delimited")?),
            _ => {}
        }
    }

    if let Some(sb) = sys_bytes {
        let mut sr = PbReader::new(sb);
        while let Some((field, val)) = sr.next_field()? {
            if field == MCTL_SYS_TO_DEV_MSGBUS || field == MCTL_SYS_TO_APP_MSGBUS {
                let raw = val.as_bytes().ok_or("msgbus_pkt not length-delimited")?;
                let pkt = MsgbusPkt::decode_pb(raw)?;
                return Ok(DecodedLubaMsg::Msgbus {
                    header,
                    is_request: field == MCTL_SYS_TO_DEV_MSGBUS,
                    pkt,
                });
            }
        }
    }

    if let Some(pb) = pdt_bytes {
        let mut pr = PbReader::new(pb);
        while let Some((field, val)) = pr.next_field()? {
            match field {
                PDT_FIELD_GET_INFO_REQ => {
                    let raw = val.as_bytes().ok_or("PdtInfoReq not length-delimited")?;
                    let mut rr = PbReader::new(raw);
                    let mut session_id = String::new();
                    let mut pdt_type = 0;
                    while let Some((rf, rv)) = rr.next_field()? {
                        match rf {
                            1 => {
                                session_id = rv
                                    .as_str()
                                    .ok_or("PdtInfoReq.sesstion_id not utf8")?
                                    .to_string()
                            }
                            2 => {
                                pdt_type =
                                    rv.as_i32().ok_or("PdtInfoReq.pdt_type wrong wire type")?
                            }
                            _ => {}
                        }
                    }
                    return Ok(DecodedLubaMsg::PdtInfoReq {
                        header,
                        session_id,
                        pdt_type,
                    });
                }
                PDT_FIELD_GET_INFO_RSP => {
                    let raw = val.as_bytes().ok_or("PdtInfoRsp not length-delimited")?;
                    let mut rr = PbReader::new(raw);
                    let mut session_id = String::new();
                    let mut data_lines = Vec::new();
                    let mut data_state = 0;
                    let mut modules_name = None;
                    while let Some((rf, rv)) = rr.next_field()? {
                        match rf {
                            1 => {
                                session_id = rv
                                    .as_str()
                                    .ok_or("PdtInfoRsp.sesstion_id not utf8")?
                                    .to_string()
                            }
                            2 => {
                                let mb = rv.as_bytes().ok_or("ModulesName not length-delimited")?;
                                let mut mr = PbReader::new(mb);
                                while let Some((mf, mv)) = mr.next_field()? {
                                    if mf == 1 {
                                        modules_name =
                                            Some(mv.as_str().ok_or("modules_name not utf8")?.to_string());
                                    }
                                }
                            }
                            3 => {
                                let ib = rv.as_bytes().ok_or("PdtItem not length-delimited")?;
                                let mut ir = PbReader::new(ib);
                                while let Some((inf, inv)) = ir.next_field()? {
                                    match inf {
                                        1 => {
                                            let s = inv.as_str().ok_or("PdtItem.data_msg not utf8")?;
                                            for line in s.lines() {
                                                let trimmed = line.trim();
                                                if !trimmed.is_empty() {
                                                    data_lines.push(trimmed.to_string());
                                                }
                                            }
                                        }
                                        2 => {
                                            data_state = inv
                                                .as_i32()
                                                .ok_or("PdtItem.data_state wrong wire type")?
                                        }
                                        _ => {}
                                    }
                                }
                            }
                            _ => {}
                        }
                    }
                    return Ok(DecodedLubaMsg::PdtInfoRsp {
                        header,
                        session_id,
                        data_lines,
                        data_state,
                        modules_name,
                    });
                }
                _ => {}
            }
        }
    }

    Ok(DecodedLubaMsg::Other { header })
}

/// Reassembles fragmented BluFi `0xFF02` notifications.
///
/// Every `0x10`-flagged fragment begins with a 2-byte little-endian count of
/// remaining payload bytes (including that fragment's data). The final packet
/// omits the `0x10` flag and carries no 2-byte remaining-length prefix.
#[derive(Debug, Default)]
pub struct BlufiFragmentReassembler {
    buf: Vec<u8>,
    last_remaining: Option<u16>,
    expected_type: Option<u8>,
}

impl BlufiFragmentReassembler {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn reset(&mut self) {
        self.buf.clear();
        self.last_remaining = None;
        self.expected_type = None;
    }

    pub fn push(&mut self, packet: &[u8]) -> Result<Option<Vec<u8>>, String> {
        if packet.len() < 4 {
            self.reset();
            return Err("blufi packet shorter than 4-byte header".to_string());
        }
        let type_byte = packet[0];
        let fc = packet[1];
        let seq = packet[2];
        let data_len = packet[3] as usize;
        if 4 + data_len > packet.len() {
            self.reset();
            return Err(format!(
                "blufi length mismatch: header declares {}, packet has {}",
                data_len,
                packet.len() - 4
            ));
        }
        if (fc & BLUFI_FC_ENCRYPTED) != 0 {
            self.reset();
            return Err("encrypted blufi fragment unsupported in raw reassembler".to_string());
        }

        let data = &packet[4..4 + data_len];
        if (fc & BLUFI_FC_CHECKSUM) != 0 {
            if packet.len() < 4 + data_len + 2 {
                self.reset();
                return Err("blufi checksum flag set but CRC bytes missing".to_string());
            }
            let c1 = blufi_crc16(0, &[seq, data_len as u8]);
            let calc = blufi_crc16(c1, data);
            let stored = u16::from_le_bytes([packet[4 + data_len], packet[4 + data_len + 1]]);
            if calc != stored {
                self.reset();
                return Err(format!(
                    "blufi CRC-16 mismatch: stored 0x{:04x}, computed 0x{:04x}",
                    stored, calc
                ));
            }
        }

        if let Some(exp) = self.expected_type {
            if exp != type_byte {
                self.reset();
                return Err(format!(
                    "blufi fragment type changed mid-stream: 0x{:02x} -> 0x{:02x}",
                    exp, type_byte
                ));
            }
        } else {
            self.expected_type = Some(type_byte);
        }

        if (fc & BLUFI_FC_FRAG) != 0 {
            if data.len() < 2 {
                self.reset();
                return Err("blufi fragmented frame missing 2-byte remaining length".to_string());
            }
            let remaining = u16::from_le_bytes([data[0], data[1]]);
            let chunk = &data[2..];
            if let Some(prev) = self.last_remaining {
                if remaining >= prev {
                    self.reset();
                    return Err(format!(
                        "blufi remaining length did not decrease: {} -> {}",
                        prev, remaining
                    ));
                }
            }
            self.last_remaining = Some(remaining);
            self.buf.extend_from_slice(chunk);
            Ok(None)
        } else {
            self.buf.extend_from_slice(data);
            let complete = std::mem::take(&mut self.buf);
            self.last_remaining = None;
            self.expected_type = None;
            Ok(Some(complete))
        }
    }
}

/// Chunk a protobuf payload into BluFi `0xFF01` custom-data write packets (direction app -> dev).
pub fn chunk_ff01_custom_data(payload: &[u8], max_data_len: usize, start_seq: u8) -> Vec<Vec<u8>> {
    let max_len = max_data_len.clamp(16, 240);
    let mut seq = start_seq;
    if payload.is_empty() {
        return vec![vec![BLUFI_TYPE_DATA_CUSTOM, 0x00, seq, 0]];
    }

    let frag_payload_cap = max_len.saturating_sub(2).max(1);
    let mut offset = 0usize;
    let mut packets = Vec::new();
    while offset < payload.len() {
        let remaining = payload.len() - offset;
        if remaining > max_len {
            let take = frag_payload_cap.min(remaining);
            let mut pkt = Vec::with_capacity(4 + 2 + take);
            pkt.push(BLUFI_TYPE_DATA_CUSTOM);
            pkt.push(BLUFI_FC_FRAG);
            pkt.push(seq);
            pkt.push((2 + take) as u8);
            pkt.extend_from_slice(&(remaining as u16).to_le_bytes());
            pkt.extend_from_slice(&payload[offset..offset + take]);
            packets.push(pkt);
            offset += take;
        } else {
            let mut pkt = Vec::with_capacity(4 + remaining);
            pkt.push(BLUFI_TYPE_DATA_CUSTOM);
            pkt.push(0x00);
            pkt.push(seq);
            pkt.push(remaining as u8);
            pkt.extend_from_slice(&payload[offset..offset + remaining]);
            packets.push(pkt);
            offset += remaining;
        }
        seq = seq.wrapping_add(1);
    }
    packets
}

/// Structured BMS diagnostic report parsed from `PDT_MOD_BATTERY` (`pdt_type = 53`) lines.
#[derive(Debug, Clone, Default, PartialEq, Serialize)]
pub struct BmsReport {
    pub voltage_v: Option<f64>,
    pub current_a: Option<f64>,
    pub soc_pct: Option<f64>,
    pub cell_voltages_v: Vec<f64>,
    pub temperature_c: Option<f64>,
    pub bq_temperature_c: Option<f64>,
    pub mos_temperature_c: Option<f64>,
    pub cell_temperatures_c: Vec<f64>,
    pub capacity_mah: Option<f64>,
    pub design_capacity_mah: Option<f64>,
    pub cycle_times: Option<u32>,
    pub protect_info: Option<String>,
    pub bms_flags: Option<String>,
    pub bms_bs_flags: Option<String>,
    pub charge_plug_flag: Option<i32>,
    pub status_info: Option<String>,
    pub charging_inferred: bool,
    pub raw_kv: BTreeMap<String, String>,
}

fn parse_f64_opt(s: &str) -> Option<f64> {
    let tok = s
        .trim()
        .trim_end_matches(|c: char| matches!(c, 'V' | 'v' | 'A' | 'a' | '%' | 'C' | 'c' | '°'));
    tok.split_whitespace().next()?.parse::<f64>().ok()
}

fn first_f64(raw: &BTreeMap<String, String>, keys: &[&str]) -> Option<f64> {
    keys.iter()
        .find_map(|k| raw.get(*k).and_then(|v| parse_f64_opt(v)))
}

fn first_str(raw: &BTreeMap<String, String>, keys: &[&str]) -> Option<String> {
    keys.iter().find_map(|k| raw.get(*k).cloned())
}

/// Split `key:value` (or `key=value`) diagnostic lines into a normalized `BTreeMap`.
pub fn parse_kv_lines(lines: &[String]) -> BTreeMap<String, String> {
    let mut map = BTreeMap::new();
    for line in lines {
        for segment in line.split(&['\n', '\r', ';'][..]) {
            let trimmed = segment.trim();
            if trimmed.is_empty() {
                continue;
            }
            if let Some((k, v)) = trimmed.split_once(':') {
                let key = k.trim().to_string();
                let val = v.trim().to_string();
                if !key.is_empty() {
                    map.insert(key, val);
                }
            } else if let Some((k, v)) = trimmed.split_once('=') {
                let key = k.trim().to_string();
                let val = v.trim().to_string();
                if !key.is_empty() {
                    map.insert(key, val);
                }
            }
        }
    }
    map
}

/// Parse a `BmsReport` covering both Luba and Yuka (`main_*` / `slave_*`) key schemas.
pub fn parse_bms_report(lines: &[String]) -> BmsReport {
    let raw_kv = parse_kv_lines(lines);
    let mut report = BmsReport {
        voltage_v: first_f64(
            &raw_kv,
            &[
                "voltage",
                "bat_voltage",
                "bms_voltage",
                "afe_voltage",
                "main_voltage",
            ],
        ),
        current_a: first_f64(
            &raw_kv,
            &[
                "current",
                "bat_current",
                "bms_current",
                "afe_current",
                "main_current",
            ],
        ),
        soc_pct: first_f64(
            &raw_kv,
            &[
                "level",
                "bat_level",
                "bms_level",
                "bms_ocv_est_soc",
                "soc",
                "main_soc",
            ],
        ),
        temperature_c: first_f64(
            &raw_kv,
            &["temperature", "bms_temperature", "bat_temperature", "main_temperature"],
        ),
        bq_temperature_c: first_f64(&raw_kv, &["bq_temperature", "main_bq_temperature"]),
        mos_temperature_c: first_f64(&raw_kv, &["mos_temperature", "main_mos_temperature"]),
        capacity_mah: first_f64(
            &raw_kv,
            &[
                "capacity",
                "bms_capacity",
                "main_battery_pack_remaining_capacity",
            ],
        ),
        design_capacity_mah: first_f64(
            &raw_kv,
            &[
                "design_cap",
                "design_capacity",
                "main_battery_rated_capacity",
            ],
        ),
        cycle_times: first_f64(&raw_kv, &["cycle_times", "main_cycle_times"])
            .filter(|v| *v >= 0.0)
            .map(|v| v.round() as u32),
        protect_info: first_str(&raw_kv, &["protect_info", "main_protect_info"]),
        bms_flags: first_str(&raw_kv, &["bms_flags", "main_bms_flags"]),
        bms_bs_flags: first_str(&raw_kv, &["bms_bs_flags", "main_bms_bs_flags"]),
        charge_plug_flag: first_f64(&raw_kv, &["charge_plug_flag"]).map(|v| v.round() as i32),
        status_info: first_str(&raw_kv, &["status_info", "main_status_info"]),
        ..BmsReport::default()
    };

    // Collect cell voltages in numeric index order across Luba and Yuka naming schemes.
    let mut indexed_cells: BTreeMap<usize, f64> = BTreeMap::new();
    let mut indexed_cell_temps: BTreeMap<usize, f64> = BTreeMap::new();
    for (k, v) in &raw_kv {
        let kl = k.to_ascii_lowercase();
        if let Some(idx_str) = kl
            .strip_prefix("cell_voltage_")
            .or_else(|| kl.strip_prefix("cellvoltage_"))
            .or_else(|| kl.strip_prefix("single_cell_voltage_"))
            .or_else(|| kl.strip_prefix("main_single_cell_voltage_"))
            .or_else(|| kl.strip_prefix("yuka_main_single_cell_voltage_"))
            .or_else(|| kl.strip_prefix("cell_v_"))
            .or_else(|| kl.strip_prefix("cell"))
        {
            if !idx_str.is_empty() && idx_str.bytes().all(|b| b.is_ascii_digit()) {
                if let (Ok(idx), Some(val)) = (idx_str.parse::<usize>(), parse_f64_opt(v)) {
                    let volts = if val > 100.0 { val / 1000.0 } else { val };
                    indexed_cells.entry(idx).or_insert(volts);
                }
            }
        }
        if let Some(idx_str) = kl
            .strip_prefix("celltemperature_")
            .or_else(|| kl.strip_prefix("cell_temperature_"))
            .or_else(|| kl.strip_prefix("cell_temp_"))
        {
            if !idx_str.is_empty() && idx_str.bytes().all(|b| b.is_ascii_digit()) {
                if let (Ok(idx), Some(val)) = (idx_str.parse::<usize>(), parse_f64_opt(v)) {
                    indexed_cell_temps.entry(idx).or_insert(val);
                }
            }
        }
    }
    report.cell_voltages_v = indexed_cells.into_values().collect();
    report.cell_temperatures_c = indexed_cell_temps.into_values().collect();
    // Positive pack current infers charging even when `charge_plug_flag` remains 0 on field units.
    report.charging_inferred =
        report.charge_plug_flag == Some(1) || report.current_a.map(|c| c > 0.05).unwrap_or(false);
    report.raw_kv = raw_kv;
    report
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum MotorShowKind {
    Wheel,
    Knife,
    Lift,
}

/// Structured motor telemetry parsed from `wheelShow`, `knifeShow`, or `liftMotorShowEnable`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct MotorShowReport {
    pub kind: MotorShowKind,
    pub wheel_line_mps: Option<f64>,
    pub wheel_ang_rps: Option<f64>,
    pub wheel_currents_a: BTreeMap<String, f64>,
    pub wheel_temps_c: BTreeMap<String, f64>,
    pub knife_rpm_main: Option<f64>,
    pub knife_rpm_left: Option<f64>,
    pub knife_rpm_right: Option<f64>,
    pub knife_current_main_a: Option<f64>,
    pub knife_current_left_a: Option<f64>,
    pub knife_current_right_a: Option<f64>,
    pub lift_height_mm: Option<f64>,
    pub lift_current_a: Option<f64>,
    pub raw_kv: BTreeMap<String, String>,
}

/// Parse space-, comma-, or newline-delimited `key:value` fields from motor show replies.
pub fn parse_motor_show(kind: MotorShowKind, text: &str) -> MotorShowReport {
    let mut raw_kv = BTreeMap::new();
    for token in text.split(|c: char| c == ',' || c == ';' || c == '\n' || c == '\r') {
        let trimmed = token.trim();
        if trimmed.is_empty() {
            continue;
        }
        // Handle whitespace-separated `key:val key2:val2` sequences as well as single pairs.
        if trimmed.matches(':').count() > 1 && !trimmed.contains(": ") {
            for sub in trimmed.split_whitespace() {
                if let Some((k, v)) = sub.split_once(':') {
                    raw_kv.insert(k.trim().to_string(), v.trim().to_string());
                }
            }
        } else if let Some((k, v)) = trimmed.split_once(':') {
            raw_kv.insert(k.trim().to_string(), v.trim().to_string());
        } else if let Some((k, v)) = trimmed.split_once('=') {
            raw_kv.insert(k.trim().to_string(), v.trim().to_string());
        }
    }

    let mut wheel_currents_a = BTreeMap::new();
    let mut wheel_temps_c = BTreeMap::new();
    for (k, v) in &raw_kv {
        let Some(num) = parse_f64_opt(v) else {
            continue;
        };
        let kl = k.to_ascii_lowercase();
        if (kl.contains("wmcur") || kl.ends_with("_cur") || kl.ends_with("cur"))
            && (kl.starts_with('l') || kl.starts_with('r'))
            && !kl.contains("km")
        {
            wheel_currents_a.insert(k.clone(), num);
        }
        if kl.contains("wmtemp")
            || (kl.ends_with("_temp")
                && (kl.starts_with("lf")
                    || kl.starts_with("lb")
                    || kl.starts_with("rf")
                    || kl.starts_with("rb")))
        {
            wheel_temps_c.insert(k.clone(), num);
        }
    }

    MotorShowReport {
        kind,
        wheel_line_mps: first_f64(&raw_kv, &["WLine", "Line", "wline"]),
        wheel_ang_rps: first_f64(&raw_kv, &["WAng", "wang"]),
        wheel_currents_a,
        wheel_temps_c,
        knife_rpm_main: first_f64(&raw_kv, &["KMSpe", "kmspe"]),
        knife_rpm_left: first_f64(&raw_kv, &["lKMSpe", "lkmspe"]),
        knife_rpm_right: first_f64(&raw_kv, &["rKMSpe", "rkmspe"]),
        knife_current_main_a: first_f64(&raw_kv, &["KMCur", "kmcur"]),
        knife_current_left_a: first_f64(&raw_kv, &["lKMCur", "lkmcur"]),
        knife_current_right_a: first_f64(&raw_kv, &["rKMCur", "rkmcur"]),
        lift_height_mm: first_f64(&raw_kv, &["height", "Height"]),
        lift_current_a: first_f64(&raw_kv, &["current", "Current"]),
        raw_kv,
    }
}

/// UDP bridge packet wrapping the verified `msgbus.Message` binary frame.
///
/// Static inspection of Mammotion Kit 4.14.3.2 (`msgbus.udpbus` and `msgbus.__init__`)
/// confirms `UdpBridgeBus` encodes messages with the exact same `LittleEndianStructure`
/// as `libremotion_hw::McuFrame`:
/// `[0xA5, 0x5A, src, dst, cmd, cmd_sub, len_le(2), seq_le(2), payload(len), crc16_modbus_le(2)]`.
/// `M2UdpBus.write_hex` transmits those raw encoded bytes directly in each UDP datagram.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct UdpBridgePacket {
    pub frame: McuFrame,
}

impl UdpBridgePacket {
    pub fn new(src: u8, dst: u8, cmd: u8, cmd_sub: u8, seq: u16, payload: Vec<u8>) -> Self {
        Self {
            frame: McuFrame {
                src,
                dst,
                msg_type: cmd,
                sub_cmd: cmd_sub,
                seq,
                payload,
            },
        }
    }

    pub fn from_mcu_frame(frame: McuFrame) -> Self {
        Self { frame }
    }

    pub fn to_mcu_frame(&self) -> &McuFrame {
        &self.frame
    }

    pub fn encode(&self) -> Result<Vec<u8>, String> {
        self.frame.encode()
    }

    pub fn decode(datagram: &[u8]) -> Result<Self, String> {
        Ok(Self {
            frame: McuFrame::decode(datagram)?,
        })
    }
}

/// RAII guard that opens PDT mode (`type = 83, typeCommand = 1`) and guarantees
/// close (`type = 83, typeCommand = 3`) is sent on completion, error, or drop.
pub struct PdtSessionGuard<'a, T: DiagTransport + ?Sized> {
    transport: &'a mut T,
    timeout: Duration,
    next_seq: i32,
    closed: bool,
}

impl<'a, T: DiagTransport + ?Sized> PdtSessionGuard<'a, T> {
    pub fn open(transport: &'a mut T, timeout: Duration, start_seq: i32) -> Result<Self, String> {
        let open_req = encode_pdt_open(start_seq);
        transport.exchange(&open_req, timeout)?;
        Ok(Self {
            transport,
            timeout,
            next_seq: start_seq.wrapping_add(1),
            closed: false,
        })
    }

    pub fn transport_mut(&mut self) -> &mut T {
        self.transport
    }

    pub fn next_seq(&mut self) -> i32 {
        let s = self.next_seq;
        self.next_seq = self.next_seq.wrapping_add(1);
        s
    }

    pub fn close(mut self) -> Result<Vec<u8>, String> {
        self.closed = true;
        let close_req = encode_pdt_close(self.next_seq);
        self.transport.exchange(&close_req, self.timeout)
    }
}

impl<T: DiagTransport + ?Sized> Drop for PdtSessionGuard<'_, T> {
    fn drop(&mut self) {
        if !self.closed {
            self.closed = true;
            let close_req = encode_pdt_close(self.next_seq);
            let _ = self.transport.exchange(&close_req, self.timeout);
        }
    }
}

/// Execute `op` while PDT mode is open, always transmitting `type = 83, typeCommand = 3` afterward.
pub fn run_with_pdt_guard<T, R, F>(
    transport: &mut T,
    timeout: Duration,
    start_seq: i32,
    op: F,
) -> Result<R, String>
where
    T: DiagTransport + ?Sized,
    F: FnOnce(&mut T, &mut i32) -> Result<R, String>,
{
    let open_req = encode_pdt_open(start_seq);
    transport.exchange(&open_req, timeout)?;
    let mut seq = start_seq.wrapping_add(1);
    let result = op(transport, &mut seq);
    let close_req = encode_pdt_close(seq);
    let close_res = transport.exchange(&close_req, timeout);
    match (result, close_res) {
        (Ok(val), Ok(_)) => Ok(val),
        (Ok(_), Err(close_err)) => Err(format!("PDT close failed: {}", close_err)),
        (Err(op_err), Ok(_)) => Err(op_err),
        (Err(op_err), Err(close_err)) => {
            Err(format!("{} (PDT close also failed: {})", op_err, close_err))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct MockTransport {
        tx_log: Vec<Vec<u8>>,
        reply_fn: Box<dyn FnMut(&[u8]) -> Result<Vec<u8>, String>>,
    }

    impl DiagTransport for MockTransport {
        fn name(&self) -> &str {
            "mock"
        }

        fn exchange(&mut self, request_payload: &[u8], _timeout: Duration) -> Result<Vec<u8>, String> {
            self.tx_log.push(request_payload.to_vec());
            (self.reply_fn)(request_payload)
        }

        fn send_mcu_frame(&mut self, frame: &McuFrame, _timeout: Duration) -> Result<McuFrame, String> {
            Ok(frame.clone())
        }
    }

    #[test]
    fn msgbus_pdt_mode_and_command_roundtrip() {
        let open_bytes = encode_pdt_open(7);
        match decode_luba_msg(&open_bytes).unwrap() {
            DecodedLubaMsg::Msgbus {
                header,
                is_request,
                pkt,
            } => {
                assert_eq!(header.msgtype, 244);
                assert_eq!(header.sender, 7);
                assert_eq!(header.rcver, 13);
                assert_eq!(header.msgattr, 1);
                assert!(is_request);
                assert_eq!(pkt.msg_type, 83);
                assert_eq!(pkt.type_command, 1);
                assert_eq!(pkt.recv_device_id, 15);
                assert_eq!(pkt.send_device_id, 7);
            }
            other => panic!("unexpected decode: {:?}", other),
        }

        let pkt = MsgbusPkt::from_ascii_nul_payload(130, 24, 1, 7, Some("wheelShow"), 9);
        assert_eq!(pkt.data_length, 10);
        assert_eq!(pkt.decode_data_text(), "wheelShow");
        let wire = encode_msgbus_request(&pkt, 9, 0, 1234);
        match decode_luba_msg(&wire).unwrap() {
            DecodedLubaMsg::Msgbus { pkt: dec, .. } => {
                assert_eq!(dec.msg_type, 130);
                assert_eq!(dec.type_command, 24);
                assert_eq!(dec.recv_device_id, 1);
                assert_eq!(dec.decode_data_text(), "wheelShow");
            }
            other => panic!("unexpected decode: {:?}", other),
        }
    }

    #[test]
    fn pdt_info_req_and_rsp_roundtrip_both_schemas() {
        let req = encode_pdt_info_request("bat_req_100", PDT_MOD_BATTERY, 3);
        match decode_luba_msg(&req).unwrap() {
            DecodedLubaMsg::PdtInfoReq {
                header,
                session_id,
                pdt_type,
            } => {
                assert_eq!(header.msgtype, 252);
                assert_eq!(header.subtype, 19);
                assert_eq!(session_id, "bat_req_100");
                assert_eq!(pdt_type, 53);
            }
            other => panic!("unexpected decode: {:?}", other),
        }

        // Repeated string entries (luba_nanopb.proto style).
        let rsp = encode_pdt_info_response(
            "bat_req_100",
            &[
                "voltage:24.40",
                "current:0.84",
                "level:78",
                "charge_plug_flag:0",
                "cell_voltage_0:4.06",
                "cell_voltage_1:4.07",
                "cell_voltage_2:4.07",
                "cell_voltage_3:4.06",
                "cell_voltage_4:4.07",
                "cell_voltage_5:4.07",
                "temperature:23",
                "bq_temperature:27",
                "mos_temperature:26",
                "celltemperature_0:24",
                "celltemperature_1:25",
                "capacity:8191",
                "design_cap:9000",
                "cycle_times:12",
                "protect_info:0x00",
            ],
            0,
            3,
        );
        match decode_luba_msg(&rsp).unwrap() {
            DecodedLubaMsg::PdtInfoRsp {
                session_id,
                data_lines,
                data_state,
                ..
            } => {
                assert_eq!(session_id, "bat_req_100");
                assert_eq!(data_state, 0);
                let bms = parse_bms_report(&data_lines);
                assert_eq!(bms.voltage_v, Some(24.40));
                assert_eq!(bms.current_a, Some(0.84));
                assert_eq!(bms.soc_pct, Some(78.0));
                assert_eq!(bms.cell_voltages_v.len(), 6);
                assert_eq!(bms.temperature_c, Some(23.0));
                assert_eq!(bms.bq_temperature_c, Some(27.0));
                assert_eq!(bms.mos_temperature_c, Some(26.0));
                assert_eq!(bms.cell_temperatures_c, vec![24.0, 25.0]);
                assert_eq!(bms.capacity_mah, Some(8191.0));
                assert_eq!(bms.design_capacity_mah, Some(9000.0));
                assert_eq!(bms.cycle_times, Some(12));
                assert_eq!(bms.charge_plug_flag, Some(0));
                assert!(bms.charging_inferred);
            }
            other => panic!("unexpected decode: {:?}", other),
        }

        // Connect Checking selector 54 with single newline-delimited string (pdt.proto style).
        let cc_req = encode_pdt_info_request("cc_1", PDT_MOD_CONNECT_CHECKING, 4);
        match decode_luba_msg(&cc_req).unwrap() {
            DecodedLubaMsg::PdtInfoReq { pdt_type, .. } => assert_eq!(pdt_type, 54),
            other => panic!("unexpected decode: {:?}", other),
        }
        let cc_rsp = encode_pdt_info_response("cc_1", &["imu:OK\nlidar:OK"], 1, 4);
        match decode_luba_msg(&cc_rsp).unwrap() {
            DecodedLubaMsg::PdtInfoRsp {
                data_lines,
                data_state,
                ..
            } => {
                assert_eq!(data_lines, vec!["imu:OK", "lidar:OK"]);
                assert_eq!(data_state, 1);
            }
            other => panic!("unexpected decode: {:?}", other),
        }
    }

    #[test]
    fn ff02_330_230_130_fragment_reassembly_and_ff01_chunker() {
        let payload: Vec<u8> = (0..330u32).map(|i| (i % 251) as u8).collect();
        // Force 3 fragments: 100 bytes, 100 bytes, 130 bytes (remaining: 330 -> 230 -> final 130).
        let mut p1 = vec![BLUFI_TYPE_DATA_CUSTOM, BLUFI_FC_DIR_DEV_TO_APP | BLUFI_FC_FRAG, 0, 102];
        p1.extend_from_slice(&330u16.to_le_bytes());
        p1.extend_from_slice(&payload[..100]);

        let mut p2 = vec![BLUFI_TYPE_DATA_CUSTOM, BLUFI_FC_DIR_DEV_TO_APP | BLUFI_FC_FRAG, 1, 102];
        p2.extend_from_slice(&230u16.to_le_bytes());
        p2.extend_from_slice(&payload[100..200]);

        let mut p3 = vec![BLUFI_TYPE_DATA_CUSTOM, BLUFI_FC_DIR_DEV_TO_APP, 2, 130];
        p3.extend_from_slice(&payload[200..330]);

        let mut rx = BlufiFragmentReassembler::new();
        assert_eq!(rx.push(&p1).unwrap(), None);
        assert_eq!(rx.push(&p2).unwrap(), None);
        let full = rx.push(&p3).unwrap().expect("final frame reassembled");
        assert_eq!(full, payload);

        // Chunker round-trip through the same reassembler.
        let chunks = chunk_ff01_custom_data(&payload, 102, 5);
        assert_eq!(chunks.len(), 4);
        assert_eq!(chunks[0][1], BLUFI_FC_FRAG);
        assert_eq!(chunks[0][2], 5);
        assert_eq!(chunks.last().unwrap()[1], 0x00);
        let mut rx2 = BlufiFragmentReassembler::new();
        let mut out = None;
        for c in &chunks {
            out = rx2.push(c).unwrap();
        }
        assert_eq!(out, Some(payload));

        // Reject non-decreasing remaining length.
        let mut bad = BlufiFragmentReassembler::new();
        assert!(bad.push(&p1).is_ok());
        assert!(bad.push(&p1).is_err());
    }

    #[test]
    fn motor_show_parsers_extract_key_metrics() {
        let wheel = parse_motor_show(
            MotorShowKind::Wheel,
            "WLine:0.95 WAng:-0.02 lWMCur:0.35 rWMCur:0.34 LF_temp:24 LB_temp:24 RF_temp:25 RB_temp:25",
        );
        assert_eq!(wheel.wheel_line_mps, Some(0.95));
        assert_eq!(wheel.wheel_ang_rps, Some(-0.02));
        assert_eq!(wheel.wheel_currents_a.get("lWMCur"), Some(&0.35));
        assert_eq!(wheel.wheel_temps_c.get("RF_temp"), Some(&25.0));

        let knife = parse_motor_show(
            MotorShowKind::Knife,
            "lKMSpe:3000, rKMSpe:-2990, lKMCur:0.62, rKMCur:0.59",
        );
        assert_eq!(knife.knife_rpm_left, Some(3000.0));
        assert_eq!(knife.knife_rpm_right, Some(-2990.0));
        assert_eq!(knife.knife_current_left_a, Some(0.62));

        let lift = parse_motor_show(MotorShowKind::Lift, "height:70,current:0.05");
        assert_eq!(lift.lift_height_mm, Some(70.0));
        assert_eq!(lift.lift_current_a, Some(0.05));
    }

    #[test]
    fn pdt_session_guard_always_closes_on_error() {
        let mut mock = MockTransport {
            tx_log: Vec::new(),
            reply_fn: Box::new(|req| Ok(req.to_vec())),
        };
        let res: Result<(), String> =
            run_with_pdt_guard(&mut mock, Duration::from_secs(1), 10, |_t, _seq| {
                Err("simulated failure".to_string())
            });
        assert_eq!(res.unwrap_err(), "simulated failure");
        assert_eq!(mock.tx_log.len(), 2);

        match decode_luba_msg(&mock.tx_log[0]).unwrap() {
            DecodedLubaMsg::Msgbus { pkt, .. } => {
                assert_eq!(pkt.msg_type, MSGBUS_TYPE_PDT_MODE);
                assert_eq!(pkt.type_command, PDT_CMD_OPEN);
                assert_eq!(pkt.recv_device_id, 15);
            }
            other => panic!("expected open pkt, got {:?}", other),
        }
        match decode_luba_msg(&mock.tx_log[1]).unwrap() {
            DecodedLubaMsg::Msgbus { pkt, .. } => {
                assert_eq!(pkt.msg_type, MSGBUS_TYPE_PDT_MODE);
                assert_eq!(pkt.type_command, PDT_CMD_CLOSE);
                assert_eq!(pkt.recv_device_id, 15);
            }
            other => panic!("expected close pkt, got {:?}", other),
        }
    }

    #[test]
    fn udp_bridge_packet_roundtrip() {
        let pkt = UdpBridgePacket::new(
            DEV_MOBILEAPP as u8,
            DEV_SOC_PDT as u8,
            130,
            24,
            0x0102,
            b"wheelShow\0".to_vec(),
        );
        let wire = pkt.encode().expect("encode");
        assert_eq!(&wire[..2], &[0xA5, 0x5A]);
        let decoded = UdpBridgePacket::decode(&wire).expect("decode");
        assert_eq!(decoded, pkt);
        let mut corrupt = wire.clone();
        *corrupt.last_mut().unwrap() ^= 0xFF;
        assert!(UdpBridgePacket::decode(&corrupt).is_err());
    }
}
