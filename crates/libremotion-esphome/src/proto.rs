use std::fmt;
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};

// Exact message type IDs verified from official ESPHome api.proto.
pub const MSG_HELLO_REQUEST: u32 = 1;
pub const MSG_HELLO_RESPONSE: u32 = 2;
pub const MSG_CONNECT_REQUEST: u32 = 3; // AuthenticationRequest in api.proto
pub const MSG_CONNECT_RESPONSE: u32 = 4; // AuthenticationResponse in api.proto
pub const MSG_DISCONNECT_REQUEST: u32 = 5;
pub const MSG_DISCONNECT_RESPONSE: u32 = 6;
pub const MSG_PING_REQUEST: u32 = 7;
pub const MSG_PING_RESPONSE: u32 = 8;
pub const MSG_DEVICE_INFO_REQUEST: u32 = 9;
pub const MSG_DEVICE_INFO_RESPONSE: u32 = 10;
pub const MSG_LIST_ENTITIES_REQUEST: u32 = 11;
pub const MSG_LIST_ENTITIES_BINARY_SENSOR_RESPONSE: u32 = 12;
pub const MSG_LIST_ENTITIES_SENSOR_RESPONSE: u32 = 16;
pub const MSG_LIST_ENTITIES_SWITCH_RESPONSE: u32 = 17;
pub const MSG_LIST_ENTITIES_TEXT_SENSOR_RESPONSE: u32 = 18;
pub const MSG_LIST_ENTITIES_DONE_RESPONSE: u32 = 19;
pub const MSG_SUBSCRIBE_STATES_REQUEST: u32 = 20;
pub const MSG_BINARY_SENSOR_STATE_RESPONSE: u32 = 21;
pub const MSG_SENSOR_STATE_RESPONSE: u32 = 25;
pub const MSG_SWITCH_STATE_RESPONSE: u32 = 26;
pub const MSG_TEXT_SENSOR_STATE_RESPONSE: u32 = 27;
pub const MSG_SUBSCRIBE_LOGS_REQUEST: u32 = 28;
pub const MSG_SWITCH_COMMAND_REQUEST: u32 = 33;
pub const MSG_SUBSCRIBE_HA_SERVICES_REQUEST: u32 = 34;
pub const MSG_GET_TIME_REQUEST: u32 = 36;
pub const MSG_GET_TIME_RESPONSE: u32 = 37;
pub const MSG_SUBSCRIBE_HA_STATES_REQUEST: u32 = 38;
pub const MSG_LIST_ENTITIES_SERVICES_RESPONSE: u32 = 41;
pub const MSG_EXECUTE_SERVICE_REQUEST: u32 = 42;
pub const MSG_LIST_ENTITIES_CAMERA_RESPONSE: u32 = 43;
pub const MSG_CAMERA_IMAGE_RESPONSE: u32 = 44;
pub const MSG_CAMERA_IMAGE_REQUEST: u32 = 45;
pub const MSG_LIST_ENTITIES_NUMBER_RESPONSE: u32 = 49;
pub const MSG_NUMBER_STATE_RESPONSE: u32 = 50;
pub const MSG_NUMBER_COMMAND_REQUEST: u32 = 51;
pub const MSG_LIST_ENTITIES_SELECT_RESPONSE: u32 = 52;
pub const MSG_SELECT_STATE_RESPONSE: u32 = 53;
pub const MSG_SELECT_COMMAND_REQUEST: u32 = 54;
pub const MSG_LIST_ENTITIES_BUTTON_RESPONSE: u32 = 61;
pub const MSG_BUTTON_COMMAND_REQUEST: u32 = 62;
pub const MSG_EXECUTE_SERVICE_RESPONSE: u32 = 131;
pub const MSG_DEVICE_CAPABILITIES_REQUEST: u32 = 149;
pub const MSG_DEVICE_CAPABILITIES_RESPONSE: u32 = 150;

pub const WIRE_VARINT: u8 = 0;
pub const WIRE_LEN: u8 = 2;
pub const WIRE_FIXED32: u8 = 5;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Frame {
    pub msg_type: u32,
    pub payload: Vec<u8>,
}

#[derive(Debug)]
pub struct ProtoError(pub String);

impl fmt::Display for ProtoError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(&self.0)
    }
}

impl std::error::Error for ProtoError {}

#[derive(Debug, Default)]
pub struct ProtoWriter {
    buf: Vec<u8>,
}

impl ProtoWriter {
    pub fn new() -> Self {
        Self { buf: Vec::new() }
    }

    pub fn into_bytes(self) -> Vec<u8> {
        self.buf
    }

    fn tag(&mut self, field_num: u32, wire_type: u8) {
        self.raw_varint(((field_num as u64) << 3) | (wire_type as u64));
    }

    pub fn raw_varint(&mut self, mut v: u64) {
        loop {
            let mut b = (v & 0x7f) as u8;
            v >>= 7;
            if v != 0 {
                b |= 0x80;
            }
            self.buf.push(b);
            if v == 0 {
                break;
            }
        }
    }

    pub fn uint32(&mut self, field_num: u32, value: u32) {
        if value != 0 {
            self.tag(field_num, WIRE_VARINT);
            self.raw_varint(value as u64);
        }
    }

    pub fn int32(&mut self, field_num: u32, value: i32) {
        if value != 0 {
            self.tag(field_num, WIRE_VARINT);
            self.raw_varint(value as i64 as u64);
        }
    }

    pub fn bool_field(&mut self, field_num: u32, value: bool) {
        if value {
            self.tag(field_num, WIRE_VARINT);
            self.buf.push(1);
        }
    }

    pub fn fixed32(&mut self, field_num: u32, value: u32) {
        if value != 0 {
            self.tag(field_num, WIRE_FIXED32);
            self.buf.extend_from_slice(&value.to_le_bytes());
        }
    }

    pub fn float(&mut self, field_num: u32, value: f32) {
        if value != 0.0 || value.is_sign_negative() {
            self.tag(field_num, WIRE_FIXED32);
            self.buf.extend_from_slice(&value.to_le_bytes());
        }
    }

    pub fn string(&mut self, field_num: u32, value: &str) {
        if !value.is_empty() {
            self.bytes(field_num, value.as_bytes());
        }
    }

    pub fn string_always(&mut self, field_num: u32, value: &str) {
        self.bytes(field_num, value.as_bytes());
    }

    pub fn bytes(&mut self, field_num: u32, value: &[u8]) {
        self.tag(field_num, WIRE_LEN);
        self.raw_varint(value.len() as u64);
        self.buf.extend_from_slice(value);
    }
}

pub struct ProtoReader<'a> {
    data: &'a [u8],
    pos: usize,
}

pub enum FieldValue<'a> {
    Varint(u64),
    Fixed64(u64),
    Bytes(&'a [u8]),
    Fixed32([u8; 4]),
}

impl<'a> ProtoReader<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    pub fn read_varint(&mut self) -> Result<u64, ProtoError> {
        let mut out = 0u64;
        let mut shift = 0u32;
        loop {
            if self.pos >= self.data.len() {
                return Err(ProtoError("truncated varint".to_string()));
            }
            let b = self.data[self.pos];
            self.pos += 1;
            if shift >= 64 {
                return Err(ProtoError("varint overflow".to_string()));
            }
            out |= ((b & 0x7f) as u64) << shift;
            if b & 0x80 == 0 {
                return Ok(out);
            }
            shift += 7;
        }
    }

    pub fn next_field(&mut self) -> Result<Option<(u32, FieldValue<'a>)>, ProtoError> {
        if self.pos >= self.data.len() {
            return Ok(None);
        }
        let tag = self.read_varint()?;
        let field_num = (tag >> 3) as u32;
        let wire_type = (tag & 0x07) as u8;
        let val = match wire_type {
            0 => FieldValue::Varint(self.read_varint()?),
            1 => {
                let end = self.pos + 8;
                let s = self
                    .data
                    .get(self.pos..end)
                    .ok_or_else(|| ProtoError("truncated fixed64".to_string()))?;
                self.pos = end;
                FieldValue::Fixed64(u64::from_le_bytes(s.try_into().unwrap()))
            }
            2 => {
                let len = self.read_varint()? as usize;
                let end = self
                    .pos
                    .checked_add(len)
                    .ok_or_else(|| ProtoError("length overflow".to_string()))?;
                let s = self
                    .data
                    .get(self.pos..end)
                    .ok_or_else(|| ProtoError("truncated bytes field".to_string()))?;
                self.pos = end;
                FieldValue::Bytes(s)
            }
            5 => {
                let end = self.pos + 4;
                let s = self
                    .data
                    .get(self.pos..end)
                    .ok_or_else(|| ProtoError("truncated fixed32".to_string()))?;
                self.pos = end;
                FieldValue::Fixed32(s.try_into().unwrap())
            }
            other => {
                return Err(ProtoError(format!("unsupported wire type {}", other)));
            }
        };
        Ok(Some((field_num, val)))
    }
}

pub fn zigzag_decode_i32(v: u64) -> i32 {
    let n = v as u32;
    ((n >> 1) as i32) ^ (-((n & 1) as i32))
}

pub fn encode_varint_vec(mut v: u64, out: &mut Vec<u8>) {
    loop {
        let mut b = (v & 0x7f) as u8;
        v >>= 7;
        if v != 0 {
            b |= 0x80;
        }
        out.push(b);
        if v == 0 {
            break;
        }
    }
}

/// Encode plaintext ESPHome frame: `0x00 | varint(payload_len) | varint(msg_type) | payload`.
pub fn encode_frame(msg_type: u32, payload: &[u8]) -> Vec<u8> {
    let mut out = Vec::with_capacity(payload.len() + 12);
    out.push(0x00);
    encode_varint_vec(payload.len() as u64, &mut out);
    encode_varint_vec(msg_type as u64, &mut out);
    out.extend_from_slice(payload);
    out
}

pub fn decode_frame(bytes: &[u8]) -> Result<(Frame, usize), ProtoError> {
    if bytes.is_empty() {
        return Err(ProtoError("empty frame".to_string()));
    }
    if bytes[0] != 0x00 {
        return Err(ProtoError(format!(
            "unsupported ESPHome preamble 0x{:02x} (expected plaintext 0x00)",
            bytes[0]
        )));
    }
    let mut r = ProtoReader::new(&bytes[1..]);
    let payload_len = r.read_varint()? as usize;
    let msg_type = r.read_varint()? as u32;
    let header_len = 1 + r.pos;
    let end = header_len
        .checked_add(payload_len)
        .ok_or_else(|| ProtoError("frame length overflow".to_string()))?;
    let payload = bytes
        .get(header_len..end)
        .ok_or_else(|| ProtoError("truncated frame payload".to_string()))?;
    Ok((
        Frame {
            msg_type,
            payload: payload.to_vec(),
        },
        end,
    ))
}

pub async fn read_frame<R: AsyncRead + Unpin>(reader: &mut R) -> Result<Option<Frame>, ProtoError> {
    let mut indicator = [0u8; 1];
    match reader.read_exact(&mut indicator).await {
        Ok(_) => {}
        Err(e) if e.kind() == std::io::ErrorKind::UnexpectedEof => return Ok(None),
        Err(e) => return Err(ProtoError(e.to_string())),
    }
    if indicator[0] != 0x00 {
        return Err(ProtoError(format!(
            "unsupported ESPHome preamble 0x{:02x}",
            indicator[0]
        )));
    }
    let payload_len = read_varint_async(reader).await? as usize;
    if payload_len > 1024 * 1024 {
        return Err(ProtoError(format!("frame too large: {}", payload_len)));
    }
    let msg_type = read_varint_async(reader).await? as u32;
    let mut payload = vec![0u8; payload_len];
    if payload_len > 0 {
        reader
            .read_exact(&mut payload)
            .await
            .map_err(|e| ProtoError(e.to_string()))?;
    }
    Ok(Some(Frame { msg_type, payload }))
}

async fn read_varint_async<R: AsyncRead + Unpin>(reader: &mut R) -> Result<u64, ProtoError> {
    let mut out = 0u64;
    let mut shift = 0u32;
    let mut byte = [0u8; 1];
    loop {
        reader
            .read_exact(&mut byte)
            .await
            .map_err(|e| ProtoError(e.to_string()))?;
        let b = byte[0];
        if shift >= 64 {
            return Err(ProtoError("varint overflow".to_string()));
        }
        out |= ((b & 0x7f) as u64) << shift;
        if b & 0x80 == 0 {
            return Ok(out);
        }
        shift += 7;
    }
}

pub async fn write_frame<W: AsyncWrite + Unpin>(
    writer: &mut W,
    msg_type: u32,
    payload: &[u8],
) -> Result<(), ProtoError> {
    let frame = encode_frame(msg_type, payload);
    writer
        .write_all(&frame)
        .await
        .map_err(|e| ProtoError(e.to_string()))?;
    writer.flush().await.map_err(|e| ProtoError(e.to_string()))
}
