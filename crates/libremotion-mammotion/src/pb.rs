//! Minimal wire-format protobuf encoder/decoder supporting all types in `luba_nanopb.proto`.

pub const WIRE_VARINT: u8 = 0;
pub const WIRE_FIXED64: u8 = 1;
pub const WIRE_LEN: u8 = 2;
pub const WIRE_FIXED32: u8 = 5;

#[derive(Debug, Default, Clone)]
pub struct PbWriter {
    buf: Vec<u8>,
}

impl PbWriter {
    pub fn new() -> Self {
        Self { buf: Vec::new() }
    }

    pub fn into_bytes(self) -> Vec<u8> {
        self.buf
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.buf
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

    pub fn uint64(&mut self, field_num: u32, value: u64) {
        if value != 0 {
            self.tag(field_num, WIRE_VARINT);
            self.raw_varint(value);
        }
    }

    pub fn int32(&mut self, field_num: u32, value: i32) {
        if value != 0 {
            self.tag(field_num, WIRE_VARINT);
            self.raw_varint(value as i64 as u64);
        }
    }

    pub fn int64(&mut self, field_num: u32, value: i64) {
        if value != 0 {
            self.tag(field_num, WIRE_VARINT);
            self.raw_varint(value as u64);
        }
    }

    pub fn int64_always(&mut self, field_num: u32, value: i64) {
        self.tag(field_num, WIRE_VARINT);
        self.raw_varint(value as u64);
    }

    pub fn packed_int64(&mut self, field_num: u32, values: &[i64]) {
        if values.is_empty() {
            return;
        }
        let mut inner = PbWriter::new();
        for &v in values {
            inner.raw_varint(v as u64);
        }
        self.bytes(field_num, inner.as_bytes());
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

    pub fn float_always(&mut self, field_num: u32, value: f32) {
        self.tag(field_num, WIRE_FIXED32);
        self.buf.extend_from_slice(&value.to_le_bytes());
    }

    pub fn fixed64(&mut self, field_num: u32, value: u64) {
        if value != 0 {
            self.tag(field_num, WIRE_FIXED64);
            self.buf.extend_from_slice(&value.to_le_bytes());
        }
    }

    pub fn double(&mut self, field_num: u32, value: f64) {
        if value != 0.0 || value.is_sign_negative() {
            self.tag(field_num, WIRE_FIXED64);
            self.buf.extend_from_slice(&value.to_le_bytes());
        }
    }

    pub fn double_always(&mut self, field_num: u32, value: f64) {
        self.tag(field_num, WIRE_FIXED64);
        self.buf.extend_from_slice(&value.to_le_bytes());
    }

    pub fn packed_uint32(&mut self, field_num: u32, values: &[u32]) {
        if values.is_empty() {
            return;
        }
        let mut inner = PbWriter::new();
        for &v in values {
            inner.raw_varint(v as u64);
        }
        self.bytes(field_num, inner.as_bytes());
    }

    pub fn string(&mut self, field_num: u32, value: &str) {
        if !value.is_empty() {
            self.bytes(field_num, value.as_bytes());
        }
    }

    pub fn bytes(&mut self, field_num: u32, value: &[u8]) {
        self.tag(field_num, WIRE_LEN);
        self.raw_varint(value.len() as u64);
        self.buf.extend_from_slice(value);
    }

    pub fn message(&mut self, field_num: u32, inner: &PbWriter) {
        self.bytes(field_num, inner.as_bytes());
    }
}

pub enum PbValue<'a> {
    Varint(u64),
    Fixed64(u64),
    Bytes(&'a [u8]),
    Fixed32([u8; 4]),
}

impl<'a> PbValue<'a> {
    pub fn as_u64(&self) -> Option<u64> {
        match *self {
            PbValue::Varint(v) => Some(v),
            PbValue::Fixed64(v) => Some(v),
            _ => None,
        }
    }

    pub fn as_i64(&self) -> Option<i64> {
        self.as_u64().map(|v| v as i64)
    }

    pub fn as_i32(&self) -> Option<i32> {
        match *self {
            PbValue::Varint(v) => Some(v as i32),
            _ => None,
        }
    }

    pub fn as_u32(&self) -> Option<u32> {
        match *self {
            PbValue::Varint(v) => Some(v as u32),
            PbValue::Fixed32(b) => Some(u32::from_le_bytes(b)),
            _ => None,
        }
    }

    pub fn as_f32(&self) -> Option<f32> {
        match *self {
            PbValue::Fixed32(b) => Some(f32::from_le_bytes(b)),
            _ => None,
        }
    }

    pub fn as_bool(&self) -> Option<bool> {
        match *self {
            PbValue::Varint(v) => Some(v != 0),
            _ => None,
        }
    }

    pub fn as_bytes(&self) -> Option<&'a [u8]> {
        match *self {
            PbValue::Bytes(b) => Some(b),
            _ => None,
        }
    }

    pub fn as_str(&self) -> Option<&'a str> {
        self.as_bytes().and_then(|b| std::str::from_utf8(b).ok())
    }
}

pub struct PbReader<'a> {
    data: &'a [u8],
    pos: usize,
}

impl<'a> PbReader<'a> {
    pub fn new(data: &'a [u8]) -> Self {
        Self { data, pos: 0 }
    }

    pub fn read_varint(&mut self) -> Result<u64, String> {
        let mut result = 0u64;
        let mut shift = 0u32;
        loop {
            let b = *self
                .data
                .get(self.pos)
                .ok_or_else(|| "truncated protobuf varint".to_string())?;
            self.pos += 1;
            result |= ((b & 0x7f) as u64) << shift;
            if (b & 0x80) == 0 {
                return Ok(result);
            }
            shift += 7;
            if shift >= 70 {
                return Err("protobuf varint overflow".to_string());
            }
        }
    }

    pub fn next_field(&mut self) -> Result<Option<(u32, PbValue<'a>)>, String> {
        if self.pos >= self.data.len() {
            return Ok(None);
        }
        let tag = self.read_varint()?;
        let field_num = (tag >> 3) as u32;
        let wire_type = (tag & 0x07) as u8;
        if field_num == 0 {
            return Err("invalid protobuf field number 0".to_string());
        }
        let val = match wire_type {
            WIRE_VARINT => PbValue::Varint(self.read_varint()?),
            WIRE_FIXED64 => {
                let end = self.pos.checked_add(8).ok_or("offset overflow")?;
                let slice = self
                    .data
                    .get(self.pos..end)
                    .ok_or_else(|| "truncated fixed64".to_string())?;
                self.pos = end;
                let mut arr = [0u8; 8];
                arr.copy_from_slice(slice);
                PbValue::Fixed64(u64::from_le_bytes(arr))
            }
            WIRE_LEN => {
                let len = self.read_varint()? as usize;
                let end = self.pos.checked_add(len).ok_or("offset overflow")?;
                let slice = self
                    .data
                    .get(self.pos..end)
                    .ok_or_else(|| "truncated length-delimited field".to_string())?;
                self.pos = end;
                PbValue::Bytes(slice)
            }
            WIRE_FIXED32 => {
                let end = self.pos.checked_add(4).ok_or("offset overflow")?;
                let slice = self
                    .data
                    .get(self.pos..end)
                    .ok_or_else(|| "truncated fixed32".to_string())?;
                self.pos = end;
                let mut arr = [0u8; 4];
                arr.copy_from_slice(slice);
                PbValue::Fixed32(arr)
            }
            other => return Err(format!("unsupported protobuf wire type {}", other)),
        };
        Ok(Some((field_num, val)))
    }
}

pub fn decode_packed_varints(bytes: &[u8]) -> Result<Vec<u64>, String> {
    let mut r = PbReader::new(bytes);
    let mut out = Vec::new();
    while r.pos < r.data.len() {
        out.push(r.read_varint()?);
    }
    Ok(out)
}
