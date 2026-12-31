use crc32fast::Hasher as Crc32Hasher;
use flate2::read::DeflateDecoder;
use libremotion_mammotion::crypto::{hex_encode_lower, sha256};
use serde::Serialize;
use serde_json::Value;
use std::collections::{BTreeMap, BTreeSet};
use std::fs::{self, File};
use std::io::Read;
use std::path::{Component, Path, PathBuf};
use std::process::Command;

/// Length of the fixed outer header on Mammotion ATO firmware images.
pub const ATO_HEADER_LEN: usize = 0x1C;
/// Length of the 4-byte prefix between the ATO header and payload.
pub const ATO_PAYLOAD_OFFSET: usize = 0x20;
/// Block size of the sparse XOR scrambler applied from offset 0x1C.
pub const SCRAMBLE_BLOCK_LEN: usize = 32;
/// Standard header length before the zstd stream in CVQH BSP packages.
pub const CVQH_HEADER_LEN: usize = 128;
/// Zstd frame magic bytes (little-endian 0xFD2FB528).
pub const ZSTD_MAGIC: [u8; 4] = [0x28, 0xB5, 0x2F, 0xFD];
/// ESP-IDF application descriptor magic word at image offset 0x20.
pub const ESP32_APP_DESC_MAGIC: u32 = 0xABCD_5432;
/// Flattened Device Tree (FDT/FIT) big-endian magic.
const FDT_MAGIC: u32 = 0xD00D_FEED;

/// Undo Mammotion's sparse XOR scramble on ATO*, CVQH, and BUPG containers.
///
/// Starting at `0x1C`, for each block where `b + 32 < input.len()`, bytes
/// `[t .. t + 4]` (where `t = b + 6 + 4 * (input[b + 5] % 6)`) are XORed with
/// `input[b - 1 .. b + 3]`.
///
/// Note on boundary condition: `scripts/ato_decode.py` looped through
/// `b <= len - 32`, which corrupts the final 32-byte block whenever
/// `(len - 0x1C) % 32 == 0`. Strict `b + 32 < input.len()` matches
/// Mammotion's own `.ota -> .bin` RTK firmware pairs byte-for-byte (5/5) and
/// avoids corrupting the tail of `204-MNCutterfG4BT`.
pub fn descramble(input: &[u8]) -> Vec<u8> {
    let mut out = input.to_vec();
    descramble_in_place(&mut out);
    out
}

/// Apply Mammotion's sparse XOR scramble.
///
/// Each block writes only within `[b + 6, b + 29]`, which is disjoint from
/// both its own selector/key bytes and every adjacent block's selector/key
/// bytes. The transform is therefore its own exact involution.
pub fn scramble(input: &[u8]) -> Vec<u8> {
    descramble(input)
}

fn descramble_in_place(buf: &mut [u8]) {
    if buf.len() <= ATO_HEADER_LEN + SCRAMBLE_BLOCK_LEN {
        return;
    }
    let mut b = ATO_HEADER_LEN;
    while b + SCRAMBLE_BLOCK_LEN < buf.len() {
        let sel = (buf[b + 5] % 6) as usize;
        let t = b + 6 + 4 * sel;
        let k0 = buf[b - 1];
        let k1 = buf[b];
        let k2 = buf[b + 1];
        let k3 = buf[b + 2];
        buf[t] ^= k0;
        buf[t + 1] ^= k1;
        buf[t + 2] ^= k2;
        buf[t + 3] ^= k3;
        b += SCRAMBLE_BLOCK_LEN;
    }
}

/// Pure-Rust RFC 1321 MD5 digest.
pub fn md5(data: &[u8]) -> [u8; 16] {
    let mut state = Md5::new();
    state.update(data);
    state.finalize()
}

/// Lowercase hexadecimal RFC 1321 MD5 digest.
pub fn md5_hex(data: &[u8]) -> String {
    hex_encode_lower(&md5(data))
}

/// Compute lowercase hex MD5 of a file, optionally capped to `limit` bytes.
pub fn md5_file_prefix(path: &Path, limit: Option<u64>) -> Result<String, String> {
    let mut file = File::open(path).map_err(|e| format!("open {}: {e}", path.display()))?;
    let mut hasher = Md5::new();
    let mut buf = [0u8; 64 * 1024];
    let mut remaining = limit;
    loop {
        let to_read = match remaining {
            Some(0) => break,
            Some(rem) => (buf.len() as u64).min(rem) as usize,
            None => buf.len(),
        };
        let n = file
            .read(&mut buf[..to_read])
            .map_err(|e| format!("read {}: {e}", path.display()))?;
        if n == 0 {
            break;
        }
        hasher.update(&buf[..n]);
        if let Some(rem) = remaining.as_mut() {
            *rem -= n as u64;
        }
    }
    Ok(hex_encode_lower(&hasher.finalize()))
}

struct Md5 {
    state: [u32; 4],
    count: u64,
    buffer: [u8; 64],
    buf_len: usize,
}

impl Md5 {
    const SHIFTS: [u32; 64] = [
        7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 7, 12, 17, 22, 5, 9, 14, 20, 5, 9, 14, 20, 5,
        9, 14, 20, 5, 9, 14, 20, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 4, 11, 16, 23, 6, 10,
        15, 21, 6, 10, 15, 21, 6, 10, 15, 21, 6, 10, 15, 21,
    ];

    const K: [u32; 64] = [
        0xD76A_A478, 0xE8C7_B756, 0x2420_70DB, 0xC1BD_CEEE, 0xF57C_0FAF, 0x4787_C62A, 0xA830_4613,
        0xFD46_9501, 0x6980_98D8, 0x8B44_F7AF, 0xFFFF_5BB1, 0x895C_D7BE, 0x6B90_1122, 0xFD98_7193,
        0xA679_438E, 0x49B4_0821, 0xF61E_2562, 0xC040_B340, 0x265E_5A51, 0xE9B6_C7AA, 0xD62F_105D,
        0x0244_1453, 0xD8A1_E681, 0xE7D3_FBC8, 0x21E1_CDE6, 0xC337_07D6, 0xF4D5_0D87, 0x455A_14ED,
        0xA9E3_E905, 0xFCEF_A3F8, 0x676F_02D9, 0x8D2A_4C8A, 0xFFFA_3942, 0x8771_F681, 0x6D9D_6122,
        0xFDE5_380C, 0xA4BE_EA44, 0x4BDE_CFA9, 0xF6BB_4B60, 0xBEBF_BC70, 0x289B_7EC6, 0xEAA1_27FA,
        0xD4EF_3085, 0x0488_1D05, 0xD9D4_D039, 0xE6DB_99E5, 0x1FA2_7CF8, 0xC4AC_5665, 0xF429_2244,
        0x432A_FF97, 0xAB94_23A7, 0xFC93_A039, 0x655B_59C3, 0x8F0C_CC92, 0xFFEF_F47D, 0x8584_5DD1,
        0x6FA8_7E4F, 0xFE2C_E6E0, 0xA301_4314, 0x4E08_11A1, 0xF753_7E82, 0xBD3A_F235, 0x2AD7_D2BB,
        0xEB86_D391,
    ];

    fn new() -> Self {
        Self {
            state: [0x6745_2301, 0xEFCD_AB89, 0x98BA_DCFE, 0x1032_5476],
            count: 0,
            buffer: [0u8; 64],
            buf_len: 0,
        }
    }

    fn update(&mut self, mut input: &[u8]) {
        self.count = self.count.wrapping_add(input.len() as u64);
        if self.buf_len > 0 {
            let take = (64 - self.buf_len).min(input.len());
            self.buffer[self.buf_len..self.buf_len + take].copy_from_slice(&input[..take]);
            self.buf_len += take;
            input = &input[take..];
            if self.buf_len == 64 {
                let block = self.buffer;
                self.compress(&block);
                self.buf_len = 0;
            }
        }
        while input.len() >= 64 {
            let mut block = [0u8; 64];
            block.copy_from_slice(&input[..64]);
            self.compress(&block);
            input = &input[64..];
        }
        if !input.is_empty() {
            self.buffer[..input.len()].copy_from_slice(input);
            self.buf_len = input.len();
        }
    }

    fn finalize(mut self) -> [u8; 16] {
        let bit_len = self.count.wrapping_mul(8);
        let mut pad = [0u8; 72];
        pad[0] = 0x80;
        let pad_len = if self.buf_len < 56 {
            56 - self.buf_len
        } else {
            120 - self.buf_len
        };
        self.update(&pad[..pad_len]);
        self.update(&bit_len.to_le_bytes());

        let mut out = [0u8; 16];
        for (i, word) in self.state.iter().enumerate() {
            out[i * 4..i * 4 + 4].copy_from_slice(&word.to_le_bytes());
        }
        out
    }

    fn compress(&mut self, block: &[u8; 64]) {
        let mut m = [0u32; 16];
        for (i, word) in m.iter_mut().enumerate() {
            *word = u32::from_le_bytes([
                block[i * 4],
                block[i * 4 + 1],
                block[i * 4 + 2],
                block[i * 4 + 3],
            ]);
        }

        let mut a = self.state[0];
        let mut b = self.state[1];
        let mut c = self.state[2];
        let mut d = self.state[3];

        for i in 0..64 {
            let (f, g) = match i {
                0..=15 => ((b & c) | ((!b) & d), i),
                16..=31 => ((d & b) | ((!d) & c), (5 * i + 1) % 16),
                32..=47 => (b ^ c ^ d, (3 * i + 5) % 16),
                _ => (c ^ (b | (!d)), (7 * i) % 16),
            };
            let temp = d;
            d = c;
            c = b;
            let sum = a.wrapping_add(f).wrapping_add(Self::K[i]).wrapping_add(m[g]);
            b = b.wrapping_add(sum.rotate_left(Self::SHIFTS[i]));
            a = temp;
        }

        self.state[0] = self.state[0].wrapping_add(a);
        self.state[1] = self.state[1].wrapping_add(b);
        self.state[2] = self.state[2].wrapping_add(c);
        self.state[3] = self.state[3].wrapping_add(d);
    }
}

/// Metadata for one entry inside a ZIP archive.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct ZipEntryInfo {
    pub name: String,
    pub method: u16,
    pub compressed_size: u64,
    pub uncompressed_size: u64,
    pub crc32: u32,
    pub local_header_offset: u64,
}

fn read_u16_le(data: &[u8], off: usize) -> Option<u16> {
    let bytes = data.get(off..off + 2)?;
    Some(u16::from_le_bytes([bytes[0], bytes[1]]))
}

fn read_u32_le(data: &[u8], off: usize) -> Option<u32> {
    let bytes = data.get(off..off + 4)?;
    Some(u32::from_le_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
}

fn read_u32_be(data: &[u8], off: usize) -> Option<u32> {
    let bytes = data.get(off..off + 4)?;
    Some(u32::from_be_bytes([bytes[0], bytes[1], bytes[2], bytes[3]]))
}

fn read_u64_le(data: &[u8], off: usize) -> Option<u64> {
    let bytes = data.get(off..off + 8)?;
    Some(u64::from_le_bytes([
        bytes[0], bytes[1], bytes[2], bytes[3], bytes[4], bytes[5], bytes[6], bytes[7],
    ]))
}

/// Validate that a ZIP entry path is strictly relative and free of traversal.
pub fn validate_safe_zip_path(name: &str) -> Result<PathBuf, String> {
    if name.is_empty() {
        return Err("empty ZIP entry path".to_string());
    }
    if name.contains('\0') {
        return Err(format!("ZIP entry path contains NUL byte: {name:?}"));
    }
    if name.starts_with('/') || name.starts_with('\\') {
        return Err(format!("ZIP entry path must not be absolute: {name}"));
    }
    if name.contains('\\') {
        return Err(format!("ZIP entry path contains backslash: {name}"));
    }
    if name.len() >= 2 && name.as_bytes()[0].is_ascii_alphabetic() && name.as_bytes()[1] == b':' {
        return Err(format!("ZIP entry path has drive prefix: {name}"));
    }
    let path = Path::new(name);
    let mut clean = PathBuf::new();
    for comp in path.components() {
        match comp {
            Component::Normal(seg) => clean.push(seg),
            Component::CurDir => {}
            Component::ParentDir | Component::RootDir | Component::Prefix(_) => {
                return Err(format!("ZIP entry path escapes target directory: {name}"));
            }
        }
    }
    if clean.as_os_str().is_empty() && !name.ends_with('/') {
        return Err(format!("ZIP entry path resolves to empty path: {name}"));
    }
    Ok(clean)
}

fn is_zip_bytes(data: &[u8]) -> bool {
    data.len() >= 22 && (data.starts_with(b"PK\x03\x04") || data.starts_with(b"PK\x05\x06"))
}

/// Read central directory entries from a ZIP archive in memory.
pub fn read_zip_entries(data: &[u8]) -> Result<Vec<ZipEntryInfo>, String> {
    if data.len() < 22 {
        return Err("ZIP buffer shorter than EOCD record".to_string());
    }
    let search_start = data.len().saturating_sub(22 + 65_535);
    let mut eocd_off = None;
    let mut pos = data.len() - 22;
    loop {
        if data.get(pos..pos + 4) == Some(b"PK\x05\x06") {
            let comment_len = read_u16_le(data, pos + 20).unwrap_or(u16::MAX) as usize;
            if pos + 22 + comment_len == data.len() {
                eocd_off = Some(pos);
                break;
            }
        }
        if pos == search_start {
            break;
        }
        pos -= 1;
    }
    let eocd = eocd_off.ok_or_else(|| "ZIP end-of-central-directory record not found".to_string())?;
    let total_entries = read_u16_le(data, eocd + 10)
        .ok_or_else(|| "truncated ZIP EOCD entry count".to_string())? as usize;
    let cd_size = read_u32_le(data, eocd + 12)
        .ok_or_else(|| "truncated ZIP EOCD cd size".to_string())? as usize;
    let cd_off = read_u32_le(data, eocd + 16)
        .ok_or_else(|| "truncated ZIP EOCD cd offset".to_string())? as usize;

    let cd_end = cd_off
        .checked_add(cd_size)
        .ok_or_else(|| "ZIP central directory offset overflow".to_string())?;
    if cd_end > data.len() {
        return Err("ZIP central directory extends past end of file".to_string());
    }

    let mut entries = Vec::with_capacity(total_entries.min(4096));
    let mut cursor = cd_off;
    for _ in 0..total_entries {
        if data.get(cursor..cursor + 4) != Some(b"PK\x01\x02") {
            return Err(format!("invalid ZIP central directory signature at offset {cursor}"));
        }
        let method = read_u16_le(data, cursor + 10)
            .ok_or_else(|| "truncated ZIP cd method".to_string())?;
        let crc32 =
            read_u32_le(data, cursor + 16).ok_or_else(|| "truncated ZIP cd crc32".to_string())?;
        let compressed_size = read_u32_le(data, cursor + 20)
            .ok_or_else(|| "truncated ZIP cd compressed size".to_string())?
            as u64;
        let uncompressed_size = read_u32_le(data, cursor + 24)
            .ok_or_else(|| "truncated ZIP cd uncompressed size".to_string())?
            as u64;
        let name_len = read_u16_le(data, cursor + 28)
            .ok_or_else(|| "truncated ZIP cd name len".to_string())? as usize;
        let extra_len = read_u16_le(data, cursor + 30)
            .ok_or_else(|| "truncated ZIP cd extra len".to_string())? as usize;
        let comment_len = read_u16_le(data, cursor + 32)
            .ok_or_else(|| "truncated ZIP cd comment len".to_string())? as usize;
        let local_header_offset = read_u32_le(data, cursor + 42)
            .ok_or_else(|| "truncated ZIP cd local header offset".to_string())?
            as u64;
        let name_start = cursor + 46;
        let name_end = name_start
            .checked_add(name_len)
            .ok_or_else(|| "ZIP cd name overflow".to_string())?;
        let name_bytes = data
            .get(name_start..name_end)
            .ok_or_else(|| "truncated ZIP cd name".to_string())?;
        let name = String::from_utf8(name_bytes.to_vec())
            .map_err(|_| format!("ZIP entry name is not valid UTF-8 at offset {cursor}"))?;
        let _ = validate_safe_zip_path(&name)?;

        cursor = name_end
            .checked_add(extra_len)
            .and_then(|v| v.checked_add(comment_len))
            .ok_or_else(|| "ZIP cd record overflow".to_string())?;
        if cursor > data.len() {
            return Err("truncated ZIP central directory record".to_string());
        }

        entries.push(ZipEntryInfo {
            name,
            method,
            compressed_size,
            uncompressed_size,
            crc32,
            local_header_offset,
        });
    }

    Ok(entries)
}

/// Extract and CRC32-verify one entry from a ZIP archive in memory.
pub fn extract_zip_entry(data: &[u8], entry: &ZipEntryInfo) -> Result<Vec<u8>, String> {
    let _ = validate_safe_zip_path(&entry.name)?;
    let lfh = entry.local_header_offset as usize;
    if data.get(lfh..lfh + 4) != Some(b"PK\x03\x04") {
        return Err(format!(
            "invalid ZIP local file header for {} at offset {lfh}",
            entry.name
        ));
    }
    let name_len = read_u16_le(data, lfh + 26)
        .ok_or_else(|| format!("truncated ZIP local header name len for {}", entry.name))?
        as usize;
    let extra_len = read_u16_le(data, lfh + 28)
        .ok_or_else(|| format!("truncated ZIP local header extra len for {}", entry.name))?
        as usize;
    let data_start = lfh
        .checked_add(30)
        .and_then(|v| v.checked_add(name_len))
        .and_then(|v| v.checked_add(extra_len))
        .ok_or_else(|| format!("ZIP local data offset overflow for {}", entry.name))?;
    let csize = usize::try_from(entry.compressed_size)
        .map_err(|_| format!("ZIP entry too large for platform memory: {}", entry.name))?;
    let data_end = data_start
        .checked_add(csize)
        .ok_or_else(|| format!("ZIP local data end overflow for {}", entry.name))?;
    let comp = data
        .get(data_start..data_end)
        .ok_or_else(|| format!("truncated ZIP payload for {}", entry.name))?;

    let out = match entry.method {
        0 => comp.to_vec(),
        8 => {
            let mut decoder = DeflateDecoder::new(comp);
            let mut buf = Vec::new();
            decoder
                .read_to_end(&mut buf)
                .map_err(|e| format!("deflate decode failed for {}: {e}", entry.name))?;
            buf
        }
        other => {
            return Err(format!(
                "unsupported ZIP compression method {other} for {}",
                entry.name
            ));
        }
    };

    if out.len() as u64 != entry.uncompressed_size {
        return Err(format!(
            "ZIP uncompressed size mismatch for {}: expected {}, got {}",
            entry.name,
            entry.uncompressed_size,
            out.len()
        ));
    }
    let mut hasher = Crc32Hasher::new();
    hasher.update(&out);
    let actual_crc = hasher.finalize();
    if actual_crc != entry.crc32 {
        return Err(format!(
            "ZIP CRC32 mismatch for {}: expected 0x{:08x}, got 0x{:08x}",
            entry.name, entry.crc32, actual_crc
        ));
    }
    Ok(out)
}

/// Container classification for Mammotion OTA files.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum OtaContainerKind {
    AtoCortexM,
    AtoEsp32,
    AtoZip,
    AtoZstd,
    AtoRaw,
    CvqhBsp,
    BupgDelta,
    RawZip,
    RawZstd,
    Unknown,
}

/// Detected Cortex-M vector table summary.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct CortexMInfo {
    pub initial_sp: u32,
    pub reset_handler: u32,
    pub is_app_slot: bool,
}

/// Parsed ESP-IDF application descriptor summary.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Esp32AppInfo {
    pub chip_id: u16,
    pub secure_version: u32,
    pub version: String,
    pub project_name: String,
    pub build_time: String,
    pub build_date: String,
    pub idf_or_git_hash: String,
    pub elf_sha256: String,
}

/// Parsed BUPG middleware delta header summary.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct BupgInfo {
    pub header_name: String,
    pub zstd_offset: Option<usize>,
    pub old_size: Option<u64>,
    pub old_sha256: Option<String>,
    pub new_size: Option<u64>,
    pub new_sha256: Option<String>,
}

/// One sub-image inside a U-Boot FIT/FDT `boot.img`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct FitImageInfo {
    pub name: String,
    pub description: Option<String>,
    pub image_type: Option<String>,
    pub arch: Option<String>,
    pub os: Option<String>,
    pub compression: Option<String>,
    pub size: Option<usize>,
    pub sha256: Option<String>,
}

/// Parsed Flattened Device Tree / U-Boot FIT summary.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct FitSummary {
    pub version: u32,
    pub total_size: u32,
    pub sha256: String,
    pub images: Vec<FitImageInfo>,
}

/// Verification result for one `bsp/data.json` `md5_scope` entry.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct Md5CheckResult {
    pub file: String,
    pub scope_bytes: u64,
    pub expected_md5: String,
    pub actual_md5: String,
    pub ok: bool,
}

/// Inspection metadata for a single firmware file/module.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct OtaModuleInfo {
    pub file: String,
    pub size: u64,
    pub sha256: String,
    pub md5: String,
    pub outer_magic: String,
    pub header_name: Option<String>,
    pub header_version: Option<String>,
    pub manifest_mod_id: Option<u32>,
    pub manifest_version: Option<String>,
    pub prefix_hex: Option<String>,
    pub container: OtaContainerKind,
    pub payload_size: u64,
    pub payload_sha256: Option<String>,
    pub cortex_m: Option<CortexMInfo>,
    pub esp32: Option<Esp32AppInfo>,
    pub bupg: Option<BupgInfo>,
    pub zip_entries: Vec<String>,
    pub version_hints: Vec<String>,
    pub notes: Vec<String>,
}

/// Result of inspecting a single `.ota`/`.bin`, release directory, or `.zip` bundle.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct OtaInspectionReport {
    pub input: String,
    pub is_bundle: bool,
    pub release_version: Option<String>,
    pub manifest_file: Option<String>,
    pub modules: Vec<OtaModuleInfo>,
}

/// Per-module outcome from `unpack_path`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct OtaUnpackModuleReport {
    pub file: String,
    pub container: OtaContainerKind,
    pub outputs: Vec<String>,
    pub payload_sha256: Option<String>,
    pub md5_checks: Vec<Md5CheckResult>,
    pub boot_fit: Option<FitSummary>,
    pub warnings: Vec<String>,
}

/// Result of unpacking an OTA file or release bundle.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct OtaUnpackReport {
    pub input: String,
    pub out_dir: String,
    pub raw_zst: bool,
    pub modules: Vec<OtaUnpackModuleReport>,
}

/// Comparison result for one module between old and new firmware inputs.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct OtaModuleDiff {
    pub key: String,
    pub status: String,
    pub old_version: Option<String>,
    pub new_version: Option<String>,
    pub is_rollback: bool,
    pub old_size: Option<u64>,
    pub new_size: Option<u64>,
    pub size_delta: Option<i64>,
    pub old_sha256: Option<String>,
    pub new_sha256: Option<String>,
    pub old_container: Option<OtaContainerKind>,
    pub new_container: Option<OtaContainerKind>,
}

/// Comparison report emitted by `diff_paths`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct OtaDiffReport {
    pub old_input: String,
    pub new_input: String,
    pub old_release_version: Option<String>,
    pub new_release_version: Option<String>,
    pub release_is_rollback: bool,
    pub added: usize,
    pub removed: usize,
    pub changed: usize,
    pub unchanged: usize,
    pub rollbacks: usize,
    pub modules: Vec<OtaModuleDiff>,
}

#[derive(Debug, Clone, Default)]
struct ManifestInfo {
    release_version: Option<String>,
    by_filename: BTreeMap<String, ManifestModuleMeta>,
}

#[derive(Debug, Clone, Default)]
struct ManifestModuleMeta {
    mod_id: Option<u32>,
    version: Option<String>,
    expected_size: Option<u64>,
    expected_md5: Option<String>,
}

fn cstr_ascii(slice: &[u8]) -> String {
    let end = slice.iter().position(|&b| b == 0).unwrap_or(slice.len());
    String::from_utf8_lossy(&slice[..end]).trim().to_string()
}

fn detect_cortex_m(payload: &[u8]) -> Option<CortexMInfo> {
    if payload.len() < 8 {
        return None;
    }
    let sp = read_u32_le(payload, 0)?;
    let reset = read_u32_le(payload, 4)?;
    let sp_valid = (0x2000_0000..=0x2010_0000).contains(&sp) && (sp & 0x3) == 0;
    let rst_valid = (reset & 1) == 1 && (0x0800_0000..0x0840_0000).contains(&(reset & !1));
    if sp_valid && rst_valid {
        let rst_addr = reset & !1;
        Some(CortexMInfo {
            initial_sp: sp,
            reset_handler: reset,
            is_app_slot: rst_addr >= 0x0800_2000,
        })
    } else {
        None
    }
}

fn detect_esp32(payload: &[u8]) -> Option<Esp32AppInfo> {
    if payload.len() < 0xD0 || payload[0] != 0xE9 {
        return None;
    }
    let magic = read_u32_le(payload, 0x20)?;
    if magic != ESP32_APP_DESC_MAGIC {
        return None;
    }
    let chip_id = read_u16_le(payload, 12).unwrap_or(0);
    let secure_version = read_u32_le(payload, 0x24).unwrap_or(0);
    let version = cstr_ascii(&payload[0x30..0x50]);
    let project_name = cstr_ascii(&payload[0x50..0x70]);
    let build_time = cstr_ascii(&payload[0x70..0x80]);
    let build_date = cstr_ascii(&payload[0x80..0x90]);
    let idf_or_git_hash = cstr_ascii(&payload[0x90..0xB0]);
    let elf_sha256 = hex_encode_lower(&payload[0xB0..0xD0]);
    Some(Esp32AppInfo {
        chip_id,
        secure_version,
        version,
        project_name,
        build_time,
        build_date,
        idf_or_git_hash,
        elf_sha256,
    })
}

fn find_bytes(haystack: &[u8], needle: &[u8], start: usize) -> Option<usize> {
    if needle.is_empty() || start >= haystack.len() || haystack.len() - start < needle.len() {
        return None;
    }
    haystack[start..]
        .windows(needle.len())
        .position(|w| w == needle)
        .map(|idx| start + idx)
}

fn parse_bupg(descrambled: &[u8]) -> BupgInfo {
    let header_name = if descrambled.len() >= 44 {
        cstr_ascii(&descrambled[12..44])
    } else {
        String::new()
    };
    let zstd_offset = find_bytes(descrambled, &ZSTD_MAGIC, 128)
        .or_else(|| find_bytes(descrambled, &ZSTD_MAGIC, 0));
    let (old_size, old_sha256, new_size, new_sha256) = if zstd_offset.unwrap_or(0) >= 208
        && descrambled.len() >= 200
    {
        (
            read_u64_le(descrambled, 120),
            Some(hex_encode_lower(&descrambled[128..160])),
            read_u64_le(descrambled, 160),
            Some(hex_encode_lower(&descrambled[168..200])),
        )
    } else {
        (None, None, None, None)
    };
    BupgInfo {
        header_name,
        zstd_offset,
        old_size,
        old_sha256,
        new_size,
        new_sha256,
    }
}

fn extract_version_hints(payload: &[u8]) -> Vec<String> {
    let cap = payload.len().min(2 * 1024 * 1024);
    let data = &payload[..cap];
    let mut seen = BTreeSet::new();
    let mut hints = Vec::new();
    let mut i = 0;
    while i < data.len() && hints.len() < 12 {
        let b = data[i];
        if b.is_ascii_digit() || b == b'V' || b == b'v' {
            let start = i;
            while i < data.len()
                && (data[i].is_ascii_alphanumeric()
                    || data[i] == b'.'
                    || data[i] == b'-'
                    || data[i] == b'_')
                && i - start < 32
            {
                i += 1;
            }
            let cand = &data[start..i];
            if is_version_hint(cand) {
                if let Ok(s) = std::str::from_utf8(cand) {
                    if seen.insert(s.to_string()) {
                        hints.push(s.to_string());
                    }
                }
            }
        } else {
            i += 1;
        }
    }
    hints
}

fn is_version_hint(bytes: &[u8]) -> bool {
    let stripped = if matches!(bytes.first(), Some(b'v' | b'V')) {
        &bytes[1..]
    } else {
        bytes
    };
    let parts: Vec<&[u8]> = stripped.split(|&c| c == b'.').collect();
    if parts.len() < 3 || parts.len() > 4 {
        return false;
    }
    parts.iter().all(|p| {
        !p.is_empty() && p.len() <= 5 && p.iter().all(|c| c.is_ascii_digit())
    })
}

fn is_scrambled_magic(raw: &[u8]) -> bool {
    raw.len() >= 4
        && (raw.starts_with(b"ATO") || raw.starts_with(b"CVQH") || raw.starts_with(b"BUPG"))
}

fn magic_display(raw: &[u8]) -> String {
    let take = raw.len().min(4);
    if raw[..take].iter().all(|b| b.is_ascii_graphic() || *b == b' ') {
        String::from_utf8_lossy(&raw[..take]).to_string()
    } else {
        format!("0x{}", hex_encode_lower(&raw[..take]))
    }
}

fn inspect_bytes(
    file_name: &str,
    raw: &[u8],
    manifest_meta: Option<&ManifestModuleMeta>,
) -> OtaModuleInfo {
    let outer_magic = magic_display(raw);
    let file_sha256 = hex_encode_lower(&sha256(raw));
    let file_md5 = md5_hex(raw);
    let scrambled = is_scrambled_magic(raw);
    let descrambled = if scrambled { descramble(raw) } else { raw.to_vec() };

    let mut info = OtaModuleInfo {
        file: file_name.to_string(),
        size: raw.len() as u64,
        sha256: file_sha256,
        md5: file_md5,
        outer_magic,
        header_name: None,
        header_version: None,
        manifest_mod_id: manifest_meta.and_then(|m| m.mod_id),
        manifest_version: manifest_meta.and_then(|m| m.version.clone()),
        prefix_hex: None,
        container: OtaContainerKind::Unknown,
        payload_size: raw.len() as u64,
        payload_sha256: None,
        cortex_m: None,
        esp32: None,
        bupg: None,
        zip_entries: Vec::new(),
        version_hints: Vec::new(),
        notes: Vec::new(),
    };

    if let Some(meta) = manifest_meta {
        if let Some(exp_sz) = meta.expected_size {
            if exp_sz != raw.len() as u64 {
                info.notes.push(format!(
                    "manifest size mismatch: expected {exp_sz}, actual {}",
                    raw.len()
                ));
            }
        }
        if let Some(exp_md5) = &meta.expected_md5 {
            if !exp_md5.eq_ignore_ascii_case(&info.md5) {
                info.notes.push(format!(
                    "manifest md5 mismatch: expected {}, actual {}",
                    exp_md5, info.md5
                ));
            }
        }
    }

    if raw.starts_with(b"CVQH") {
        info.container = OtaContainerKind::CvqhBsp;
        if descrambled.len() >= 48 {
            let n = cstr_ascii(&descrambled[16..48]);
            if !n.is_empty() {
                info.header_name = Some(n);
            }
        }
        if descrambled.len() >= 80 {
            let v = cstr_ascii(&descrambled[48..80]);
            if !v.is_empty() {
                info.header_version = Some(v);
            }
        }
        let zoff = if descrambled.get(CVQH_HEADER_LEN..CVQH_HEADER_LEN + 4) == Some(&ZSTD_MAGIC) {
            CVQH_HEADER_LEN
        } else {
            find_bytes(&descrambled, &ZSTD_MAGIC, CVQH_HEADER_LEN).unwrap_or(CVQH_HEADER_LEN)
        };
        if zoff <= descrambled.len() {
            let payload = &descrambled[zoff..];
            info.payload_size = payload.len() as u64;
            info.payload_sha256 = Some(hex_encode_lower(&sha256(payload)));
        }
        return info;
    }

    if raw.starts_with(b"BUPG") {
        info.container = OtaContainerKind::BupgDelta;
        let bupg = parse_bupg(&descrambled);
        if !bupg.header_name.is_empty() {
            info.header_name = Some(bupg.header_name.clone());
        }
        if let Some(zoff) = bupg.zstd_offset {
            let payload = &descrambled[zoff..];
            info.payload_size = payload.len() as u64;
            info.payload_sha256 = Some(hex_encode_lower(&sha256(payload)));
        }
        info.bupg = Some(bupg);
        return info;
    }

    if raw.starts_with(b"ATO") && descrambled.len() >= ATO_PAYLOAD_OFFSET {
        let name = cstr_ascii(&raw[8..28]);
        if !name.is_empty() {
            info.header_name = Some(name);
        }
        info.prefix_hex = Some(hex_encode_lower(&descrambled[ATO_HEADER_LEN..ATO_PAYLOAD_OFFSET]));
        let payload = &descrambled[ATO_PAYLOAD_OFFSET..];
        info.payload_size = payload.len() as u64;
        info.payload_sha256 = Some(hex_encode_lower(&sha256(payload)));

        if payload.starts_with(&ZSTD_MAGIC) {
            info.container = OtaContainerKind::AtoZstd;
        } else if is_zip_bytes(payload) {
            info.container = OtaContainerKind::AtoZip;
            match read_zip_entries(payload) {
                Ok(entries) => info.zip_entries = entries.into_iter().map(|e| e.name).collect(),
                Err(e) => info.notes.push(format!("ZIP parse error: {e}")),
            }
        } else if let Some(esp) = detect_esp32(payload) {
            info.container = OtaContainerKind::AtoEsp32;
            info.esp32 = Some(esp);
            info.version_hints = extract_version_hints(payload);
        } else if let Some(cm) = detect_cortex_m(payload) {
            info.container = OtaContainerKind::AtoCortexM;
            info.cortex_m = Some(cm);
            info.version_hints = extract_version_hints(payload);
        } else {
            info.container = OtaContainerKind::AtoRaw;
            info.version_hints = extract_version_hints(payload);
        }
        return info;
    }

    // Raw unframed payload (e.g. .bin or standalone .zip)
    if descrambled.starts_with(&ZSTD_MAGIC) {
        info.container = OtaContainerKind::RawZstd;
    } else if is_zip_bytes(&descrambled) {
        info.container = OtaContainerKind::RawZip;
        match read_zip_entries(&descrambled) {
            Ok(entries) => info.zip_entries = entries.into_iter().map(|e| e.name).collect(),
            Err(e) => info.notes.push(format!("ZIP parse error: {e}")),
        }
    } else if let Some(esp) = detect_esp32(&descrambled) {
        info.container = OtaContainerKind::Unknown;
        info.esp32 = Some(esp);
        info.version_hints = extract_version_hints(&descrambled);
    } else if let Some(cm) = detect_cortex_m(&descrambled) {
        info.container = OtaContainerKind::Unknown;
        info.cortex_m = Some(cm);
        info.version_hints = extract_version_hints(&descrambled);
    } else {
        info.version_hints = extract_version_hints(&descrambled);
    }
    info.payload_sha256 = Some(info.sha256.clone());
    info
}

fn parse_manifest_json(text: &str) -> ManifestInfo {
    let mut info = ManifestInfo::default();
    let val: Value = match serde_json::from_str(text) {
        Ok(v) => v,
        Err(_) => return info,
    };

    if let Some(obj) = val.as_object() {
        info.release_version = obj
            .get("ver")
            .or_else(|| obj.get("device_version"))
            .or_else(|| obj.get("version"))
            .and_then(Value::as_str)
            .map(ToString::to_string);

        // Support manifest.json (`mods`), firmwares.json (`firmwares`), and MQTT manifests (`params.modules`/`fw_info`).
        let arr = obj
            .get("mods")
            .and_then(Value::as_array)
            .or_else(|| obj.get("firmwares").and_then(Value::as_array))
            .or_else(|| obj.get("modules").and_then(Value::as_array))
            .or_else(|| obj.get("fwInfo").and_then(Value::as_array))
            .or_else(|| obj.get("fw_info").and_then(Value::as_array))
            .or_else(|| {
                obj.get("params").and_then(Value::as_object).and_then(|p| {
                    p.get("modules")
                        .and_then(Value::as_array)
                        .or_else(|| p.get("fw_info").and_then(Value::as_array))
                })
            });

        if let Some(items) = arr {
            for item in items {
                let Some(m) = item.as_object() else { continue };
                let mod_id = m
                    .get("mod")
                    .or_else(|| m.get("module_id"))
                    .and_then(Value::as_u64)
                    .and_then(|v| u32::try_from(v).ok());
                let version = m
                    .get("ver")
                    .or_else(|| m.get("version"))
                    .and_then(Value::as_str)
                    .map(ToString::to_string);
                let expected_size = m.get("size").and_then(Value::as_u64);
                let expected_md5 = m
                    .get("md5")
                    .or_else(|| m.get("md5sum"))
                    .and_then(Value::as_str)
                    .map(|s| s.to_ascii_lowercase());

                let mut fname = m
                    .get("file")
                    .or_else(|| m.get("original_file_name"))
                    .and_then(Value::as_str)
                    .map(ToString::to_string);

                if fname.is_none() {
                    if let Some(url) = m
                        .get("url")
                        .or_else(|| m.get("download_url"))
                        .and_then(Value::as_str)
                    {
                        let base = url.split('?').next().unwrap_or(url);
                        if let Some(tail) = base.rsplit('/').next() {
                            if let Some(id) = mod_id {
                                // Match both raw filename (840647661261422592.ota) and `<mod>-<name>__<file>`.
                                let segs: Vec<&str> = base.rsplit('/').take(2).collect();
                                if segs.len() == 2 {
                                    let joined = format!("{}__{}", segs[1], segs[0]);
                                    info.by_filename.insert(
                                        joined,
                                        ManifestModuleMeta {
                                            mod_id: Some(id),
                                            version: version.clone(),
                                            expected_size,
                                            expected_md5: expected_md5.clone(),
                                        },
                                    );
                                }
                            }
                            fname = Some(tail.to_string());
                        }
                    }
                }

                if let Some(key) = fname {
                    info.by_filename.insert(
                        key,
                        ManifestModuleMeta {
                            mod_id,
                            version,
                            expected_size,
                            expected_md5,
                        },
                    );
                }
            }
        }
    }
    info
}

fn find_manifest_meta<'a>(manifest: &'a ManifestInfo, file_name: &str) -> Option<&'a ManifestModuleMeta> {
    if let Some(meta) = manifest.by_filename.get(file_name) {
        return Some(meta);
    }
    let normalized = file_name.replace(".full.ota", ".ota");
    if let Some(meta) = manifest.by_filename.get(&normalized) {
        return Some(meta);
    }
    if let Some((_, tail)) = file_name.split_once("__") {
        if let Some(meta) = manifest.by_filename.get(tail) {
            return Some(meta);
        }
    }
    None
}

fn load_dir_manifest(dir: &Path) -> (Option<String>, ManifestInfo) {
    for cand in [
        "manifest.json",
        "manifest-full-midware.json",
        "firmwares.json",
    ] {
        let p = dir.join(cand);
        if p.is_file() {
            if let Ok(text) = fs::read_to_string(&p) {
                return (Some(cand.to_string()), parse_manifest_json(&text));
            }
        }
    }
    (None, ManifestInfo::default())
}

/// Inspect a single `.ota`/`.bin` file, a release directory, or a `.zip` release bundle.
pub fn inspect_path(path: &Path) -> Result<OtaInspectionReport, String> {
    if !path.exists() {
        return Err(format!("path does not exist: {}", path.display()));
    }
    if path.is_dir() {
        let (manifest_file, manifest) = load_dir_manifest(path);
        let mut ota_files = Vec::new();
        for entry in fs::read_dir(path).map_err(|e| format!("read dir {}: {e}", path.display()))? {
            let entry = entry.map_err(|e| format!("dir entry error: {e}"))?;
            let p = entry.path();
            if p.is_file() {
                if let Some(ext) = p.extension().and_then(|s| s.to_str()) {
                    if ext.eq_ignore_ascii_case("ota") {
                        ota_files.push(p);
                    }
                }
            }
        }
        ota_files.sort();
        let mut modules = Vec::with_capacity(ota_files.len());
        for ota in ota_files {
            let fname = ota
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("unknown")
                .to_string();
            let raw = fs::read(&ota).map_err(|e| format!("read {}: {e}", ota.display()))?;
            let meta = find_manifest_meta(&manifest, &fname);
            modules.push(inspect_bytes(&fname, &raw, meta));
        }
        return Ok(OtaInspectionReport {
            input: path.display().to_string(),
            is_bundle: true,
            release_version: manifest.release_version,
            manifest_file,
            modules,
        });
    }

    let file_name = path
        .file_name()
        .and_then(|s| s.to_str())
        .unwrap_or("unknown")
        .to_string();
    let raw = fs::read(path).map_err(|e| format!("read {}: {e}", path.display()))?;

    // Treat `.zip` files as release bundles when they contain `.ota` or manifest files.
    if is_zip_bytes(&raw) {
        if let Ok(entries) = read_zip_entries(&raw) {
            let has_bundle_members = entries.iter().any(|e| {
                let lower = e.name.to_ascii_lowercase();
                lower.ends_with(".ota")
                    || lower.ends_with("manifest.json")
                    || lower.ends_with("manifest-full-midware.json")
                    || lower.ends_with("firmwares.json")
            });
            if has_bundle_members {
                let mut manifest_file = None;
                let mut manifest = ManifestInfo::default();
                for cand in [
                    "manifest.json",
                    "manifest-full-midware.json",
                    "firmwares.json",
                ] {
                    if let Some(entry) = entries.iter().find(|e| {
                        e.name.rsplit('/').next().unwrap_or(&e.name) == cand
                    }) {
                        let bytes = extract_zip_entry(&raw, entry)?;
                        if let Ok(text) = String::from_utf8(bytes) {
                            manifest = parse_manifest_json(&text);
                            manifest_file = Some(entry.name.clone());
                            break;
                        }
                    }
                }
                let mut modules = Vec::new();
                for entry in &entries {
                    if entry.name.to_ascii_lowercase().ends_with(".ota") {
                        let bytes = extract_zip_entry(&raw, entry)?;
                        let base = entry.name.rsplit('/').next().unwrap_or(&entry.name);
                        let meta = find_manifest_meta(&manifest, base);
                        modules.push(inspect_bytes(base, &bytes, meta));
                    }
                }
                modules.sort_by(|a, b| a.file.cmp(&b.file));
                return Ok(OtaInspectionReport {
                    input: path.display().to_string(),
                    is_bundle: true,
                    release_version: manifest.release_version,
                    manifest_file,
                    modules,
                });
            }
        }
    }

    let info = inspect_bytes(&file_name, &raw, None);
    Ok(OtaInspectionReport {
        input: path.display().to_string(),
        is_bundle: false,
        release_version: None,
        manifest_file: None,
        modules: vec![info],
    })
}

/// Parse a U-Boot FIT / Flattened Device Tree (0xD00DFEED) image.
pub fn parse_fdt_fit(data: &[u8]) -> Result<FitSummary, String> {
    if data.len() < 40 {
        return Err("FDT buffer too small".to_string());
    }
    let magic = read_u32_be(data, 0).unwrap_or(0);
    if magic != FDT_MAGIC {
        return Err(format!("invalid FDT magic 0x{magic:08x}"));
    }
    let total_size = read_u32_be(data, 4).unwrap_or(0);
    let off_struct = read_u32_be(data, 8).unwrap_or(0) as usize;
    let off_strings = read_u32_be(data, 12).unwrap_or(0) as usize;
    let version = read_u32_be(data, 20).unwrap_or(0);
    let limit = (total_size as usize).min(data.len());
    if off_struct >= limit || off_strings >= data.len() {
        return Err("FDT section offsets out of range".to_string());
    }

    let mut pos = off_struct;
    let mut stack: Vec<String> = Vec::new();
    let mut images: BTreeMap<String, FitImageInfo> = BTreeMap::new();

    while pos + 4 <= limit {
        let tok = read_u32_be(data, pos).unwrap_or(0);
        pos += 4;
        match tok {
            1 => {
                // FDT_BEGIN_NODE
                let end = data[pos..limit]
                    .iter()
                    .position(|&b| b == 0)
                    .map(|rel| pos + rel)
                    .ok_or_else(|| "unterminated FDT node name".to_string())?;
                let name = String::from_utf8_lossy(&data[pos..end]).to_string();
                pos = (end + 4) & !3;
                stack.push(name.clone());
                if stack.len() == 3 && stack[1] == "images" {
                    images.entry(name.clone()).or_insert_with(|| FitImageInfo {
                        name,
                        description: None,
                        image_type: None,
                        arch: None,
                        os: None,
                        compression: None,
                        size: None,
                        sha256: None,
                    });
                }
            }
            2 => {
                // FDT_END_NODE
                stack.pop();
            }
            3 => {
                // FDT_PROP
                let plen = match read_u32_be(data, pos) {
                    Some(v) => v as usize,
                    None => break,
                };
                let nameoff = match read_u32_be(data, pos + 4) {
                    Some(v) => v as usize,
                    None => break,
                };
                pos += 8;
                let p_end = match pos.checked_add(plen) {
                    Some(v) if v <= limit => v,
                    _ => break,
                };
                let pval = &data[pos..p_end];
                pos = (p_end + 3) & !3;
                let str_start = match off_strings.checked_add(nameoff) {
                    Some(v) if v < data.len() => v,
                    _ => continue,
                };
                let pname = cstr_ascii(&data[str_start..]);
                if stack.len() == 3 && stack[1] == "images" {
                    if let Some(img) = images.get_mut(&stack[2]) {
                        match pname.as_str() {
                            "data" => {
                                img.size = Some(plen);
                                img.sha256 = Some(hex_encode_lower(&sha256(pval)));
                            }
                            "description" => img.description = Some(cstr_ascii(pval)),
                            "type" => img.image_type = Some(cstr_ascii(pval)),
                            "arch" => img.arch = Some(cstr_ascii(pval)),
                            "os" => img.os = Some(cstr_ascii(pval)),
                            "compression" => img.compression = Some(cstr_ascii(pval)),
                            _ => {}
                        }
                    }
                }
            }
            4 => {} // FDT_NOP
            9 => break, // FDT_END
            _ => break,
        }
    }

    Ok(FitSummary {
        version,
        total_size,
        sha256: hex_encode_lower(&sha256(data)),
        images: images.into_values().collect(),
    })
}

/// Verify `md5sum` and `md5_scope` entries recorded in an unpacked `bsp/data.json`.
pub fn verify_bsp_data_json(bsp_dir: &Path) -> Result<Vec<Md5CheckResult>, String> {
    let data_json = bsp_dir.join("data.json");
    if !data_json.is_file() {
        return Ok(Vec::new());
    }
    let text = fs::read_to_string(&data_json)
        .map_err(|e| format!("read {}: {e}", data_json.display()))?;
    let val: Value =
        serde_json::from_str(&text).map_err(|e| format!("parse {}: {e}", data_json.display()))?;
    let Some(part_info) = val.get("partition_info").and_then(Value::as_object) else {
        return Ok(Vec::new());
    };

    let mut checks = Vec::new();
    for (_part_name, pval) in part_info {
        let Some(pobj) = pval.as_object() else { continue };
        let Some(md5map) = pobj.get("md5sum").and_then(Value::as_object) else {
            continue;
        };
        let scope_map = pobj.get("md5_scope").and_then(Value::as_object);
        for (fname, expected_val) in md5map {
            let rel = validate_safe_zip_path(fname)?;
            let Some(expected_md5) = expected_val.as_str() else {
                continue;
            };
            let target = bsp_dir.join(rel);
            if !target.is_file() {
                checks.push(Md5CheckResult {
                    file: fname.clone(),
                    scope_bytes: 0,
                    expected_md5: expected_md5.to_ascii_lowercase(),
                    actual_md5: String::new(),
                    ok: false,
                });
                continue;
            }
            let file_len = fs::metadata(&target)
                .map_err(|e| format!("stat {}: {e}", target.display()))?
                .len();
            let scope_bytes = scope_map
                .and_then(|m| m.get(fname))
                .and_then(Value::as_u64)
                .unwrap_or(file_len);
            let actual_md5 = md5_file_prefix(&target, Some(scope_bytes))?;
            let ok = scope_bytes <= file_len && actual_md5.eq_ignore_ascii_case(expected_md5);
            checks.push(Md5CheckResult {
                file: fname.clone(),
                scope_bytes,
                expected_md5: expected_md5.to_ascii_lowercase(),
                actual_md5,
                ok,
            });
        }
    }
    Ok(checks)
}

fn find_zstd_bin() -> Option<PathBuf> {
    if let Some(path_var) = std::env::var_os("PATH") {
        for dir in std::env::split_paths(&path_var) {
            let cand = dir.join("zstd");
            if cand.is_file() {
                return Some(cand);
            }
        }
    }
    for cand in ["/run/current-system/sw/bin/zstd", "/opt/homebrew/bin/zstd", "/usr/bin/zstd"] {
        let p = PathBuf::from(cand);
        if p.is_file() {
            return Some(p);
        }
    }
    None
}

fn decompress_zstd_file(src: &Path, dst: &Path, raw_zst: bool) -> Result<bool, String> {
    if raw_zst {
        return Ok(false);
    }
    let Some(zstd) = find_zstd_bin() else {
        return Err(
            "zstd binary not found on PATH; install zstd or pass --raw-zst to keep compressed payloads"
                .to_string(),
        );
    };
    let status = Command::new(&zstd)
        .args(["-d", "-f", "-q"])
        .arg(src)
        .arg("-o")
        .arg(dst)
        .status()
        .map_err(|e| format!("failed to run {}: {e}", zstd.display()))?;
    if !status.success() {
        return Err(format!("{} exited with status {status}", zstd.display()));
    }
    Ok(true)
}

fn extract_zip_to_dir(zip_bytes: &[u8], dest_dir: &Path) -> Result<Vec<String>, String> {
    let entries = read_zip_entries(zip_bytes)?;
    fs::create_dir_all(dest_dir)
        .map_err(|e| format!("create dir {}: {e}", dest_dir.display()))?;
    let mut extracted = Vec::new();
    for entry in &entries {
        let rel = validate_safe_zip_path(&entry.name)?;
        if entry.name.ends_with('/') {
            let dir = dest_dir.join(rel);
            fs::create_dir_all(&dir).map_err(|e| format!("create dir {}: {e}", dir.display()))?;
            continue;
        }
        let target = dest_dir.join(rel);
        if let Some(parent) = target.parent() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("create dir {}: {e}", parent.display()))?;
        }
        let bytes = extract_zip_entry(zip_bytes, entry)?;
        fs::write(&target, &bytes).map_err(|e| format!("write {}: {e}", target.display()))?;
        extracted.push(target.display().to_string());
    }
    Ok(extracted)
}

fn unpack_single_ota(
    file_name: &str,
    raw: &[u8],
    out_dir: &Path,
    raw_zst: bool,
    manifest_meta: Option<&ManifestModuleMeta>,
) -> Result<OtaUnpackModuleReport, String> {
    let stem = file_name.strip_suffix(".ota").unwrap_or(file_name);
    let descrambled = if is_scrambled_magic(raw) {
        descramble(raw)
    } else {
        raw.to_vec()
    };
    let mut report = OtaUnpackModuleReport {
        file: file_name.to_string(),
        container: OtaContainerKind::Unknown,
        outputs: Vec::new(),
        payload_sha256: None,
        md5_checks: Vec::new(),
        boot_fit: None,
        warnings: Vec::new(),
    };

    if let Some(meta) = manifest_meta {
        if let Some(exp_md5) = &meta.expected_md5 {
            let actual = md5_hex(raw);
            let ok = actual.eq_ignore_ascii_case(exp_md5);
            report.md5_checks.push(Md5CheckResult {
                file: file_name.to_string(),
                scope_bytes: raw.len() as u64,
                expected_md5: exp_md5.clone(),
                actual_md5: actual,
                ok,
            });
            if !ok {
                return Err(format!("manifest MD5 mismatch for {file_name}"));
            }
        }
    }

    if raw.starts_with(b"CVQH") {
        report.container = OtaContainerKind::CvqhBsp;
        let zoff = if descrambled.get(CVQH_HEADER_LEN..CVQH_HEADER_LEN + 4) == Some(&ZSTD_MAGIC) {
            CVQH_HEADER_LEN
        } else {
            find_bytes(&descrambled, &ZSTD_MAGIC, CVQH_HEADER_LEN).unwrap_or(CVQH_HEADER_LEN)
        };
        let hdr_path = out_dir.join(format!("{stem}.header.bin"));
        let zst_path = out_dir.join(format!("{stem}.payload.zst"));
        fs::write(&hdr_path, &descrambled[..zoff.min(descrambled.len())])
            .map_err(|e| format!("write {}: {e}", hdr_path.display()))?;
        fs::write(&zst_path, &descrambled[zoff.min(descrambled.len())..])
            .map_err(|e| format!("write {}: {e}", zst_path.display()))?;
        report.outputs.push(hdr_path.display().to_string());
        report.outputs.push(zst_path.display().to_string());

        let img_path = out_dir.join(format!("{stem}.img"));
        if decompress_zstd_file(&zst_path, &img_path, raw_zst)? {
            report.outputs.push(img_path.display().to_string());
            let img_bytes =
                fs::read(&img_path).map_err(|e| format!("read {}: {e}", img_path.display()))?;
            report.payload_sha256 = Some(hex_encode_lower(&sha256(&img_bytes)));
            if is_zip_bytes(&img_bytes) {
                let bsp_dir = out_dir.join("bsp");
                let extracted = extract_zip_to_dir(&img_bytes, &bsp_dir)?;
                report.outputs.extend(extracted);
                let boot_img = bsp_dir.join("boot.img");
                if boot_img.is_file() {
                    let boot_bytes = fs::read(&boot_img)
                        .map_err(|e| format!("read {}: {e}", boot_img.display()))?;
                    match parse_fdt_fit(&boot_bytes) {
                        Ok(fit) => report.boot_fit = Some(fit),
                        Err(e) => report.warnings.push(format!("boot.img FIT parse: {e}")),
                    }
                }
                let checks = verify_bsp_data_json(&bsp_dir)?;
                if checks.iter().any(|c| !c.ok) {
                    return Err(format!("BSP data.json MD5 verification failed for {file_name}"));
                }
                report.md5_checks.extend(checks);
            }
        } else {
            report.payload_sha256 = Some(hex_encode_lower(&sha256(&descrambled[zoff.min(descrambled.len())..])));
            report
                .warnings
                .push("kept raw zstd payload (--raw-zst)".to_string());
        }
        return Ok(report);
    }

    if raw.starts_with(b"BUPG") {
        report.container = OtaContainerKind::BupgDelta;
        let bupg = parse_bupg(&descrambled);
        if let Some(zoff) = bupg.zstd_offset {
            let hdr_path = out_dir.join(format!("{stem}.header.bin"));
            let zst_path = out_dir.join(format!("{stem}.payload.zst"));
            fs::write(&hdr_path, &descrambled[..zoff])
                .map_err(|e| format!("write {}: {e}", hdr_path.display()))?;
            fs::write(&zst_path, &descrambled[zoff..])
                .map_err(|e| format!("write {}: {e}", zst_path.display()))?;
            report.outputs.push(hdr_path.display().to_string());
            report.outputs.push(zst_path.display().to_string());
            report.payload_sha256 = Some(hex_encode_lower(&sha256(&descrambled[zoff..])));
        }
        return Ok(report);
    }

    let payload = if raw.starts_with(b"ATO") && descrambled.len() >= ATO_PAYLOAD_OFFSET {
        &descrambled[ATO_PAYLOAD_OFFSET..]
    } else {
        &descrambled[..]
    };

    if payload.starts_with(&ZSTD_MAGIC) {
        report.container = if raw.starts_with(b"ATO") {
            OtaContainerKind::AtoZstd
        } else {
            OtaContainerKind::RawZstd
        };
        let zst_path = out_dir.join(format!("{stem}.payload.zst"));
        fs::write(&zst_path, payload).map_err(|e| format!("write {}: {e}", zst_path.display()))?;
        report.outputs.push(zst_path.display().to_string());
        let img_path = out_dir.join(format!("{stem}.img"));
        if decompress_zstd_file(&zst_path, &img_path, raw_zst)? {
            report.outputs.push(img_path.display().to_string());
            let img_bytes =
                fs::read(&img_path).map_err(|e| format!("read {}: {e}", img_path.display()))?;
            report.payload_sha256 = Some(hex_encode_lower(&sha256(&img_bytes)));
        } else {
            report.payload_sha256 = Some(hex_encode_lower(&sha256(payload)));
            report
                .warnings
                .push("kept raw zstd payload (--raw-zst)".to_string());
        }
    } else if is_zip_bytes(payload) {
        report.container = if raw.starts_with(b"ATO") {
            OtaContainerKind::AtoZip
        } else {
            OtaContainerKind::RawZip
        };
        let bin_path = out_dir.join(format!("{stem}.bin"));
        fs::write(&bin_path, payload).map_err(|e| format!("write {}: {e}", bin_path.display()))?;
        report.outputs.push(bin_path.display().to_string());
        report.payload_sha256 = Some(hex_encode_lower(&sha256(payload)));
        let sub_dir = out_dir.join(stem);
        let extracted = extract_zip_to_dir(payload, &sub_dir)?;
        report.outputs.extend(extracted);
    } else {
        report.container = if raw.starts_with(b"ATO") {
            if detect_esp32(payload).is_some() {
                OtaContainerKind::AtoEsp32
            } else if detect_cortex_m(payload).is_some() {
                OtaContainerKind::AtoCortexM
            } else {
                OtaContainerKind::AtoRaw
            }
        } else {
            OtaContainerKind::Unknown
        };
        let bin_path = out_dir.join(format!("{stem}.bin"));
        fs::write(&bin_path, payload).map_err(|e| format!("write {}: {e}", bin_path.display()))?;
        report.outputs.push(bin_path.display().to_string());
        report.payload_sha256 = Some(hex_encode_lower(&sha256(payload)));
    }

    Ok(report)
}

/// Unpack a single OTA file, release directory, or `.zip` release bundle.
pub fn unpack_path(path: &Path, out_dir: &Path, raw_zst: bool) -> Result<OtaUnpackReport, String> {
    if !path.exists() {
        return Err(format!("path does not exist: {}", path.display()));
    }
    fs::create_dir_all(out_dir).map_err(|e| format!("create dir {}: {e}", out_dir.display()))?;
    let mut modules = Vec::new();

    if path.is_dir() {
        let (_manifest_file, manifest) = load_dir_manifest(path);
        let mut ota_files = Vec::new();
        for entry in fs::read_dir(path).map_err(|e| format!("read dir {}: {e}", path.display()))? {
            let entry = entry.map_err(|e| format!("dir entry error: {e}"))?;
            let p = entry.path();
            if p.is_file() {
                if let Some(ext) = p.extension().and_then(|s| s.to_str()) {
                    if ext.eq_ignore_ascii_case("ota") {
                        ota_files.push(p);
                    }
                }
            }
        }
        ota_files.sort();
        for ota in ota_files {
            let fname = ota
                .file_name()
                .and_then(|s| s.to_str())
                .unwrap_or("unknown");
            let raw = fs::read(&ota).map_err(|e| format!("read {}: {e}", ota.display()))?;
            let meta = find_manifest_meta(&manifest, fname);
            modules.push(unpack_single_ota(fname, &raw, out_dir, raw_zst, meta)?);
        }
    } else {
        let fname = path
            .file_name()
            .and_then(|s| s.to_str())
            .unwrap_or("unknown");
        let raw = fs::read(path).map_err(|e| format!("read {}: {e}", path.display()))?;
        let mut handled_bundle = false;
        if is_zip_bytes(&raw) {
            if let Ok(entries) = read_zip_entries(&raw) {
                let has_ota = entries
                    .iter()
                    .any(|e| e.name.to_ascii_lowercase().ends_with(".ota"));
                if has_ota {
                    handled_bundle = true;
                    let mut manifest = ManifestInfo::default();
                    for cand in [
                        "manifest.json",
                        "manifest-full-midware.json",
                        "firmwares.json",
                    ] {
                        if let Some(entry) = entries.iter().find(|e| {
                            e.name.rsplit('/').next().unwrap_or(&e.name) == cand
                        }) {
                            let bytes = extract_zip_entry(&raw, entry)?;
                            if let Ok(text) = String::from_utf8(bytes) {
                                manifest = parse_manifest_json(&text);
                                break;
                            }
                        }
                    }
                    for entry in &entries {
                        if entry.name.to_ascii_lowercase().ends_with(".ota") {
                            let bytes = extract_zip_entry(&raw, entry)?;
                            let base = entry.name.rsplit('/').next().unwrap_or(&entry.name);
                            let meta = find_manifest_meta(&manifest, base);
                            modules.push(unpack_single_ota(base, &bytes, out_dir, raw_zst, meta)?);
                        }
                    }
                }
            }
        }
        if !handled_bundle {
            modules.push(unpack_single_ota(fname, &raw, out_dir, raw_zst, None)?);
        }
    }

    Ok(OtaUnpackReport {
        input: path.display().to_string(),
        out_dir: out_dir.display().to_string(),
        raw_zst,
        modules,
    })
}

fn parse_numeric_version(ver: &str) -> Option<Vec<u64>> {
    let token = ver.split_whitespace().next()?;
    let trimmed = token
        .strip_prefix('v')
        .or_else(|| token.strip_prefix('V'))
        .unwrap_or(token);
    let mut parts = Vec::new();
    for seg in trimmed.split('.') {
        if seg.is_empty() || !seg.bytes().all(|b| b.is_ascii_digit()) {
            return None;
        }
        parts.push(seg.parse::<u64>().ok()?);
    }
    if parts.is_empty() {
        None
    } else {
        Some(parts)
    }
}

/// Return true when both strings contain numeric dotted versions and `new_ver < old_ver`.
pub fn is_version_rollback(old_ver: &str, new_ver: &str) -> bool {
    let (Some(a), Some(b)) = (parse_numeric_version(old_ver), parse_numeric_version(new_ver)) else {
        return false;
    };
    let len = a.len().max(b.len());
    for i in 0..len {
        let av = a.get(i).copied().unwrap_or(0);
        let bv = b.get(i).copied().unwrap_or(0);
        if bv < av {
            return true;
        }
        if bv > av {
            return false;
        }
    }
    false
}

fn module_match_key(info: &OtaModuleInfo) -> String {
    if let Some(id) = info.manifest_mod_id {
        if let Some(name) = &info.header_name {
            return format!("{id}-{name}");
        }
        return format!("mod-{id}");
    }
    if let Some((prefix, _)) = info.file.split_once("__") {
        return prefix.to_string();
    }
    if let Some(name) = &info.header_name {
        return name.clone();
    }
    info.file
        .strip_suffix(".full.ota")
        .or_else(|| info.file.strip_suffix(".ota"))
        .unwrap_or(&info.file)
        .to_string()
}

fn effective_version(info: &OtaModuleInfo) -> Option<String> {
    info.manifest_version
        .clone()
        .or_else(|| info.header_version.clone())
        .or_else(|| {
            info.esp32
                .as_ref()
                .filter(|e| !e.version.is_empty())
                .map(|e| e.version.clone())
        })
        .or_else(|| info.version_hints.first().cloned())
}

/// Compare two firmware files, release directories, or `.zip` release bundles.
pub fn diff_paths(old_path: &Path, new_path: &Path) -> Result<OtaDiffReport, String> {
    let old_rep = inspect_path(old_path)?;
    let new_rep = inspect_path(new_path)?;

    let mut old_map: BTreeMap<String, &OtaModuleInfo> = BTreeMap::new();
    let mut new_map: BTreeMap<String, &OtaModuleInfo> = BTreeMap::new();

    for m in &old_rep.modules {
        old_map.insert(module_match_key(m), m);
    }
    for m in &new_rep.modules {
        new_map.insert(module_match_key(m), m);
    }

    let mut keys = BTreeSet::new();
    keys.extend(old_map.keys().cloned());
    keys.extend(new_map.keys().cloned());

    let mut added = 0;
    let mut removed = 0;
    let mut changed = 0;
    let mut unchanged = 0;
    let mut rollbacks = 0;
    let mut modules = Vec::new();

    for key in keys {
        match (old_map.get(&key), new_map.get(&key)) {
            (None, Some(nm)) => {
                added += 1;
                modules.push(OtaModuleDiff {
                    key,
                    status: "added".to_string(),
                    old_version: None,
                    new_version: effective_version(nm),
                    is_rollback: false,
                    old_size: None,
                    new_size: Some(nm.size),
                    size_delta: Some(nm.size as i64),
                    old_sha256: None,
                    new_sha256: Some(nm.sha256.clone()),
                    old_container: None,
                    new_container: Some(nm.container),
                });
            }
            (Some(om), None) => {
                removed += 1;
                modules.push(OtaModuleDiff {
                    key,
                    status: "removed".to_string(),
                    old_version: effective_version(om),
                    new_version: None,
                    is_rollback: false,
                    old_size: Some(om.size),
                    new_size: None,
                    size_delta: Some(-(om.size as i64)),
                    old_sha256: Some(om.sha256.clone()),
                    new_sha256: None,
                    old_container: Some(om.container),
                    new_container: None,
                });
            }
            (Some(om), Some(nm)) => {
                let ov = effective_version(om);
                let nv = effective_version(nm);
                let is_rollback = match (&ov, &nv) {
                    (Some(a), Some(b)) => is_version_rollback(a, b),
                    _ => false,
                };
                if is_rollback {
                    rollbacks += 1;
                }
                let status = if om.sha256 == nm.sha256 {
                    unchanged += 1;
                    "unchanged"
                } else {
                    changed += 1;
                    if is_rollback {
                        "rollback"
                    } else {
                        "changed"
                    }
                };
                modules.push(OtaModuleDiff {
                    key,
                    status: status.to_string(),
                    old_version: ov,
                    new_version: nv,
                    is_rollback,
                    old_size: Some(om.size),
                    new_size: Some(nm.size),
                    size_delta: Some(nm.size as i64 - om.size as i64),
                    old_sha256: Some(om.sha256.clone()),
                    new_sha256: Some(nm.sha256.clone()),
                    old_container: Some(om.container),
                    new_container: Some(nm.container),
                });
            }
            (None, None) => {}
        }
    }

    let release_is_rollback = match (&old_rep.release_version, &new_rep.release_version) {
        (Some(a), Some(b)) => is_version_rollback(a, b),
        _ => false,
    };

    Ok(OtaDiffReport {
        old_input: old_rep.input,
        new_input: new_rep.input,
        old_release_version: old_rep.release_version,
        new_release_version: new_rep.release_version,
        release_is_rollback,
        added,
        removed,
        changed,
        unchanged,
        rollbacks,
        modules,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::io::Write;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn unique_tmp_dir(tag: &str) -> PathBuf {
        let nanos = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!("lm-ota-test-{tag}-{nanos}"));
        fs::create_dir_all(&dir).unwrap();
        dir
    }

    fn build_synthetic_ato(name: &str, magic_byte: u8, payload: &[u8]) -> Vec<u8> {
        let mut raw = vec![0u8; ATO_PAYLOAD_OFFSET + payload.len()];
        raw[0..3].copy_from_slice(b"ATO");
        raw[3] = magic_byte;
        let len_u32 = payload.len() as u32;
        raw[4..8].copy_from_slice(&len_u32.to_le_bytes());
        let nb = name.as_bytes();
        let take = nb.len().min(20);
        raw[8..8 + take].copy_from_slice(&nb[..take]);
        raw[ATO_HEADER_LEN..ATO_PAYLOAD_OFFSET].copy_from_slice(&[0x11, 0x22, 0x33, 0x44]);
        raw[ATO_PAYLOAD_OFFSET..].copy_from_slice(payload);
        scramble(&raw)
    }

    fn build_stored_zip(entries: &[(&str, &[u8])]) -> Vec<u8> {
        let mut out = Vec::new();
        let mut cd = Vec::new();
        for (name, data) in entries {
            let lfh_off = out.len() as u32;
            let mut crc = Crc32Hasher::new();
            crc.update(data);
            let crc32 = crc.finalize();
            let nb = name.as_bytes();

            out.extend_from_slice(b"PK\x03\x04");
            out.extend_from_slice(&20u16.to_le_bytes()); // version needed
            out.extend_from_slice(&0u16.to_le_bytes()); // flags
            out.extend_from_slice(&0u16.to_le_bytes()); // store
            out.extend_from_slice(&0u16.to_le_bytes()); // mtime
            out.extend_from_slice(&0u16.to_le_bytes()); // mdate
            out.extend_from_slice(&crc32.to_le_bytes());
            out.extend_from_slice(&(data.len() as u32).to_le_bytes());
            out.extend_from_slice(&(data.len() as u32).to_le_bytes());
            out.extend_from_slice(&(nb.len() as u16).to_le_bytes());
            out.extend_from_slice(&0u16.to_le_bytes()); // extra len
            out.extend_from_slice(nb);
            out.extend_from_slice(data);

            cd.extend_from_slice(b"PK\x01\x02");
            cd.extend_from_slice(&20u16.to_le_bytes()); // ver made
            cd.extend_from_slice(&20u16.to_le_bytes()); // ver needed
            cd.extend_from_slice(&0u16.to_le_bytes()); // flags
            cd.extend_from_slice(&0u16.to_le_bytes()); // method
            cd.extend_from_slice(&0u16.to_le_bytes()); // mtime
            cd.extend_from_slice(&0u16.to_le_bytes()); // mdate
            cd.extend_from_slice(&crc32.to_le_bytes());
            cd.extend_from_slice(&(data.len() as u32).to_le_bytes());
            cd.extend_from_slice(&(data.len() as u32).to_le_bytes());
            cd.extend_from_slice(&(nb.len() as u16).to_le_bytes());
            cd.extend_from_slice(&0u16.to_le_bytes()); // extra len
            cd.extend_from_slice(&0u16.to_le_bytes()); // comment len
            cd.extend_from_slice(&0u16.to_le_bytes()); // disk
            cd.extend_from_slice(&0u16.to_le_bytes()); // internal attrs
            cd.extend_from_slice(&0u32.to_le_bytes()); // external attrs
            cd.extend_from_slice(&lfh_off.to_le_bytes());
            cd.extend_from_slice(nb);
        }
        let cd_off = out.len() as u32;
        out.extend_from_slice(&cd);
        out.extend_from_slice(b"PK\x05\x06");
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out.extend_from_slice(&(entries.len() as u16).to_le_bytes());
        out.extend_from_slice(&(entries.len() as u16).to_le_bytes());
        out.extend_from_slice(&(cd.len() as u32).to_le_bytes());
        out.extend_from_slice(&cd_off.to_le_bytes());
        out.extend_from_slice(&0u16.to_le_bytes());
        out
    }

    #[test]
    fn scramble_descramble_roundtrip_and_tail() {
        // Length with trailing 13-byte partial block.
        let mut buf: Vec<u8> = (0..137).map(|i| (i * 37 + 11) as u8).collect();
        let orig = buf.clone();
        let scr = scramble(&buf);
        assert_ne!(scr, orig);
        // Trailing partial block (< 32 bytes) must be untouched.
        assert_eq!(&scr[124..], &orig[124..]);
        let round = descramble(&scr);
        assert_eq!(round, orig);

        // Exact boundary where (len - 0x1c) % 32 == 0: last 32-byte block must stay untouched.
        buf = (0..(0x1C + 64)).map(|i| (i * 19 + 3) as u8).collect();
        let scr_exact = scramble(&buf);
        assert_eq!(&scr_exact[0x1C + 32..], &buf[0x1C + 32..]);
        assert_eq!(descramble(&scr_exact), buf);
    }

    #[test]
    fn md5_rfc1321_vectors() {
        assert_eq!(md5_hex(b""), "d41d8cd98f00b204e9800998ecf8427e");
        assert_eq!(md5_hex(b"abc"), "900150983cd24fb0d6963f7d28e17f72");
        assert_eq!(
            md5_hex(b"message digest"),
            "f96b697d7cb7938d525a2f31aaf161d0"
        );
    }

    #[test]
    fn zip_deflate_and_path_traversal_rejection() {
        let content = b"hello libreMotion OTA firmware payload content 1234567890";
        let mut encoder =
            flate2::write::DeflateEncoder::new(Vec::new(), flate2::Compression::default());
        encoder.write_all(content).unwrap();
        let compressed = encoder.finish().unwrap();

        let mut crc = Crc32Hasher::new();
        crc.update(content);
        let crc32 = crc.finalize();

        let mut zip = Vec::new();
        zip.extend_from_slice(b"PK\x03\x04");
        zip.extend_from_slice(&20u16.to_le_bytes());
        zip.extend_from_slice(&0u16.to_le_bytes());
        zip.extend_from_slice(&8u16.to_le_bytes()); // deflate
        zip.extend_from_slice(&0u32.to_le_bytes());
        zip.extend_from_slice(&crc32.to_le_bytes());
        zip.extend_from_slice(&(compressed.len() as u32).to_le_bytes());
        zip.extend_from_slice(&(content.len() as u32).to_le_bytes());
        let name = b"nested/fw.bin";
        zip.extend_from_slice(&(name.len() as u16).to_le_bytes());
        zip.extend_from_slice(&0u16.to_le_bytes());
        zip.extend_from_slice(name);
        zip.extend_from_slice(&compressed);

        let cd_off = zip.len() as u32;
        let mut cd = Vec::new();
        cd.extend_from_slice(b"PK\x01\x02");
        cd.extend_from_slice(&20u16.to_le_bytes());
        cd.extend_from_slice(&20u16.to_le_bytes());
        cd.extend_from_slice(&0u16.to_le_bytes());
        cd.extend_from_slice(&8u16.to_le_bytes());
        cd.extend_from_slice(&0u32.to_le_bytes());
        cd.extend_from_slice(&crc32.to_le_bytes());
        cd.extend_from_slice(&(compressed.len() as u32).to_le_bytes());
        cd.extend_from_slice(&(content.len() as u32).to_le_bytes());
        cd.extend_from_slice(&(name.len() as u16).to_le_bytes());
        cd.extend_from_slice(&0u32.to_le_bytes()); // extra + comment
        cd.extend_from_slice(&0u32.to_le_bytes()); // disk + internal
        cd.extend_from_slice(&0u32.to_le_bytes()); // external
        cd.extend_from_slice(&0u32.to_le_bytes()); // lfh offset
        cd.extend_from_slice(name);
        zip.extend_from_slice(&cd);
        zip.extend_from_slice(b"PK\x05\x06");
        zip.extend_from_slice(&0u32.to_le_bytes());
        zip.extend_from_slice(&1u16.to_le_bytes());
        zip.extend_from_slice(&1u16.to_le_bytes());
        zip.extend_from_slice(&(cd.len() as u32).to_le_bytes());
        zip.extend_from_slice(&cd_off.to_le_bytes());
        zip.extend_from_slice(&0u16.to_le_bytes());

        let entries = read_zip_entries(&zip).unwrap();
        assert_eq!(entries.len(), 1);
        assert_eq!(extract_zip_entry(&zip, &entries[0]).unwrap(), content);

        let evil = build_stored_zip(&[("../escape.bin", b"nope")]);
        assert!(read_zip_entries(&evil).is_err());
        let abs = build_stored_zip(&[("/etc/passwd", b"nope")]);
        assert!(read_zip_entries(&abs).is_err());
    }

    #[test]
    fn inspect_synthetic_ato_cvqh_bupg_containers() {
        // Cortex-M ATO
        let mut cm_payload = vec![0u8; 96];
        cm_payload[0..4].copy_from_slice(&0x2000_8C50u32.to_le_bytes());
        cm_payload[4..8].copy_from_slice(&0x0800_2275u32.to_le_bytes());
        let cm_ota = build_synthetic_ato("TestMcu", b'6', &cm_payload);
        let cm_info = inspect_bytes("test-mcu.ota", &cm_ota, None);
        assert_eq!(cm_info.container, OtaContainerKind::AtoCortexM);
        assert_eq!(cm_info.header_name.as_deref(), Some("TestMcu"));
        let cm = cm_info.cortex_m.unwrap();
        assert_eq!(cm.initial_sp, 0x2000_8C50);
        assert_eq!(cm.reset_handler, 0x0800_2275);
        assert!(cm.is_app_slot);

        // ESP32 ATO with 0xE9 + 0xABCD5432 app descriptor
        let mut esp_payload = vec![0u8; 0x100];
        esp_payload[0] = 0xE9;
        esp_payload[12..14].copy_from_slice(&9u16.to_le_bytes()); // ESP32-S3
        esp_payload[0x20..0x24].copy_from_slice(&ESP32_APP_DESC_MAGIC.to_le_bytes());
        esp_payload[0x30..0x39].copy_from_slice(b"1.11.5.82");
        esp_payload[0x70..0x78].copy_from_slice(b"13:29:55");
        esp_payload[0x80..0x8B].copy_from_slice(b"Jan 29 2026");
        esp_payload[0x90..0x98].copy_from_slice(b"ea9777bd");
        let esp_ota = build_synthetic_ato("ESP32S3v0", 0xC3, &esp_payload);
        let esp_info = inspect_bytes("esp.ota", &esp_ota, None);
        assert_eq!(esp_info.container, OtaContainerKind::AtoEsp32);
        let esp = esp_info.esp32.unwrap();
        assert_eq!(esp.chip_id, 9);
        assert_eq!(esp.version, "1.11.5.82");
        assert_eq!(esp.build_date, "Jan 29 2026");
        assert_eq!(esp.idf_or_git_hash, "ea9777bd");

        // ZIP ATO
        let z = build_stored_zip(&[("part_a.bin", b"1234"), ("part_b.bin", b"5678")]);
        let zip_ota = build_synthetic_ato("LdTest", b'E', &z);
        let zip_info = inspect_bytes("ld.ota", &zip_ota, None);
        assert_eq!(zip_info.container, OtaContainerKind::AtoZip);
        assert_eq!(zip_info.zip_entries, vec!["part_a.bin", "part_b.bin"]);

        // CVQH BSP
        let mut cvqh = vec![0u8; 160];
        cvqh[0..4].copy_from_slice(b"CVQH");
        cvqh[16..24].copy_from_slice(b"TestBsp!");
        cvqh[48..57].copy_from_slice(b"1.0.0.442");
        cvqh[128..132].copy_from_slice(&ZSTD_MAGIC);
        let cvqh_ota = scramble(&cvqh);
        let cvqh_info = inspect_bytes("bsp.ota", &cvqh_ota, None);
        assert_eq!(cvqh_info.container, OtaContainerKind::CvqhBsp);
        assert_eq!(cvqh_info.header_name.as_deref(), Some("TestBsp!"));
        assert_eq!(cvqh_info.header_version.as_deref(), Some("1.0.0.442"));

        // BUPG delta
        let mut bupg = vec![0u8; 240];
        bupg[0..4].copy_from_slice(b"BUPG");
        bupg[12..22].copy_from_slice(b"TestMidwar");
        bupg[120..128].copy_from_slice(&12345u64.to_le_bytes());
        bupg[128..160].fill(0xAA);
        bupg[160..168].copy_from_slice(&67890u64.to_le_bytes());
        bupg[168..200].fill(0xBB);
        bupg[208..212].copy_from_slice(&ZSTD_MAGIC);
        let bupg_ota = scramble(&bupg);
        let bupg_info = inspect_bytes("mid.ota", &bupg_ota, None);
        assert_eq!(bupg_info.container, OtaContainerKind::BupgDelta);
        let bi = bupg_info.bupg.unwrap();
        assert_eq!(bi.old_size, Some(12345));
        assert_eq!(bi.new_size, Some(67890));
        assert_eq!(bi.zstd_offset, Some(208));
        assert_eq!(bi.old_sha256.as_deref(), Some("aa".repeat(32).as_str()));
        assert_eq!(bi.new_sha256.as_deref(), Some("bb".repeat(32).as_str()));
    }

    #[test]
    fn diff_paths_detects_rollback() {
        let dir_old = unique_tmp_dir("old");
        let dir_new = unique_tmp_dir("new");

        let mut payload_old = vec![0u8; 64];
        payload_old[0..4].copy_from_slice(&0x2000_8000u32.to_le_bytes());
        payload_old[4..8].copy_from_slice(&0x0800_2001u32.to_le_bytes());
        let ota_old = build_synthetic_ato("McuA", b'6', &payload_old);

        let mut payload_new = payload_old.clone();
        payload_new[8] = 0x42;
        let ota_new = build_synthetic_ato("McuA", b'6', &payload_new);

        fs::write(dir_old.join("1-McuA__100.ota"), &ota_old).unwrap();
        fs::write(
            dir_old.join("manifest.json"),
            r#"{"ver":"2.3.35.18","mods":[{"mod":1,"size":96,"url":"https://example.invalid/fw/1-McuA/100.ota","ver":"5.1.2.3056"}]}"#,
        )
        .unwrap();
        fs::write(dir_new.join("1-McuA__200.ota"), &ota_new).unwrap();
        fs::write(
            dir_new.join("manifest.json"),
            r#"{"ver":"2.3.30.39","mods":[{"mod":1,"size":96,"url":"https://example.invalid/fw/1-McuA/200.ota","ver":"5.1.2.2900"}]}"#,
        )
        .unwrap();

        let diff = diff_paths(&dir_old, &dir_new).unwrap();
        assert!(diff.release_is_rollback);
        assert_eq!(diff.rollbacks, 1);
        assert_eq!(diff.modules.len(), 1);
        assert_eq!(diff.modules[0].status, "rollback");
        assert!(diff.modules[0].is_rollback);

        let _ = fs::remove_dir_all(&dir_old);
        let _ = fs::remove_dir_all(&dir_new);
    }

    #[test]
    fn verify_bsp_md5_scope_checks_prefix() {
        let dir = unique_tmp_dir("bsp");
        let img = b"0123456789ABCDEFtrailing_bytes_outside_scope";
        fs::write(dir.join("part.img"), img).unwrap();
        let expected = md5_hex(&img[..16]);
        let json = format!(
            r#"{{"partition_info":{{"part":{{"md5sum":{{"part.img":"{expected}"}},"md5_scope":{{"part.img":16}}}}}}}}"#
        );
        fs::write(dir.join("data.json"), json).unwrap();
        let res = verify_bsp_data_json(&dir).unwrap();
        assert_eq!(res.len(), 1);
        assert!(res[0].ok);
        assert_eq!(res[0].scope_bytes, 16);
        let _ = fs::remove_dir_all(&dir);
    }
}
