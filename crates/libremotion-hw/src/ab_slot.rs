use std::fs::{self, OpenOptions};
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::Path;

pub const DEFAULT_MISC_DEVICE: &str = "/dev/mmcblk0p4";
pub const MISC_MIN_SIZE: usize = 0x0C30;
pub const BCB_OFFSET: usize = 0x0800;
pub const BCB_LEN: usize = 32;
pub const BCB_MAGIC: u32 = 0x4241_4342; // "BCAB" little-endian
pub const HOBOT_AB_OFFSET: usize = 0x0C00;
pub const HOBOT_AB_LEN: usize = 48;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BootSlot {
    A,
    B,
}

impl BootSlot {
    pub fn index(self) -> usize {
        match self {
            BootSlot::A => 0,
            BootSlot::B => 1,
        }
    }

    pub fn from_index(idx: usize) -> Option<Self> {
        match idx {
            0 => Some(BootSlot::A),
            1 => Some(BootSlot::B),
            _ => None,
        }
    }

    pub fn suffix_byte(self) -> u8 {
        match self {
            BootSlot::A => b'a',
            BootSlot::B => b'b',
        }
    }

    pub fn as_str(self) -> &'static str {
        match self {
            BootSlot::A => "a",
            BootSlot::B => "b",
        }
    }

    pub fn parse(s: &str) -> Result<Self, String> {
        match s.trim().trim_start_matches('_').to_ascii_lowercase().as_str() {
            "a" | "0" => Ok(BootSlot::A),
            "b" | "1" => Ok(BootSlot::B),
            other => Err(format!("invalid boot slot '{}', expected a or b", other)),
        }
    }

    pub fn other(self) -> Self {
        match self {
            BootSlot::A => BootSlot::B,
            BootSlot::B => BootSlot::A,
        }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SlotMetadata {
    pub priority: u8,
    pub tries_remaining: u8,
    pub successful_boot: bool,
    pub verity_corrupted: bool,
}

impl SlotMetadata {
    pub fn from_bytes(b: [u8; 2]) -> Self {
        Self {
            priority: b[0] & 0x0f,
            tries_remaining: (b[0] >> 4) & 0x07,
            successful_boot: (b[0] & 0x80) != 0,
            verity_corrupted: (b[1] & 0x01) != 0,
        }
    }

    pub fn to_bytes(self) -> [u8; 2] {
        let b0 = (self.priority & 0x0f)
            | ((self.tries_remaining & 0x07) << 4)
            | if self.successful_boot { 0x80 } else { 0x00 };
        let b1 = if self.verity_corrupted { 0x01 } else { 0x00 };
        [b0, b1]
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct BootloaderControl {
    pub slot_suffix: [u8; 4],
    pub magic: u32,
    pub version: u8,
    pub nb_slot_flags: u8,
    pub reserved0: [u8; 2],
    pub slots: [SlotMetadata; 4],
    pub reserved1: [u8; 8],
    pub crc32_le: u32,
}

impl BootloaderControl {
    pub fn parse(raw: &[u8]) -> Result<Self, String> {
        if raw.len() < BCB_LEN {
            return Err(format!("BCB slice too short: {} < {}", raw.len(), BCB_LEN));
        }
        let magic = u32::from_le_bytes(raw[4..8].try_into().unwrap());
        if magic != BCB_MAGIC {
            return Err(format!(
                "invalid BCB magic 0x{:08x} (expected 0x{:08x})",
                magic, BCB_MAGIC
            ));
        }
        let stored_crc = u32::from_le_bytes(raw[28..32].try_into().unwrap());
        let computed_crc = crc32_ieee(&raw[..28]);
        if stored_crc != computed_crc {
            return Err(format!(
                "BCB CRC32 mismatch: stored 0x{:08x}, computed 0x{:08x}",
                stored_crc, computed_crc
            ));
        }
        Ok(Self {
            slot_suffix: raw[0..4].try_into().unwrap(),
            magic,
            version: raw[8],
            nb_slot_flags: raw[9],
            reserved0: raw[10..12].try_into().unwrap(),
            slots: [
                SlotMetadata::from_bytes([raw[12], raw[13]]),
                SlotMetadata::from_bytes([raw[14], raw[15]]),
                SlotMetadata::from_bytes([raw[16], raw[17]]),
                SlotMetadata::from_bytes([raw[18], raw[19]]),
            ],
            reserved1: raw[20..28].try_into().unwrap(),
            crc32_le: stored_crc,
        })
    }

    pub fn active_slot(&self) -> Option<BootSlot> {
        match self.slot_suffix[0] {
            b'a' => Some(BootSlot::A),
            b'b' => Some(BootSlot::B),
            _ => None,
        }
    }

    pub fn encode(&self) -> [u8; BCB_LEN] {
        let mut out = [0u8; BCB_LEN];
        out[0..4].copy_from_slice(&self.slot_suffix);
        out[4..8].copy_from_slice(&self.magic.to_le_bytes());
        out[8] = self.version;
        out[9] = self.nb_slot_flags;
        out[10..12].copy_from_slice(&self.reserved0);
        for (i, slot) in self.slots.iter().enumerate() {
            let b = slot.to_bytes();
            out[12 + 2 * i] = b[0];
            out[12 + 2 * i + 1] = b[1];
        }
        out[20..28].copy_from_slice(&self.reserved1);
        let crc = crc32_ieee(&out[..28]);
        out[28..32].copy_from_slice(&crc.to_le_bytes());
        out
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HobotExpectedSlot {
    pub flags: u32,
    pub expected_slot: u32,
    pub reserved: [u8; 36],
    pub crc32_le: u32,
}

impl HobotExpectedSlot {
    pub fn parse(raw: &[u8]) -> Result<Self, String> {
        if raw.len() < HOBOT_AB_LEN {
            return Err(format!(
                "hobot expected_slot slice too short: {} < {}",
                raw.len(),
                HOBOT_AB_LEN
            ));
        }
        let stored_crc = u32::from_le_bytes(raw[44..48].try_into().unwrap());
        let computed_crc = crc32_ieee(&raw[..44]);
        if stored_crc != computed_crc {
            return Err(format!(
                "hobot expected_slot CRC32 mismatch: stored 0x{:08x}, computed 0x{:08x}",
                stored_crc, computed_crc
            ));
        }
        Ok(Self {
            flags: u32::from_le_bytes(raw[0..4].try_into().unwrap()),
            expected_slot: u32::from_le_bytes(raw[4..8].try_into().unwrap()),
            reserved: raw[8..44].try_into().unwrap(),
            crc32_le: stored_crc,
        })
    }

    pub fn slot(&self) -> Option<BootSlot> {
        BootSlot::from_index(self.expected_slot as usize)
    }

    pub fn encode(&self) -> [u8; HOBOT_AB_LEN] {
        let mut out = [0u8; HOBOT_AB_LEN];
        out[0..4].copy_from_slice(&self.flags.to_le_bytes());
        out[4..8].copy_from_slice(&self.expected_slot.to_le_bytes());
        out[8..44].copy_from_slice(&self.reserved);
        let crc = crc32_ieee(&out[..44]);
        out[44..48].copy_from_slice(&crc.to_le_bytes());
        out
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct MiscState {
    pub bcb: BootloaderControl,
    pub hobot: Option<HobotExpectedSlot>,
}

/// Standard IEEE 802.3 CRC-32 (polynomial 0xEDB88320 reflected, init 0xFFFFFFFF, xorout 0xFFFFFFFF).
pub fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &byte in data {
        crc ^= byte as u32;
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0xEDB8_8320;
            } else {
                crc >>= 1;
            }
        }
    }
    !crc
}

/// Read the active slot suffix from `/proc/cmdline` (`hobotboot.slot_suffix=_a|_b`).
pub fn detect_slot_from_cmdline() -> Result<BootSlot, String> {
    let cmdline = fs::read_to_string("/proc/cmdline")
        .map_err(|e| format!("failed to read /proc/cmdline: {}", e))?;
    parse_slot_from_cmdline(&cmdline)
}

pub fn parse_slot_from_cmdline(cmdline: &str) -> Result<BootSlot, String> {
    for token in cmdline.split_whitespace() {
        if let Some(val) = token.strip_prefix("hobotboot.slot_suffix=") {
            return BootSlot::parse(val);
        }
    }
    Err("hobotboot.slot_suffix not found in kernel cmdline".to_string())
}

pub fn read_misc(path: &Path) -> Result<MiscState, String> {
    let mut f =
        fs::File::open(path).map_err(|e| format!("open misc '{}': {}", path.display(), e))?;
    let mut buf = vec![0u8; MISC_MIN_SIZE];
    f.read_exact(&mut buf)
        .map_err(|e| format!("read misc '{}': {}", path.display(), e))?;
    let bcb = BootloaderControl::parse(&buf[BCB_OFFSET..BCB_OFFSET + BCB_LEN])?;
    let hobot = HobotExpectedSlot::parse(&buf[HOBOT_AB_OFFSET..HOBOT_AB_OFFSET + HOBOT_AB_LEN]).ok();
    Ok(MiscState { bcb, hobot })
}

fn write_misc_blocks(
    path: &Path,
    bcb: &BootloaderControl,
    hobot: Option<&HobotExpectedSlot>,
) -> Result<(), String> {
    let mut f = OpenOptions::new()
        .read(true)
        .write(true)
        .open(path)
        .map_err(|e| format!("open misc rw '{}': {}", path.display(), e))?;

    let bcb_bytes = bcb.encode();
    f.seek(SeekFrom::Start(BCB_OFFSET as u64))
        .map_err(|e| format!("seek BCB: {}", e))?;
    f.write_all(&bcb_bytes)
        .map_err(|e| format!("write BCB: {}", e))?;

    if let Some(hb) = hobot {
        let hb_bytes = hb.encode();
        f.seek(SeekFrom::Start(HOBOT_AB_OFFSET as u64))
            .map_err(|e| format!("seek hobot block: {}", e))?;
        f.write_all(&hb_bytes)
            .map_err(|e| format!("write hobot block: {}", e))?;
    }

    f.sync_all().map_err(|e| format!("fsync misc: {}", e))?;
    Ok(())
}

/// Mark `current_slot` as booted successfully in the `misc` partition,
/// clearing rollback risk once the system is confirmed healthy.
pub fn mark_current_slot_good(path: &Path, current_slot: BootSlot) -> Result<MiscState, String> {
    let mut state = read_misc(path)?;
    let idx = current_slot.index();
    state.bcb.slot_suffix = [current_slot.suffix_byte(), 0, 0, 0];
    state.bcb.slots[idx].successful_boot = true;
    state.bcb.slots[idx].tries_remaining = state.bcb.slots[idx].tries_remaining.max(3);
    state.bcb.slots[idx].priority = 15;
    let other_idx = current_slot.other().index();
    if state.bcb.slots[other_idx].priority >= 15 {
        state.bcb.slots[other_idx].priority = 14;
    }
    if state.bcb.slots[other_idx].successful_boot {
        state.bcb.slots[other_idx].tries_remaining =
            state.bcb.slots[other_idx].tries_remaining.max(2);
    }

    let hb = state.hobot.get_or_insert(HobotExpectedSlot {
        flags: 0,
        expected_slot: idx as u32,
        reserved: [0u8; 36],
        crc32_le: 0,
    });
    hb.expected_slot = idx as u32;

    write_misc_blocks(path, &state.bcb, state.hobot.as_ref())?;
    read_misc(path)
}

/// Select `target_slot` for the next boot with `tries` attempts before U-Boot falls back.
/// Sets `successful_boot = false` on the target slot until `mark_current_slot_good` confirms it.
pub fn set_active_slot(path: &Path, target_slot: BootSlot, tries: u8) -> Result<MiscState, String> {
    let mut state = read_misc(path)?;
    let target_idx = target_slot.index();
    let other_idx = target_slot.other().index();
    let clamped_tries = tries.clamp(1, 7);

    state.bcb.slot_suffix = [target_slot.suffix_byte(), 0, 0, 0];
    state.bcb.slots[target_idx].priority = 15;
    state.bcb.slots[target_idx].tries_remaining = clamped_tries;
    state.bcb.slots[target_idx].successful_boot = false;
    state.bcb.slots[target_idx].verity_corrupted = false;

    state.bcb.slots[other_idx].priority = 14;
    if state.bcb.slots[other_idx].successful_boot {
        state.bcb.slots[other_idx].tries_remaining =
            state.bcb.slots[other_idx].tries_remaining.max(2);
        state.bcb.slots[other_idx].verity_corrupted = false;
    }

    let hb = state.hobot.get_or_insert(HobotExpectedSlot {
        flags: 0,
        expected_slot: target_idx as u32,
        reserved: [0u8; 36],
        crc32_le: 0,
    });
    hb.expected_slot = target_idx as u32;

    write_misc_blocks(path, &state.bcb, state.hobot.as_ref())?;
    read_misc(path)
}

/// Return whether `slot` has `successful_boot = true` in the `misc` BCB along with its metadata.
pub fn is_slot_confirmed(path: &Path, slot: BootSlot) -> Result<(bool, SlotMetadata), String> {
    let state = read_misc(path)?;
    let meta = state.bcb.slots[slot.index()];
    Ok((meta.successful_boot, meta))
}

/// Demote `current_slot` and restore the peer slot in the `misc` partition so the next
/// reboot lands immediately on the fallback slot without waiting for remaining tries.
///
/// Per `uboot_b` disassembly (`boot/android_ab.c` `0x8fed1da8: tst x0, #0x70; b.eq skip`),
/// `ab_select_slot` skips any slot whose `tries_remaining == 0`, even when
/// `successful_boot == true`. Stock slot `_b` keeps `[0x9f, 0x00]`
/// (`priority=15, tries_remaining=1, successful_boot=true`), so preserve `tries_remaining >= 1`
/// for a previously confirmed fallback slot and `>= 3` otherwise.
pub fn rollback_to_other_slot(path: &Path, current_slot: BootSlot) -> Result<MiscState, String> {
    let mut state = read_misc(path)?;
    let cur_idx = current_slot.index();
    let fallback = current_slot.other();
    let fb_idx = fallback.index();

    state.bcb.slots[cur_idx].priority = 14;
    state.bcb.slots[cur_idx].tries_remaining = 0;
    state.bcb.slots[cur_idx].successful_boot = false;

    state.bcb.slots[fb_idx].priority = 15;
    state.bcb.slots[fb_idx].verity_corrupted = false;
    if state.bcb.slots[fb_idx].successful_boot {
        state.bcb.slots[fb_idx].tries_remaining = state.bcb.slots[fb_idx].tries_remaining.max(1);
    } else {
        state.bcb.slots[fb_idx].tries_remaining = state.bcb.slots[fb_idx].tries_remaining.max(3);
    }

    state.bcb.slot_suffix = [fallback.suffix_byte(), 0, 0, 0];

    let hb = state.hobot.get_or_insert(HobotExpectedSlot {
        flags: 0,
        expected_slot: fb_idx as u32,
        reserved: [0u8; 36],
        crc32_le: 0,
    });
    hb.expected_slot = fb_idx as u32;

    write_misc_blocks(path, &state.bcb, state.hobot.as_ref())?;
    read_misc(path)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    const STOCK_BCB: [u8; 32] = [
        0x62, 0x00, 0x00, 0x00, 0x42, 0x43, 0x41, 0x42, 0x01, 0x02, 0x01, 0x00, 0x9e, 0x00, 0x9f,
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0xe0, 0xbd,
        0xdc, 0x4e,
    ];

    fn stock_hobot() -> [u8; 48] {
        let mut h = [0u8; 48];
        h[4] = 0x01; // expected_slot = 1 (Slot B)
        h[44..48].copy_from_slice(&[0x5b, 0xf4, 0x60, 0x2c]);
        h
    }

    #[test]
    fn parses_exact_stock_misc_blocks() {
        let bcb = BootloaderControl::parse(&STOCK_BCB).expect("parse stock BCB");
        assert_eq!(bcb.crc32_le, 0x4edc_bde0);
        assert_eq!(bcb.active_slot(), Some(BootSlot::B));
        assert_eq!(bcb.slots[0].priority, 14);
        assert_eq!(bcb.slots[0].tries_remaining, 1);
        assert!(bcb.slots[0].successful_boot);
        assert_eq!(bcb.slots[1].priority, 15);
        assert_eq!(bcb.slots[1].tries_remaining, 1);
        assert!(bcb.slots[1].successful_boot);
        assert_eq!(bcb.encode(), STOCK_BCB);

        let hb_raw = stock_hobot();
        let hb = HobotExpectedSlot::parse(&hb_raw).expect("parse stock hobot block");
        assert_eq!(hb.crc32_le, 0x2c60_f45b);
        assert_eq!(hb.expected_slot, 1);
        assert_eq!(hb.slot(), Some(BootSlot::B));
        assert_eq!(hb.encode(), hb_raw);
    }

    #[test]
    fn set_active_and_mark_good_roundtrip() {
        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let tmp = std::env::temp_dir().join(format!("libremotion_misc_{}.bin", nonce));
        let mut img = vec![0u8; 4096];
        img[BCB_OFFSET..BCB_OFFSET + BCB_LEN].copy_from_slice(&STOCK_BCB);
        img[HOBOT_AB_OFFSET..HOBOT_AB_OFFSET + HOBOT_AB_LEN].copy_from_slice(&stock_hobot());
        fs::write(&tmp, &img).unwrap();

        let switched = set_active_slot(&tmp, BootSlot::A, 3).unwrap();
        assert_eq!(switched.bcb.active_slot(), Some(BootSlot::A));
        assert_eq!(switched.bcb.slots[0].priority, 15);
        assert_eq!(switched.bcb.slots[0].tries_remaining, 3);
        assert!(!switched.bcb.slots[0].successful_boot);
        assert_eq!(switched.bcb.slots[1].priority, 14);
        assert_eq!(switched.hobot.as_ref().unwrap().slot(), Some(BootSlot::A));

        let good = mark_current_slot_good(&tmp, BootSlot::A).unwrap();
        assert!(good.bcb.slots[0].successful_boot);
        assert_eq!(good.bcb.slots[0].priority, 15);
        assert_eq!(good.bcb.slots[1].priority, 14);

        let _ = fs::remove_file(&tmp);
    }

    #[test]
    fn parses_cmdline_slot_suffix() {
        let line = "console=ttyS0,115200n8 root=/dev/mmcblk0p13 ro hobotboot.slot_suffix=_b hobotboot.mode=normal";
        assert_eq!(parse_slot_from_cmdline(line).unwrap(), BootSlot::B);
    }

    #[test]
    fn rollback_restores_stock_slot_b_without_clearing_successful_boot() {
        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let tmp = std::env::temp_dir().join(format!("libremotion_misc_rb_{}.bin", nonce));
        let mut img = vec![0u8; 4096];
        img[BCB_OFFSET..BCB_OFFSET + BCB_LEN].copy_from_slice(&STOCK_BCB);
        img[HOBOT_AB_OFFSET..HOBOT_AB_OFFSET + HOBOT_AB_LEN].copy_from_slice(&stock_hobot());
        fs::write(&tmp, &img).unwrap();

        set_active_slot(&tmp, BootSlot::A, 3).unwrap();
        let (confirmed_a, meta_a) = is_slot_confirmed(&tmp, BootSlot::A).unwrap();
        assert!(!confirmed_a);
        assert_eq!(meta_a.tries_remaining, 3);

        let rolled = rollback_to_other_slot(&tmp, BootSlot::A).unwrap();
        assert_eq!(rolled.bcb.active_slot(), Some(BootSlot::B));
        assert_eq!(rolled.bcb.slots[0].priority, 14);
        assert_eq!(rolled.bcb.slots[0].tries_remaining, 0);
        assert!(!rolled.bcb.slots[0].successful_boot);
        assert_eq!(rolled.bcb.slots[1].to_bytes(), [0xaf, 0x00]);
        assert_eq!(rolled.bcb.slots[1].priority, 15);
        assert_eq!(rolled.bcb.slots[1].tries_remaining, 2);
        assert!(rolled.bcb.slots[1].successful_boot);
        assert_eq!(rolled.hobot.as_ref().unwrap().expected_slot, 1);

        let (confirmed_b, _) = is_slot_confirmed(&tmp, BootSlot::B).unwrap();
        assert!(confirmed_b);

        let _ = fs::remove_file(&tmp);
    }

    #[test]
    fn ping_pong_ab_upgrade_and_downgrade_roundtrip() {
        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let tmp = std::env::temp_dir().join(format!("libremotion_misc_pp_{}.bin", nonce));
        let mut img = vec![0u8; 4096];
        img[BCB_OFFSET..BCB_OFFSET + BCB_LEN].copy_from_slice(&STOCK_BCB);
        img[HOBOT_AB_OFFSET..HOBOT_AB_OFFSET + HOBOT_AB_LEN].copy_from_slice(&stock_hobot());
        fs::write(&tmp, &img).unwrap();

        let good_a = mark_current_slot_good(&tmp, BootSlot::A).unwrap();
        assert!(good_a.bcb.slots[0].successful_boot);
        assert!(good_a.bcb.slots[0].tries_remaining >= 3);
        assert!(good_a.bcb.slots[1].tries_remaining >= 2);

        let trial_b = set_active_slot(&tmp, BootSlot::B, 3).unwrap();
        assert_eq!(trial_b.bcb.active_slot(), Some(BootSlot::B));
        assert_eq!(trial_b.bcb.slots[1].priority, 15);
        assert_eq!(trial_b.bcb.slots[1].tries_remaining, 3);
        assert!(!trial_b.bcb.slots[1].successful_boot);
        assert!(trial_b.bcb.slots[0].successful_boot);
        assert!(trial_b.bcb.slots[0].tries_remaining >= 2);
        assert_eq!(trial_b.hobot.as_ref().unwrap().expected_slot, 1);

        let good_b = mark_current_slot_good(&tmp, BootSlot::B).unwrap();
        assert!(good_b.bcb.slots[1].successful_boot);
        assert!(good_b.bcb.slots[1].tries_remaining >= 3);
        assert!(good_b.bcb.slots[0].successful_boot);
        assert!(good_b.bcb.slots[0].tries_remaining >= 2);

        let trial_a = set_active_slot(&tmp, BootSlot::A, 3).unwrap();
        assert_eq!(trial_a.bcb.active_slot(), Some(BootSlot::A));
        assert_eq!(trial_a.bcb.slots[0].priority, 15);
        assert!(!trial_a.bcb.slots[0].successful_boot);
        assert!(trial_a.bcb.slots[1].successful_boot);
        assert!(trial_a.bcb.slots[1].tries_remaining >= 2);
        assert_eq!(trial_a.hobot.as_ref().unwrap().expected_slot, 0);

        let rolled = rollback_to_other_slot(&tmp, BootSlot::A).unwrap();
        assert_eq!(rolled.bcb.active_slot(), Some(BootSlot::B));
        assert!(rolled.bcb.slots[1].successful_boot);
        assert!(rolled.bcb.slots[1].tries_remaining >= 2);
        assert_eq!(rolled.hobot.as_ref().unwrap().expected_slot, 1);

        let _ = fs::remove_file(&tmp);
    }
}
