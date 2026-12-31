pub const DEFAULT_LIDAR_PORT_PRIMARY: &str = "/dev/ttyS1";
pub const DEFAULT_LIDAR_PORT_SECONDARY: &str = "/dev/ttyS7";
pub const DEFAULT_LIDAR_BAUD: u32 = 4_000_000;

pub const AK1_MSOP_MAGIC: [u8; 4] = [0x5A, 0xFF, 0x55, 0xAA];
pub const AK1_MSOP_LEN: usize = 104;
pub const AK1_IMU_LEN: usize = 51;
pub const AK1_DIFOP_LEN: usize = 337;
pub const AK1_PKT_TYPE_MSOP: u8 = 0x01;
pub const AK1_PKT_TYPE_IMU: u8 = 0x02;
pub const AK1_PKT_TYPE_DIFOP: u8 = 0x03;
pub const AK1_CHANNEL_COUNT: usize = 24;
pub const AK1_CMD_PREFIX: [u8; 6] = [0x5A, 0xFF, 0x00, 0x00, 0x00, 0x04];

/// AK1 bracket blind-sector azimuth intervals (deg) in LiDAR frame (`0 = +x_lidar`, CCW),
/// from Mammotion `2.3.35.18` `lidar_motion_proto.yaml` `fuse_sectors_by_lidar.AK1`.
pub const AK1_BLIND_SECTORS_DEG: [(f32, f32); 6] = [
    (10.0, 20.0),
    (100.0, 109.0),
    (125.0, 135.0),
    (-21.0, -13.0),
    (-114.0, -100.0),
    (-140.0, -131.0),
];
/// Maximum XY range (meters) within which returns in `AK1_BLIND_SECTORS_DEG` are treated as
/// close-range bracket self-reflections.
pub const AK1_BRACKET_SELF_HIT_RADIUS_M: f32 = 0.22;

/// Returns `true` when a LiDAR-frame point lies inside the close-range mounting bracket blind
/// sector zone defined by `AK1_BLIND_SECTORS_DEG`.
pub fn is_ak1_bracket_self_hit(lidar_pt: [f32; 3]) -> bool {
    let r_xy = lidar_pt[0].hypot(lidar_pt[1]);
    if !r_xy.is_finite() || r_xy >= AK1_BRACKET_SELF_HIT_RADIUS_M {
        return false;
    }
    let yaw_deg = lidar_pt[1].atan2(lidar_pt[0]).to_degrees();
    AK1_BLIND_SECTORS_DEG
        .iter()
        .any(|&(lo, hi)| yaw_deg >= lo && yaw_deg <= hi)
}

/// Verified from `lidar` `.data` (`RSDecoderConstParam` at `0x470758`..`0x470793`).
pub const AK1_DISTANCE_MIN_M: f32 = 0.1;
pub const AK1_DISTANCE_MAX_M: f32 = 100.0;
pub const AK1_DISTANCE_RES_M: f32 = 0.005;
pub const AK1_TEMPERATURE_RES_C: f32 = 0.01;
pub const AK1_RX_M: f32 = 0.0088;
pub const AK1_RY_M: f32 = 0.0066;
pub const AK1_RZ_M: f32 = 0.0483;
/// Verified at `lidar` `0x431f50..0x431f64` -> `0x432084..0x432088`: `sqrt(RX^2 + RY^2) = 0.011 m`.
pub const AK1_R_OFF_M: f32 = 0.011;
/// Verified at `lidar` `0x451630` (`BLOCK_TDURATION` = 166.6 us).
pub const AK1_BLOCK_DURATION_S: f64 = 0.000_166_6;
/// Verified at `lidar` `0x435a60` (`0x8ca0 = 36000`, 0.01 deg per raw azimuth LSB).
pub const AK1_AZIMUTH_UNITS_PER_REV: i32 = 36_000;
/// Verified at `lidar` `0x4515d0` (0.01 deg per angle table unit).
pub const AK1_ANGLE_UNIT_DEG: f32 = 0.01;

/// Per-channel firing time offsets in microseconds, verified at `lidar` `0x44b920` (24 `f32`).
/// Normalized in `DecoderRS0352` by dividing by `166.6f` (`BLOCK_TDURATION` in us).
pub const AK1_CHANNEL_TIME_OFFSET_US: [f32; AK1_CHANNEL_COUNT] = [
    0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 25.0, 25.0, 25.0, 25.0, 25.0, 25.0, 75.0, 75.0, 75.0, 75.0, 75.0,
    75.0, 125.0, 125.0, 125.0, 125.0, 125.0, 125.0,
];

/// Per-channel vertical angle correction in `0.01 deg`, verified at `lidar` `0x44d6e0` (24 `i32`).
/// Added to the DIFOP-supplied per-channel vertical angle at `lidar` `0x435c34`.
pub const AK1_VERT_ANGLE_CORRECTION_CDEG: [i32; AK1_CHANNEL_COUNT] = [
    68, 67, 65, 64, 62, 62, 61, 59, 57, 57, 55, 54, 52, 51, 50, 48, 47, 46, 45, 43, 42, 41, 39, 38,
];

/// Per-channel vertical angle corrections in degrees (`AK1_VERT_ANGLE_CORRECTION_CDEG * 0.01`).
/// Note: RoboSense AiryLite base vertical and horizontal angles are NOT hardcoded in the `lidar`
/// binary; they are loaded from the 337-byte DIFOP packet (`0x52..0xB7`) via `ChanAngles`.
pub const AK1_VERT_ANGLE_CORRECTION_DEG: [f32; AK1_CHANNEL_COUNT] = [
    0.68, 0.67, 0.65, 0.64, 0.62, 0.62, 0.61, 0.59, 0.57, 0.57, 0.55, 0.54, 0.52, 0.51, 0.50, 0.48,
    0.47, 0.46, 0.45, 0.43, 0.42, 0.41, 0.39, 0.38,
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ak1ChannelSample {
    pub raw_distance: u16, // 14-bit distance (LSB = 0.005 m)
    pub flags: u8,         // top 2 bits
    pub extra: u8,         // byte +2: intensity (verified at `lidar` 0x435cc4 -> +0x0c)
}

/// Per-channel vertical and horizontal base angles in `0.01 deg`, matching `ChanAngles`
/// (`lidar` `0x429d90`). Loaded from a 337-byte DIFOP packet (`0x52..0xB7`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ak1ChannelAngles {
    pub vert_cdeg: [i32; AK1_CHANNEL_COUNT],
    pub horiz_cdeg: [i32; AK1_CHANNEL_COUNT],
}

impl Default for Ak1ChannelAngles {
    fn default() -> Self {
        Self::zero()
    }
}

impl Ak1ChannelAngles {
    /// Zero base angles (only the static `AK1_VERT_ANGLE_CORRECTION_CDEG` offset is applied).
    /// Calibrated 3D projection requires angles parsed from DIFOP via [`Self::from_difop`].
    pub const fn zero() -> Self {
        Self {
            vert_cdeg: [0; AK1_CHANNEL_COUNT],
            horiz_cdeg: [0; AK1_CHANNEL_COUNT],
        }
    }

    /// Parse per-channel vertical and horizontal angles from a 337-byte AK1 DIFOP packet.
    ///
    /// Layout verified in `lidar` `0x429d90..0x429ebc`:
    /// - `0x52..0x81`: 24 big-endian `u16` vertical angle magnitudes (`0.01 deg`).
    /// - `0x82..0x84`: 24-bit little-order sign bitmap for vertical angles (bit set => negate).
    /// - `0x85..0xB4`: 24 big-endian `u16` horizontal angle magnitudes (`0.01 deg`).
    /// - `0xB5..0xB7`: 24-bit little-order sign bitmap for horizontal angles (bit set => negate).
    pub fn from_difop(raw: &[u8]) -> Result<Self, String> {
        if raw.len() != AK1_DIFOP_LEN {
            return Err(format!(
                "AK1 DIFOP length mismatch: expected {}, got {}",
                AK1_DIFOP_LEN,
                raw.len()
            ));
        }
        if raw[0..4] != AK1_MSOP_MAGIC {
            return Err("invalid AK1 DIFOP magic".to_string());
        }
        let mut vert_cdeg = [0i32; AK1_CHANNEL_COUNT];
        let mut horiz_cdeg = [0i32; AK1_CHANNEL_COUNT];
        for ch in 0..AK1_CHANNEL_COUNT {
            let v_off = 0x52 + ch * 2;
            let mut v = u16::from_be_bytes([raw[v_off], raw[v_off + 1]]) as i32;
            if ((raw[0x82 + (ch / 8)] >> (ch % 8)) & 1) != 0 {
                v = -v;
            }
            let h_off = 0x85 + ch * 2;
            let mut h = u16::from_be_bytes([raw[h_off], raw[h_off + 1]]) as i32;
            if ((raw[0xB5 + (ch / 8)] >> (ch % 8)) & 1) != 0 {
                h = -h;
            }
            vert_cdeg[ch] = v;
            horiz_cdeg[ch] = h;
        }
        Ok(Self {
            vert_cdeg,
            horiz_cdeg,
        })
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Ak1MsopPacket {
    pub timestamp_sec: u64,
    pub timestamp_usec: u32,
    pub azimuth_raw: u16,
    pub channels: [Ak1ChannelSample; AK1_CHANNEL_COUNT],
    pub packet_counter: u16,
}

impl Ak1MsopPacket {
    pub fn timestamp_f64(&self) -> f64 {
        (self.timestamp_sec as f64) + (self.timestamp_usec as f64) * 1e-6
    }

    pub fn parse(raw: &[u8]) -> Result<Self, String> {
        if raw.len() != AK1_MSOP_LEN {
            return Err(format!(
                "AK1 MSOP length mismatch: expected {}, got {}",
                AK1_MSOP_LEN,
                raw.len()
            ));
        }
        if raw[0..4] != AK1_MSOP_MAGIC {
            return Err("invalid AK1 MSOP magic".to_string());
        }
        let mut sec_bytes = [0u8; 8];
        sec_bytes[2..8].copy_from_slice(&raw[0x06..0x0C]);
        let timestamp_sec = u64::from_be_bytes(sec_bytes);
        let timestamp_usec = u32::from_be_bytes(raw[0x0C..0x10].try_into().unwrap());
        let azimuth_raw = u16::from_be_bytes([raw[0x10], raw[0x11]]);

        let mut channels = [Ak1ChannelSample {
            raw_distance: 0,
            flags: 0,
            extra: 0,
        }; AK1_CHANNEL_COUNT];
        for (idx, ch) in channels.iter_mut().enumerate() {
            let off = 0x12 + idx * 3;
            let word = u16::from_be_bytes([raw[off], raw[off + 1]]);
            *ch = Ak1ChannelSample {
                raw_distance: word & 0x3FFF,
                flags: ((word >> 14) & 0x03) as u8,
                extra: raw[off + 2],
            };
        }

        let packet_counter = u16::from_be_bytes([raw[0x64], raw[0x65]]);
        Ok(Self {
            timestamp_sec,
            timestamp_usec,
            azimuth_raw,
            channels,
            packet_counter,
        })
    }

    /// Decode valid channels to 3D Cartesian points `[x, y, z]` (meters) in the LiDAR frame,
    /// using zero base angles plus the verified static `AK1_VERT_ANGLE_CORRECTION_CDEG` table.
    ///
    /// For calibrated elevations and horizontal offsets, pass DIFOP angles to
    /// [`Self::to_cartesian_points_with_angles`].
    pub fn to_cartesian_points(&self) -> Vec<[f32; 3]> {
        self.to_cartesian_points_with_angles(&Ak1ChannelAngles::zero(), 0)
    }

    /// Decode valid channels to 3D Cartesian points `[x, y, z]` (meters) in the LiDAR frame,
    /// matching `DecoderRS0352` at `lidar` `0x435c34..0x435cf0`:
    ///
    /// - `distance = (raw_distance as f32) * 0.005`, filtered to `[0.1, 100.0]` m.
    /// - `elev = (vert_cdeg[ch] + AK1_VERT_ANGLE_CORRECTION_CDEG[ch]) * 0.01 deg`.
    /// - `az_base = azimuth_raw + ((AK1_CHANNEL_TIME_OFFSET_US[ch] / 166.6) * block_az_delta)`.
    /// - `az_ch = az_base + horiz_cdeg[ch]`.
    /// - `r_xy = distance * cos(elev)`.
    /// - `x = r_xy * cos(az_ch) + r_off * cos(az_base)`.
    /// - `y = r_off * sin(az_base) - r_xy * sin(az_ch)`.
    /// - `z = distance * sin(elev) + AK1_RZ_M`.
    pub fn to_cartesian_points_with_angles(
        &self,
        angles: &Ak1ChannelAngles,
        block_az_delta: i32,
    ) -> Vec<[f32; 3]> {
        let block_dur_us = (AK1_BLOCK_DURATION_S * 1_000_000.0) as f32;
        let deg_to_rad = std::f32::consts::PI / 180.0;
        let mut pts = Vec::with_capacity(AK1_CHANNEL_COUNT);

        for (ch, sample) in self.channels.iter().enumerate() {
            let dist = (sample.raw_distance as f32) * AK1_DISTANCE_RES_M;
            if dist < AK1_DISTANCE_MIN_M || dist > AK1_DISTANCE_MAX_M {
                continue;
            }
            let time_frac = AK1_CHANNEL_TIME_OFFSET_US[ch] / block_dur_us;
            let az_interp_cdeg = (time_frac * (block_az_delta as f32)) as i32;
            let az_base_cdeg = (self.azimuth_raw as i32) + az_interp_cdeg;
            let az_ch_cdeg = az_base_cdeg + angles.horiz_cdeg[ch];
            let elev_cdeg = angles.vert_cdeg[ch] + AK1_VERT_ANGLE_CORRECTION_CDEG[ch];

            let elev_rad = (elev_cdeg as f32) * AK1_ANGLE_UNIT_DEG * deg_to_rad;
            let az_base_rad = (az_base_cdeg as f32) * AK1_ANGLE_UNIT_DEG * deg_to_rad;
            let az_ch_rad = (az_ch_cdeg as f32) * AK1_ANGLE_UNIT_DEG * deg_to_rad;

            let (sin_e, cos_e) = elev_rad.sin_cos();
            let (sin_ab, cos_ab) = az_base_rad.sin_cos();
            let (sin_ac, cos_ac) = az_ch_rad.sin_cos();

            let r_xy = dist * cos_e;
            let x = r_xy * cos_ac + AK1_R_OFF_M * cos_ab;
            let y = AK1_R_OFF_M * sin_ab - r_xy * sin_ac;
            let z = dist * sin_e + AK1_RZ_M;
            pts.push([x, y, z]);
        }
        pts
    }
}

/// Accumulates AK1 MSOP packets into full 360-degree scans, emitting a scan on azimuth wraparound.
#[derive(Debug, Clone)]
pub struct Ak1ScanAssembler {
    angles: Ak1ChannelAngles,
    last_azimuth_raw: Option<u16>,
    current_scan: Vec<[f32; 3]>,
    current_stamps_s: Vec<f64>,
    pub filter_bracket_self_hits: bool,
}

impl Default for Ak1ScanAssembler {
    fn default() -> Self {
        Self::new(Ak1ChannelAngles::zero())
    }
}

impl Ak1ScanAssembler {
    pub fn new(angles: Ak1ChannelAngles) -> Self {
        Self {
            angles,
            last_azimuth_raw: None,
            current_scan: Vec::new(),
            current_stamps_s: Vec::new(),
            filter_bracket_self_hits: true,
        }
    }

    pub fn set_angles(&mut self, angles: Ak1ChannelAngles) {
        self.angles = angles;
    }

    pub fn apply_difop(&mut self, raw: &[u8]) -> Result<(), String> {
        self.angles = Ak1ChannelAngles::from_difop(raw)?;
        Ok(())
    }

    pub fn angles(&self) -> &Ak1ChannelAngles {
        &self.angles
    }

    pub fn pending_points(&self) -> usize {
        self.current_scan.len()
    }

    /// Push one MSOP packet. Returns `Some(scan)` when azimuth wraps around across 36000
    /// and the completed scan contains at least one valid point.
    pub fn push_packet(&mut self, pkt: &Ak1MsopPacket) -> Option<Vec<[f32; 3]>> {
        self.push_packet_with_rel_times(pkt)
            .map(|timed| timed.into_iter().map(|(p, _)| p).collect())
    }

    /// Push one MSOP packet, returning each point with its relative time `dt <= 0.0`
    /// in seconds to the end of the 360-degree sweep for motion deskewing.
    pub fn push_packet_with_rel_times(
        &mut self,
        pkt: &Ak1MsopPacket,
    ) -> Option<Vec<([f32; 3], f32)>> {
        let mut completed = None;
        let block_az_delta = match self.last_azimuth_raw {
            None => 0,
            Some(prev) => {
                if pkt.azimuth_raw < prev {
                    if !self.current_scan.is_empty() {
                        let pts = std::mem::take(&mut self.current_scan);
                        let stamps = std::mem::take(&mut self.current_stamps_s);
                        let t_first = stamps.first().copied().unwrap_or(0.0);
                        let t_end = stamps.last().copied().unwrap_or(t_first);
                        let span = t_end - t_first;
                        let use_stamps = stamps.len() == pts.len() && (0.02..=0.25).contains(&span);
                        let n = pts.len().max(1) as f64;
                        let timed = pts
                            .into_iter()
                            .enumerate()
                            .map(|(i, p)| {
                                let dt = if use_stamps {
                                    (stamps[i] - t_end).clamp(-0.15, 0.0) as f32
                                } else {
                                    (((i as f64) / n) - 1.0) as f32 * 0.10
                                };
                                (p, dt)
                            })
                            .collect();
                        completed = Some(timed);
                    }
                    let wrapped =
                        (pkt.azimuth_raw as i32) + AK1_AZIMUTH_UNITS_PER_REV - (prev as i32);
                    wrapped.clamp(0, AK1_AZIMUTH_UNITS_PER_REV / 4)
                } else {
                    ((pkt.azimuth_raw as i32) - (prev as i32))
                        .clamp(0, AK1_AZIMUTH_UNITS_PER_REV / 4)
                }
            }
        };

        let pkt_stamp_s = (pkt.timestamp_sec as f64) + (pkt.timestamp_usec as f64) * 1e-6;
        let pts = pkt.to_cartesian_points_with_angles(&self.angles, block_az_delta);
        if !pts.is_empty() {
            if self.filter_bracket_self_hits {
                for p in pts {
                    if !is_ak1_bracket_self_hit(p) {
                        self.current_scan.push(p);
                        self.current_stamps_s.push(pkt_stamp_s);
                    }
                }
            } else {
                let count = pts.len();
                self.current_scan.extend(pts);
                self.current_stamps_s
                    .resize(self.current_stamps_s.len() + count, pkt_stamp_s);
            }
        }
        self.last_azimuth_raw = Some(pkt.azimuth_raw);
        completed
    }

    /// Flush any accumulated points as a partial scan.
    pub fn flush(&mut self) -> Option<Vec<[f32; 3]>> {
        self.last_azimuth_raw = None;
        self.current_stamps_s.clear();
        if self.current_scan.is_empty() {
            None
        } else {
            Some(std::mem::take(&mut self.current_scan))
        }
    }
}

/// Compensate intra-sweep rotational and translational motion across a 10 Hz AK1 scan
/// (`dt <= 0.0` seconds relative to the end-of-scan body frame).
pub fn deskew_body_scan(
    points_with_dt: &[([f32; 3], f32)],
    v_lin_mps: f64,
    w_z_radps: f64,
) -> Vec<[f32; 3]> {
    if v_lin_mps.abs() < 0.02 && w_z_radps.abs() < 0.03 {
        return points_with_dt.iter().map(|&(p, _)| p).collect();
    }
    let v_lin = v_lin_mps.clamp(-1.5, 1.5);
    let w_z = w_z_radps.clamp(-3.0, 3.0);
    points_with_dt
        .iter()
        .map(|&(p, dt_f32)| {
            let dt = (dt_f32 as f64).clamp(-0.15, 0.0);
            let dtheta = w_z * dt;
            let (s, c) = dtheta.sin_cos();
            let x = p[0] as f64;
            let y = p[1] as f64;
            let x_end = c * x - s * y + v_lin * dt;
            let y_end = s * x + c * y;
            [x_end as f32, y_end as f32, p[2]]
        })
        .collect()
}

/// CRC-16/X-25 (init 0xFFFF, reflected poly 0x8408, xorout 0xFFFF).
/// Matches `lidar` command builder CRC routine at `0x40ff60`.
pub fn crc16_x25(data: &[u8]) -> u16 {
    let mut crc: u16 = 0xFFFF;
    for &b in data {
        crc ^= b as u16;
        for _ in 0..8 {
            if (crc & 1) != 0 {
                crc = (crc >> 1) ^ 0x8408;
            } else {
                crc >>= 1;
            }
        }
    }
    !crc
}

/// Encode a host-to-LiDAR AK1 UART command frame (big-endian length and CRC-16/X-25).
pub fn encode_ak1_command(payload: &[u8]) -> Vec<u8> {
    let len = payload.len() as u16;
    let mut out = Vec::with_capacity(6 + 2 + payload.len() + 2);
    out.extend_from_slice(&AK1_CMD_PREFIX);
    out.extend_from_slice(&len.to_be_bytes());
    out.extend_from_slice(payload);
    let crc = crc16_x25(&out);
    out.extend_from_slice(&crc.to_be_bytes());
    out
}

pub fn cmd_set_mode(active: bool) -> Vec<u8> {
    encode_ak1_command(&[0x2E, 0xFD, 0x0F, u8::from(active)])
}

pub fn cmd_set_gap_angle(angle: u16) -> Vec<u8> {
    let be = angle.to_be_bytes();
    encode_ak1_command(&[0x2E, 0xFD, 0x16, be[0], be[1]])
}

/// Discriminated AK1 UART packet sharing `[0x5A, 0xFF, 0x55, 0xAA]` magic.
///
/// Verified against `sensor/lidar/lidar` (`input_serial_4m.hpp` `0x421ea8..0x421f50` and
/// `DecoderRS0352` `0x42e180..0x42e440`): byte `5` selects `0x01` MSOP (104 B), `0x02` IMU (51 B),
/// or `0x03` DIFOP (337 B). Sensor-to-host packets do NOT carry `crc16_x25`.
#[derive(Debug, Clone, PartialEq)]
pub enum Ak1Packet {
    Msop(Ak1MsopPacket),
    Imu([u8; AK1_IMU_LEN]),
    Difop(Ak1ChannelAngles),
}

#[derive(Default)]
pub struct Ak1StreamParser {
    buf: Vec<u8>,
    pub packets_ok: u64,
    pub difop_ok: u64,
    pub imu_ok: u64,
    pub sync_drops: u64,
}

impl Ak1StreamParser {
    pub fn push_packets(&mut self, bytes: &[u8]) -> Vec<Ak1Packet> {
        self.buf.extend_from_slice(bytes);
        let mut out = Vec::new();
        loop {
            let Some(pos) = self.buf.windows(4).position(|w| w == AK1_MSOP_MAGIC) else {
                let keep = self.buf.len().min(3);
                let drop_n = self.buf.len() - keep;
                self.buf.drain(..drop_n);
                break;
            };
            if pos > 0 {
                self.buf.drain(..pos);
            }
            if self.buf.len() < 6 {
                break;
            }
            let pkt_len = match self.buf[5] {
                // Accept 0x00 alongside 0x01 for synthetic zero-header MSOP fixtures.
                0x00 | AK1_PKT_TYPE_MSOP => AK1_MSOP_LEN,
                AK1_PKT_TYPE_IMU => AK1_IMU_LEN,
                AK1_PKT_TYPE_DIFOP => AK1_DIFOP_LEN,
                _ => {
                    self.sync_drops += 1;
                    self.buf.drain(..1);
                    continue;
                }
            };
            if self.buf.len() < pkt_len {
                break;
            }
            match self.buf[5] {
                0x00 | AK1_PKT_TYPE_MSOP => {
                    if let Ok(pkt) = Ak1MsopPacket::parse(&self.buf[..AK1_MSOP_LEN]) {
                        out.push(Ak1Packet::Msop(pkt));
                        self.packets_ok += 1;
                    }
                }
                AK1_PKT_TYPE_IMU => {
                    let mut raw = [0u8; AK1_IMU_LEN];
                    raw.copy_from_slice(&self.buf[..AK1_IMU_LEN]);
                    out.push(Ak1Packet::Imu(raw));
                    self.imu_ok += 1;
                }
                AK1_PKT_TYPE_DIFOP => {
                    if let Ok(angles) = Ak1ChannelAngles::from_difop(&self.buf[..AK1_DIFOP_LEN]) {
                        out.push(Ak1Packet::Difop(angles));
                        self.difop_ok += 1;
                    }
                }
                _ => unreachable!(),
            }
            self.buf.drain(..pkt_len);
        }
        out
    }

    pub fn push(&mut self, bytes: &[u8]) -> Vec<Ak1MsopPacket> {
        self.push_packets(bytes)
            .into_iter()
            .filter_map(|p| match p {
                Ak1Packet::Msop(m) => Some(m),
                _ => None,
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_msop(az_raw: u16, raw_dist: u16, counter: u16) -> Ak1MsopPacket {
        let mut channels = [Ak1ChannelSample {
            raw_distance: 0,
            flags: 0,
            extra: 0,
        }; AK1_CHANNEL_COUNT];
        for ch in &mut channels {
            ch.raw_distance = raw_dist;
            ch.extra = 100;
        }
        Ak1MsopPacket {
            timestamp_sec: 1,
            timestamp_usec: 0,
            azimuth_raw: az_raw,
            channels,
            packet_counter: counter,
        }
    }

    #[test]
    fn x25_crc_known_vector() {
        assert_eq!(crc16_x25(b"123456789"), 0x906E);
    }

    #[test]
    fn deskew_body_scan_removes_rotational_and_linear_sweep_warp() {
        // Stationary beacon at (2.0, 0.0) in end-of-scan frame (yaw=0, x=0).
        // At dt = -0.10 s with w_z = +0.80 rad/s, robot yaw was -0.08 rad, so beacon appeared
        // rotated by +0.08 rad in the body frame at t = -0.10 s.
        let angle = 0.08f64;
        let obs_rot = [
            (2.0 * angle.cos()) as f32,
            (2.0 * angle.sin()) as f32,
            0.12,
        ];
        let out_rot = deskew_body_scan(&[(obs_rot, -0.10)], 0.0, 0.80);
        assert!((out_rot[0][0] - 2.0).abs() < 1e-4, "rot x={}", out_rot[0][0]);
        assert!(out_rot[0][1].abs() < 1e-4, "rot y={}", out_rot[0][1]);
        assert!((out_rot[0][2] - 0.12).abs() < 1e-6);

        // Moving forward at v_lin = +0.50 m/s for 0.10 s: beacon appeared +0.05 m farther ahead.
        let out_lin = deskew_body_scan(&[([2.05, 0.0, 0.0], -0.10)], 0.50, 0.0);
        assert!((out_lin[0][0] - 2.0).abs() < 1e-4, "lin x={}", out_lin[0][0]);
        assert!(out_lin[0][1].abs() < 1e-4, "lin y={}", out_lin[0][1]);
    }

    #[test]
    fn ak1_msop_and_command_framing() {
        let mut pkt = [0u8; AK1_MSOP_LEN];
        pkt[0..4].copy_from_slice(&AK1_MSOP_MAGIC);
        pkt[0x06..0x0C].copy_from_slice(&[0x00, 0x00, 0x00, 0x00, 0x04, 0x00]); // 1024 s
        pkt[0x0C..0x10].copy_from_slice(&500_000u32.to_be_bytes());
        pkt[0x10..0x12].copy_from_slice(&12_345u16.to_be_bytes());
        let ch0_word: u16 = (2 << 14) | 0x0ABC;
        pkt[0x12..0x14].copy_from_slice(&ch0_word.to_be_bytes());
        pkt[0x14] = 0x55;
        pkt[0x64..0x66].copy_from_slice(&777u16.to_be_bytes());

        let parsed = Ak1MsopPacket::parse(&pkt).expect("parse MSOP");
        assert_eq!(parsed.timestamp_sec, 1024);
        assert_eq!(parsed.timestamp_usec, 500_000);
        assert_eq!(parsed.azimuth_raw, 12_345);
        assert_eq!(parsed.channels[0].raw_distance, 0x0ABC);
        assert_eq!(parsed.channels[0].flags, 2);
        assert_eq!(parsed.channels[0].extra, 0x55);
        assert_eq!(parsed.packet_counter, 777);

        let cmd = cmd_set_mode(true);
        assert_eq!(&cmd[..8], &[0x5A, 0xFF, 0x00, 0x00, 0x00, 0x04, 0x00, 0x04]);
        assert_eq!(&cmd[8..12], &[0x2E, 0xFD, 0x0F, 0x01]);
        let stored_crc = u16::from_be_bytes([cmd[12], cmd[13]]);
        assert_eq!(stored_crc, crc16_x25(&cmd[..12]));
    }

    #[test]
    fn cartesian_projection_and_range_filter() {
        // 200 * 0.005 = 1.0 m at azimuth 0 deg.
        let mut pkt = make_msop(0, 200, 1);
        pkt.channels[1].raw_distance = 10; // 0.05 m < 0.1 m min -> filtered
        pkt.channels[2].raw_distance = 0x3FFF; // 81.915 m valid
        for i in 3..AK1_CHANNEL_COUNT {
            pkt.channels[i].raw_distance = 0; // filtered
        }

        let mut angles = Ak1ChannelAngles::zero();
        angles.vert_cdeg[0] = -68; // cancels static correction +68 -> exact 0 deg elevation
        let pts = pkt.to_cartesian_points_with_angles(&angles, 0);
        assert_eq!(pts.len(), 2);
        assert!((pts[0][0] - (1.0 + AK1_R_OFF_M)).abs() < 1e-5);
        assert!(pts[0][1].abs() < 1e-5);
        assert!((pts[0][2] - AK1_RZ_M).abs() < 1e-5);

        // Verify right-handed clockwise azimuth at 90 deg (9000 cdeg): cos=0, sin=1 -> y = r_off - r_xy.
        let pkt90 = make_msop(9_000, 200, 2);
        let pts90 = pkt90.to_cartesian_points_with_angles(&angles, 0);
        assert!((pts90[0][0]).abs() < 1e-5);
        assert!((pts90[0][1] - (AK1_R_OFF_M - 1.0)).abs() < 1e-5);
    }

    #[test]
    fn difop_angle_parsing() {
        let mut difop = [0u8; AK1_DIFOP_LEN];
        difop[0..4].copy_from_slice(&AK1_MSOP_MAGIC);
        difop[0x52..0x54].copy_from_slice(&1500u16.to_be_bytes()); // ch0 vert = -15.00 deg
        difop[0x82] = 0b0000_0001;
        difop[0x85..0x87].copy_from_slice(&250u16.to_be_bytes()); // ch0 horiz = +2.50 deg
        difop[0x87..0x89].copy_from_slice(&300u16.to_be_bytes()); // ch1 horiz = -3.00 deg
        difop[0xB5] = 0b0000_0010;

        let angles = Ak1ChannelAngles::from_difop(&difop).expect("parse DIFOP");
        assert_eq!(angles.vert_cdeg[0], -1500);
        assert_eq!(angles.horiz_cdeg[0], 250);
        assert_eq!(angles.horiz_cdeg[1], -300);
    }

    #[test]
    fn scan_assembler_wraparound_and_degenerate_packets() {
        let mut asm = Ak1ScanAssembler::default();
        // Empty packet must not emit anything even on wraparound.
        assert!(asm.push_packet(&make_msop(35_000, 0, 1)).is_none());
        assert!(asm.push_packet(&make_msop(100, 0, 2)).is_none());
        assert_eq!(asm.pending_points(), 0);

        // Two non-empty packets then wraparound.
        assert!(asm.push_packet(&make_msop(18_000, 400, 3)).is_none());
        assert!(asm.push_packet(&make_msop(35_500, 400, 4)).is_none());
        let scan = asm
            .push_packet(&make_msop(200, 400, 5))
            .expect("wraparound should emit scan");
        assert_eq!(scan.len(), AK1_CHANNEL_COUNT * 2);
        assert_eq!(asm.pending_points(), AK1_CHANNEL_COUNT);
    }

    #[test]
    fn stream_parser_discriminates_msop_imu_difop_and_filters_bracket() {
        let mut stream = Vec::new();
        // Leading noise.
        stream.extend_from_slice(&[0xDE, 0xAD, 0xBE, 0xEF, 0x5A, 0xFF]);

        // DIFOP (337 B, buf[5] = 0x03) with calibrated ch0 vertical angle = -12.00 deg.
        let mut difop = [0u8; AK1_DIFOP_LEN];
        difop[0..4].copy_from_slice(&AK1_MSOP_MAGIC);
        difop[5] = AK1_PKT_TYPE_DIFOP;
        difop[0x52..0x54].copy_from_slice(&1200u16.to_be_bytes());
        difop[0x82] = 0x01;
        // Put a fake magic inside DIFOP body to confirm parser drains full 337 B.
        difop[40..44].copy_from_slice(&AK1_MSOP_MAGIC);
        difop[45] = AK1_PKT_TYPE_MSOP;
        stream.extend_from_slice(&difop);

        // IMU (51 B, buf[5] = 0x02).
        let mut imu = [0u8; AK1_IMU_LEN];
        imu[0..4].copy_from_slice(&AK1_MSOP_MAGIC);
        imu[5] = AK1_PKT_TYPE_IMU;
        stream.extend_from_slice(&imu);

        // False sync magic with unknown packet type 0x99 -> must drop 1 byte and resync.
        stream.extend_from_slice(&[0x5A, 0xFF, 0x55, 0xAA, 0x00, 0x99]);

        // MSOP (104 B, buf[5] = 0x01) with ch0 = 1.0 m at 0 deg.
        let mut msop = [0u8; AK1_MSOP_LEN];
        msop[0..4].copy_from_slice(&AK1_MSOP_MAGIC);
        msop[5] = AK1_PKT_TYPE_MSOP;
        msop[0x10..0x12].copy_from_slice(&1000u16.to_be_bytes());
        msop[0x12..0x14].copy_from_slice(&200u16.to_be_bytes());
        stream.extend_from_slice(&msop);

        let mut parser = Ak1StreamParser::default();
        let mut asm = Ak1ScanAssembler::default();
        let mut got_difop = false;
        let mut got_imu = false;
        let mut got_msop = false;

        for chunk in stream.chunks(17) {
            for pkt in parser.push_packets(chunk) {
                match pkt {
                    Ak1Packet::Difop(angles) => {
                        got_difop = true;
                        assert_eq!(angles.vert_cdeg[0], -1200);
                        asm.set_angles(angles);
                    }
                    Ak1Packet::Imu(raw) => {
                        got_imu = true;
                        assert_eq!(raw[5], AK1_PKT_TYPE_IMU);
                    }
                    Ak1Packet::Msop(m) => {
                        got_msop = true;
                        assert_eq!(m.azimuth_raw, 1000);
                        assert_eq!(m.channels[0].raw_distance, 200);
                        asm.push_packet(&m);
                    }
                }
            }
        }
        assert!(got_difop && got_imu && got_msop);
        assert_eq!(parser.difop_ok, 1);
        assert_eq!(parser.imu_ok, 1);
        assert_eq!(parser.sync_drops, 1);
        assert_eq!(parser.packets_ok, 1);
        assert_eq!(asm.angles().vert_cdeg[0], -1200);
        assert_eq!(asm.pending_points(), 1);

        // Close-range return inside AK1 blind sector (15 deg, 0.15 m) is filtered; far return kept.
        let deg15 = 15.0_f32.to_radians();
        assert!(is_ak1_bracket_self_hit([0.15 * deg15.cos(), 0.15 * deg15.sin(), 0.05]));
        assert!(!is_ak1_bracket_self_hit([0.80 * deg15.cos(), 0.80 * deg15.sin(), 0.05]));
        assert!(!is_ak1_bracket_self_hit([0.15, 0.0, 0.05]));
    }
}
