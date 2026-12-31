use crate::mcu_uart::{McuFrame, ModuleId};

pub const MSG_TYPE_CHASSIS_STATE: u8 = 0xA9; // 169, MCU -> DDS
pub const MSG_TYPE_CHASSIS_CTRL_CMD: u8 = 0xAA; // 170, DDS -> MCU
pub const MSG_TYPE_WHEEL_ODOM_DATA: u8 = 0xAE; // 174, MCU -> DDS
pub const MSG_TYPE_MAINTAIN_DATA: u8 = 0xB9; // 185, MCU -> DDS

pub const CHASSIS_STATE_LEN: usize = 128;
pub const CHASSIS_CTRL_CMD_LEN: usize = 128;
pub const WHEEL_ODOM_LEN: usize = 80;
pub const MAINTAIN_DATA_LEN: usize = 24;

pub const CHASSIS_MAX_LINEAR_VEL: f64 = 3.0;
pub const CHASSIS_MAX_ANGULAR_VEL: f64 = 3.0;
pub const CHASSIS_PARAM_27_MAX: u32 = 0x168E_6A00;

/// Verified `chassis_state[0x0A]` safety interlock bitfield (`agilex_navigation` `0x50176c..0x5017b0`,
/// log string `0x864e48`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ChassisLockFlags(pub u8);

impl ChassisLockFlags {
    pub const STOP_KEY_PRESSED: u8 = 1 << 0;
    pub const STOP_KEY_PRESSING: u8 = 1 << 1;
    pub const SAFE_KEY_NOT_INSERTED: u8 = 1 << 2;
    pub const CHASSIS_LIFTED: u8 = 1 << 3;
    pub const CHASSIS_TILTED: u8 = 1 << 4;
    pub const CHASSIS_ROLLOVER: u8 = 1 << 5;
    pub const SAFE_BRACKET_UNINSTALLED: u8 = 1 << 6;
    pub const ALL_KNOWN_MASK: u8 = 0x7F;

    pub const fn any_interlock_active(self) -> bool {
        (self.0 & Self::ALL_KNOWN_MASK) != 0
    }

    pub const fn e_stop(self) -> bool {
        (self.0 & (Self::STOP_KEY_PRESSED | Self::STOP_KEY_PRESSING)) != 0
    }

    pub const fn safe_key_missing(self) -> bool {
        (self.0 & Self::SAFE_KEY_NOT_INSERTED) != 0
    }

    pub const fn lifted(self) -> bool {
        (self.0 & Self::CHASSIS_LIFTED) != 0
    }

    pub const fn tilted(self) -> bool {
        (self.0 & Self::CHASSIS_TILTED) != 0
    }

    pub const fn rollover(self) -> bool {
        (self.0 & Self::CHASSIS_ROLLOVER) != 0
    }

    pub const fn safe_bracket_uninstalled(self) -> bool {
        (self.0 & Self::SAFE_BRACKET_UNINSTALLED) != 0
    }
}

/// Verified `chassis_state[0x3A]` bumper trigger flags (`agilex_navigation` `0x492798..0x4927b0`).
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct ChassisBumperFlags(pub u8);

impl ChassisBumperFlags {
    pub const BUMPER_BIT0: u8 = 1 << 0;
    pub const BUMPER_BIT4: u8 = 1 << 4;
    pub const TRIGGER_MASK: u8 = Self::BUMPER_BIT0 | Self::BUMPER_BIT4;

    pub const fn any_triggered(self) -> bool {
        (self.0 & Self::TRIGGER_MASK) != 0
    }
}

/// 128-byte `chassis_state` (`chassis::data_t`, `msg_type = 0xA9`, MCU -> DDS).
///
/// Only fields verified in `agilex_navigation` and `embed_service` are parsed explicitly;
/// all opaque bytes (including `0x46..0x7F`, which `agilex_navigation` does not copy)
/// are preserved verbatim in `raw`.
#[derive(Debug, Clone, PartialEq)]
pub struct ChassisState {
    pub raw: [u8; CHASSIS_STATE_LEN],
    /// `0x00`: stored in `embed_service` `0x720aa8` (exact enum name unverified).
    pub ready_flag: u8,
    /// `0x01..0x08`: LE `f64` timestamp.
    pub timestamp: f64,
    /// `0x09`: passed to `embed_service` `0x417040` (checks 1/2; candidate `sys_status`).
    pub status_09: u8,
    /// `0x0A`: verified `lock_state` interlock bitfield.
    pub lock_state: ChassisLockFlags,
    /// `0x0B..0x12`: LE `f64` linear velocity (`rc_lin`, verified at `nav 0x646e8c`).
    pub rc_lin: f64,
    /// `0x13..0x1A`: LE `f64` angular velocity (`rc_ang`, verified at `nav 0x646e94`).
    pub rc_ang: f64,
    /// `0x21`: verified `blade_motor_state` (`nav 0x50173c`).
    pub blade_motor_state: u8,
    /// `0x23`: verified `cut_height` (`embed_service` `0x44d5c0`).
    pub cut_height: u8,
    /// `0x2A`: verified `battery_val` (`embed_service` `0x44d470`).
    pub battery_val: u8,
    /// `0x2B`: verified `charge_state` (`embed_service` `0x44d3e0`).
    pub charge_state: u8,
    /// `0x2D..0x2E`: sensor pair read at `nav 0x49287c` and `embed_service` `0x43bda4`.
    pub sensor_pair: [u8; 2],
    /// `0x2F..0x36`: 4x LE `u16` raw values read at `nav 0x4928d4` (exact meaning unverified).
    pub raw_sensors_2f: [u16; 4],
    /// `0x3A`: verified bumper bitfield (bits 0 and 4).
    pub bumper_flags: ChassisBumperFlags,
    /// `0x40`: verified `charge_mos_state` (`nav 0x5016d0`).
    pub charge_mos_state: u8,
    /// `0x41`: verified `side_blade_motor_state` (`nav 0x501840`).
    pub side_blade_motor_state: u8,
    /// `0x42`: verified `battery_heat_flag` (`embed_service` `0x44d514`).
    pub battery_heat_flag: u8,
    /// `0x43`: second `side_blade_motor_state` byte (`nav 0x501894`).
    pub side_blade_motor_state_2: u8,
}

impl Default for ChassisState {
    fn default() -> Self {
        Self::decode(&[0u8; CHASSIS_STATE_LEN]).expect("zero buffer is valid")
    }
}

impl ChassisState {
    pub fn decode(bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() != CHASSIS_STATE_LEN {
            return Err(format!(
                "chassis_state length mismatch: expected {}, got {}",
                CHASSIS_STATE_LEN,
                bytes.len()
            ));
        }
        let mut raw = [0u8; CHASSIS_STATE_LEN];
        raw.copy_from_slice(bytes);
        Ok(Self {
            raw,
            ready_flag: raw[0x00],
            timestamp: read_f64_le(&raw, 0x01),
            status_09: raw[0x09],
            lock_state: ChassisLockFlags(raw[0x0A]),
            rc_lin: read_f64_le(&raw, 0x0B),
            rc_ang: read_f64_le(&raw, 0x13),
            blade_motor_state: raw[0x21],
            cut_height: raw[0x23],
            battery_val: raw[0x2A],
            charge_state: raw[0x2B],
            sensor_pair: [raw[0x2D], raw[0x2E]],
            raw_sensors_2f: [
                read_u16_le(&raw, 0x2F),
                read_u16_le(&raw, 0x31),
                read_u16_le(&raw, 0x33),
                read_u16_le(&raw, 0x35),
            ],
            bumper_flags: ChassisBumperFlags(raw[0x3A]),
            charge_mos_state: raw[0x40],
            side_blade_motor_state: raw[0x41],
            battery_heat_flag: raw[0x42],
            side_blade_motor_state_2: raw[0x43],
        })
    }

    pub fn encode(&self) -> [u8; CHASSIS_STATE_LEN] {
        let mut out = self.raw;
        out[0x00] = self.ready_flag;
        write_f64_le(&mut out, 0x01, self.timestamp);
        out[0x09] = self.status_09;
        out[0x0A] = self.lock_state.0;
        write_f64_le(&mut out, 0x0B, self.rc_lin);
        write_f64_le(&mut out, 0x13, self.rc_ang);
        out[0x21] = self.blade_motor_state;
        out[0x23] = self.cut_height;
        out[0x2A] = self.battery_val;
        out[0x2B] = self.charge_state;
        out[0x2D] = self.sensor_pair[0];
        out[0x2E] = self.sensor_pair[1];
        for (i, v) in self.raw_sensors_2f.iter().copied().enumerate() {
            write_u16_le(&mut out, 0x2F + i * 2, v);
        }
        out[0x3A] = self.bumper_flags.0;
        out[0x40] = self.charge_mos_state;
        out[0x41] = self.side_blade_motor_state;
        out[0x42] = self.battery_heat_flag;
        out[0x43] = self.side_blade_motor_state_2;
        out
    }

    /// True whenever any verified lock flag (e-stop, missing safe key, lift, tilt, rollover,
    /// missing safe bracket) or bumper trigger bit is active.
    pub fn safety_interlock_active(&self) -> bool {
        self.lock_state.any_interlock_active() || self.bumper_flags.any_triggered()
    }
}

/// 128-byte `chassis_ctrl_cmd` (`chassis::data_t`, `msg_type = 0xAA`, DDS -> MCU).
///
/// Field offsets match `agilex_navigation` `0x6512e0..0x65151c`. Bytes whose MCU meaning
/// is not proven by log strings retain neutral `cmd_*` / `flag_*` names.
#[derive(Debug, Clone, PartialEq)]
pub struct ChassisCtrlCmd {
    pub raw: [u8; CHASSIS_CTRL_CMD_LEN],
    /// `0x00`: stock always sets `1`.
    pub enable: u8,
    /// `0x01..0x08`: LE `f64` steady-clock timestamp in milliseconds.
    pub timestamp_ms: f64,
    /// `0x09` (mirrored to `0x25` and `0x2C`): verified `charge_mos_cmd` (`nav 0x87e748`).
    pub charge_mos_cmd: u8,
    /// `0x0A`: verified `cutter_work_cmd` (`ActuatesDriver setCutterModuleWorkCmd`, `0` = OFF, `1` = ON).
    pub cmd_0a: u8,
    /// `0x0B` (mirrored to `0x0D` and `0x20`): `0` or `1` in stock `nav`.
    pub flag_0b: u8,
    /// `0x0C`: verified `collect_work_cmd` (`setCollectModuleWorkCmd`, `0` without sweeper).
    pub cmd_0c: u8,
    /// `0x0E`: verified `unload_work_cmd` (`setUnloadModuleWorkCmd`, `0` without sweeper).
    pub cmd_0e: u8,
    /// `0x0F`: mode byte (`0`, `1`, or `2` in stock `nav`).
    pub mode_0f: u8,
    /// `0x10..0x17`: LE `f64` linear velocity (clamped to `[-3.0, +3.0]` m/s).
    pub linear_vel: f64,
    /// `0x18..0x1F`: LE `f64` angular velocity (clamped to `[-3.0, +3.0]` rad/s).
    pub angular_vel: f64,
    /// `0x21..0x22`: LE `i16` verified `knife_height_mm` (`ActuatesDriver setCutterModuleKnifeHeight`,
    /// target cutting height in millimeters `20..=70`, or `0` when uncommanded; NEVER blade RPM!).
    pub aux_i16_21: i16,
    /// `0x23`: `(q_590 << 1) | q_4e0` 2-bit flag (semantic name unverified).
    pub flags_23: u8,
    /// `0x24`: from mutex queue `+0x430`, defaults to `1`.
    pub flag_24: u8,
    /// `0x26`: verified `side_cutter_work_cmd` (`setSideCutterModuleWorkCmd`, `0` on YUKA mini 2).
    pub cmd_26: u8,
    /// `0x27..0x2A`: LE `u32`, clamped to `[0, 0x168E6A00]`.
    pub param_27: u32,
    /// `0x2B`: boolean result of `agilex_navigation` `0x531810`.
    pub flag_2b: u8,
    /// `0x2D`: verified `edge_work_cmd` (`setEdgeModuleWorkCmd`, `0` on YUKA mini 2).
    pub cmd_2d: u8,
}

impl Default for ChassisCtrlCmd {
    fn default() -> Self {
        Self::new_drive(0.0, 0.0, 0.0)
    }
}

impl ChassisCtrlCmd {
    /// Build a stock-shaped drive command matching `agilex_navigation` defaults.
    pub fn new_drive(timestamp_ms: f64, linear_vel: f64, angular_vel: f64) -> Self {
        let mut raw = [0u8; CHASSIS_CTRL_CMD_LEN];
        raw[0x00] = 1;
        raw[0x0B] = 1;
        raw[0x0D] = 1;
        raw[0x0F] = 1;
        raw[0x20] = 1;
        raw[0x24] = 1;
        let cmd = Self {
            raw,
            enable: 1,
            timestamp_ms,
            charge_mos_cmd: 0,
            cmd_0a: 0,
            flag_0b: 1,
            cmd_0c: 0,
            cmd_0e: 0,
            mode_0f: 1,
            linear_vel: clamp_vel(linear_vel, CHASSIS_MAX_LINEAR_VEL),
            angular_vel: clamp_vel(angular_vel, CHASSIS_MAX_ANGULAR_VEL),
            aux_i16_21: 0,
            flags_23: 0,
            flag_24: 1,
            cmd_26: 0,
            param_27: 0,
            flag_2b: 0,
            cmd_2d: 0,
        };
        let encoded = cmd.encode();
        Self { raw: encoded, ..cmd }
    }

    pub fn decode(bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() != CHASSIS_CTRL_CMD_LEN {
            return Err(format!(
                "chassis_ctrl_cmd length mismatch: expected {}, got {}",
                CHASSIS_CTRL_CMD_LEN,
                bytes.len()
            ));
        }
        let mut raw = [0u8; CHASSIS_CTRL_CMD_LEN];
        raw.copy_from_slice(bytes);
        Ok(Self {
            raw,
            enable: raw[0x00],
            timestamp_ms: read_f64_le(&raw, 0x01),
            charge_mos_cmd: raw[0x09],
            cmd_0a: raw[0x0A],
            flag_0b: raw[0x0B],
            cmd_0c: raw[0x0C],
            cmd_0e: raw[0x0E],
            mode_0f: raw[0x0F],
            linear_vel: read_f64_le(&raw, 0x10),
            angular_vel: read_f64_le(&raw, 0x18),
            aux_i16_21: read_i16_le(&raw, 0x21),
            flags_23: raw[0x23],
            flag_24: raw[0x24],
            cmd_26: raw[0x26],
            param_27: read_u32_le(&raw, 0x27),
            flag_2b: raw[0x2B],
            cmd_2d: raw[0x2D],
        })
    }

    /// Encode into 128 wire bytes, mirroring `charge_mos_cmd` (`0x09 -> 0x25, 0x2C`)
    /// and `flag_0b` (`0x0B -> 0x0D, 0x20`) just like `agilex_navigation` `0x651414..0x651518`.
    pub fn encode(&self) -> [u8; CHASSIS_CTRL_CMD_LEN] {
        let mut out = self.raw;
        out[0x00] = self.enable;
        write_f64_le(&mut out, 0x01, self.timestamp_ms);
        out[0x09] = self.charge_mos_cmd;
        out[0x0A] = self.cmd_0a;
        out[0x0B] = self.flag_0b;
        out[0x0C] = self.cmd_0c;
        out[0x0D] = self.flag_0b;
        out[0x0E] = self.cmd_0e;
        out[0x0F] = self.mode_0f;
        write_f64_le(&mut out, 0x10, clamp_vel(self.linear_vel, CHASSIS_MAX_LINEAR_VEL));
        write_f64_le(
            &mut out,
            0x18,
            clamp_vel(self.angular_vel, CHASSIS_MAX_ANGULAR_VEL),
        );
        out[0x20] = self.flag_0b;
        write_i16_le(&mut out, 0x21, self.aux_i16_21);
        out[0x23] = self.flags_23;
        out[0x24] = self.flag_24;
        out[0x25] = self.charge_mos_cmd;
        out[0x26] = self.cmd_26;
        write_u32_le(&mut out, 0x27, self.param_27.min(CHASSIS_PARAM_27_MAX));
        out[0x2B] = self.flag_2b;
        out[0x2C] = self.charge_mos_cmd;
        out[0x2D] = self.cmd_2d;
        out
    }

    /// Set verified main cutter enable (`0x0A`), cutting height in mm (`0x21..0x22`),
    /// and charging MOS state (`0x09`), keeping `self.raw` synchronized.
    pub fn with_cutter(mut self, blades_on: bool, knife_height_mm: u8, docked_charging: bool) -> Self {
        self.cmd_0a = u8::from(blades_on);
        self.aux_i16_21 = knife_height_mm.clamp(20, 70) as i16;
        self.charge_mos_cmd = u8::from(docked_charging);
        self.raw = self.encode();
        self
    }

    pub fn cutter_work_cmd(&self) -> u8 {
        self.cmd_0a
    }

    pub fn knife_height_mm(&self) -> i16 {
        self.aux_i16_21
    }

    /// Enforce safety interlocks against `state`: whenever any lock flag (e-stop, safe key
    /// removed, lift, tilt, rollover, safe bracket removed) or bumper trigger bit is active,
    /// zeroes `linear_vel`, `angular_vel`, `aux_i16_21` (`knife_height_mm`), and all
    /// actuator command bytes (`cmd_0a`, `cmd_0c`, `cmd_0e`, `flags_23`, `cmd_26`, `cmd_2d`).
    pub fn with_safety_interlock(&self, state: &ChassisState) -> Self {
        let mut out = self.clone();
        out.linear_vel = clamp_vel(out.linear_vel, CHASSIS_MAX_LINEAR_VEL);
        out.angular_vel = clamp_vel(out.angular_vel, CHASSIS_MAX_ANGULAR_VEL);
        if state.safety_interlock_active() {
            out.linear_vel = 0.0;
            out.angular_vel = 0.0;
            out.aux_i16_21 = 0;
            out.cmd_0a = 0;
            out.cmd_0c = 0;
            out.cmd_0e = 0;
            out.flags_23 = 0;
            out.cmd_26 = 0;
            out.cmd_2d = 0;
        }
        out.raw = out.encode();
        out
    }
}

/// 80-byte `wheel_odom_data` (`sensor::wheel_odom_data_t`, `msg_type = 0xAE`).
/// Inner field layout verified in stock `SocRunSlam::WheelOdomCallback` (`0x1e850`),
/// `DeadReckoning::WheelOdomCallback` (`0x1a7770`), and `lidar` (`0x40c0f0`):
/// - `0x00` (`field_00`): `timestamp_s` (`f64`)
/// - `0x08` (`field_08`): `seq` (`u64`)
/// - `0x10` (`values[0]`): `linear_vel_mps` (body FLU `+X` velocity in m/s)
/// - `0x18` (`values[1]`): `angular_vel_radps` (body FLU `+Z` yaw rate in rad/s)
/// - `0x20..0x38` (`values[2..5]`): integrated odom position `(x, y, z)`
/// - `0x38..0x50` (`values[5..8]`): attitude fields
#[derive(Debug, Clone, PartialEq)]
pub struct WheelOdomSample {
    pub field_00: f64,
    pub field_08: u64,
    pub values: [f64; 8],
}

impl WheelOdomSample {
    pub fn timestamp_s(&self) -> f64 {
        self.field_00
    }

    pub fn seq(&self) -> u64 {
        self.field_08
    }

    pub fn linear_vel_mps(&self) -> f64 {
        self.values[0]
    }

    pub fn angular_vel_radps(&self) -> f64 {
        self.values[1]
    }

    pub fn odom_xyz(&self) -> [f64; 3] {
        [self.values[2], self.values[3], self.values[4]]
    }

    pub fn decode(bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() != WHEEL_ODOM_LEN {
            return Err(format!(
                "wheel_odom_data length mismatch: expected {}, got {}",
                WHEEL_ODOM_LEN,
                bytes.len()
            ));
        }
        let mut values = [0.0f64; 8];
        for (i, slot) in values.iter_mut().enumerate() {
            *slot = read_f64_le(bytes, 0x10 + i * 8);
        }
        Ok(Self {
            field_00: read_f64_le(bytes, 0x00),
            field_08: read_u64_le(bytes, 0x08),
            values,
        })
    }

    pub fn encode(&self) -> [u8; WHEEL_ODOM_LEN] {
        let mut out = [0u8; WHEEL_ODOM_LEN];
        write_f64_le(&mut out, 0x00, self.field_00);
        write_u64_le(&mut out, 0x08, self.field_08);
        for (i, &v) in self.values.iter().enumerate() {
            write_f64_le(&mut out, 0x10 + i * 8, v);
        }
        out
    }
}

/// 24-byte `maintain_data` (`maintain_data_t`, `msg_type = 0xB9`).
/// Verified from CycloneDDS descriptor and `embed_service` `0x44a668..0x44a70c` (`0x62c710`).
#[derive(Debug, Clone, PartialEq)]
pub struct MaintainData {
    pub mileage_m: f64,
    pub mowing_time_sec: u32,
    pub bat_cycles: u16,
    pub bat2_cycles: u16,
    pub reserved_10: u32,
    pub reserved_14: u32,
}

impl MaintainData {
    pub fn mowing_time_hours(&self) -> f64 {
        (self.mowing_time_sec as f64) / 3600.0
    }

    pub fn decode(bytes: &[u8]) -> Result<Self, String> {
        if bytes.len() != MAINTAIN_DATA_LEN {
            return Err(format!(
                "maintain_data length mismatch: expected {}, got {}",
                MAINTAIN_DATA_LEN,
                bytes.len()
            ));
        }
        Ok(Self {
            mileage_m: read_f64_le(bytes, 0x00),
            mowing_time_sec: read_u32_le(bytes, 0x08),
            bat_cycles: read_u16_le(bytes, 0x0C),
            bat2_cycles: read_u16_le(bytes, 0x0E),
            reserved_10: read_u32_le(bytes, 0x10),
            reserved_14: read_u32_le(bytes, 0x14),
        })
    }

    pub fn encode(&self) -> [u8; MAINTAIN_DATA_LEN] {
        let mut out = [0u8; MAINTAIN_DATA_LEN];
        write_f64_le(&mut out, 0x00, self.mileage_m);
        write_u32_le(&mut out, 0x08, self.mowing_time_sec);
        write_u16_le(&mut out, 0x0C, self.bat_cycles);
        write_u16_le(&mut out, 0x0E, self.bat2_cycles);
        write_u32_le(&mut out, 0x10, self.reserved_10);
        write_u32_le(&mut out, 0x14, self.reserved_14);
        out
    }
}

/// Decoded payload of a chassis/telemetry MCU UART frame.
#[derive(Debug, Clone, PartialEq)]
pub enum ChassisMessage {
    State(ChassisState),
    CtrlCmd(ChassisCtrlCmd),
    WheelOdom(WheelOdomSample),
    Maintain(MaintainData),
}

/// Wrap a raw chassis/telemetry payload into a CRC-16/MODBUS `McuFrame` wire packet
/// matching `libagl_capi.so::msg_frame_encap` (`wire[2] = src`, `wire[3] = dst`, `wire[4] = msg_type`, `wire[5] = sub_cmd`).
pub fn encode_mcu_frame(
    src: ModuleId,
    dst: ModuleId,
    msg_type: u8,
    sub_cmd: u8,
    seq: u16,
    payload: &[u8],
) -> Result<Vec<u8>, String> {
    let frame = McuFrame {
        src: src as u8,
        dst: dst as u8,
        msg_type,
        sub_cmd,
        seq,
        payload: payload.to_vec(),
    };
    frame.encode()
}

/// Decode and CRC-verify an `McuFrame` wire packet, then parse recognized chassis message types.
pub fn decode_mcu_frame(raw: &[u8]) -> Result<(McuFrame, Option<ChassisMessage>), String> {
    let frame = McuFrame::decode(raw)?;
    let msg = match frame.msg_type {
        MSG_TYPE_CHASSIS_STATE => Some(ChassisMessage::State(ChassisState::decode(&frame.payload)?)),
        MSG_TYPE_CHASSIS_CTRL_CMD => {
            Some(ChassisMessage::CtrlCmd(ChassisCtrlCmd::decode(&frame.payload)?))
        }
        MSG_TYPE_WHEEL_ODOM_DATA => {
            Some(ChassisMessage::WheelOdom(WheelOdomSample::decode(&frame.payload)?))
        }
        MSG_TYPE_MAINTAIN_DATA => {
            Some(ChassisMessage::Maintain(MaintainData::decode(&frame.payload)?))
        }
        _ => None,
    };
    Ok((frame, msg))
}

fn clamp_vel(v: f64, limit: f64) -> f64 {
    if v.is_finite() {
        v.clamp(-limit, limit)
    } else {
        0.0
    }
}

fn read_u16_le(buf: &[u8], off: usize) -> u16 {
    u16::from_le_bytes([buf[off], buf[off + 1]])
}

fn write_u16_le(buf: &mut [u8], off: usize, v: u16) {
    buf[off..off + 2].copy_from_slice(&v.to_le_bytes());
}

fn read_i16_le(buf: &[u8], off: usize) -> i16 {
    i16::from_le_bytes([buf[off], buf[off + 1]])
}

fn write_i16_le(buf: &mut [u8], off: usize, v: i16) {
    buf[off..off + 2].copy_from_slice(&v.to_le_bytes());
}

fn read_u32_le(buf: &[u8], off: usize) -> u32 {
    u32::from_le_bytes(buf[off..off + 4].try_into().unwrap())
}

fn write_u32_le(buf: &mut [u8], off: usize, v: u32) {
    buf[off..off + 4].copy_from_slice(&v.to_le_bytes());
}

fn read_u64_le(buf: &[u8], off: usize) -> u64 {
    u64::from_le_bytes(buf[off..off + 8].try_into().unwrap())
}

fn write_u64_le(buf: &mut [u8], off: usize, v: u64) {
    buf[off..off + 8].copy_from_slice(&v.to_le_bytes());
}

fn read_f64_le(buf: &[u8], off: usize) -> f64 {
    f64::from_le_bytes(buf[off..off + 8].try_into().unwrap())
}

fn write_f64_le(buf: &mut [u8], off: usize, v: f64) {
    buf[off..off + 8].copy_from_slice(&v.to_le_bytes());
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn chassis_state_roundtrip_and_raw_preservation() {
        let mut raw = [0u8; CHASSIS_STATE_LEN];
        raw[0x00] = 1;
        write_f64_le(&mut raw, 0x01, 1234.5);
        raw[0x09] = 2;
        raw[0x0A] = ChassisLockFlags::CHASSIS_LIFTED | ChassisLockFlags::STOP_KEY_PRESSED;
        write_f64_le(&mut raw, 0x0B, 0.45);
        write_f64_le(&mut raw, 0x13, -0.25);
        raw[0x1D] = 0xAB; // opaque byte preserved
        raw[0x21] = 1;
        raw[0x23] = 55;
        raw[0x2A] = 87;
        raw[0x2B] = 1;
        raw[0x2D] = 3;
        raw[0x2E] = 4;
        write_u16_le(&mut raw, 0x2F, 1111);
        write_u16_le(&mut raw, 0x35, 4444);
        raw[0x3A] = ChassisBumperFlags::BUMPER_BIT4;
        raw[0x40] = 1;
        raw[0x41] = 2;
        raw[0x42] = 1;
        raw[0x43] = 3;
        raw[0x7F] = 0xEE; // opaque tail preserved

        let st = ChassisState::decode(&raw).expect("decode chassis_state");
        assert_eq!(st.ready_flag, 1);
        assert_eq!(st.timestamp, 1234.5);
        assert_eq!(st.status_09, 2);
        assert!(st.lock_state.lifted());
        assert!(st.lock_state.e_stop());
        assert!(st.bumper_flags.any_triggered());
        assert!(st.safety_interlock_active());
        assert!((st.rc_lin - 0.45).abs() < 1e-12);
        assert!((st.rc_ang - (-0.25)).abs() < 1e-12);
        assert_eq!(st.blade_motor_state, 1);
        assert_eq!(st.cut_height, 55);
        assert_eq!(st.battery_val, 87);
        assert_eq!(st.charge_state, 1);
        assert_eq!(st.sensor_pair, [3, 4]);
        assert_eq!(st.raw_sensors_2f, [1111, 0, 0, 4444]);
        assert_eq!(st.charge_mos_state, 1);
        assert_eq!(st.side_blade_motor_state, 2);
        assert_eq!(st.battery_heat_flag, 1);
        assert_eq!(st.side_blade_motor_state_2, 3);
        assert_eq!(st.encode(), raw);
    }

    #[test]
    fn chassis_ctrl_cmd_roundtrip_and_safety_interlock() {
        let mut cmd = ChassisCtrlCmd::new_drive(999.0, 5.0, -4.0);
        cmd.charge_mos_cmd = 1;
        cmd.aux_i16_21 = 3000;
        cmd.cmd_0a = 1;
        cmd.cmd_0c = 1;
        cmd.cmd_0e = 1;
        cmd.flags_23 = 0x03;
        cmd.cmd_26 = 2;
        cmd.cmd_2d = 1;
        cmd.param_27 = 0xFFFF_FFFF;

        let encoded = cmd.encode();
        assert_eq!(encoded[0x00], 1);
        assert_eq!(encoded[0x09], 1);
        assert_eq!(encoded[0x25], 1);
        assert_eq!(encoded[0x2C], 1);
        assert_eq!(encoded[0x0B], 1);
        assert_eq!(encoded[0x0D], 1);
        assert_eq!(encoded[0x20], 1);
        assert_eq!(read_f64_le(&encoded, 0x10), 3.0);
        assert_eq!(read_f64_le(&encoded, 0x18), -3.0);
        assert_eq!(read_u32_le(&encoded, 0x27), CHASSIS_PARAM_27_MAX);

        let decoded = ChassisCtrlCmd::decode(&encoded).expect("decode ctrl cmd");
        assert_eq!(decoded.encode(), encoded);

        // Clear state preserves clamped motion and actuator commands.
        let safe_state = ChassisState::default();
        let pass = decoded.with_safety_interlock(&safe_state);
        assert_eq!(pass.linear_vel, 3.0);
        assert_eq!(pass.angular_vel, -3.0);
        assert_eq!(pass.aux_i16_21, 3000);

        // Each hazard independently forces motion and cutter candidates to zero.
        let hazards = [
            (ChassisLockFlags::STOP_KEY_PRESSED, 0),
            (ChassisLockFlags::STOP_KEY_PRESSING, 0),
            (ChassisLockFlags::SAFE_KEY_NOT_INSERTED, 0),
            (ChassisLockFlags::CHASSIS_LIFTED, 0),
            (ChassisLockFlags::CHASSIS_TILTED, 0),
            (ChassisLockFlags::CHASSIS_ROLLOVER, 0),
            (ChassisLockFlags::SAFE_BRACKET_UNINSTALLED, 0),
            (0, ChassisBumperFlags::BUMPER_BIT0),
            (0, ChassisBumperFlags::BUMPER_BIT4),
        ];
        for (lock_bits, bumper_bits) in hazards {
            let mut st = ChassisState::default();
            st.lock_state = ChassisLockFlags(lock_bits);
            st.bumper_flags = ChassisBumperFlags(bumper_bits);
            let stopped = decoded.with_safety_interlock(&st);
            assert_eq!(stopped.linear_vel, 0.0);
            assert_eq!(stopped.angular_vel, 0.0);
            assert_eq!(stopped.aux_i16_21, 0);
            assert_eq!(stopped.cmd_0a, 0);
            assert_eq!(stopped.cmd_0c, 0);
            assert_eq!(stopped.cmd_0e, 0);
            assert_eq!(stopped.flags_23, 0);
            assert_eq!(stopped.cmd_26, 0);
            assert_eq!(stopped.cmd_2d, 0);
            assert_eq!(stopped.charge_mos_cmd, 1);
            assert_eq!(stopped.enable, 1);
        }

        // Non-finite velocities are sanitized to 0.0 even when unlocked.
        let mut nan_cmd = cmd.clone();
        nan_cmd.linear_vel = f64::NAN;
        nan_cmd.angular_vel = f64::INFINITY;
        let sanitized = nan_cmd.with_safety_interlock(&safe_state);
        assert_eq!(sanitized.linear_vel, 0.0);
        assert_eq!(sanitized.angular_vel, 0.0);
    }

    #[test]
    fn wheel_odom_and_maintain_data_roundtrip() {
        let odom = WheelOdomSample {
            field_00: 42.25,
            field_08: 987_654_321,
            values: [1.0, -2.0, 3.5, 4.0, -5.0, 6.0, 7.0, 8.0],
        };
        let odom_bytes = odom.encode();
        assert_eq!(WheelOdomSample::decode(&odom_bytes).unwrap(), odom);

        let maint = MaintainData {
            mileage_m: 1234.75,
            mowing_time_sec: 7200,
            bat_cycles: 14,
            bat2_cycles: 9,
            reserved_10: 11,
            reserved_14: 22,
        };
        assert!((maint.mowing_time_hours() - 2.0).abs() < 1e-12);
        let maint_bytes = maint.encode();
        assert_eq!(MaintainData::decode(&maint_bytes).unwrap(), maint);
    }

    #[test]
    fn chassis_ctrl_cmd_with_cutter_uses_height_mm() {
        let cmd = ChassisCtrlCmd::new_drive(12.0, 0.35, -0.1).with_cutter(true, 95, false);
        assert_eq!(cmd.cutter_work_cmd(), 1);
        assert_eq!(cmd.knife_height_mm(), 70);
        assert_eq!(cmd.raw[0x0A], 1);
        assert_eq!(read_i16_le(&cmd.raw, 0x21), 70);
        assert_eq!(cmd.charge_mos_cmd, 0);

        let docked = ChassisCtrlCmd::new_drive(12.0, 0.0, 0.0).with_cutter(false, 10, true);
        assert_eq!(docked.cutter_work_cmd(), 0);
        assert_eq!(docked.knife_height_mm(), 20);
        assert_eq!(docked.charge_mos_cmd, 1);
    }

    #[test]
    fn mcu_frame_crc_integration() {
        let cmd = ChassisCtrlCmd::new_drive(500.0, 0.5, -0.2);
        let payload = cmd.encode();
        let wire = encode_mcu_frame(
            ModuleId::SocProxyData,
            ModuleId::McMcu,
            MSG_TYPE_CHASSIS_CTRL_CMD,
            0,
            7,
            &payload,
        )
        .expect("encode frame");
        assert_eq!(wire.len(), CHASSIS_CTRL_CMD_LEN + 12);
        let (frame, parsed) = decode_mcu_frame(&wire).expect("decode frame");
        assert_eq!(frame.src, ModuleId::SocProxyData as u8);
        assert_eq!(frame.dst, ModuleId::McMcu as u8);
        assert_eq!(frame.msg_type, MSG_TYPE_CHASSIS_CTRL_CMD);
        assert_eq!(frame.sub_cmd, 0);
        assert_eq!(frame.seq, 7);
        assert_eq!(parsed, Some(ChassisMessage::CtrlCmd(cmd)));

        let mut corrupt = wire.clone();
        corrupt[15] ^= 0x01;
        assert!(decode_mcu_frame(&corrupt).is_err());
    }
}
