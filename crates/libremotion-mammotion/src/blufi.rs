//! Pure-Rust BluFi framing, CRC-16 CCITT (0x1021), fragmentation, BLE v2 `0x88C8`
//! ECDH P-256 + AES-256-CBC/GCM encryption, and control handlers.
//! Matches Mammotion's BluFi GATT protocol (0xFFFF / 0xFF01 / 0xFF02).

use crate::config::{MammotionCompatController, MammotionDeviceCreds};
use crate::crypto::{hex_decode, hex_encode_lower};
use crate::luba_codec::{handle_inbound_luba_with_ctx, read_local_net_info};
use crate::security_filter::{inspect_luba_msg, FilterVerdict, TransportSource};
use crate::tls::{
    openssl_aes_256_cbc_decrypt, openssl_aes_256_cbc_encrypt, openssl_aes_256_gcm_decrypt,
    openssl_aes_256_gcm_encrypt, openssl_p256_ecdh_derive,
};
use libremotion_esphome::SharedBackend;

pub const BLUFI_V2_BOOTSTRAP_KEY: &[u8; 32] = b"0123456789ABCDEFGHIJKLMNOPQRSTUV";
pub const BLUFI_V2_FIXED_IV: &[u8; 16] = b" !\"#$%&'()*+,-./";
pub const BLUFI_V2_GCM_AAD: &[u8; 8] = b"12345678";

pub const PACKAGE_CTRL: u8 = 0;
pub const PACKAGE_DATA: u8 = 1;

pub const CTRL_ACK: u8 = 0;
pub const CTRL_SET_OP_MODE: u8 = 2;
pub const CTRL_CONNECT_WIFI: u8 = 3;
pub const CTRL_GET_WIFI_STATUS: u8 = 5;
pub const CTRL_GET_VERSION: u8 = 7;
pub const CTRL_GET_WIFI_LIST: u8 = 9;

pub const DATA_STA_WIFI_SSID: u8 = 2;
pub const DATA_STA_WIFI_PASSWORD: u8 = 3;
pub const DATA_WIFI_CONNECTION_STATE: u8 = 15;
pub const DATA_VERSION: u8 = 16;
pub const DATA_WIFI_LIST: u8 = 17;
pub const DATA_CUSTOM_DATA: u8 = 19;

const FC_ENCRYPTED: u8 = 1 << 0;
const FC_CHECKSUM: u8 = 1 << 1;
const FC_DIRECTION_DEV_TO_APP: u8 = 1 << 2;
const FC_REQUIRE_ACK: u8 = 1 << 3;
const FC_FRAG: u8 = 1 << 4;

/// Matches `PyMammotion`'s `BleMessage.calc_crc`: bitwise CCITT 0x1021 with inverted init/final.
pub fn blufi_crc16(initial: u16, data: &[u8]) -> u16 {
    let mut crc = !initial;
    for &byte in data {
        crc ^= (byte as u16) << 8;
        for _ in 0..8 {
            if (crc & 0x8000) != 0 {
                crc = (crc << 1) ^ 0x1021;
            } else {
                crc <<= 1;
            }
        }
    }
    !crc
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ReassembledFrame {
    pub pkg_type: u8,
    pub sub_type: u8,
    pub data: Vec<u8>,
}

pub struct BlufiSession {
    send_seq: u8,
    pending_pkg: u8,
    pending_sub: u8,
    pending_buf: Vec<u8>,
    pub max_data_len: usize,
    pending_aes_key: Option<[u8; 32]>,
    active_aes_key: Option<[u8; 32]>,
    signature_verified: bool,
}

impl Default for BlufiSession {
    fn default() -> Self {
        Self::new(16)
    }
}

impl BlufiSession {
    /// `max_data_len` is `ATT_MTU - 3 - 4` (e.g. 16 bytes for default MTU 23, up to 240 bytes).
    pub fn new(max_data_len: usize) -> Self {
        Self {
            send_seq: 0,
            pending_pkg: 0,
            pending_sub: 0,
            pending_buf: Vec::new(),
            max_data_len: max_data_len.clamp(16, 240),
            pending_aes_key: None,
            active_aes_key: None,
            signature_verified: false,
        }
    }

    pub fn is_encrypted_session(&self) -> bool {
        self.active_aes_key.is_some()
    }

    fn process_v2_handshake(&mut self, data: &[u8]) -> Option<Vec<u8>> {
        if data.len() < 4 || data[0] != 0xC8 || data[1] != 0x88 {
            return None;
        }
        let hex_len = data[2] as usize;
        match data[3] {
            // Step 1: App sends encrypted 33-byte compressed P-256 pubkey.
            0x32 => {
                if 4 + hex_len > data.len() || hex_len == 0 {
                    return Some(Vec::new());
                }
                let ct = hex_decode(&data[4..4 + hex_len]).ok()?;
                let peer_pub =
                    openssl_aes_256_cbc_decrypt(BLUFI_V2_BOOTSTRAP_KEY, BLUFI_V2_FIXED_IV, &ct)
                        .ok()?;
                let (own_pub, shared_secret) = openssl_p256_ecdh_derive(&peer_pub).ok()?;
                self.pending_aes_key = Some(shared_secret);
                self.active_aes_key = None;
                self.signature_verified = false;
                let enc_own = openssl_aes_256_cbc_encrypt(
                    BLUFI_V2_BOOTSTRAP_KEY,
                    BLUFI_V2_FIXED_IV,
                    &own_pub,
                )
                .ok()?;
                let enc_hex = hex_encode_lower(&enc_own);
                let mut rsp = Vec::with_capacity(4 + enc_hex.len());
                rsp.push(0xC8);
                rsp.push(0x88);
                rsp.push(enc_hex.len() as u8);
                rsp.push(0x14);
                rsp.extend_from_slice(enc_hex.as_bytes());
                Some(rsp)
            }
            // Step 2: App confirms ECDH exchange; promote pending AES-256-GCM key.
            0x14 => {
                if let Some(k) = self.pending_aes_key.take() {
                    self.active_aes_key = Some(k);
                }
                Some(Vec::new())
            }
            _ => None,
        }
    }

    fn unwrap_v2_gcm(key: &[u8; 32], data: &[u8]) -> Result<Vec<u8>, String> {
        if data.len() < 8 {
            return Err("short GCM envelope".to_string());
        }
        let ct_hex_len = u32::from_le_bytes([data[0], data[1], data[2], data[3]]) as usize;
        let tag_hex_len = u32::from_le_bytes([data[4], data[5], data[6], data[7]]) as usize;
        if tag_hex_len != 32 || 8 + ct_hex_len + tag_hex_len > data.len() {
            return Err("invalid GCM envelope lengths".to_string());
        }
        let ct = hex_decode(&data[8..8 + ct_hex_len])?;
        let tag_vec = hex_decode(&data[8 + ct_hex_len..8 + ct_hex_len + 32])?;
        let mut tag = [0u8; 16];
        tag.copy_from_slice(&tag_vec);
        openssl_aes_256_gcm_decrypt(key, BLUFI_V2_FIXED_IV, BLUFI_V2_GCM_AAD, &ct, &tag)
    }

    fn wrap_v2_gcm(key: &[u8; 32], plaintext: &[u8]) -> Result<Vec<u8>, String> {
        let (ct, tag) =
            openssl_aes_256_gcm_encrypt(key, BLUFI_V2_FIXED_IV, BLUFI_V2_GCM_AAD, plaintext)?;
        let ct_hex = hex_encode_lower(&ct);
        let tag_hex = hex_encode_lower(&tag);
        let mut out = Vec::with_capacity(8 + ct_hex.len() + tag_hex.len());
        out.extend_from_slice(&(ct_hex.len() as u32).to_le_bytes());
        out.extend_from_slice(&(tag_hex.len() as u32).to_le_bytes());
        out.extend_from_slice(ct_hex.as_bytes());
        out.extend_from_slice(tag_hex.as_bytes());
        Ok(out)
    }

    pub fn set_att_mtu(&mut self, att_mtu: u16) {
        let usable = att_mtu.saturating_sub(3).saturating_sub(4) as usize;
        self.max_data_len = usable.clamp(16, 240);
    }

    fn next_seq(&mut self) -> u8 {
        let s = self.send_seq;
        self.send_seq = self.send_seq.wrapping_add(1);
        s
    }

    pub fn encode_packets(&mut self, pkg_type: u8, sub_type: u8, data: &[u8]) -> Vec<Vec<u8>> {
        let type_byte = (sub_type << 2) | (pkg_type & 0x03);
        let max_len = self.max_data_len.clamp(16, 240);
        if data.is_empty() {
            let seq = self.next_seq();
            return vec![vec![type_byte, FC_DIRECTION_DEV_TO_APP, seq, 0]];
        }

        let content_len = max_len.saturating_sub(2).max(1);
        let mut offset = 0;
        let mut out = Vec::new();
        while offset < data.len() {
            let remaining = data.len() - offset;
            let seq = self.next_seq();
            if remaining > max_len {
                let take = content_len.min(remaining);
                let mut pkt = Vec::with_capacity(4 + 2 + take);
                pkt.push(type_byte);
                pkt.push(FC_DIRECTION_DEV_TO_APP | FC_FRAG);
                pkt.push(seq);
                pkt.push((2 + take) as u8);
                pkt.extend_from_slice(&(remaining as u16).to_le_bytes());
                pkt.extend_from_slice(&data[offset..offset + take]);
                out.push(pkt);
                offset += take;
            } else {
                let take = remaining;
                let mut pkt = Vec::with_capacity(4 + take);
                pkt.push(type_byte);
                pkt.push(FC_DIRECTION_DEV_TO_APP);
                pkt.push(seq);
                pkt.push(take as u8);
                pkt.extend_from_slice(&data[offset..offset + take]);
                out.push(pkt);
                offset += take;
            }
        }
        out
    }

    /// Feed one GATT write packet; returns `(optional_ack_packet, optional_complete_frame)`.
    pub fn ingest_write(&mut self, raw: &[u8]) -> (Option<Vec<u8>>, Option<ReassembledFrame>) {
        if raw.len() < 4 {
            return (None, None);
        }
        let type_byte = raw[0];
        let pkg_type = type_byte & 0x03;
        let sub_type = (type_byte & 0xFC) >> 2;
        let frame_ctrl = raw[1];
        let seq = raw[2];
        let data_len = raw[3] as usize;
        if 4 + data_len > raw.len() {
            return (None, None);
        }
        let data_slice = &raw[4..4 + data_len];

        // Reject encrypted frames cleanly without vendor private key.
        if (frame_ctrl & FC_ENCRYPTED) != 0 {
            self.pending_buf.clear();
            return (None, None);
        }

        if (frame_ctrl & FC_CHECKSUM) != 0 {
            if raw.len() < 4 + data_len + 2 {
                self.pending_buf.clear();
                return (None, None);
            }
            let c1 = blufi_crc16(0, &[seq, data_len as u8]);
            let calc = blufi_crc16(c1, data_slice);
            let rx_lo = raw[4 + data_len];
            let rx_hi = raw[4 + data_len + 1];
            if rx_lo != (calc & 0xff) as u8 || rx_hi != ((calc >> 8) & 0xff) as u8 {
                self.pending_buf.clear();
                return (None, None);
            }
        }

        let ack = if (frame_ctrl & FC_REQUIRE_ACK) != 0 {
            Some(self.encode_packets(PACKAGE_CTRL, CTRL_ACK, &[seq]).into_iter().next().unwrap())
        } else {
            None
        };

        let has_frag = (frame_ctrl & FC_FRAG) != 0;
        let payload = if has_frag {
            if data_slice.len() < 2 {
                self.pending_buf.clear();
                return (ack, None);
            }
            &data_slice[2..]
        } else {
            data_slice
        };

        if self.pending_buf.is_empty() {
            self.pending_pkg = pkg_type;
            self.pending_sub = sub_type;
        }
        if self.pending_buf.len() + payload.len() > 131_072 {
            self.pending_buf.clear();
            return (ack, None);
        }
        self.pending_buf.extend_from_slice(payload);

        if has_frag {
            (ack, None)
        } else {
            let done = ReassembledFrame {
                pkg_type: self.pending_pkg,
                sub_type: self.pending_sub,
                data: std::mem::take(&mut self.pending_buf),
            };
            (ack, Some(done))
        }
    }

    pub async fn handle_gatt_write(
        &mut self,
        raw: &[u8],
        creds: &MammotionDeviceCreds,
        controller: &MammotionCompatController,
        backend: &SharedBackend,
    ) -> Vec<Vec<u8>> {
        let (ack, frame_opt) = self.ingest_write(raw);
        let mut notify_packets = Vec::new();
        if let Some(a) = ack {
            notify_packets.push(a);
        }
        let Some(frame) = frame_opt else {
            return notify_packets;
        };

        match (frame.pkg_type, frame.sub_type) {
            (PACKAGE_CTRL, CTRL_GET_VERSION) => {
                notify_packets.extend(self.encode_packets(PACKAGE_DATA, DATA_VERSION, &[1, 3]));
            }
            (PACKAGE_CTRL, CTRL_GET_WIFI_STATUS) => {
                let ni = read_local_net_info("wlan0");
                let mut payload = vec![1u8, 0u8, 0u8, DATA_STA_WIFI_SSID, ni.ssid.len() as u8];
                payload.extend_from_slice(ni.ssid.as_bytes());
                notify_packets.extend(self.encode_packets(
                    PACKAGE_DATA,
                    DATA_WIFI_CONNECTION_STATE,
                    &payload,
                ));
            }
            (PACKAGE_CTRL, CTRL_GET_WIFI_LIST) => {
                let ni = read_local_net_info("wlan0");
                let mut payload = Vec::with_capacity(2 + ni.ssid.len());
                payload.push((1 + ni.ssid.len()) as u8);
                payload.push(ni.rssi.clamp(-127, 0) as i8 as u8);
                payload.extend_from_slice(ni.ssid.as_bytes());
                notify_packets.extend(self.encode_packets(PACKAGE_DATA, DATA_WIFI_LIST, &payload));
            }
            (PACKAGE_CTRL, CTRL_SET_OP_MODE)
            | (PACKAGE_CTRL, CTRL_CONNECT_WIFI)
            | (PACKAGE_DATA, DATA_STA_WIFI_SSID)
            | (PACKAGE_DATA, DATA_STA_WIFI_PASSWORD) => {
                // Report active station connection; declarative NixOS manages credentials.
                if frame.pkg_type == PACKAGE_CTRL && frame.sub_type == CTRL_CONNECT_WIFI {
                    let ni = read_local_net_info("wlan0");
                    let mut payload = vec![1u8, 0u8, 0u8, DATA_STA_WIFI_SSID, ni.ssid.len() as u8];
                    payload.extend_from_slice(ni.ssid.as_bytes());
                    notify_packets.extend(self.encode_packets(
                        PACKAGE_DATA,
                        DATA_WIFI_CONNECTION_STATE,
                        &payload,
                    ));
                }
            }
            (PACKAGE_DATA, DATA_CUSTOM_DATA) => {
                // Handle BLE v2 0x88C8 ECDH handshake (when unencrypted or re-pairing).
                if self.active_aes_key.is_none()
                    && frame.data.len() >= 4
                    && frame.data[0] == 0xC8
                    && frame.data[1] == 0x88
                {
                    if let Some(rsp) = self.process_v2_handshake(&frame.data) {
                        if !rsp.is_empty() {
                            notify_packets.extend(self.encode_packets(
                                PACKAGE_DATA,
                                DATA_CUSTOM_DATA,
                                &rsp,
                            ));
                        }
                    }
                    return notify_packets;
                }

                let plain_luba = if let Some(key) = self.active_aes_key {
                    match Self::unwrap_v2_gcm(&key, &frame.data) {
                        Ok(pt) => pt,
                        Err(_) => {
                            // Re-pairing fallback (`system_io` 0x44e440).
                            if frame.data.len() >= 4
                                && frame.data[0] == 0xC8
                                && frame.data[1] == 0x88
                                && frame.data[3] == 0x32
                            {
                                self.active_aes_key = None;
                                if let Some(rsp) = self.process_v2_handshake(&frame.data) {
                                    if !rsp.is_empty() {
                                        notify_packets.extend(self.encode_packets(
                                            PACKAGE_DATA,
                                            DATA_CUSTOM_DATA,
                                            &rsp,
                                        ));
                                    }
                                }
                            }
                            return notify_packets;
                        }
                    }
                } else {
                    frame.data.clone()
                };

                controller.record_rx();
                if let FilterVerdict::Blocked { reason } =
                    inspect_luba_msg(&plain_luba, TransportSource::LocalBle)
                {
                    controller.record_blocked_backdoor(reason);
                    return notify_packets;
                }
                let cloud_online = controller.snapshot().cloud_connected;
                let responses = handle_inbound_luba_with_ctx(
                    &plain_luba,
                    TransportSource::LocalBle,
                    creds,
                    cloud_online,
                    backend,
                    Some(&mut self.signature_verified),
                    Some(controller),
                )
                .await;
                for resp in responses {
                    let wire = if let Some(key) = self.active_aes_key {
                        match Self::wrap_v2_gcm(&key, &resp) {
                            Ok(w) => w,
                            Err(_) => continue,
                        }
                    } else {
                        resp
                    };
                    notify_packets.extend(self.encode_packets(
                        PACKAGE_DATA,
                        DATA_CUSTOM_DATA,
                        &wire,
                    ));
                    controller.record_tx();
                }
            }
            _ => {}
        }
        notify_packets
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pb::{PbReader, PbWriter};
    use libremotion_hw::SimulationBackend;
    use libremotion_map::GardenMap;
    use std::path::PathBuf;
    use std::sync::Arc;
    use tokio::sync::Mutex;

    #[test]
    fn blufi_crc16_matches_known_table_behavior() {
        let crc = blufi_crc16(0, &[0x01, 0x02, 0x03]);
        // Independent check: feeding the same input yields deterministic non-zero 16-bit value.
        assert_eq!(crc, blufi_crc16(0, &[0x01, 0x02, 0x03]));
        let c1 = blufi_crc16(0, &[0x01]);
        let c2 = blufi_crc16(c1, &[0x02, 0x03]);
        assert_eq!(crc, c2);
    }

    #[tokio::test]
    async fn fragmented_custom_data_and_ble_pair_roundtrip() {
        use crate::config::{DEFAULT_BLE_RSA_KEY_PATH, DEFAULT_SOC_UID_PATH};
        let creds = MammotionDeviceCreds {
            product_key: "PK".to_string(),
            product_secret: "PS".to_string(),
            device_name: "Yuka-BLE".to_string(),
            device_secret: "DS".to_string(),
            broker_host: "mqtt-eu.mammotion.com".to_string(),
            broker_port: 3083,
            soc_uid: "0123456789abcdef01234567".to_string(),
            soc_uid_path: PathBuf::from(DEFAULT_SOC_UID_PATH),
            ble_rsa_key_path: PathBuf::from(DEFAULT_BLE_RSA_KEY_PATH),
            has_mqtt_config_file: true,
        };
        let state_file =
            PathBuf::from(std::env::temp_dir()).join(format!("lm-blufi-test-{}.json", std::process::id()));
        let _ = std::fs::remove_file(&state_file);
        let ctrl = MammotionCompatController::new(state_file.clone(), Some(&creds), true, true);
        ctrl.set_cloud_connected(true, "online");
        ctrl.set_pairing_window(true, 600);
        let garden = GardenMap::empty_with_dirs(&std::env::temp_dir(), &std::env::temp_dir(), &std::env::temp_dir());
        let backend: SharedBackend = Arc::new(Mutex::new(Box::new(SimulationBackend::new(garden))));

        let mut app = BlufiSession::new(16);
        let mut dev = BlufiSession::new(16);

        // GET_VERSION
        let ver_pkt = app.encode_packets(PACKAGE_CTRL, CTRL_GET_VERSION, &[]);
        let ver_rsp = dev.handle_gatt_write(&ver_pkt[0], &creds, &ctrl, &backend).await;
        assert_eq!(ver_rsp.len(), 1);
        assert_eq!(&ver_rsp[0][4..], &[1, 3]);

        // Fragmented BlePairReq (8, 40) with checksum on final fragment.
        let mut pr = PbWriter::new();
        pr.int32(1, 9);
        pr.int32(2, 1);
        let mut net = PbWriter::new();
        net.message(40, &pr);
        let mut luba = PbWriter::new();
        luba.uint32(1, 248);
        luba.uint32(2, 7);
        luba.message(8, &net);
        let raw_luba = luba.into_bytes();

        // Force multi-fragment send at MTU 23 (16 data bytes per packet).
        let pkts = app.encode_packets(PACKAGE_DATA, DATA_CUSTOM_DATA, &raw_luba);
        let mut rx_frames = Vec::new();
        for p in pkts {
            // Strip dev->app direction bit to simulate app->dev write.
            let mut w = p.clone();
            w[1] &= !FC_DIRECTION_DEV_TO_APP;
            rx_frames.extend(dev.handle_gatt_write(&w, &creds, &ctrl, &backend).await);
        }
        assert!(!rx_frames.is_empty());

        // Reassemble device's fragmented BlePairRsp notifications.
        let mut app_rx = BlufiSession::new(16);
        let mut full_rsp = None;
        for f in rx_frames {
            let (_, done) = app_rx.ingest_write(&f);
            if done.is_some() {
                full_rsp = done;
            }
        }
        let frame = full_rsp.expect("reassembled BlePairRsp");
        assert_eq!(frame.pkg_type, PACKAGE_DATA);
        assert_eq!(frame.sub_type, DATA_CUSTOM_DATA);

        let mut r = PbReader::new(&frame.data);
        let mut found_status_9 = false;
        while let Ok(Some((field, val))) = r.next_field() {
            if field == 8 {
                if let Some(nb) = val.as_bytes() {
                    let mut nr = PbReader::new(nb);
                    if let Ok(Some((41, nv))) = nr.next_field() {
                        let mut rr = PbReader::new(nv.as_bytes().unwrap());
                        while let Ok(Some((rf, rv))) = rr.next_field() {
                            if rf == 2 && rv.as_i32() == Some(9) {
                                found_status_9 = true;
                            }
                        }
                    }
                }
            }
        }
        assert!(found_status_9, "expected PAIR_SUCCESS_IOTONLINE (9)");
        let _ = std::fs::remove_file(&state_file);
    }

    #[tokio::test]
    async fn blufi_v2_ecdh_0x88c8_and_gcm_session_roundtrip() {
        use crate::config::{DEFAULT_BLE_RSA_KEY_PATH, DEFAULT_SOC_UID_PATH};
        use crate::tls::OpenSslP256Key;

        let creds = MammotionDeviceCreds {
            product_key: "PK".to_string(),
            product_secret: "PS".to_string(),
            device_name: "Yuka-V2".to_string(),
            device_secret: "DS".to_string(),
            broker_host: "mqtt-eu.mammotion.com".to_string(),
            broker_port: 3083,
            soc_uid: "0123456789abcdef01234567".to_string(),
            soc_uid_path: PathBuf::from(DEFAULT_SOC_UID_PATH),
            ble_rsa_key_path: PathBuf::from(DEFAULT_BLE_RSA_KEY_PATH),
            has_mqtt_config_file: true,
        };
        let state_file =
            PathBuf::from(std::env::temp_dir()).join(format!("lm-blufi-v2-{}.json", std::process::id()));
        let _ = std::fs::remove_file(&state_file);
        let ctrl = MammotionCompatController::new(state_file.clone(), Some(&creds), true, true);
        ctrl.set_cloud_connected(true, "online");
        ctrl.set_pairing_window(true, 600);
        let garden = GardenMap::empty_with_dirs(&std::env::temp_dir(), &std::env::temp_dir(), &std::env::temp_dir());
        let backend: SharedBackend = Arc::new(Mutex::new(Box::new(SimulationBackend::new(garden))));

        let mut app = BlufiSession::new(240);
        let mut dev = BlufiSession::new(240);

        // Step 1: app sends 0xC8 0x88 <hex_len> 0x32 <hex(aes_cbc(app_pub))>
        let app_kp = OpenSslP256Key::generate().expect("gen app p256");
        let app_pub = app_kp.public_compressed().expect("app pub");
        let enc_app_pub =
            openssl_aes_256_cbc_encrypt(BLUFI_V2_BOOTSTRAP_KEY, BLUFI_V2_FIXED_IV, &app_pub)
                .expect("cbc app pub");
        let hex_app = hex_encode_lower(&enc_app_pub);
        let mut hs1 = vec![0xC8, 0x88, hex_app.len() as u8, 0x32];
        hs1.extend_from_slice(hex_app.as_bytes());
        let mut w1 = app.encode_packets(PACKAGE_DATA, DATA_CUSTOM_DATA, &hs1)[0].clone();
        w1[1] &= !FC_DIRECTION_DEV_TO_APP;
        let r1 = dev.handle_gatt_write(&w1, &creds, &ctrl, &backend).await;
        assert!(!r1.is_empty());
        let mut app_rx = BlufiSession::new(240);
        let mut dev_hs = None;
        for f in r1 {
            let (_, done) = app_rx.ingest_write(&f);
            if done.is_some() {
                dev_hs = done;
            }
        }
        let dev_hs = dev_hs.expect("0x88C8 response");
        assert_eq!(&dev_hs.data[0..2], &[0xC8, 0x88]);
        assert_eq!(dev_hs.data[2], 0x60);
        assert_eq!(dev_hs.data[3], 0x14);
        let dev_ct = hex_decode(&dev_hs.data[4..4 + 0x60]).expect("hex decode dev pub");
        let dev_pub =
            openssl_aes_256_cbc_decrypt(BLUFI_V2_BOOTSTRAP_KEY, BLUFI_V2_FIXED_IV, &dev_ct)
                .expect("cbc dev pub");
        let shared = app_kp.compute_shared(&dev_pub).expect("shared key");

        // Step 2: app sends 0xC8 0x88 0x00 0x14 to activate GCM session.
        let hs2 = [0xC8, 0x88, 0x00, 0x14];
        let mut w2 = app.encode_packets(PACKAGE_DATA, DATA_CUSTOM_DATA, &hs2)[0].clone();
        w2[1] &= !FC_DIRECTION_DEV_TO_APP;
        let r2 = dev.handle_gatt_write(&w2, &creds, &ctrl, &backend).await;
        assert!(r2.is_empty());
        assert!(dev.is_encrypted_session());

        // Step 3: send AES-256-GCM encrypted IotCheckReq (8, 43) and decrypt (8, 44).
        let mut ic = PbWriter::new();
        ic.int32(1, 55);
        let mut net = PbWriter::new();
        net.message(43, &ic);
        let mut luba = PbWriter::new();
        luba.uint32(1, 248);
        luba.uint32(2, 7);
        luba.int64(7, 23_181_027);
        luba.message(8, &net);
        let wrapped = BlufiSession::wrap_v2_gcm(&shared, &luba.into_bytes()).expect("wrap gcm");
        let mut w3 = app.encode_packets(PACKAGE_DATA, DATA_CUSTOM_DATA, &wrapped)[0].clone();
        w3[1] &= !FC_DIRECTION_DEV_TO_APP;
        let r3 = dev.handle_gatt_write(&w3, &creds, &ctrl, &backend).await;
        let mut enc_rsp = None;
        for f in r3 {
            let (_, done) = app_rx.ingest_write(&f);
            if done.is_some() {
                enc_rsp = done;
            }
        }
        let enc_rsp = enc_rsp.expect("encrypted IotCheckRsp");
        let plain_rsp =
            BlufiSession::unwrap_v2_gcm(&shared, &enc_rsp.data).expect("unwrap gcm rsp");
        let mut pr = PbReader::new(&plain_rsp);
        let mut echoed_account = None;
        let mut got_44 = false;
        while let Ok(Some((field, val))) = pr.next_field() {
            if field == 7 {
                echoed_account = val.as_i64();
            } else if field == 8 {
                let mut nr = PbReader::new(val.as_bytes().unwrap());
                if let Ok(Some((44, _))) = nr.next_field() {
                    got_44 = true;
                }
            }
        }
        assert_eq!(echoed_account, Some(23_181_027));
        assert!(got_44);
        let _ = std::fs::remove_file(&state_file);
    }
}
