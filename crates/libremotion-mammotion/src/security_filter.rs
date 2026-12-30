//! Hard-coded security firewall blocking all vendor backdoors, OTA writes,
//! remote shell / SSH changes, raw msgbus injection, file transfers, and
//! cloud-initiated Wi-Fi changes. Zero subprocess or shell APIs exist here.

use crate::pb::PbReader;
use serde_json::Value;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TransportSource {
    CloudMqtt,
    LocalBle,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FilterVerdict {
    Allow,
    Blocked { reason: &'static str },
}

pub const ALLOWED_DEVICE_CONFIG_CODES: &[i64] = &[1, 2, 4, 5, 8, 11, 13, 17];

pub fn extract_device_config_code(payload: &Value) -> Option<i64> {
    let params = payload.get("params")?;
    let parsed_owned;
    let map_opt = match params {
        Value::Object(map) => Some(map),
        Value::String(s) => {
            parsed_owned = serde_json::from_str::<Value>(s).ok();
            parsed_owned.as_ref().and_then(Value::as_object)
        }
        _ => None,
    };
    if let Some(map) = map_opt {
        if map.get("identifier").is_none() {
            if let Some(code) = map.get("code").and_then(Value::as_i64) {
                return Some(code);
            }
        }
        if let Some(val_obj) = map.get("value").and_then(Value::as_object) {
            if map.get("identifier").is_none() {
                if let Some(code) = val_obj.get("code").and_then(Value::as_i64) {
                    return Some(code);
                }
            }
        }
    }
    None
}

pub fn inspect_mqtt_service(topic: &str, payload: &Value) -> FilterVerdict {
    const BLOCKED_SERVICES: &[(&str, &str)] = &[
        ("ota_upgrade_service", "mqtt:ota_upgrade_service"),
        ("device_file_config_service", "mqtt:device_file_config_service"),
        ("cfg_restore", "mqtt:cfg_restore"),
        ("data_trace_service", "mqtt:data_trace_service"),
    ];

    for (svc, reason) in BLOCKED_SERVICES {
        if topic.contains(svc) {
            return FilterVerdict::Blocked { reason };
        }
    }

    if topic.contains("device_config_resp_service") {
        return match extract_device_config_code(payload) {
            Some(7) => FilterVerdict::Blocked {
                reason: "mqtt:device_config_resp code=7 (remote SSH activation)",
            },
            Some(16) => FilterVerdict::Blocked {
                reason: "mqtt:device_config_resp code=16 (blackbox cloud upload)",
            },
            Some(c) if ALLOWED_DEVICE_CONFIG_CODES.contains(&c) => FilterVerdict::Allow,
            _ => FilterVerdict::Blocked {
                reason: "mqtt:device_config_resp disallowed or missing code",
            },
        };
    }

    if let Some(code) = extract_device_config_code(payload) {
        if code == 7 {
            return FilterVerdict::Blocked {
                reason: "mqtt:device_config_req code=7 (remote SSH activation)",
            };
        }
        if code == 16 {
            return FilterVerdict::Blocked {
                reason: "mqtt:device_config_req code=16 (blackbox cloud upload)",
            };
        }
    }

    FilterVerdict::Allow
}

fn first_inner_tag(bytes: &[u8]) -> Option<u32> {
    let mut r = PbReader::new(bytes);
    r.next_field().ok().flatten().map(|(f, _)| f)
}

pub fn inspect_luba_msg(raw_luba: &[u8], source: TransportSource) -> FilterVerdict {
    let mut r = PbReader::new(raw_luba);
    while let Ok(Some((field, val))) = r.next_field() {
        match field {
            // DevNet (8)
            8 => {
                if let Some(inner) = val.as_bytes() {
                    if let Some(sub) = first_inner_tag(inner) {
                        match sub {
                            9 => return FilterVerdict::Blocked { reason: "DevNet.DrvUploadFileReq" },
                            15 => {
                                return FilterVerdict::Blocked {
                                    reason: "DevNet.DrvUploadFileToAppReq",
                                }
                            }
                            26 => return FilterVerdict::Blocked { reason: "DevNet.DrvDebugDdsZmq" },
                            36 => return FilterVerdict::Blocked { reason: "DevNet.GetIdentityReq" },
                            2 | 5 | 32 if source == TransportSource::CloudMqtt => {
                                return FilterVerdict::Blocked {
                                    reason: "DevNet.WifiMutateOverCloud",
                                }
                            }
                            _ => {}
                        }
                    }
                }
            }
            // MctlSys (10): 23/49/65 are routed to LibreMotion's safe idle-gated pure-Rust handlers.
            10 => {
                if let Some(inner) = val.as_bytes() {
                    if let Some(sub) = first_inner_tag(inner) {
                        match sub {
                            30 => return FilterVerdict::Blocked { reason: "MctlSys.SysOffChipFlash" },
                            42 => return FilterVerdict::Blocked { reason: "MctlSys.simulation_cmd" },
                            53 => return FilterVerdict::Blocked { reason: "MctlSys.debug_enable" },
                            54 => return FilterVerdict::Blocked { reason: "MctlSys.debug_cfg_read" },
                            55 => return FilterVerdict::Blocked { reason: "MctlSys.debug_cfg_write" },
                            57 | 58 => return FilterVerdict::Blocked { reason: "MctlSys.msgbus_pkt" },
                            72 => {
                                return FilterVerdict::Blocked {
                                    reason: "MctlSys.iot_product_param_req",
                                }
                            }
                            75 => return FilterVerdict::Blocked { reason: "MctlSys.FileTransferRequest" },
                            _ => {}
                        }
                    }
                }
            }
            // MctlNav (11)
            11 => {
                if let Some(inner) = val.as_bytes() {
                    if first_inner_tag(inner) == Some(42) {
                        return FilterVerdict::Blocked {
                            reason: "MctlNav.SimulationCmdData",
                        };
                    }
                }
            }
            // MctlOta (13): allow read-only getInfoReq (1), block download/flash (3, 4, 5).
            13 => {
                if let Some(inner) = val.as_bytes() {
                    if let Some(sub) = first_inner_tag(inner) {
                        if matches!(sub, 3 | 4 | 5) {
                            return FilterVerdict::Blocked { reason: "MctlOta.firmware_mutation" };
                        }
                    }
                }
            }
            // SocMul (14): allow audio config (1, 2) and Headlamp (7, 8); block camera/video/FPV streams.
            14 => {
                if let Some(inner) = val.as_bytes() {
                    if let Some(sub) = first_inner_tag(inner) {
                        if matches!(sub, 3..=6 | 11) {
                            return FilterVerdict::Blocked { reason: "SocMul.media_stream_blocked" };
                        }
                    }
                }
            }
            // PdtMessage (19) and MctlCfg (20): block factory test and raw config channels.
            19 => return FilterVerdict::Blocked { reason: "LubaMsg.PdtMessage" },
            20 => return FilterVerdict::Blocked { reason: "LubaMsg.MctlCfg" },
            _ => {}
        }
    }
    FilterVerdict::Allow
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pb::PbWriter;
    use serde_json::json;

    #[test]
    fn blocks_all_vendor_mqtt_backdoor_services() {
        let benign = json!({"id": "1", "params": {"content": "AAAA"}});
        assert_eq!(
            inspect_mqtt_service("/sys/pk/dn/rrpc/request/device_protobuf_sync_service", &benign),
            FilterVerdict::Allow
        );

        for svc in [
            "ota_upgrade_service",
            "device_file_config_service",
            "cfg_restore",
            "data_trace_service",
        ] {
            let topic = format!("/sys/pk/dn/rrpc/request/{}", svc);
            assert!(matches!(
                inspect_mqtt_service(&topic, &benign),
                FilterVerdict::Blocked { .. }
            ));
        }

        // Surgical device_config_resp_service filtering.
        for bad_code in [7, 16, 99] {
            let bad = json!({"id": "9", "params": {"code": bad_code, "bizId": "x", "params": "{}"}});
            assert!(matches!(
                inspect_mqtt_service("/sys/pk/dn/rrpc/request/device_config_resp_service", &bad),
                FilterVerdict::Blocked { .. }
            ));
        }
        assert!(matches!(
            inspect_mqtt_service("/sys/pk/dn/rrpc/request/device_config_resp_service", &benign),
            FilterVerdict::Blocked { .. }
        ));
        for ok_code in [1, 2, 4, 5, 8, 11, 13, 17] {
            let ok = json!({"id": "10", "params": {"code": ok_code, "bizId": "x", "params": "{}"}});
            assert_eq!(
                inspect_mqtt_service("/sys/pk/dn/rrpc/request/device_config_resp_service", &ok),
                FilterVerdict::Allow
            );
        }

        let code7 = json!({"id": "9", "params": {"code": 7, "bizId": "x", "params": "{}"}});
        assert!(matches!(
            inspect_mqtt_service("/sys/pk/dn/thing/service/custom", &code7),
            FilterVerdict::Blocked { .. }
        ));
    }

    #[test]
    fn blocks_dangerous_luba_submessages_and_allows_controls() {
        let mk = |top_field: u32, inner_field: u32| -> Vec<u8> {
            let mut inner = PbWriter::new();
            let mut payload = PbWriter::new();
            payload.uint32(1, 1);
            inner.message(inner_field, &payload);
            let mut top = PbWriter::new();
            top.message(top_field, &inner);
            top.into_bytes()
        };

        // Always blocked.
        for (top, sub) in [
            (13, 3), // MctlOta.fwDownloadCtrl
            (13, 4), // MctlOta.FotaInfo_t
            (10, 30), // SysOffChipFlash
            (10, 53), // debug_enable
            (10, 55), // debug_cfg_write
            (10, 57), // msgbus_pkt
            (10, 72), // iot_product_param_req
            (10, 75), // FileTransferRequest
            (8, 9), // DrvUploadFileReq
            (8, 15), // DrvUploadFileToAppReq
            (8, 26), // DrvDebugDdsZmq
            (8, 36), // GetIdentityReq
            (11, 42), // SimulationCmdData
            (14, 3), // MulSetVideo
            (19, 1), // PdtMessage
            (20, 1), // MctlCfg
        ] {
            let msg = mk(top, sub);
            assert!(
                matches!(
                    inspect_luba_msg(&msg, TransportSource::LocalBle),
                    FilterVerdict::Blocked { .. }
                ),
                "expected ({}, {}) blocked on BLE",
                top,
                sub
            );
            assert!(
                matches!(
                    inspect_luba_msg(&msg, TransportSource::CloudMqtt),
                    FilterVerdict::Blocked { .. }
                ),
                "expected ({}, {}) blocked on Cloud",
                top,
                sub
            );
        }

        // Cloud-only blocked Wi-Fi mutations.
        let wifi_connect = mk(8, 32);
        assert!(matches!(
            inspect_luba_msg(&wifi_connect, TransportSource::CloudMqtt),
            FilterVerdict::Blocked { .. }
        ));
        assert_eq!(
            inspect_luba_msg(&wifi_connect, TransportSource::LocalBle),
            FilterVerdict::Allow
        );

        // Allowed benign messages (including safe pure-Rust reset/reboot and audio config).
        assert_eq!(inspect_luba_msg(&mk(13, 1), TransportSource::CloudMqtt), FilterVerdict::Allow);
        assert_eq!(inspect_luba_msg(&mk(10, 23), TransportSource::CloudMqtt), FilterVerdict::Allow);
        assert_eq!(inspect_luba_msg(&mk(10, 49), TransportSource::CloudMqtt), FilterVerdict::Allow);
        assert_eq!(inspect_luba_msg(&mk(10, 65), TransportSource::CloudMqtt), FilterVerdict::Allow);
        assert_eq!(inspect_luba_msg(&mk(11, 30), TransportSource::CloudMqtt), FilterVerdict::Allow);
        assert_eq!(inspect_luba_msg(&mk(11, 37), TransportSource::CloudMqtt), FilterVerdict::Allow);
        assert_eq!(inspect_luba_msg(&mk(14, 1), TransportSource::CloudMqtt), FilterVerdict::Allow);
        assert_eq!(inspect_luba_msg(&mk(14, 2), TransportSource::CloudMqtt), FilterVerdict::Allow);
        assert_eq!(inspect_luba_msg(&mk(14, 8), TransportSource::CloudMqtt), FilterVerdict::Allow);
        assert_eq!(inspect_luba_msg(&mk(8, 40), TransportSource::LocalBle), FilterVerdict::Allow);
    }
}
