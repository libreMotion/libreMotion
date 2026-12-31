//! Async Mammotion MIOT MQTT 3.1.1 client over strict verified TLS 1.2/1.3.

use crate::config::{
    archive_blocked_ota_manifest, bootstrap_miot_endpoint_https, unix_timestamp_ms,
    unix_timestamp_sec, MammotionCompatController, MammotionDeviceCreds,
};
use crate::crypto::{base64_decode, base64_encode};
use crate::luba_codec::{
    build_report_info_luba, handle_inbound_luba_with_ctx, mower_mode_to_device_state,
    read_local_net_info, ReportMapContext, FW_MODULES_2_3_35_18, PRODUCT_EXT_MODEL,
    PRODUCT_INT_MODEL_STR, SYNTHETIC_FW_VERSION,
};
use crate::pb::{PbReader, PbWriter};
use crate::security_filter::{
    extract_device_config_code, inspect_luba_msg, inspect_mqtt_service, FilterVerdict,
    TransportSource,
};
use crate::tls::VerifiedTlsStream;
use libremotion_esphome::SharedBackend;
use libremotion_hw::{MowerMode, ParamUpdate, RainTactics};
use libremotion_map::PlanOptions;
use serde_json::{json, Map, Value};
use std::sync::Arc;
use std::time::{Duration, Instant};
use tokio::io::{AsyncRead, AsyncReadExt, AsyncWrite, AsyncWriteExt};

pub async fn run_mammotion_cloud_bridge(
    mut creds: MammotionDeviceCreds,
    controller: Arc<MammotionCompatController>,
    backend: SharedBackend,
) {
    let mut backoff_secs = 2u64;
    let mut consecutive_failures = 0u32;
    let mut attempted_bootstrap = false;
    loop {
        if !controller.snapshot().cloud_enabled {
            controller.set_cloud_connected(false, "cloud bridge disabled");
            controller.wait_cloud_change().await;
            backoff_secs = 2;
            continue;
        }

        // Re-read STM32H5 24-hex UID if NativeHardwareBackend cached it after startup.
        creds.refresh_soc_uid();

        // Optional HTTPS broker bootstrap when config file is absent or cached host failed twice.
        if (!creds.has_mqtt_config_file || consecutive_failures >= 2) && !attempted_bootstrap {
            attempted_bootstrap = true;
            if let Ok((host, port)) =
                bootstrap_miot_endpoint_https(&creds.product_key, &creds.device_name).await
            {
                creds.broker_host = host.clone();
                creds.broker_port = port;
                creds.has_mqtt_config_file = true;
                controller.set_broker_endpoint(host, port);
            }
        }

        controller.set_cloud_connected(
            false,
            format!("connecting tls {}:{}", creds.broker_host, creds.broker_port),
        );

        let connect_res = tokio::select! {
            r = VerifiedTlsStream::connect(&creds.broker_host, creds.broker_port, None) => Some(r),
            _ = controller.wait_cloud_change() => None,
        };

        let stream = match connect_res {
            None => continue,
            Some(Ok(s)) => s,
            Some(Err(e)) => {
                consecutive_failures = consecutive_failures.saturating_add(1);
                controller.set_cloud_connected(false, format!("TLS connect error: {}", e));
                tokio::select! {
                    _ = tokio::time::sleep(Duration::from_secs(backoff_secs)) => {}
                    _ = controller.wait_cloud_change() => {}
                }
                backoff_secs = (backoff_secs * 2).min(60);
                continue;
            }
        };

        let session_res = run_mqtt_session_over_io(stream, &creds, &controller, &backend).await;
        match session_res {
            Ok(()) => {
                backoff_secs = 2;
                consecutive_failures = 0;
            }
            Err(e) => {
                consecutive_failures = consecutive_failures.saturating_add(1);
                controller.set_cloud_connected(false, format!("cloud disconnected: {}", e));
                if controller.snapshot().cloud_enabled {
                    tokio::select! {
                        _ = tokio::time::sleep(Duration::from_secs(backoff_secs)) => {}
                        _ = controller.wait_cloud_change() => {}
                    }
                    backoff_secs = (backoff_secs * 2).min(60);
                }
            }
        }
    }
}

pub async fn run_mqtt_session_over_io<S>(
    mut stream: S,
    creds: &MammotionDeviceCreds,
    controller: &Arc<MammotionCompatController>,
    backend: &SharedBackend,
) -> Result<(), String>
where
    S: AsyncRead + AsyncWrite + Unpin,
{
    let auth = creds.build_miot_mqtt_auth(unix_timestamp_sec());
    let connect_pkt = build_connect(&auth.client_id, &auth.username, &auth.password, 60);
    stream
        .write_all(&connect_pkt)
        .await
        .map_err(|e| format!("send CONNECT: {}", e))?;
    stream.flush().await.map_err(|e| e.to_string())?;

    let (pkt_type, body) = read_mqtt_packet(&mut stream).await?;
    if (pkt_type & 0xF0) != 0x20 || body.len() < 2 {
        return Err(format!("expected CONNACK, got 0x{:02x}", pkt_type));
    }
    if body[1] != 0x00 {
        return Err(format!("CONNACK rejected (rc={})", body[1]));
    }

    let pk = &creds.product_key;
    let dn = &creds.device_name;
    let topics = [
        format!("/sys/{}/{}/rrpc/request/+", pk, dn),
        format!("/sys/{}/{}/thing/service/+", pk, dn),
        format!("/sys/{}/{}/thing/service/property/set", pk, dn),
        format!("/sys/{}/{}/thing/event/+/post_reply", pk, dn),
    ];
    let sub_pkt = build_subscribe(1, &topics);
    stream
        .write_all(&sub_pkt)
        .await
        .map_err(|e| format!("send SUBSCRIBE: {}", e))?;
    stream.flush().await.map_err(|e| e.to_string())?;

    controller.set_cloud_connected(true, format!("connected {}:{}", creds.broker_host, creds.broker_port));

    let mut msg_seq = 1u64;
    let mut last_app_activity = Instant::now();
    publish_property_post(&mut stream, creds, backend, &mut msg_seq).await?;
    controller.record_tx();
    publish_config_req_events(&mut stream, creds, &mut msg_seq).await?;
    controller.record_tx();

    let mut ping_tick = tokio::time::interval(Duration::from_secs(25));
    ping_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    ping_tick.tick().await;

    let mut prop_tick = tokio::time::interval(Duration::from_secs(30));
    prop_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    prop_tick.tick().await;

    let mut telem_tick = tokio::time::interval(Duration::from_secs(5));
    telem_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);
    telem_tick.tick().await;

    loop {
        tokio::select! {
            _ = controller.wait_cloud_change() => {
                if !controller.snapshot().cloud_enabled {
                    let _ = stream.write_all(&[0xE0, 0x00]).await;
                    let _ = stream.flush().await;
                    let _ = stream.shutdown().await;
                    controller.set_cloud_connected(false, "cloud bridge disabled");
                    return Ok(());
                }
            }
            _ = ping_tick.tick() => {
                stream.write_all(&[0xC0, 0x00]).await.map_err(|e| format!("PINGREQ: {}", e))?;
                stream.flush().await.map_err(|e| e.to_string())?;
            }
            _ = prop_tick.tick() => {
                publish_property_post(&mut stream, creds, backend, &mut msg_seq).await?;
                controller.record_tx();
            }
            _ = telem_tick.tick() => {
                let (st, ctx) = {
                    let guard = backend.lock().await;
                    let s = guard.get_state();
                    let c = ReportMapContext::from_garden(guard.garden(), &s);
                    (s, c)
                };
                let active = matches!(st.mode, MowerMode::Mowing | MowerMode::Returning);
                if active || last_app_activity.elapsed() < Duration::from_secs(60) {
                    let net = read_local_net_info("wlan0");
                    let luba = build_report_info_luba(&st, &ctx, &net, msg_seq as i32);
                    publish_luba_event(&mut stream, creds, &luba, &mut msg_seq).await?;
                    controller.record_tx();
                }
            }
            pkt_res = read_mqtt_packet(&mut stream) => {
                let (header, body) = pkt_res?;
                match header & 0xF0 {
                    0x30 => {
                        let qos = (header >> 1) & 0x03;
                        let Some((topic, pkt_id, payload)) = parse_publish(qos, &body) else {
                            continue;
                        };
                        if qos == 1 {
                            if let Some(id) = pkt_id {
                                let puback = [0x40, 0x02, (id >> 8) as u8, id as u8];
                                let _ = stream.write_all(&puback).await;
                            }
                        }
                        if topic.ends_with("/post_reply") {
                            continue;
                        }
                        controller.record_rx();
                        last_app_activity = Instant::now();

                        let Ok(val) = serde_json::from_slice::<Value>(payload) else {
                            continue;
                        };
                        let req_id = val
                            .get("id")
                            .and_then(|v| v.as_str().map(String::from).or_else(|| v.as_u64().map(|n| n.to_string())))
                            .unwrap_or_else(|| "0".to_string());

                        // Backdoor firewall check before any service dispatch.
                        if let FilterVerdict::Blocked { reason } = inspect_mqtt_service(&topic, &val) {
                            if reason == "mqtt:ota_upgrade_service" {
                                let _ = archive_blocked_ota_manifest(
                                    &controller.ota_manifest_archive_dir(),
                                    payload,
                                );
                            }
                            controller.record_blocked_backdoor(reason);
                            if let Some(reply_topic) = build_reply_topic(&topic) {
                                let deny = json!({
                                    "code": 403,
                                    "data": {},
                                    "id": req_id,
                                    "message": "blocked by LibreMotion firewall",
                                    "version": "1.0"
                                });
                                let pkt = build_publish(&reply_topic, deny.to_string().as_bytes(), 0);
                                let _ = stream.write_all(&pkt).await;
                                let _ = stream.flush().await;
                                controller.record_tx();
                            }
                            continue;
                        }

                        if let Some(reply_topic) = build_reply_topic(&topic) {
                            let reply_json = if topic.contains("get_attribute_service") {
                                handle_get_attribute_service(&req_id, &val, backend).await
                            } else if topic.contains("device_config_resp_service") {
                                handle_device_config_resp_service(&req_id, &val, backend).await
                            } else if topic.contains("device_work_service") {
                                handle_device_work_service(&req_id, &val, backend).await
                            } else {
                                json!({
                                    "code": 200,
                                    "data": {},
                                    "id": req_id,
                                    "message": "success",
                                    "version": "1.0"
                                })
                            };
                            let pkt = build_publish(&reply_topic, reply_json.to_string().as_bytes(), 0);
                            stream.write_all(&pkt).await.map_err(|e| format!("send ack: {}", e))?;
                            stream.flush().await.map_err(|e| e.to_string())?;
                            controller.record_tx();
                        }

                        if topic.contains("device_protobuf_sync_service") {
                            if let Some(b64_content) = extract_params_content(&val) {
                                let Ok(raw_luba) = base64_decode(&b64_content) else {
                                    continue;
                                };
                                if let FilterVerdict::Blocked { reason } =
                                    inspect_luba_msg(&raw_luba, TransportSource::CloudMqtt)
                                {
                                    controller.record_blocked_backdoor(reason);
                                    continue;
                                }
                                let responses = handle_inbound_luba_with_ctx(
                                    &raw_luba,
                                    TransportSource::CloudMqtt,
                                    creds,
                                    true,
                                    backend,
                                    None,
                                    Some(controller.as_ref()),
                                )
                                .await;
                                for resp in responses {
                                    publish_luba_event(&mut stream, creds, &resp, &mut msg_seq).await?;
                                    controller.record_tx();
                                }
                            }
                        }
                    }
                    0xD0 | 0x90 | 0x40 => {
                        // PINGRESP / SUBACK / PUBACK
                    }
                    0xE0 => {
                        return Err("broker sent DISCONNECT".to_string());
                    }
                    _ => {}
                }
            }
        }
    }
}

fn extract_params_content(val: &Value) -> Option<String> {
    let params = val.get("params")?;
    match params {
        Value::Object(map) => map.get("content").and_then(Value::as_str).map(String::from),
        Value::String(s) => {
            let parsed: Value = serde_json::from_str(s).ok()?;
            parsed.get("content").and_then(Value::as_str).map(String::from)
        }
        _ => None,
    }
}

fn build_reply_topic(topic: &str) -> Option<String> {
    if let Some((prefix, svc)) = topic.split_once("/rrpc/request/") {
        return Some(format!("{}/rrpc/response/{}", prefix, svc));
    }
    if topic.starts_with("/ext/rrpc/") {
        if topic.ends_with("/thing/service/property/set") {
            return Some(format!("{}_reply", topic));
        }
        if topic.contains("/thing/service/") && !topic.ends_with("_reply") && !topic.ends_with("/reply") {
            return Some(format!("{}_reply", topic));
        }
    }
    if topic.ends_with("/thing/service/property/set") {
        return Some(format!("{}_reply", topic));
    }
    if topic.contains("/thing/service/") && !topic.ends_with("/reply") {
        return Some(format!("{}/reply", topic));
    }
    None
}

fn build_device_version_info_json() -> String {
    let fw_info: Vec<Value> = FW_MODULES_2_3_35_18
        .iter()
        .map(|(id, name, ver)| {
            json!({
                "t": id.to_string(),
                "c": name,
                "v": ver,
                "h": "",
            })
        })
        .collect();
    json!({
        "devVer": SYNTHETIC_FW_VERSION,
        "whole": 1,
        "fwInfo": fw_info,
    })
    .to_string()
}

fn parse_json_object_field(v: &Value) -> Option<Map<String, Value>> {
    match v {
        Value::Object(map) => Some(map.clone()),
        Value::String(s) => serde_json::from_str::<Value>(s)
            .ok()
            .and_then(|parsed| parsed.as_object().cloned()),
        _ => None,
    }
}

async fn build_attribute_map(backend: &SharedBackend) -> Map<String, Value> {
    let (st, warn_time, used_time) = {
        let guard = backend.lock().await;
        let params = &guard.garden().user_system_param;
        (
            guard.get_state(),
            params.get_i64("blade_used_warn_time").unwrap_or(0),
            params.get_i64("blade_used_time_sec").unwrap_or(0),
        )
    };
    let net = read_local_net_info("wlan0");
    let net_json = json!({
        "ssid": net.ssid,
        "wifi_sta_mac": net.mac,
        "wifi_rssi": net.rssi,
        "wifi_ip": net.ip.to_string(),
        "wifi_available": 1,
        "used_net": 1,
        "ssh_flag": "0"
    });
    let net_status_json = json!({
        "used_net": 1,
        "wifi": {
            "wifi_available": 1,
            "wifi_rssi": net.rssi,
        },
        "mnet": {
            "mnet_available": 0,
            "mnet_rssi": 0,
        }
    });
    let check_json = json!({
        "result": "OK",
        "Error": [],
        "Warn": [],
        "OK": [1, 2, 16, 17, 18]
    });
    let bms_json = json!({
        "cycles": 0,
    });
    let total_area = st.total_lawn_area_m2.round().clamp(0.0, 65000.0) as i32;
    let done_area = (st.total_lawn_area_m2 * (st.progress_pct as f64 / 100.0))
        .round()
        .clamp(0.0, 65000.0) as i32;
    let work_progress_json = json!({
        "progress": ((done_area & 0xFFFF) << 16) | (total_area & 0xFFFF),
        "area": total_area,
    });
    let knife_status_json = json!({
        "warn_time": warn_time,
        "used_time": used_time,
    });
    let animal_json = json!({
        "subCmd": if st.settings.animal_friendly_mode { 1 } else { 0 },
        "timeStamp": unix_timestamp_sec(),
        "sunRiseTime": 29040,
        "sunSetTime": 60060,
        "locationTime": 60,
    });
    let coord_json = json!({
        "lon": 0.0,
        "lat": 0.0,
    });
    let charge_status = if st.docked && !st.charging {
        5
    } else if st.charging {
        2
    } else {
        0
    };
    let mut map = Map::new();
    map.insert("deviceState".to_string(), json!(mower_mode_to_device_state(st.mode)));
    map.insert("chargeStatus".to_string(), json!(charge_status));
    map.insert(
        "batteryPercentage".to_string(),
        json!(st.battery_pct.round().clamp(0.0, 100.0) as i32),
    );
    map.insert("deviceVersion".to_string(), json!(SYNTHETIC_FW_VERSION));
    map.insert("deviceVersionInfo".to_string(), json!(build_device_version_info_json()));
    map.insert("knifeHeight".to_string(), json!(st.settings.cutting_height_mm as i32));
    map.insert("extMod".to_string(), json!(PRODUCT_EXT_MODEL));
    map.insert("intMod".to_string(), json!(PRODUCT_INT_MODEL_STR));
    map.insert("iotState".to_string(), json!(1));
    map.insert("networkInfo".to_string(), json!(net_json.to_string()));
    map.insert("networkStatus".to_string(), json!(net_status_json.to_string()));
    map.insert("checkData".to_string(), json!(check_json.to_string()));
    map.insert("coordinate".to_string(), json!(coord_json.to_string()));
    map.insert("bms".to_string(), json!(bms_json.to_string()));
    map.insert("workProgress".to_string(), json!(work_progress_json.to_string()));
    map.insert("knifeStatus".to_string(), json!(knife_status_json.to_string()));
    map.insert("animalProtectConfig".to_string(), json!(animal_json.to_string()));
    map
}

async fn handle_get_attribute_service(req_id: &str, val: &Value, backend: &SharedBackend) -> Value {
    let all = build_attribute_map(backend).await;
    let outer_params = val.get("params").and_then(parse_json_object_field);
    let requested: Vec<String> = match outer_params.as_ref().and_then(|p| p.get("params")) {
        Some(Value::String(s)) => serde_json::from_str::<Vec<String>>(s).unwrap_or_default(),
        Some(Value::Array(arr)) => arr
            .iter()
            .filter_map(|x| x.as_str().map(String::from))
            .collect(),
        _ => Vec::new(),
    };
    let mut data_map = Map::new();
    if requested.is_empty() {
        data_map = all;
    } else {
        for key in requested {
            if let Some(v) = all.get(&key) {
                data_map.insert(key, v.clone());
            }
        }
    }
    json!({
        "code": 200,
        "data": {
            "msg": "ok",
            "code": 0,
            "data": data_map
        },
        "id": req_id,
        "message": "success",
        "version": "1.0"
    })
}

async fn handle_device_config_resp_service(
    req_id: &str,
    val: &Value,
    backend: &SharedBackend,
) -> Value {
    if extract_device_config_code(val) == Some(17) {
        let outer = val.get("params").and_then(parse_json_object_field);
        let inner_obj = outer
            .as_ref()
            .and_then(|p| p.get("data").or_else(|| p.get("params")))
            .and_then(parse_json_object_field);
        if let Some(obj) = inner_obj {
            let mut guard = backend.lock().await;
            if let Some(en) = obj
                .get("enable")
                .or_else(|| obj.get("rainProtectionMode"))
                .and_then(|v| v.as_bool().or_else(|| v.as_i64().map(|n| n != 0)))
            {
                let _ = guard.set_param(ParamUpdate::RainProtection(en));
            }
            if let Some(tactics) = obj.get("rainTactics").and_then(Value::as_i64) {
                let _ = guard.set_param(ParamUpdate::RainTactics(RainTactics::from_code(tactics)));
            }
        }
    }
    json!({
        "code": 200,
        "data": {
            "code": 0,
            "msg": "ok"
        },
        "id": req_id,
        "message": "success",
        "version": "1.0"
    })
}

/// Handle `WorkService::WorkServiceInvoke` (`proto/vendor/work_service.proto`).
async fn handle_device_work_service(req_id: &str, val: &Value, backend: &SharedBackend) -> Value {
    let Some(b64) = extract_params_content(val) else {
        return json!({
            "code": 200,
            "data": {},
            "id": req_id,
            "message": "success",
            "version": "1.0"
        });
    };
    let Ok(raw) = base64_decode(&b64) else {
        return json!({
            "code": 200,
            "data": {},
            "id": req_id,
            "message": "success",
            "version": "1.0"
        });
    };

    let mut biz_id = String::new();
    let mut param_bytes: &[u8] = &[];
    let mut r = PbReader::new(&raw);
    while let Ok(Some((f, v))) = r.next_field() {
        match f {
            2 => biz_id = v.as_str().unwrap_or("").to_string(),
            5 => param_bytes = v.as_bytes().unwrap_or(&[]),
            _ => {}
        }
    }
    let mut pr = PbReader::new(param_bytes);
    let Ok(Some((param_field, param_val))) = pr.next_field() else {
        return json!({
            "code": 200,
            "data": {},
            "id": req_id,
            "message": "success",
            "version": "1.0"
        });
    };
    let req_bytes = param_val.as_bytes().unwrap_or(&[]);
    let mut knife_h = 0i32;
    let mut width_cm = 0i32;
    let mut toward = 0i32;
    let mut speed = 0.0f32;
    let mut nr = PbReader::new(req_bytes);
    while let Ok(Some((f, v))) = nr.next_field() {
        match f {
            7 => knife_h = v.as_i32().unwrap_or(0),
            8 => width_cm = v.as_i32().unwrap_or(0),
            11 => toward = v.as_i32().unwrap_or(0),
            12 => speed = v.as_f32().unwrap_or(0.0),
            _ => {}
        }
    }

    let resp_bytes = match param_field {
        // CalculateWorkDurationAreaResp
        1 => {
            let plan = {
                let guard = backend.lock().await;
                let st = guard.get_state();
                let opts = PlanOptions {
                    angle_deg: if toward != 0 {
                        toward as f64
                    } else {
                        st.settings.mowing_angle_deg
                    },
                    spacing_m: if (8..=25).contains(&width_cm) {
                        width_cm as f64 / 100.0
                    } else {
                        st.settings.path_spacing_cm as f64 / 100.0
                    },
                    border_laps: st.settings.border_laps,
                    speed_mps: if (0.2..=0.6).contains(&(speed as f64)) {
                        speed as f64
                    } else {
                        st.settings.mowing_speed_mps
                    },
                };
                guard.compute_plan(None, &opts)
            };
            let mut data = PbWriter::new();
            data.double_always(1, plan.area_m2);
            data.double_always(2, plan.estimated_minutes * 60.0);
            let mut resp = PbWriter::new();
            resp.int32(1, 0);
            resp.string(2, &biz_id);
            resp.string(3, "ok");
            resp.message(4, &data);
            resp.into_bytes()
        }
        // GetCurrentWorkParamResp
        2 => {
            let st = backend.lock().await.get_state();
            let mut p = PbWriter::new();
            p.int32(7, if knife_h > 0 { knife_h } else { st.settings.cutting_height_mm as i32 });
            p.int32(8, st.settings.path_spacing_cm as i32);
            p.int32(11, st.settings.mowing_angle_deg.round() as i32);
            p.float_always(12, st.settings.mowing_speed_mps as f32);
            let mut resp = PbWriter::new();
            resp.int32(1, 0);
            resp.string(2, &biz_id);
            resp.string(3, "ok");
            resp.message(4, &p);
            resp.into_bytes()
        }
        _ => Vec::new(),
    };

    json!({
        "code": 200,
        "data": { "content": base64_encode(&resp_bytes) },
        "id": req_id,
        "message": "success",
        "version": "1.0"
    })
}

async fn publish_config_req_events<S: AsyncWrite + Unpin>(
    stream: &mut S,
    creds: &MammotionDeviceCreds,
    seq: &mut u64,
) -> Result<(), String> {
    let topic = format!(
        "/sys/{}/{}/thing/event/device_config_req_event/post",
        creds.product_key, creds.device_name
    );
    for code in [13, 11, 1] {
        let payload = json!({
            "id": seq.to_string(),
            "version": "1.0",
            "sys": { "ack": 0 },
            "params": {
                "code": code,
                "bizId": unix_timestamp_ms().to_string(),
                "params": "",
            },
            "method": "thing.event.device_config_req_event.post"
        });
        *seq = seq.wrapping_add(1);
        let pkt = build_publish(&topic, payload.to_string().as_bytes(), 0);
        stream.write_all(&pkt).await.map_err(|e| e.to_string())?;
    }
    stream.flush().await.map_err(|e| e.to_string())
}

async fn publish_property_post<S: AsyncWrite + Unpin>(
    stream: &mut S,
    creds: &MammotionDeviceCreds,
    backend: &SharedBackend,
    seq: &mut u64,
) -> Result<(), String> {
    let params = build_attribute_map(backend).await;
    let payload = json!({
        "id": seq.to_string(),
        "version": "1.0",
        "sys": { "ack": 0 },
        "params": params,
        "method": "thing.event.property.post"
    });
    *seq = seq.wrapping_add(1);
    let topic = format!(
        "/sys/{}/{}/thing/event/property/post",
        creds.product_key, creds.device_name
    );
    let pkt = build_publish(&topic, payload.to_string().as_bytes(), 0);
    stream.write_all(&pkt).await.map_err(|e| e.to_string())?;
    stream.flush().await.map_err(|e| e.to_string())
}

async fn publish_luba_event<S: AsyncWrite + Unpin>(
    stream: &mut S,
    creds: &MammotionDeviceCreds,
    luba_bytes: &[u8],
    seq: &mut u64,
) -> Result<(), String> {
    let payload = json!({
        "id": seq.to_string(),
        "version": "1.0",
        "sys": { "ack": 0 },
        "params": { "content": base64_encode(luba_bytes) },
        "method": "thing.event.device_protobuf_msg_event.post"
    });
    *seq = seq.wrapping_add(1);
    let topic = format!(
        "/sys/{}/{}/thing/event/device_protobuf_msg_event/post",
        creds.product_key, creds.device_name
    );
    let pkt = build_publish(&topic, payload.to_string().as_bytes(), 0);
    stream.write_all(&pkt).await.map_err(|e| e.to_string())?;
    stream.flush().await.map_err(|e| e.to_string())
}

fn push_str(s: &str, out: &mut Vec<u8>) {
    let len = s.len().min(u16::MAX as usize);
    out.extend_from_slice(&(len as u16).to_be_bytes());
    out.extend_from_slice(&s.as_bytes()[..len]);
}

fn encode_rem_len(mut len: usize, out: &mut Vec<u8>) {
    loop {
        let mut b = (len % 128) as u8;
        len /= 128;
        if len > 0 {
            b |= 0x80;
        }
        out.push(b);
        if len == 0 {
            break;
        }
    }
}

fn build_connect(client_id: &str, user: &str, pass: &str, keepalive_sec: u16) -> Vec<u8> {
    let mut body = Vec::with_capacity(64 + client_id.len() + user.len() + pass.len());
    push_str("MQTT", &mut body);
    body.push(0x04); // MQTT 3.1.1
    body.push(0xC2); // username + password + clean_session
    body.extend_from_slice(&keepalive_sec.to_be_bytes());
    push_str(client_id, &mut body);
    push_str(user, &mut body);
    push_str(pass, &mut body);

    let mut pkt = Vec::with_capacity(5 + body.len());
    pkt.push(0x10);
    encode_rem_len(body.len(), &mut pkt);
    pkt.extend_from_slice(&body);
    pkt
}

fn build_subscribe(packet_id: u16, topics: &[String]) -> Vec<u8> {
    let mut body = Vec::new();
    body.extend_from_slice(&packet_id.to_be_bytes());
    for t in topics {
        push_str(t, &mut body);
        body.push(0); // QoS 0 matching stock system_io
    }
    let mut pkt = Vec::with_capacity(5 + body.len());
    pkt.push(0x82);
    encode_rem_len(body.len(), &mut pkt);
    pkt.extend_from_slice(&body);
    pkt
}

fn build_publish(topic: &str, payload: &[u8], qos: u8) -> Vec<u8> {
    let mut body = Vec::with_capacity(2 + topic.len() + payload.len());
    push_str(topic, &mut body);
    body.extend_from_slice(payload);
    let mut pkt = Vec::with_capacity(5 + body.len());
    pkt.push(0x30 | ((qos & 0x03) << 1));
    encode_rem_len(body.len(), &mut pkt);
    pkt.extend_from_slice(&body);
    pkt
}

fn parse_publish(qos: u8, body: &[u8]) -> Option<(String, Option<u16>, &[u8])> {
    if body.len() < 2 {
        return None;
    }
    let tlen = u16::from_be_bytes([body[0], body[1]]) as usize;
    let mut off = 2 + tlen;
    if off > body.len() {
        return None;
    }
    let topic = String::from_utf8_lossy(&body[2..off]).into_owned();
    let pkt_id = if qos > 0 {
        if off + 2 > body.len() {
            return None;
        }
        let id = u16::from_be_bytes([body[off], body[off + 1]]);
        off += 2;
        Some(id)
    } else {
        None
    };
    Some((topic, pkt_id, &body[off..]))
}

async fn read_mqtt_packet<S: AsyncRead + Unpin>(stream: &mut S) -> Result<(u8, Vec<u8>), String> {
    let mut first = [0u8; 1];
    stream
        .read_exact(&mut first)
        .await
        .map_err(|e| format!("read header: {}", e))?;

    let mut rem_len = 0usize;
    let mut mult = 1usize;
    let mut found = false;
    for _ in 0..4 {
        let mut b = [0u8; 1];
        stream
            .read_exact(&mut b)
            .await
            .map_err(|e| format!("read rem_len: {}", e))?;
        rem_len += ((b[0] & 0x7f) as usize) * mult;
        if (b[0] & 0x80) == 0 {
            found = true;
            break;
        }
        mult *= 128;
    }
    if !found || rem_len > 262_144 {
        return Err(format!("invalid MQTT remaining length {}", rem_len));
    }

    let mut body = vec![0u8; rem_len];
    if rem_len > 0 {
        stream
            .read_exact(&mut body)
            .await
            .map_err(|e| format!("read body: {}", e))?;
    }
    Ok((first[0], body))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::luba_codec::decode_packed_hashes_for_test;
    use crate::pb::PbWriter;
    use libremotion_hw::SimulationBackend;
    use libremotion_map::GardenMap;
    use std::path::PathBuf;
    use tokio::net::TcpListener;
    use tokio::sync::Mutex;

    fn read_mqtt_str(buf: &[u8], off: usize) -> (String, usize) {
        let len = u16::from_be_bytes([buf[off], buf[off + 1]]) as usize;
        let end = off + 2 + len;
        (String::from_utf8_lossy(&buf[off + 2..end]).into_owned(), end)
    }

    #[tokio::test]
    async fn mock_miot_broker_auth_rrpc_firewall_and_kill_switch() {
        use crate::config::{DEFAULT_BLE_RSA_KEY_PATH, DEFAULT_SOC_UID_PATH};
        let creds = MammotionDeviceCreds {
            product_key: "5BMtap5Q3Yq".to_string(),
            product_secret: "ps".to_string(),
            device_name: "Yuka-Test1".to_string(),
            device_secret: "unit-test-secret-key".to_string(),
            broker_host: "127.0.0.1".to_string(),
            broker_port: 3083,
            soc_uid: "0123456789abcdef01234567".to_string(),
            soc_uid_path: PathBuf::from(DEFAULT_SOC_UID_PATH),
            ble_rsa_key_path: PathBuf::from(DEFAULT_BLE_RSA_KEY_PATH),
            has_mqtt_config_file: true,
        };
        let state_file =
            PathBuf::from(std::env::temp_dir()).join(format!("lm-mqtt-test-{}.json", std::process::id()));
        let _ = std::fs::remove_file(&state_file);
        let controller = Arc::new(MammotionCompatController::new(
            state_file.clone(),
            Some(&creds),
            true,
            false,
        ));
        let garden = GardenMap::empty_with_dirs(&std::env::temp_dir(), &std::env::temp_dir(), &std::env::temp_dir());
        let backend: SharedBackend = Arc::new(Mutex::new(Box::new(SimulationBackend::new(garden))));

        let listener = TcpListener::bind("127.0.0.1:0").await.unwrap();
        let addr = listener.local_addr().unwrap();

        let creds_c = creds.clone();
        let ctrl_c = Arc::clone(&controller);
        let be_c = Arc::clone(&backend);
        let client_task = tokio::spawn(async move {
            let s = tokio::net::TcpStream::connect(addr).await.unwrap();
            run_mqtt_session_over_io(s, &creds_c, &ctrl_c, &be_c).await
        });

        let (mut srv, _) = listener.accept().await.unwrap();
        let (hdr, body) = read_mqtt_packet(&mut srv).await.unwrap();
        assert_eq!(hdr & 0xF0, 0x10);
        // Skip proto name(6)+ver(1)+flags(1)+keepalive(2) = 10
        let (cid, off) = read_mqtt_str(&body, 10);
        let (user, off) = read_mqtt_str(&body, off);
        let (pass, _) = read_mqtt_str(&body, off);
        assert_eq!(cid, "5BMtap5Q3Yq&Yuka-Test1");
        assert!(user.starts_with("Yuka-Test1&5BMtap5Q3Yq;timestamp="));
        assert!(user.ends_with(";cpuId=0123456789abcdef01234567"));
        assert_eq!(pass.len(), 64);

        // Send CONNACK accepted.
        srv.write_all(&[0x20, 0x02, 0x00, 0x00]).await.unwrap();

        // Read SUBSCRIBE (4 topics, QoS 0).
        let (hdr, _) = read_mqtt_packet(&mut srv).await.unwrap();
        assert_eq!(hdr & 0xF0, 0x80);
        srv.write_all(&[0x90, 0x06, 0x00, 0x01, 0, 0, 0, 0]).await.unwrap();

        // Read initial property.post and verify ssh_flag == "0", deviceState == 11, and 9 fwInfo modules.
        let (hdr, body) = read_mqtt_packet(&mut srv).await.unwrap();
        assert_eq!(hdr & 0xF0, 0x30);
        let (topic, _, payload) = parse_publish(0, &body).unwrap();
        assert_eq!(topic, "/sys/5BMtap5Q3Yq/Yuka-Test1/thing/event/property/post");
        let prop_json: Value = serde_json::from_slice(payload).unwrap();
        assert_eq!(prop_json["params"]["deviceState"], 11);
        let net_info = prop_json["params"]["networkInfo"].as_str().unwrap();
        assert!(net_info.contains("\"ssh_flag\":\"0\""));
        let fw_info_str = prop_json["params"]["deviceVersionInfo"].as_str().unwrap();
        let fw_info: Value = serde_json::from_str(fw_info_str).unwrap();
        assert_eq!(fw_info["fwInfo"].as_array().unwrap().len(), 9);
        assert_eq!(fw_info["fwInfo"][0]["t"], "202");

        // Drain 3 device_config_req_event/post messages (code 13, 11, 1).
        for expected_code in [13, 11, 1] {
            let (_, cb) = read_mqtt_packet(&mut srv).await.unwrap();
            let (ct, _, cp) = parse_publish(0, &cb).unwrap();
            assert!(ct.ends_with("/thing/event/device_config_req_event/post"));
            assert_eq!(
                serde_json::from_slice::<Value>(cp).unwrap()["params"]["code"],
                expected_code
            );
        }

        // Test get_attribute_service with stringified outer params matching real cloud RRPC.
        let get_attr = json!({
            "id": "11",
            "params": "{\"id\":\"970\",\"params\":\"[\\\"deviceVersion\\\",\\\"deviceState\\\",\\\"deviceVersionInfo\\\"]\"}"
        });
        srv.write_all(&build_publish(
            "/sys/5BMtap5Q3Yq/Yuka-Test1/rrpc/request/get_attribute_service",
            get_attr.to_string().as_bytes(),
            0,
        ))
        .await
        .unwrap();
        let (_, ab) = read_mqtt_packet(&mut srv).await.unwrap();
        let (at, _, ap) = parse_publish(0, &ab).unwrap();
        assert!(at.ends_with("/rrpc/response/get_attribute_service"));
        let attr_rsp: Value = serde_json::from_slice(ap).unwrap();
        assert_eq!(attr_rsp["data"]["code"], 0);
        assert_eq!(attr_rsp["data"]["data"]["deviceState"], 11);
        assert!(attr_rsp["data"]["data"].get("deviceVersionInfo").is_some());
        assert!(attr_rsp["data"]["data"].get("networkInfo").is_none());

        // Inject benign NavGetHashList RRPC.
        let mut hreq = PbWriter::new();
        hreq.int32(1, 1);
        let mut nav = PbWriter::new();
        nav.message(30, &hreq);
        let mut luba = PbWriter::new();
        luba.uint32(1, 240);
        luba.uint32(2, 7);
        luba.message(11, &nav);
        let rrpc = json!({
            "id": "42",
            "params": { "content": base64_encode(&luba.into_bytes()) }
        });
        srv.write_all(&build_publish(
            "/sys/5BMtap5Q3Yq/Yuka-Test1/rrpc/request/device_protobuf_sync_service",
            rrpc.to_string().as_bytes(),
            0,
        ))
        .await
        .unwrap();

        // Expect RRPC ack + NavGetHashListAck event.
        let (_, b1) = read_mqtt_packet(&mut srv).await.unwrap();
        let (t1, _, p1) = parse_publish(0, &b1).unwrap();
        assert!(t1.ends_with("/rrpc/response/device_protobuf_sync_service"));
        assert_eq!(serde_json::from_slice::<Value>(p1).unwrap()["code"], 200);

        let (_, b2) = read_mqtt_packet(&mut srv).await.unwrap();
        let (t2, _, p2) = parse_publish(0, &b2).unwrap();
        assert!(t2.ends_with("/thing/event/device_protobuf_msg_event/post"));
        let ev_b64 = serde_json::from_slice::<Value>(p2).unwrap()["params"]["content"]
            .as_str()
            .unwrap()
            .to_string();
        let ev_raw = base64_decode(&ev_b64).unwrap();
        let _ = decode_packed_hashes_for_test(&ev_raw);

        // Inject allowed device_config_resp_service code=17 (rain protection).
        let rain_cfg = json!({
            "id": "55",
            "params": { "code": 17, "params": "{\"enable\":true,\"rainTactics\":1}" }
        });
        srv.write_all(&build_publish(
            "/sys/5BMtap5Q3Yq/Yuka-Test1/rrpc/request/device_config_resp_service",
            rain_cfg.to_string().as_bytes(),
            0,
        ))
        .await
        .unwrap();
        let (_, rb) = read_mqtt_packet(&mut srv).await.unwrap();
        let (_, _, rp) = parse_publish(0, &rb).unwrap();
        assert_eq!(serde_json::from_slice::<Value>(rp).unwrap()["code"], 200);
        assert!(backend.lock().await.get_state().settings.rain_protection);

        // Test device_work_service (calculate_work_duration_area).
        let mut calc = PbWriter::new();
        calc.int32(7, 50);
        let mut wsp = PbWriter::new();
        wsp.message(1, &calc);
        let mut invoke = PbWriter::new();
        invoke.string(2, "biz-1");
        invoke.message(5, &wsp);
        let work_req = json!({
            "id": "66",
            "params": { "content": base64_encode(&invoke.into_bytes()) }
        });
        srv.write_all(&build_publish(
            "/sys/5BMtap5Q3Yq/Yuka-Test1/rrpc/request/device_work_service",
            work_req.to_string().as_bytes(),
            0,
        ))
        .await
        .unwrap();
        let (_, wb) = read_mqtt_packet(&mut srv).await.unwrap();
        let (_, _, wp) = parse_publish(0, &wb).unwrap();
        let work_rsp: Value = serde_json::from_slice(wp).unwrap();
        assert_eq!(work_rsp["code"], 200);
        assert!(!work_rsp["data"]["content"].as_str().unwrap().is_empty());

        // Inject SSH backdoor service (code=7), blackbox upload (code=16), and SysOffChipFlash; all blocked.
        for bad_code in [7, 16] {
            let backdoor = json!({"id": "77", "params": {"code": bad_code}});
            srv.write_all(&build_publish(
                "/sys/5BMtap5Q3Yq/Yuka-Test1/rrpc/request/device_config_resp_service",
                backdoor.to_string().as_bytes(),
                0,
            ))
            .await
            .unwrap();
            let (_, b3) = read_mqtt_packet(&mut srv).await.unwrap();
            let (_, _, p3) = parse_publish(0, &b3).unwrap();
            assert_eq!(serde_json::from_slice::<Value>(p3).unwrap()["code"], 403);
        }

        let mut flash = PbWriter::new();
        flash.uint32(1, 1);
        let mut sys = PbWriter::new();
        sys.message(30, &flash);
        let mut bad_luba = PbWriter::new();
        bad_luba.message(10, &sys);
        let bad_rrpc = json!({
            "id": "88",
            "params": { "content": base64_encode(&bad_luba.into_bytes()) }
        });
        srv.write_all(&build_publish(
            "/sys/5BMtap5Q3Yq/Yuka-Test1/rrpc/request/device_protobuf_sync_service",
            bad_rrpc.to_string().as_bytes(),
            0,
        ))
        .await
        .unwrap();
        // Ack for wrapper arrives, inner payload is blocked.
        let _ = read_mqtt_packet(&mut srv).await.unwrap();
        tokio::time::sleep(Duration::from_millis(50)).await;
        assert_eq!(controller.snapshot().blocked_backdoor_attempts, 3);

        // Flip runtime kill switch off -> expects MQTT DISCONNECT.
        controller.set_cloud_enabled(false);
        let (disc_hdr, _) = read_mqtt_packet(&mut srv).await.unwrap();
        assert_eq!(disc_hdr, 0xE0);
        let _ = client_task.await.unwrap();
        assert!(!controller.snapshot().cloud_connected);
        let _ = std::fs::remove_file(&state_file);
    }
}
