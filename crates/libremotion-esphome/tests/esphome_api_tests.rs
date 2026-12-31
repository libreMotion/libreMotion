use libremotion_esphome::entities::{entity_key, OID_BTN_START, OID_MOWER_STATE};
use libremotion_esphome::proto::{
    read_frame, write_frame, FieldValue, ProtoReader, ProtoWriter, MSG_BUTTON_COMMAND_REQUEST,
    MSG_CAMERA_IMAGE_REQUEST, MSG_CAMERA_IMAGE_RESPONSE, MSG_CONNECT_REQUEST, MSG_CONNECT_RESPONSE,
    MSG_DEVICE_INFO_REQUEST, MSG_DEVICE_INFO_RESPONSE, MSG_DISCONNECT_REQUEST,
    MSG_DISCONNECT_RESPONSE, MSG_HELLO_REQUEST, MSG_HELLO_RESPONSE,
    MSG_LIST_ENTITIES_BINARY_SENSOR_RESPONSE, MSG_LIST_ENTITIES_BUTTON_RESPONSE,
    MSG_LIST_ENTITIES_CAMERA_RESPONSE, MSG_LIST_ENTITIES_DONE_RESPONSE,
    MSG_LIST_ENTITIES_NUMBER_RESPONSE, MSG_LIST_ENTITIES_REQUEST,
    MSG_LIST_ENTITIES_SELECT_RESPONSE, MSG_LIST_ENTITIES_SENSOR_RESPONSE,
    MSG_LIST_ENTITIES_SWITCH_RESPONSE, MSG_LIST_ENTITIES_TEXT_SENSOR_RESPONSE, MSG_PING_REQUEST,
    MSG_PING_RESPONSE, MSG_SUBSCRIBE_STATES_REQUEST, MSG_TEXT_SENSOR_STATE_RESPONSE,
};
use libremotion_esphome::{run_esphome_server, EspHomeConfig, SharedBackend};
use libremotion_hw::{HardwareBackend, SimulationBackend};
use libremotion_map::GardenMap;
use std::collections::HashSet;
use std::path::PathBuf;
use std::sync::Arc;
use tokio::net::{TcpListener, TcpStream};
use tokio::sync::Mutex;

fn backup_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("../../firmware/stock/2.3.30.39/garden-backup")
}

#[tokio::test]
async fn esphome_native_api_end_to_end() {
    let garden = GardenMap::load_from_data_dir(backup_dir()).expect("load garden");
    let sim: Box<dyn HardwareBackend> = Box::new(SimulationBackend::new(garden));
    let shared: SharedBackend = Arc::new(Mutex::new(sim));

    let listener = TcpListener::bind("127.0.0.1:0").await.expect("bind");
    let addr = listener.local_addr().unwrap();
    let cfg = EspHomeConfig {
        bind_addr: addr,
        node_name: "libremotion-test".to_string(),
        friendly_name: "LibreMotion Test".to_string(),
        mac_address: "02:4C:4D:00:00:99".to_string(),
        version: "2026.12.0".to_string(),
        webserver_port: 8080,
        compat_hook: None,
        ai_hook: None,
    };

    let server_task = tokio::spawn(run_esphome_server(listener, cfg, shared.clone()));

    let mut client = TcpStream::connect(addr).await.expect("connect");

    // 1. HelloRequest -> HelloResponse
    let mut hw = ProtoWriter::new();
    hw.string(1, "aioesphomeapi-test");
    hw.uint32(2, 1);
    hw.uint32(3, 10);
    write_frame(&mut client, MSG_HELLO_REQUEST, &hw.into_bytes())
        .await
        .unwrap();
    let resp = read_frame(&mut client).await.unwrap().unwrap();
    assert_eq!(resp.msg_type, MSG_HELLO_RESPONSE);

    // 2. ConnectRequest -> ConnectResponse
    write_frame(&mut client, MSG_CONNECT_REQUEST, &[])
        .await
        .unwrap();
    let resp = read_frame(&mut client).await.unwrap().unwrap();
    assert_eq!(resp.msg_type, MSG_CONNECT_RESPONSE);

    // 3. PingRequest -> PingResponse
    write_frame(&mut client, MSG_PING_REQUEST, &[])
        .await
        .unwrap();
    let resp = read_frame(&mut client).await.unwrap().unwrap();
    assert_eq!(resp.msg_type, MSG_PING_RESPONSE);

    // 4. DeviceInfoRequest -> DeviceInfoResponse
    write_frame(&mut client, MSG_DEVICE_INFO_REQUEST, &[])
        .await
        .unwrap();
    let resp = read_frame(&mut client).await.unwrap().unwrap();
    assert_eq!(resp.msg_type, MSG_DEVICE_INFO_RESPONSE);
    let mut r = ProtoReader::new(&resp.payload);
    let mut saw_name = false;
    while let Some((f, v)) = r.next_field().unwrap() {
        if f == 2 {
            if let FieldValue::Bytes(b) = v {
                assert_eq!(std::str::from_utf8(b).unwrap(), "libremotion-test");
                saw_name = true;
            }
        }
    }
    assert!(saw_name);

    // 5. ListEntitiesRequest -> all entity types + Done
    write_frame(&mut client, MSG_LIST_ENTITIES_REQUEST, &[])
        .await
        .unwrap();
    let mut seen_types = HashSet::new();
    loop {
        let f = read_frame(&mut client).await.unwrap().unwrap();
        if f.msg_type == MSG_LIST_ENTITIES_DONE_RESPONSE {
            break;
        }
        seen_types.insert(f.msg_type);
    }
    for expected in [
        MSG_LIST_ENTITIES_BINARY_SENSOR_RESPONSE,
        MSG_LIST_ENTITIES_SENSOR_RESPONSE,
        MSG_LIST_ENTITIES_SWITCH_RESPONSE,
        MSG_LIST_ENTITIES_TEXT_SENSOR_RESPONSE,
        MSG_LIST_ENTITIES_CAMERA_RESPONSE,
        MSG_LIST_ENTITIES_NUMBER_RESPONSE,
        MSG_LIST_ENTITIES_SELECT_RESPONSE,
        MSG_LIST_ENTITIES_BUTTON_RESPONSE,
    ] {
        assert!(
            seen_types.contains(&expected),
            "missing entity list response msg type {}",
            expected
        );
    }

    // 6. SubscribeStatesRequest -> initial state frames
    write_frame(&mut client, MSG_SUBSCRIBE_STATES_REQUEST, &[])
        .await
        .unwrap();
    let mut got_docked_state = false;
    for _ in 0..28 {
        let f = read_frame(&mut client).await.unwrap().unwrap();
        if f.msg_type == MSG_TEXT_SENSOR_STATE_RESPONSE {
            let mut tr = ProtoReader::new(&f.payload);
            let mut key = 0u32;
            let mut st_str = String::new();
            while let Some((field, val)) = tr.next_field().unwrap() {
                match (field, val) {
                    (1, FieldValue::Fixed32(b)) => key = u32::from_le_bytes(b),
                    (2, FieldValue::Bytes(b)) => st_str = String::from_utf8_lossy(b).into_owned(),
                    _ => {}
                }
            }
            if key == entity_key(OID_MOWER_STATE) {
                assert_eq!(st_str, "docked");
                got_docked_state = true;
            }
        }
    }
    assert!(got_docked_state);

    // 7. CameraImageRequest -> chunked PNG ending with done=true
    let mut cw = ProtoWriter::new();
    cw.bool_field(1, true);
    write_frame(&mut client, MSG_CAMERA_IMAGE_REQUEST, &cw.into_bytes())
        .await
        .unwrap();
    let mut png_data = Vec::new();
    loop {
        let f = read_frame(&mut client).await.unwrap().unwrap();
        if f.msg_type != MSG_CAMERA_IMAGE_RESPONSE {
            continue;
        }
        let mut cr = ProtoReader::new(&f.payload);
        let mut done = false;
        while let Some((field, val)) = cr.next_field().unwrap() {
            match (field, val) {
                (2, FieldValue::Bytes(b)) => png_data.extend_from_slice(b),
                (3, FieldValue::Varint(v)) => done = v != 0,
                _ => {}
            }
        }
        if done {
            break;
        }
    }
    assert!(png_data.starts_with(b"\x89PNG\r\n\x1a\n"));
    assert!(png_data.len() > 15_000);

    // 8. ButtonCommandRequest(start_mowing) -> transitions state to mowing
    let mut bw = ProtoWriter::new();
    bw.fixed32(1, entity_key(OID_BTN_START));
    write_frame(&mut client, MSG_BUTTON_COMMAND_REQUEST, &bw.into_bytes())
        .await
        .unwrap();

    let mut saw_mowing = false;
    for _ in 0..40 {
        let f = read_frame(&mut client).await.unwrap().unwrap();
        if f.msg_type == MSG_TEXT_SENSOR_STATE_RESPONSE {
            let mut tr = ProtoReader::new(&f.payload);
            let mut key = 0u32;
            let mut st_str = String::new();
            while let Some((field, val)) = tr.next_field().unwrap() {
                match (field, val) {
                    (1, FieldValue::Fixed32(b)) => key = u32::from_le_bytes(b),
                    (2, FieldValue::Bytes(b)) => st_str = String::from_utf8_lossy(b).into_owned(),
                    _ => {}
                }
            }
            if key == entity_key(OID_MOWER_STATE) && st_str == "mowing" {
                saw_mowing = true;
                break;
            }
        }
    }
    assert!(saw_mowing, "expected mower_state to transition to mowing");

    // 9. DisconnectRequest -> DisconnectResponse
    write_frame(&mut client, MSG_DISCONNECT_REQUEST, &[])
        .await
        .unwrap();
    loop {
        let f = read_frame(&mut client).await.unwrap().unwrap();
        if f.msg_type == MSG_DISCONNECT_RESPONSE {
            break;
        }
    }

    server_task.abort();
}
