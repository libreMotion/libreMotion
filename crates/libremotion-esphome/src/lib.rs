pub mod entities;
pub mod mdns;
pub mod mqtt;
pub mod proto;
pub mod server;

pub use entities::{entity_key, EntityCatalog};
pub use mdns::{run_mdns_responder, MdnsConfig};
pub use mqtt::{run_mqtt_bridge, MqttConfig};
pub use proto::{decode_frame, encode_frame, Frame, ProtoReader, ProtoWriter};
pub use server::{
    run_esphome_server, AiBridgeHook, CompatBridgeHook, EspHomeConfig, SharedBackend,
};
