use std::net::{Ipv4Addr, SocketAddr, UdpSocket};
use std::time::Duration;

const MDNS_ADDR: Ipv4Addr = Ipv4Addr::new(224, 0, 0, 251);
const MDNS_PORT: u16 = 5353;

#[derive(Debug, Clone)]
pub struct MdnsConfig {
    pub node_name: String,
    pub esphome_port: u16,
    pub mac_address: String,
    pub version: String,
}

/// Lightweight best-effort mDNS responder advertising `<node>._esphomelib._tcp.local.`.
/// Waits for a non-loopback LAN IPv4 address (for example while DHCP is still completing)
/// and retries cleanly if multicast join or bind is temporarily unavailable.
pub async fn run_mdns_responder(config: MdnsConfig) {
    let mcast_dest = SocketAddr::from((MDNS_ADDR, MDNS_PORT));
    let mut logged_waiting = false;

    loop {
        let Some(mut host_ip) = detect_local_ipv4().filter(|ip| !ip.is_loopback() && !ip.is_unspecified()) else {
            if !logged_waiting {
                eprintln!("mdns responder waiting for LAN IPv4 interface...");
                logged_waiting = true;
            }
            tokio::time::sleep(Duration::from_secs(5)).await;
            continue;
        };

        let socket = match bind_mdns_socket() {
            Ok(s) => s,
            Err(e) => {
                if !logged_waiting {
                    eprintln!("mdns responder waiting for LAN IPv4 interface... ({})", e);
                    logged_waiting = true;
                }
                tokio::time::sleep(Duration::from_secs(5)).await;
                continue;
            }
        };

        logged_waiting = false;
        let mut response_pkt = build_announcement_packet(&config, host_ip);
        eprintln!(
            "mdns responder active on {}:{} ({}._esphomelib._tcp.local.)",
            host_ip, MDNS_PORT, config.node_name
        );

        let _ = socket.send_to(&response_pkt, mcast_dest);
        let mut buf = [0u8; 1500];
        let mut announce_tick = tokio::time::interval(Duration::from_secs(60));
        announce_tick.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Skip);

        loop {
            tokio::select! {
                _ = announce_tick.tick() => {
                    match detect_local_ipv4().filter(|ip| !ip.is_loopback() && !ip.is_unspecified()) {
                        Some(new_ip) if new_ip != host_ip => {
                            host_ip = new_ip;
                            response_pkt = build_announcement_packet(&config, host_ip);
                            eprintln!(
                                "mdns responder active on {}:{} ({}._esphomelib._tcp.local.)",
                                host_ip, MDNS_PORT, config.node_name
                            );
                            if socket.join_multicast_v4(&MDNS_ADDR, &Ipv4Addr::UNSPECIFIED).is_err() {
                                break;
                            }
                        }
                        None => break,
                        _ => {}
                    }
                    if socket.send_to(&response_pkt, mcast_dest).is_err() {
                        break;
                    }
                }
                _ = tokio::time::sleep(Duration::from_millis(250)) => {
                    while let Ok((n, _src)) = socket.recv_from(&mut buf) {
                        if n >= 12 && is_esphomelib_query(&buf[..n], &config.node_name) {
                            let _ = socket.send_to(&response_pkt, mcast_dest);
                        }
                    }
                }
            }
        }
    }
}

fn bind_mdns_socket() -> std::io::Result<UdpSocket> {
    let sock = UdpSocket::bind(("0.0.0.0", MDNS_PORT))?;
    sock.set_nonblocking(true)?;
    sock.set_multicast_loop_v4(true)?;
    sock.join_multicast_v4(&MDNS_ADDR, &Ipv4Addr::UNSPECIFIED)?;
    Ok(sock)
}

fn detect_local_ipv4() -> Option<Ipv4Addr> {
    let probe = UdpSocket::bind("0.0.0.0:0").ok()?;
    probe.connect("1.1.1.1:80").ok()?;
    match probe.local_addr().ok()? {
        SocketAddr::V4(v4) => Some(*v4.ip()),
        _ => None,
    }
}

fn is_esphomelib_query(pkt: &[u8], node_name: &str) -> bool {
    if pkt.len() < 12 {
        return false;
    }
    let flags = u16::from_be_bytes([pkt[2], pkt[3]]);
    if flags & 0x8000 != 0 {
        return false; // response, not query
    }
    let lower = String::from_utf8_lossy(&pkt[12..]).to_ascii_lowercase();
    lower.contains("_esphomelib") || lower.contains(&node_name.to_ascii_lowercase())
}

fn encode_dns_name(name: &str, out: &mut Vec<u8>) {
    for label in name.trim_end_matches('.').split('.') {
        if label.is_empty() {
            continue;
        }
        out.push(label.len() as u8);
        out.extend_from_slice(label.as_bytes());
    }
    out.push(0);
}

fn write_rr(name: &str, rtype: u16, rclass: u16, ttl: u32, rdata: &[u8], out: &mut Vec<u8>) {
    encode_dns_name(name, out);
    out.extend_from_slice(&rtype.to_be_bytes());
    out.extend_from_slice(&rclass.to_be_bytes());
    out.extend_from_slice(&ttl.to_be_bytes());
    out.extend_from_slice(&(rdata.len() as u16).to_be_bytes());
    out.extend_from_slice(rdata);
}

pub fn build_announcement_packet(cfg: &MdnsConfig, ip: Ipv4Addr) -> Vec<u8> {
    let service = "_esphomelib._tcp.local";
    let instance = format!("{}._esphomelib._tcp.local", cfg.node_name);
    let host = format!("{}.local", cfg.node_name);

    let mut pkt = Vec::with_capacity(384);
    // DNS Header: id=0, flags=0x8400 (QR + AA), qdcount=0, ancount=4
    pkt.extend_from_slice(&0u16.to_be_bytes());
    pkt.extend_from_slice(&0x8400u16.to_be_bytes());
    pkt.extend_from_slice(&0u16.to_be_bytes());
    pkt.extend_from_slice(&4u16.to_be_bytes());
    pkt.extend_from_slice(&0u16.to_be_bytes());
    pkt.extend_from_slice(&0u16.to_be_bytes());

    // PTR _esphomelib._tcp.local -> <node>._esphomelib._tcp.local
    let mut ptr_data = Vec::new();
    encode_dns_name(&instance, &mut ptr_data);
    write_rr(service, 12, 0x0001, 120, &ptr_data, &mut pkt);

    // SRV <node>._esphomelib._tcp.local -> <node>.local:port
    let mut srv_data = Vec::new();
    srv_data.extend_from_slice(&0u16.to_be_bytes()); // priority
    srv_data.extend_from_slice(&0u16.to_be_bytes()); // weight
    srv_data.extend_from_slice(&cfg.esphome_port.to_be_bytes());
    encode_dns_name(&host, &mut srv_data);
    write_rr(&instance, 33, 0x8001, 120, &srv_data, &mut pkt);

    // TXT metadata expected by Home Assistant ESPHome discovery.
    let txts = [
        format!("version={}", cfg.version),
        format!("mac={}", cfg.mac_address.replace(':', "").to_ascii_lowercase()),
        "platform=POSIX".to_string(),
        "board=d-robotics-x5m".to_string(),
        "network=wifi".to_string(),
        "api_encryption_supported=false".to_string(),
    ];
    let mut txt_data = Vec::new();
    for t in &txts {
        txt_data.push(t.len() as u8);
        txt_data.extend_from_slice(t.as_bytes());
    }
    write_rr(&instance, 16, 0x8001, 120, &txt_data, &mut pkt);

    // A <node>.local -> IPv4
    write_rr(&host, 1, 0x8001, 120, &ip.octets(), &mut pkt);
    pkt
}
