use std::fs;
use std::io::{ErrorKind, Read, Write};
use std::net::{IpAddr, Ipv4Addr, SocketAddr, TcpStream, UdpSocket};
use std::path::Path;
use std::thread;
use std::time::Duration;

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HealthProbeConfig {
    pub interface: String,
    pub ssh_port: Option<u16>,
    pub http_port: Option<u16>,
    pub tcp_ports: Vec<u16>,
    pub timeout: Duration,
    pub local_only: bool,
}

impl Default for HealthProbeConfig {
    fn default() -> Self {
        Self {
            interface: "wlan0".to_string(),
            ssh_port: Some(22),
            http_port: Some(8080),
            tcp_ports: vec![6053],
            timeout: Duration::from_millis(1500),
            local_only: false,
        }
    }
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub struct HealthProbeReport {
    pub interface: String,
    pub local_ip: Ipv4Addr,
    pub gateway_ip: Ipv4Addr,
    pub gateway_proof: String,
    pub verified_ports: Vec<u16>,
}

/// Parse Linux `/proc/net/route` and return the default IPv4 gateway for `iface`.
pub fn parse_proc_net_route_default_gw(contents: &str, iface: &str) -> Option<Ipv4Addr> {
    for line in contents.lines().skip(1) {
        let fields: Vec<&str> = line.split_whitespace().collect();
        if fields.len() < 8 {
            continue;
        }
        if fields[0] != iface {
            continue;
        }
        if fields[1] != "00000000" || fields[7] != "00000000" {
            continue;
        }
        let flags = u32::from_str_radix(fields[3], 16).ok()?;
        // RTF_UP (0x1) | RTF_GATEWAY (0x2)
        if (flags & 0x0003) != 0x0003 {
            continue;
        }
        let gw_raw = u32::from_str_radix(fields[2], 16).ok()?;
        let b = gw_raw.to_le_bytes();
        let gw = Ipv4Addr::new(b[0], b[1], b[2], b[3]);
        if gw.is_unspecified() {
            continue;
        }
        return Some(gw);
    }
    None
}

/// Parse Linux `/proc/net/arp` and return a completed (`ATF_COM`) MAC for `ip` on `iface`.
pub fn parse_proc_net_arp_completed_mac(
    contents: &str,
    ip: Ipv4Addr,
    iface: &str,
) -> Option<String> {
    let target_ip = ip.to_string();
    for line in contents.lines().skip(1) {
        let fields: Vec<&str> = line.split_whitespace().collect();
        if fields.len() < 6 {
            continue;
        }
        if fields[0] != target_ip || fields[5] != iface {
            continue;
        }
        let flags_hex = fields[2].trim_start_matches("0x").trim_start_matches("0X");
        let flags = u32::from_str_radix(flags_hex, 16).ok()?;
        // ATF_COM (0x2)
        if (flags & 0x2) == 0 {
            continue;
        }
        let mac = fields[3];
        if mac == "00:00:00:00:00:00" || !mac.contains(':') {
            continue;
        }
        return Some(mac.to_string());
    }
    None
}

/// Connect to an SSH listener and require an `SSH-2.0-` greeting banner.
pub fn verify_ssh_banner(addr: SocketAddr, timeout: Duration) -> Result<String, String> {
    let mut stream = TcpStream::connect_timeout(&addr, timeout)
        .map_err(|e| format!("ssh connect {}: {}", addr, e))?;
    stream
        .set_read_timeout(Some(timeout))
        .map_err(|e| format!("ssh set_read_timeout: {}", e))?;
    let mut buf = [0u8; 128];
    let n = stream
        .read(&mut buf)
        .map_err(|e| format!("ssh read banner {}: {}", addr, e))?;
    let banner = String::from_utf8_lossy(&buf[..n]).trim().to_string();
    if !banner.starts_with("SSH-2.0-") {
        return Err(format!("unexpected ssh banner from {}: {:?}", addr, banner));
    }
    Ok(banner)
}

/// Issue a minimal HTTP/1.0 GET request and require a `200` status line.
pub fn verify_http_status_ok(addr: SocketAddr, path: &str, timeout: Duration) -> Result<(), String> {
    let mut stream = TcpStream::connect_timeout(&addr, timeout)
        .map_err(|e| format!("http connect {}: {}", addr, e))?;
    stream
        .set_read_timeout(Some(timeout))
        .map_err(|e| format!("http set_read_timeout: {}", e))?;
    stream
        .set_write_timeout(Some(timeout))
        .map_err(|e| format!("http set_write_timeout: {}", e))?;
    let req = format!(
        "GET {} HTTP/1.0\r\nHost: 127.0.0.1\r\nConnection: close\r\n\r\n",
        path
    );
    stream
        .write_all(req.as_bytes())
        .map_err(|e| format!("http write {}: {}", addr, e))?;
    let mut buf = [0u8; 256];
    let n = stream
        .read(&mut buf)
        .map_err(|e| format!("http read {}: {}", addr, e))?;
    let resp = String::from_utf8_lossy(&buf[..n]);
    let status_line = resp.lines().next().unwrap_or("");
    if !status_line.starts_with("HTTP/1.0 200") && !status_line.starts_with("HTTP/1.1 200") {
        return Err(format!(
            "unexpected http status from {}{}: {:?}",
            addr, path, status_line
        ));
    }
    Ok(())
}

/// Verify a local TCP listener accepts connections.
pub fn verify_tcp_listen(addr: SocketAddr, timeout: Duration) -> Result<(), String> {
    TcpStream::connect_timeout(&addr, timeout)
        .map(|_| ())
        .map_err(|e| format!("tcp connect {}: {}", addr, e))
}

fn is_valid_lan_ip(ip: Ipv4Addr) -> bool {
    let o = ip.octets();
    if ip.is_unspecified() || ip.is_loopback() {
        return false;
    }
    // Reject link-local (169.254.0.0/16) and the LiDAR static link (169.1.1.0/24).
    if o[0] == 169 && o[1] == 254 {
        return false;
    }
    if o[0] == 169 && o[1] == 1 && o[2] == 1 {
        return false;
    }
    true
}

fn prove_gateway_reachability(gateway_ip: Ipv4Addr, iface: &str) -> Result<String, String> {
    let tcp_timeout = Duration::from_millis(1000);
    for port in [80u16, 53u16] {
        let addr = SocketAddr::new(IpAddr::V4(gateway_ip), port);
        match TcpStream::connect_timeout(&addr, tcp_timeout) {
            Ok(_) => return Ok(format!("tcp-connected:{}:{}", gateway_ip, port)),
            Err(e) if e.kind() == ErrorKind::ConnectionRefused => {
                return Ok(format!("tcp-rst:{}:{}", gateway_ip, port));
            }
            Err(_) => {}
        }
    }

    // Fallback when router firewall drops TCP 80/53: emit 1-byte UDP probe to trigger ARP.
    if let Ok(sock) = UdpSocket::bind("0.0.0.0:0") {
        let _ = sock.send_to(&[0u8], SocketAddr::new(IpAddr::V4(gateway_ip), 33434));
    }
    thread::sleep(Duration::from_millis(300));

    let arp = fs::read_to_string("/proc/net/arp")
        .map_err(|e| format!("read /proc/net/arp: {}", e))?;
    if let Some(mac) = parse_proc_net_arp_completed_mac(&arp, gateway_ip, iface) {
        return Ok(format!("arp-mac={}", mac));
    }

    Err(format!(
        "gateway {} unreachable on {} (no TCP SYN-ACK/RST on 80/53 and no completed ARP entry)",
        gateway_ip, iface
    ))
}

fn verify_local_services(cfg: &HealthProbeConfig) -> Result<Vec<u16>, String> {
    let loopback = IpAddr::V4(Ipv4Addr::LOCALHOST);
    let mut verified_ports = Vec::new();

    if let Some(ssh_port) = cfg.ssh_port {
        let addr = SocketAddr::new(loopback, ssh_port);
        verify_ssh_banner(addr, cfg.timeout)?;
        verified_ports.push(ssh_port);
    }

    if let Some(http_port) = cfg.http_port {
        let addr = SocketAddr::new(loopback, http_port);
        verify_http_status_ok(addr, "/api/status", cfg.timeout)?;
        verified_ports.push(http_port);
    }

    for &port in &cfg.tcp_ports {
        let addr = SocketAddr::new(loopback, port);
        verify_tcp_listen(addr, cfg.timeout)?;
        verified_ports.push(port);
    }

    Ok(verified_ports)
}

/// Run end-to-end Linux network, gateway reachability, and local daemon readiness checks.
pub fn run_linux_health_probe(cfg: &HealthProbeConfig) -> Result<HealthProbeReport, String> {
    if cfg.local_only {
        let verified_ports = verify_local_services(cfg)?;
        return Ok(HealthProbeReport {
            interface: "lo".to_string(),
            local_ip: Ipv4Addr::LOCALHOST,
            gateway_ip: Ipv4Addr::LOCALHOST,
            gateway_proof: "local-only".to_string(),
            verified_ports,
        });
    }

    let net_dir = Path::new("/sys/class/net").join(&cfg.interface);
    if !net_dir.exists() {
        return Err(format!("interface {} does not exist", cfg.interface));
    }

    if let Ok(carrier) = fs::read_to_string(net_dir.join("carrier")) {
        if carrier.trim() == "0" {
            return Err(format!("interface {} carrier is 0", cfg.interface));
        }
    }
    if let Ok(operstate) = fs::read_to_string(net_dir.join("operstate")) {
        if operstate.trim() == "down" {
            return Err(format!("interface {} operstate is down", cfg.interface));
        }
    }

    let routes = fs::read_to_string("/proc/net/route")
        .map_err(|e| format!("read /proc/net/route: {}", e))?;
    let gateway_ip = parse_proc_net_route_default_gw(&routes, &cfg.interface)
        .ok_or_else(|| format!("no default IPv4 gateway found on {}", cfg.interface))?;

    let udp = UdpSocket::bind("0.0.0.0:0").map_err(|e| format!("udp bind: {}", e))?;
    udp.connect(SocketAddr::new(IpAddr::V4(gateway_ip), 53))
        .map_err(|e| format!("udp connect gateway {}: {}", gateway_ip, e))?;
    let local_ip = match udp
        .local_addr()
        .map_err(|e| format!("udp local_addr: {}", e))?
        .ip()
    {
        IpAddr::V4(v4) => v4,
        other => return Err(format!("expected IPv4 local addr, got {}", other)),
    };
    if !is_valid_lan_ip(local_ip) {
        return Err(format!(
            "rejected non-LAN local IP {} on {}",
            local_ip, cfg.interface
        ));
    }

    let gateway_proof = prove_gateway_reachability(gateway_ip, &cfg.interface)?;
    let verified_ports = verify_local_services(cfg)?;

    Ok(HealthProbeReport {
        interface: cfg.interface.clone(),
        local_ip,
        gateway_ip,
        gateway_proof,
        verified_ports,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::net::TcpListener;

    #[test]
    fn parses_proc_net_route_default_gw() {
        let sample = "\
Iface\tDestination\tGateway\tFlags\tRefCnt\tUse\tMetric\tMask\tMTU\tWindow\tIRTT
eth0\t00000000\t010101A9\t0003\t0\t0\t100\t00000000\t0\t0\t0
wlan0\t000110AC\t00000000\t0001\t0\t0\t600\t00FFFFFF\t0\t0\t0
wlan0\t00000000\t010110AC\t0003\t0\t0\t600\t00000000\t0\t0\t0
";
        assert_eq!(
            parse_proc_net_route_default_gw(sample, "wlan0"),
            Some(Ipv4Addr::new(172, 16, 1, 1))
        );
        assert_eq!(parse_proc_net_route_default_gw(sample, "eth1"), None);

        let down_route = "\
Iface\tDestination\tGateway\tFlags\tRefCnt\tUse\tMetric\tMask\tMTU\tWindow\tIRTT
wlan0\t00000000\t010110AC\t0001\t0\t0\t600\t00000000\t0\t0\t0
";
        assert_eq!(parse_proc_net_route_default_gw(down_route, "wlan0"), None);
    }

    #[test]
    fn parses_proc_net_arp_completed_mac() {
        let sample = "\
IP address       HW type     Flags       HW address            Mask     Device
172.16.1.1       0x1         0x0         00:00:00:00:00:00     *        wlan0
172.16.1.1       0x1         0x2         aa:bb:cc:dd:ee:ff     *        eth0
172.16.1.1       0x1         0x2         11:22:33:44:55:66     *        wlan0
";
        assert_eq!(
            parse_proc_net_arp_completed_mac(sample, Ipv4Addr::new(172, 16, 1, 1), "wlan0"),
            Some("11:22:33:44:55:66".to_string())
        );

        let incomplete = "\
IP address       HW type     Flags       HW address            Mask     Device
172.16.1.1       0x1         0x0         11:22:33:44:55:66     *        wlan0
";
        assert_eq!(
            parse_proc_net_arp_completed_mac(incomplete, Ipv4Addr::new(172, 16, 1, 1), "wlan0"),
            None
        );
    }

    #[test]
    fn verifies_ssh_banner_and_http_200() {
        let ssh_listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let ssh_addr = ssh_listener.local_addr().unwrap();
        let ssh_thread = thread::spawn(move || {
            let (mut s, _) = ssh_listener.accept().unwrap();
            s.write_all(b"SSH-2.0-OpenSSH_9.9\r\n").unwrap();
        });
        let banner = verify_ssh_banner(ssh_addr, Duration::from_secs(2)).unwrap();
        assert_eq!(banner, "SSH-2.0-OpenSSH_9.9");
        ssh_thread.join().unwrap();

        let bad_ssh = TcpListener::bind("127.0.0.1:0").unwrap();
        let bad_ssh_addr = bad_ssh.local_addr().unwrap();
        let bad_ssh_thread = thread::spawn(move || {
            let (mut s, _) = bad_ssh.accept().unwrap();
            s.write_all(b"NOT-SSH\r\n").unwrap();
        });
        assert!(verify_ssh_banner(bad_ssh_addr, Duration::from_secs(2)).is_err());
        bad_ssh_thread.join().unwrap();

        let http_listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_addr = http_listener.local_addr().unwrap();
        let http_thread = thread::spawn(move || {
            let (mut s, _) = http_listener.accept().unwrap();
            let mut req_buf = [0u8; 256];
            let _ = s.read(&mut req_buf).unwrap();
            s.write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\n{}")
                .unwrap();
        });
        verify_http_status_ok(http_addr, "/api/status", Duration::from_secs(2)).unwrap();
        http_thread.join().unwrap();

        let http_500 = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_500_addr = http_500.local_addr().unwrap();
        let http_500_thread = thread::spawn(move || {
            let (mut s, _) = http_500.accept().unwrap();
            let mut req_buf = [0u8; 256];
            let _ = s.read(&mut req_buf).unwrap();
            s.write_all(b"HTTP/1.1 500 Internal Server Error\r\n\r\n")
                .unwrap();
        });
        assert!(verify_http_status_ok(http_500_addr, "/api/status", Duration::from_secs(2)).is_err());
        http_500_thread.join().unwrap();
    }

    #[test]
    fn local_only_health_probe_verifies_loopback_services() {
        let ssh_listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let ssh_port = ssh_listener.local_addr().unwrap().port();
        let ssh_thread = thread::spawn(move || {
            let (mut s, _) = ssh_listener.accept().unwrap();
            s.write_all(b"SSH-2.0-OpenSSH_9.9\r\n").unwrap();
        });

        let http_listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let http_port = http_listener.local_addr().unwrap().port();
        let http_thread = thread::spawn(move || {
            let (mut s, _) = http_listener.accept().unwrap();
            let mut req_buf = [0u8; 256];
            let _ = s.read(&mut req_buf).unwrap();
            s.write_all(b"HTTP/1.1 200 OK\r\nContent-Length: 2\r\n\r\n{}")
                .unwrap();
        });

        let tcp_listener = TcpListener::bind("127.0.0.1:0").unwrap();
        let tcp_port = tcp_listener.local_addr().unwrap().port();
        let tcp_thread = thread::spawn(move || {
            let (_s, _) = tcp_listener.accept().unwrap();
        });

        let cfg = HealthProbeConfig {
            interface: "nonexistent0".to_string(),
            ssh_port: Some(ssh_port),
            http_port: Some(http_port),
            tcp_ports: vec![tcp_port],
            timeout: Duration::from_secs(2),
            local_only: true,
        };
        let rep = run_linux_health_probe(&cfg).unwrap();
        assert_eq!(rep.interface, "lo");
        assert_eq!(rep.local_ip, Ipv4Addr::LOCALHOST);
        assert_eq!(rep.gateway_ip, Ipv4Addr::LOCALHOST);
        assert_eq!(rep.gateway_proof, "local-only");
        assert_eq!(rep.verified_ports, vec![ssh_port, http_port, tcp_port]);

        ssh_thread.join().unwrap();
        http_thread.join().unwrap();
        tcp_thread.join().unwrap();
    }
}
