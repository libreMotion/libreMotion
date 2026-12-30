use serde::Deserialize;
use std::fs;
use std::os::unix::fs::PermissionsExt;
use std::path::Path;

#[derive(Debug, Clone, Deserialize)]
pub struct DeclarativeWifiNetwork {
    pub ssid: String,
    #[serde(default)]
    pub psk_file: Option<std::path::PathBuf>,
}

#[derive(Debug, Deserialize)]
struct WifiListFile {
    #[serde(default)]
    wifi_list: Vec<WifiEntry>,
}

#[derive(Debug, Deserialize)]
struct WifiEntry {
    ssid: String,
    #[serde(default)]
    password: String,
    #[serde(default = "default_encryption")]
    encryption: i64,
}

fn default_encryption() -> i64 {
    1
}

fn escape_wpa_quoted(s: &str) -> String {
    let mut out = String::with_capacity(s.len());
    for ch in s.chars() {
        match ch {
            '\\' => out.push_str("\\\\"),
            '"' => out.push_str("\\\""),
            _ => out.push(ch),
        }
    }
    out
}

fn format_ssid_field(ssid: &str) -> String {
    let printable_ascii = ssid.bytes().all(|b| (0x20..=0x7e).contains(&b));
    if printable_ascii {
        format!("\"{}\"", escape_wpa_quoted(ssid))
    } else {
        let mut hex = String::with_capacity(ssid.len() * 2);
        for b in ssid.bytes() {
            hex.push_str(&format!("{:02x}", b));
        }
        hex
    }
}

/// Normalize a `wpa_supplicant.conf` override file (including raw `wpa_passphrase` output):
/// strips commented `#psk=` plaintext lines, updates legacy `/var/run/wpa_supplicant` paths,
/// prepends missing top-level directives (`ctrl_interface`, `ap_scan`, `country`), and ensures
/// every `network={` block includes `scan_ssid=1` for 5 GHz discovery.
fn normalize_wpa_override(raw: &str, country: &str) -> String {
    let mut has_ctrl = false;
    let mut has_ap_scan = false;
    let mut has_country = false;
    let mut in_network = false;
    let mut has_scan_ssid = false;
    let mut body = Vec::new();

    for line in raw.lines() {
        let trimmed = line.trim();
        if trimmed.starts_with("#psk=") {
            continue;
        }

        if !in_network {
            if !trimmed.starts_with('#') {
                if trimmed.starts_with("ctrl_interface=") {
                    has_ctrl = true;
                    if trimmed == "ctrl_interface=/var/run/wpa_supplicant" {
                        body.push("ctrl_interface=/run/wpa_supplicant".to_string());
                        continue;
                    }
                    if let Some(rest) = line.strip_prefix("ctrl_interface=/var/run/wpa_supplicant")
                    {
                        if rest.starts_with(char::is_whitespace) {
                            body.push(format!("ctrl_interface=/run/wpa_supplicant{}", rest));
                            continue;
                        }
                    }
                } else if trimmed.starts_with("ap_scan=") {
                    has_ap_scan = true;
                } else if trimmed.starts_with("country=") {
                    has_country = true;
                }
            }

            if trimmed.starts_with("network={") {
                if trimmed.ends_with('}') && trimmed.len() > "network={}".len() {
                    if !trimmed.contains("scan_ssid=") {
                        let inner = trimmed.strip_suffix('}').unwrap_or(trimmed).trim_end();
                        body.push(format!("{} scan_ssid=1 }}", inner));
                    } else {
                        body.push(line.to_string());
                    }
                    continue;
                }
                in_network = true;
                has_scan_ssid = trimmed.contains("scan_ssid=");
            }
            body.push(line.to_string());
        } else {
            if !trimmed.starts_with('#') && trimmed.contains("scan_ssid=") {
                has_scan_ssid = true;
            }
            if trimmed.starts_with('}') {
                if !has_scan_ssid {
                    body.push("  scan_ssid=1".to_string());
                }
                in_network = false;
                has_scan_ssid = false;
            }
            body.push(line.to_string());
        }
    }

    let cc = country.trim().to_ascii_uppercase();
    let mut header = Vec::new();
    if !has_ctrl {
        header.push("ctrl_interface=/run/wpa_supplicant".to_string());
    }
    if !has_ap_scan {
        header.push("ap_scan=1".to_string());
    }
    if !has_country && !cc.is_empty() {
        header.push(format!("country={}", cc));
    }

    let mut out = String::new();
    for h in &header {
        out.push_str(h);
        out.push('\n');
    }
    if !header.is_empty() && !body.is_empty() && !body[0].trim().is_empty() {
        out.push('\n');
    }
    for b in body {
        out.push_str(&b);
        out.push('\n');
    }
    out
}

/// Build a `wpa_supplicant.conf` string from (in precedence order):
/// 1. Declarative NixOS networks JSON (`ssid` + optional runtime `psk_file`, e.g. from `sops-nix`)
/// 2. Explicit `wpa_supplicant.conf` override file containing `ssid=`
/// 3. Mammotion's stock `/usr/config/wifi_list.json`
///
/// Returns `(content, redacted_source)`.
pub fn build_wpa_supplicant_conf_with_declarative(
    declarative_json: Option<&Path>,
    wpa_conf_override: Option<&Path>,
    wifi_list_json: Option<&Path>,
    country: &str,
) -> Result<(String, String), String> {
    if let Some(decl_path) = declarative_json {
        if decl_path.exists() {
            let raw = fs::read_to_string(decl_path)
                .map_err(|e| format!("read declarative wifi {}: {}", decl_path.display(), e))?;
            let networks: Vec<DeclarativeWifiNetwork> = serde_json::from_str(&raw)
                .map_err(|e| format!("parse declarative wifi {}: {}", decl_path.display(), e))?;

            let cc = country.trim().to_ascii_uppercase();
            let mut out = String::new();
            out.push_str("ctrl_interface=/run/wpa_supplicant\n");
            out.push_str("ap_scan=1\n");
            if !cc.is_empty() {
                out.push_str(&format!("country={}\n", cc));
            }

            let mut count = 0usize;
            for entry in networks {
                if entry.ssid.is_empty() {
                    continue;
                }
                let secret = match &entry.psk_file {
                    Some(psk_path) => {
                        let s = fs::read_to_string(psk_path).map_err(|e| {
                            format!("read psk_file {}: {}", psk_path.display(), e)
                        })?;
                        s.trim_end_matches(&['\r', '\n'][..]).to_string()
                    }
                    None => String::new(),
                };
                out.push_str("\nnetwork={\n");
                out.push_str(&format!("  ssid={}\n", format_ssid_field(&entry.ssid)));
                if secret.is_empty() {
                    out.push_str("  key_mgmt=NONE\n");
                } else if secret.len() == 64 && secret.bytes().all(|b| b.is_ascii_hexdigit()) {
                    out.push_str(&format!("  psk={}\n", secret));
                    out.push_str("  key_mgmt=WPA-PSK\n");
                } else {
                    out.push_str(&format!("  psk=\"{}\"\n", escape_wpa_quoted(&secret)));
                    out.push_str("  key_mgmt=WPA-PSK\n");
                }
                out.push_str("  scan_ssid=1\n");
                out.push_str("}\n");
                count += 1;
            }

            if count > 0 {
                return Ok((
                    out,
                    format!("declarative:{} (networks={})", decl_path.display(), count),
                ));
            }
        }
    }

    if let Some(ov_path) = wpa_conf_override {
        if ov_path.exists() {
            let text = fs::read_to_string(ov_path)
                .map_err(|e| format!("read override {}: {}", ov_path.display(), e))?;
            if text.contains("ssid=") {
                return Ok((
                    normalize_wpa_override(&text, country),
                    format!("override:{}", ov_path.display()),
                ));
            }
        }
    }

    let list_path = wifi_list_json
        .ok_or_else(|| "no valid wpa_supplicant override and no wifi_list.json path".to_string())?;
    let raw = fs::read_to_string(list_path)
        .map_err(|e| format!("read wifi_list {}: {}", list_path.display(), e))?;
    let parsed: WifiListFile = serde_json::from_str(&raw)
        .map_err(|e| format!("parse wifi_list {}: {}", list_path.display(), e))?;

    let cc = country.trim().to_ascii_uppercase();
    let mut out = String::new();
    out.push_str("ctrl_interface=/run/wpa_supplicant\n");
    out.push_str("ap_scan=1\n");
    if !cc.is_empty() {
        out.push_str(&format!("country={}\n", cc));
    }

    let mut count = 0usize;
    let mut encrypted_entries = 0usize;
    for entry in parsed.wifi_list {
        if entry.ssid.is_empty() {
            continue;
        }
        out.push_str("\nnetwork={\n");
        out.push_str(&format!("  ssid={}\n", format_ssid_field(&entry.ssid)));
        if entry.encryption == 0 || entry.password.is_empty() {
            out.push_str("  key_mgmt=NONE\n");
        } else if entry.password.len() == 64
            && entry.password.bytes().all(|b| b.is_ascii_hexdigit())
        {
            out.push_str(&format!("  psk={}\n", entry.password));
            out.push_str("  key_mgmt=WPA-PSK\n");
        } else {
            if entry.password.len() == 32 && entry.password.bytes().all(|b| b.is_ascii_hexdigit()) {
                encrypted_entries += 1;
            }
            out.push_str(&format!("  psk=\"{}\"\n", escape_wpa_quoted(&entry.password)));
            out.push_str("  key_mgmt=WPA-PSK\n");
        }
        out.push_str("  scan_ssid=1\n");
        out.push_str("}\n");
        count += 1;
    }

    if count == 0 {
        return Err(format!(
            "no valid Wi-Fi networks found in {}",
            list_path.display()
        ));
    }

    let source = if encrypted_entries > 0 {
        format!(
            "wifi_list:{} (networks={}, encrypted_entries={})",
            list_path.display(),
            count,
            encrypted_entries
        )
    } else {
        format!("wifi_list:{} (networks={})", list_path.display(), count)
    };
    Ok((out, source))
}

/// Build a `wpa_supplicant.conf` string from either an explicit override file containing `ssid=`
/// or Mammotion's stock `/usr/config/wifi_list.json`. Returns `(content, redacted_source)`.
pub fn build_wpa_supplicant_conf(
    wpa_conf_override: Option<&Path>,
    wifi_list_json: Option<&Path>,
    country: &str,
) -> Result<(String, String), String> {
    build_wpa_supplicant_conf_with_declarative(None, wpa_conf_override, wifi_list_json, country)
}

/// Write a `wpa_supplicant.conf` file with mode `0600`.
pub fn write_wpa_supplicant_conf(out_path: &Path, content: &str) -> Result<(), String> {
    if let Some(parent) = out_path.parent() {
        if !parent.as_os_str().is_empty() {
            fs::create_dir_all(parent)
                .map_err(|e| format!("create dir {}: {}", parent.display(), e))?;
        }
    }
    fs::write(out_path, content).map_err(|e| format!("write {}: {}", out_path.display(), e))?;
    fs::set_permissions(out_path, fs::Permissions::from_mode(0o600))
        .map_err(|e| format!("chmod 0600 {}: {}", out_path.display(), e))?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{SystemTime, UNIX_EPOCH};

    fn tmp_path(name: &str) -> std::path::PathBuf {
        let nonce = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        std::env::temp_dir().join(format!("libremotion_wifi_{}_{}", name, nonce))
    }

    #[test]
    fn generates_from_stock_wifi_list_and_skips_empty_stub() {
        let stub = tmp_path("stub.conf");
        let list = tmp_path("wifi_list.json");
        fs::write(
            &stub,
            "ctrl_interface=/var/run/wpa_supplicant\nap_scan=1\n\nnetwork={\n  key_mgmt=NONE\n}\n",
        )
        .unwrap();
        fs::write(
            &list,
            r#"{
                "wifi_enble": 1,
                "wifi_list": [
                    { "ssid": "TestNet", "password": "pw\"with\\slash", "encryption": 1, "wifi_mesh": 1 }
                ]
            }"#,
        )
        .unwrap();

        let (conf, src) = build_wpa_supplicant_conf(Some(&stub), Some(&list), "de").unwrap();
        assert!(src.starts_with("wifi_list:"));
        assert!(conf.contains("country=DE\n"));
        assert!(conf.contains("ssid=\"TestNet\"\n"));
        assert!(conf.contains("psk=\"pw\\\"with\\\\slash\"\n"));
        assert!(conf.contains("key_mgmt=WPA-PSK\n"));
        assert!(conf.contains("scan_ssid=1\n"));

        let out = tmp_path("out.conf");
        write_wpa_supplicant_conf(&out, &conf).unwrap();
        let mode = fs::metadata(&out).unwrap().permissions().mode() & 0o777;
        assert_eq!(mode, 0o600);

        let _ = fs::remove_file(&stub);
        let _ = fs::remove_file(&list);
        let _ = fs::remove_file(&out);
    }

    #[test]
    fn honors_override_with_ssid_and_handles_hex_psk_and_utf8_ssid() {
        let ov = tmp_path("ov.conf");
        let list = tmp_path("list2.json");
        fs::write(&ov, "network={\n  ssid=\"Override\"\n  key_mgmt=NONE\n}\n").unwrap();
        fs::write(&list, "{}").unwrap();

        let (conf, src) = build_wpa_supplicant_conf(Some(&ov), Some(&list), "DE").unwrap();
        assert!(src.starts_with("override:"));
        assert!(conf.contains("ssid=\"Override\""));

        let psk64 = "0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef";
        fs::write(
            &list,
            format!(
                r#"{{"wifi_list":[{{"ssid":"Garten\u00e4","password":"{}","encryption":1}},{{"ssid":"OpenNet","password":"","encryption":0}}]}}"#,
                psk64
            ),
        )
        .unwrap();
        let (conf2, _) = build_wpa_supplicant_conf(None, Some(&list), "DE").unwrap();
        assert!(conf2.contains("ssid=47617274656ec3a4\n"));
        assert!(conf2.contains(&format!("psk={}\n", psk64)));
        assert!(conf2.contains("ssid=\"OpenNet\"\n  key_mgmt=NONE\n"));

        let _ = fs::remove_file(&ov);
        let _ = fs::remove_file(&list);
    }

    #[test]
    fn normalizes_raw_wpa_passphrase_override_for_5ghz() {
        let ov = tmp_path("raw_ov.conf");
        let list = tmp_path("enc_list.json");
        fs::write(
            &ov,
            "ctrl_interface=/var/run/wpa_supplicant\nnetwork={\n\tssid=\"TestNet\"\n\t#psk=\"secret-phrase\"\n\tpsk=0123456789abcdef0123456789abcdef0123456789abcdef0123456789abcdef\n}\n",
        )
        .unwrap();
        fs::write(&list, "{}").unwrap();

        let (conf, src) = build_wpa_supplicant_conf(Some(&ov), Some(&list), "de").unwrap();
        assert!(src.starts_with("override:"));
        assert!(conf.contains("ctrl_interface=/run/wpa_supplicant\n"));
        assert!(!conf.contains("/var/run/wpa_supplicant"));
        assert!(conf.contains("ap_scan=1\n"));
        assert!(conf.contains("country=DE\n"));
        assert!(conf.contains("  scan_ssid=1\n"));
        assert!(!conf.contains("#psk="));

        let ov_bare = tmp_path("bare_ov.conf");
        fs::write(
            &ov_bare,
            "network={\n\tssid=\"BareNet\"\n\t#psk=\"another-secret\"\n\tpsk=abcdef0123456789abcdef0123456789abcdef0123456789abcdef0123456789\n}\n",
        )
        .unwrap();
        let (conf_bare, _) = build_wpa_supplicant_conf(Some(&ov_bare), Some(&list), "de").unwrap();
        assert!(conf_bare.starts_with("ctrl_interface=/run/wpa_supplicant\nap_scan=1\ncountry=DE\n\nnetwork={"));
        assert!(conf_bare.contains("  scan_ssid=1\n"));
        assert!(!conf_bare.contains("#psk="));

        fs::write(
            &list,
            r#"{"wifi_list":[{"ssid":"EncNet","password":"0123456789abcdef0123456789abcdef","encryption":1}]}"#,
        )
        .unwrap();
        let (_enc_conf, enc_src) = build_wpa_supplicant_conf(None, Some(&list), "DE").unwrap();
        assert!(enc_src.contains("encrypted_entries=1"));

        let _ = fs::remove_file(&ov);
        let _ = fs::remove_file(&ov_bare);
        let _ = fs::remove_file(&list);
    }

    #[test]
    fn builds_from_declarative_nixos_psk_files() {
        let decl = tmp_path("declarative.json");
        let psk_plain = tmp_path("psk_plain");
        let psk_hex = tmp_path("psk_hex");
        let hex64 = "abcdef0123456789abcdef0123456789abcdef0123456789abcdef0123456789";

        fs::write(&psk_plain, "synthetic\"pass\\word\n").unwrap();
        fs::write(&psk_hex, format!("{}\r\n", hex64)).unwrap();
        fs::write(
            &decl,
            serde_json::to_string(&serde_json::json!([
                { "ssid": "DeclPlain", "psk_file": psk_plain },
                { "ssid": "DeclHex", "psk_file": psk_hex },
                { "ssid": "DeclOpen", "psk_file": null }
            ]))
            .unwrap(),
        )
        .unwrap();

        let (conf, src) =
            build_wpa_supplicant_conf_with_declarative(Some(&decl), None, None, "de").unwrap();
        assert!(src.starts_with("declarative:"));
        assert!(src.contains("networks=3"));
        assert!(conf.contains("ctrl_interface=/run/wpa_supplicant\n"));
        assert!(conf.contains("ap_scan=1\n"));
        assert!(conf.contains("country=DE\n"));
        assert!(conf.contains("ssid=\"DeclPlain\"\n  psk=\"synthetic\\\"pass\\\\word\"\n  key_mgmt=WPA-PSK\n  scan_ssid=1\n"));
        assert!(conf.contains(&format!(
            "ssid=\"DeclHex\"\n  psk={}\n  key_mgmt=WPA-PSK\n  scan_ssid=1\n",
            hex64
        )));
        assert!(conf.contains("ssid=\"DeclOpen\"\n  key_mgmt=NONE\n  scan_ssid=1\n"));

        let _ = fs::remove_file(&decl);
        let _ = fs::remove_file(&psk_plain);
        let _ = fs::remove_file(&psk_hex);
    }
}
