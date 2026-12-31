use crate::output::SCHEMA_VERSION;
use libremotion_hw::find_mower_model;
use serde::Serialize;
use serde_json::{Map, Value};
use std::net::Ipv6Addr;
use std::str::FromStr;

const SENSITIVE_KEYS: &[&str] = &[
    "ssid",
    "wifi_ssid",
    "psk",
    "password",
    "passwd",
    "secret",
    "device_secret",
    "devicesecret",
    "product_secret",
    "productsecret",
    "iot_id",
    "iotid",
    "token",
    "access_token",
    "refresh_token",
    "api_key",
    "apikey",
    "imei",
    "imsi",
    "iccid",
    "chip_uid",
    "mcu_uid",
    "identity_data",
    "identitydata",
    "decryption_key",
    "decryptionkey",
    "mac",
    "wifi_mac",
    "wifi_sta_mac",
    "bt_mac",
    "local_ip",
    "email",
    "user_id",
    "user_account",
    "private_key",
];

const SERIAL_MODEL_PREFIXES: &[&str] = &[
    "RTKBEU", "RTKBUS", "RTKBUK", "RTKB", "MN2", "MN1", "HM6", "HM4", "LB4", "LB3", "LB2", "VA",
    "VP", "VS", "VN",
];

const IP_CONTEXT_HINTS: &[&str] = &[
    "ip", "host", "addr", "address", "gateway", "gw", "dns", "server", "broker", "http://",
    "https://", "tcp://", "udp://",
];

#[derive(Debug, Clone, Serialize)]
pub struct ReconReport {
    pub schema_version: &'static str,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub model_hint: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub detected_model_slug: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub detected_model_name: Option<String>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub ota_summary: Option<Value>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub probe_summary: Option<Value>,
    pub notes: Vec<String>,
    pub redactions_applied: bool,
    pub redaction_checklist: Vec<String>,
}

fn normalized_key(key: &str) -> String {
    key.trim().to_ascii_lowercase().replace('-', "_")
}

fn key_redaction_token(norm_key: &str) -> Option<&'static str> {
    if !SENSITIVE_KEYS.contains(&norm_key) {
        return None;
    }
    let token = match norm_key {
        "mac" | "wifi_mac" | "wifi_sta_mac" | "bt_mac" => "<REDACTED-MAC>",
        "local_ip" => "<REDACTED-IP>",
        "imei" | "imsi" | "iccid" => "<REDACTED-MODEM-ID>",
        "chip_uid" | "mcu_uid" => "<REDACTED-UID>",
        "ssid" | "wifi_ssid" => "<REDACTED-SSID>",
        "email" => "<REDACTED-EMAIL>",
        _ => "<REDACTED>",
    };
    Some(token)
}

/// Recursively scrub sensitive JSON keys and redact PII patterns in string values.
pub fn scrub_value(value: &Value) -> Value {
    match value {
        Value::Object(map) => {
            let mut out = Map::with_capacity(map.len());
            for (k, v) in map {
                let norm = normalized_key(k);
                if let Some(token) = key_redaction_token(&norm) {
                    let redacted = match v {
                        Value::Null => Value::Null,
                        _ => Value::String(token.to_string()),
                    };
                    out.insert(k.clone(), redacted);
                } else {
                    out.insert(k.clone(), scrub_value(v));
                }
            }
            Value::Object(out)
        }
        Value::Array(items) => Value::Array(items.iter().map(scrub_value).collect()),
        Value::String(s) => Value::String(scrub_text(s)),
        other => other.clone(),
    }
}

/// Scrub PII, credentials, device identifiers, and network addresses from free text
/// while preserving firmware version numbers and known mower model prefixes.
pub fn scrub_text(input: &str) -> String {
    let mut s = redact_pem_blocks(input);
    s = redact_labeled_secrets(&s);
    s = redact_labeled_uids(&s);
    s = redact_mac_addresses(&s);
    s = redact_ipv6_addresses(&s);
    s = redact_ipv4_addresses(&s);
    s = redact_mammotion_serials(&s);
    s = redact_emails(&s);
    s = redact_modem_ids(&s);
    s
}

fn redact_pem_blocks(input: &str) -> String {
    let mut out = String::with_capacity(input.len());
    let mut rest = input;
    while let Some(begin) = rest.find("-----BEGIN ") {
        out.push_str(&rest[..begin]);
        let after_begin = &rest[begin..];
        let header_end = after_begin.find("-----").map(|p| p + 5).unwrap_or(0);
        let is_private_key = after_begin[..header_end.min(after_begin.len())]
            .to_ascii_uppercase()
            .contains("PRIVATE KEY");
        if is_private_key {
            if let Some(end_idx) = after_begin.find("-----END ") {
                let after_end = &after_begin[end_idx..];
                let finish = after_end
                    .find("-----")
                    .and_then(|_| after_end[9..].find("-----").map(|p| end_idx + 9 + p + 5))
                    .unwrap_or(after_begin.len());
                out.push_str("<REDACTED-PRIVATE-KEY>");
                rest = &after_begin[finish..];
                continue;
            }
        }
        out.push_str("-----BEGIN ");
        rest = &after_begin["-----BEGIN ".len()..];
    }
    out.push_str(rest);
    out
}

fn redact_labeled_secrets(input: &str) -> String {
    let mut out_lines = Vec::new();
    for line in input.split_inclusive('\n') {
        let (body, nl) = if let Some(stripped) = line.strip_suffix('\n') {
            (stripped, "\n")
        } else {
            (line, "")
        };
        out_lines.push(format!("{}{}", redact_kv_pairs_in_line(body), nl));
    }
    if input.is_empty() {
        String::new()
    } else {
        out_lines.concat()
    }
}

fn redact_kv_pairs_in_line(line: &str) -> String {
    let bytes = line.as_bytes();
    let mut out = String::with_capacity(line.len());
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_' || bytes[i] == b'-' {
            let start = i;
            while i < bytes.len()
                && (bytes[i].is_ascii_alphanumeric() || bytes[i] == b'_' || bytes[i] == b'-')
            {
                i += 1;
            }
            let key = &line[start..i];
            let norm = normalized_key(key);
            let mut sep = i;
            while sep < bytes.len() && (bytes[sep] == b' ' || bytes[sep] == b'\t') {
                sep += 1;
            }
            let is_quoted_json_key = start > 0 && bytes[start - 1] == b'"' && sep < bytes.len() && bytes[sep] == b'"';
            let delim_pos = if is_quoted_json_key {
                let mut p = sep + 1;
                while p < bytes.len() && (bytes[p] == b' ' || bytes[p] == b'\t') {
                    p += 1;
                }
                p
            } else {
                sep
            };

            if let Some(token) = key_redaction_token(&norm) {
                if delim_pos < bytes.len() && (bytes[delim_pos] == b'=' || bytes[delim_pos] == b':') {
                    out.push_str(&line[start..=delim_pos]);
                    let mut val_start = delim_pos + 1;
                    while val_start < bytes.len()
                        && (bytes[val_start] == b' ' || bytes[val_start] == b'\t')
                    {
                        out.push(bytes[val_start] as char);
                        val_start += 1;
                    }
                    if val_start < bytes.len()
                        && (bytes[val_start] == b'"' || bytes[val_start] == b'\'')
                    {
                        let quote = bytes[val_start];
                        let mut val_end = val_start + 1;
                        while val_end < bytes.len() {
                            if bytes[val_end] == b'\\' && val_end + 1 < bytes.len() {
                                val_end += 2;
                                continue;
                            }
                            if bytes[val_end] == quote {
                                break;
                            }
                            val_end += 1;
                        }
                        if val_end < bytes.len() {
                            out.push(quote as char);
                            out.push_str(token);
                            out.push(quote as char);
                            i = val_end + 1;
                        } else {
                            out.push_str(&line[val_start..]);
                            i = bytes.len();
                        }
                        continue;
                    }
                    let mut val_end = val_start;
                    while val_end < bytes.len()
                        && !matches!(bytes[val_end], b' ' | b'\t' | b',' | b';' | b'}' | b']' | b')' | b'\r')
                    {
                        val_end += 1;
                    }
                    let raw_val = &line[val_start..val_end];
                    if !raw_val.is_empty() && raw_val != "null" && raw_val != token {
                        out.push_str(token);
                    } else {
                        out.push_str(raw_val);
                    }
                    i = val_end;
                    continue;
                }
            }
            out.push_str(key);
            continue;
        }
        let ch = line[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

fn redact_labeled_uids(input: &str) -> String {
    let lower = input.to_ascii_lowercase();
    let bytes = input.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0usize;

    while i < bytes.len() {
        let matched_label = ["chip_uid", "mcu_uid", "uid"]
            .iter()
            .find(|lbl| {
                lower[i..].starts_with(**lbl)
                    && (i == 0
                        || !(bytes[i - 1].is_ascii_alphanumeric() || bytes[i - 1] == b'_'))
            })
            .copied();

        if let Some(lbl) = matched_label {
            let after_lbl = i + lbl.len();
            let mut j = after_lbl;
            while j < bytes.len() && matches!(bytes[j], b' ' | b'\t' | b':' | b'=') {
                j += 1;
            }
            if j + 24 <= bytes.len()
                && bytes[j..j + 24].iter().all(u8::is_ascii_hexdigit)
                && (j + 24 == bytes.len() || !bytes[j + 24].is_ascii_alphanumeric())
            {
                out.push_str(&input[i..j]);
                out.push_str("<REDACTED-UID>");
                i = j + 24;
                continue;
            }
        }
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

fn is_mac_at(bytes: &[u8], pos: usize) -> bool {
    if pos + 17 > bytes.len() {
        return false;
    }
    if pos > 0 && (bytes[pos - 1].is_ascii_hexdigit()) {
        return false;
    }
    let sep = bytes[pos + 2];
    if sep != b':' && sep != b'-' {
        return false;
    }
    for group in 0..6 {
        let g = pos + group * 3;
        if !bytes[g].is_ascii_hexdigit() || !bytes[g + 1].is_ascii_hexdigit() {
            return false;
        }
        if group < 5 && bytes[g + 2] != sep {
            return false;
        }
    }
    if pos + 17 < bytes.len()
        && (bytes[pos + 17].is_ascii_hexdigit() || bytes[pos + 17] == sep)
    {
        return false;
    }
    true
}

fn redact_mac_addresses(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0usize;
    while i < bytes.len() {
        if is_mac_at(bytes, i) {
            out.push_str("<REDACTED-MAC>");
            i += 17;
            continue;
        }
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

fn redact_ipv6_addresses(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i].is_ascii_hexdigit() || bytes[i] == b':' {
            let start = i;
            while i < bytes.len()
                && (bytes[i].is_ascii_hexdigit() || bytes[i] == b':' || bytes[i] == b'%')
            {
                i += 1;
            }
            let raw_tok = &input[start..i];
            let trimmed = raw_tok.trim_end_matches(':');
            let trailing_colons = raw_tok.len() - trimmed.len();
            let core = trimmed.split('%').next().unwrap_or(trimmed);
            let colon_count = core.bytes().filter(|&b| b == b':').count();
            let left_ok = start == 0 || !bytes[start - 1].is_ascii_alphanumeric();
            let right_idx = start + trimmed.len();
            let right_ok = right_idx >= bytes.len()
                || !(bytes[right_idx].is_ascii_alphanumeric() && bytes[right_idx] != b':');
            if left_ok
                && right_ok
                && colon_count >= 2
                && core.len() >= 3
                && Ipv6Addr::from_str(core).is_ok()
                && core != "::1"
            {
                out.push_str("<REDACTED-IPV6>");
                for _ in 0..trailing_colons {
                    out.push(':');
                }
            } else {
                out.push_str(raw_tok);
            }
            continue;
        }
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

fn parse_ipv4_at(bytes: &[u8], start: usize) -> Option<(usize, [u8; 4])> {
    if start > 0 && (bytes[start - 1].is_ascii_digit() || bytes[start - 1] == b'.') {
        return None;
    }
    let mut i = start;
    let mut octets = [0u8; 4];
    for idx in 0..4 {
        let d_start = i;
        while i < bytes.len() && bytes[i].is_ascii_digit() {
            i += 1;
        }
        let len = i - d_start;
        if len == 0 || len > 3 {
            return None;
        }
        let part = std::str::from_utf8(&bytes[d_start..i]).ok()?;
        let val: u16 = part.parse().ok()?;
        if val > 255 {
            return None;
        }
        octets[idx] = val as u8;
        if idx < 3 {
            if i >= bytes.len() || bytes[i] != b'.' {
                return None;
            }
            i += 1;
        }
    }
    if i < bytes.len() && (bytes[i].is_ascii_digit() || bytes[i] == b'.') {
        return None;
    }
    Some((i, octets))
}

fn should_redact_ipv4(octets: [u8; 4], prefix_context: &str) -> bool {
    let [a, b, c, d] = octets;
    if (a == 127 && b == 0 && c == 0 && d == 1) || (a == 0 && b == 0 && c == 0 && d == 0) {
        return false;
    }
    let is_rfc1918 =
        a == 10 || (a == 172 && (16..=31).contains(&b)) || (a == 192 && b == 168);
    let is_link_local = a == 169 && b == 254;
    let is_cgnat = a == 100 && (64..=127).contains(&b);
    let is_rfc5737 = (a == 192 && b == 0 && c == 2)
        || (a == 198 && b == 51 && c == 100)
        || (a == 203 && b == 0 && c == 113);
    if is_rfc1918 || is_link_local || is_cgnat || is_rfc5737 {
        return true;
    }
    let lower_ctx = prefix_context.to_ascii_lowercase();
    let version_hint = lower_ctx.ends_with('v')
        || lower_ctx.contains("version")
        || lower_ctx.contains("firmware")
        || lower_ctx.contains("fw ");
    if version_hint {
        return false;
    }
    IP_CONTEXT_HINTS.iter().any(|h| lower_ctx.contains(h))
}

fn redact_ipv4_addresses(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i].is_ascii_digit() {
            if let Some((end, octets)) = parse_ipv4_at(bytes, i) {
                let ctx_start = i.saturating_sub(24);
                let ctx = &input[ctx_start..i];
                if should_redact_ipv4(octets, ctx) {
                    out.push_str("<REDACTED-IP>");
                    i = end;
                    continue;
                }
            }
        }
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

fn redact_mammotion_serials(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0usize;
    while i < bytes.len() {
        let left_ok = i == 0 || !bytes[i - 1].is_ascii_alphanumeric();
        if left_ok {
            let slice = &input[i..];
            let brand = if slice.len() >= 5 && slice[..5].eq_ignore_ascii_case("luba-") {
                Some(&slice[..5])
            } else if slice.len() >= 5 && slice[..5].eq_ignore_ascii_case("yuka-") {
                Some(&slice[..5])
            } else {
                None
            };
            if let Some(brand_str) = brand {
                let mut end = i + brand_str.len();
                while end < bytes.len() && bytes[end].is_ascii_alphanumeric() {
                    end += 1;
                }
                let suffix = &input[i + brand_str.len()..end];
                let has_digit = suffix.bytes().any(|b| b.is_ascii_digit());
                if suffix.len() >= 5 && has_digit {
                    let matched_prefix = SERIAL_MODEL_PREFIXES
                        .iter()
                        .find(|p| {
                            suffix.len() > p.len()
                                && suffix[..p.len()].eq_ignore_ascii_case(p)
                        })
                        .copied();
                    out.push_str(brand_str);
                    if let Some(pref) = matched_prefix {
                        out.push_str(&suffix[..pref.len()]);
                    }
                    out.push_str("<REDACTED>");
                    i = end;
                    continue;
                }
            }

            if let Some(rtk_pref) = ["RTKBEU", "RTKBUS", "RTKBUK", "RTKB"]
                .iter()
                .find(|p| slice.len() > p.len() && slice[..p.len()].eq_ignore_ascii_case(p))
                .copied()
            {
                let mut end = i + rtk_pref.len();
                while end < bytes.len() && bytes[end].is_ascii_alphanumeric() {
                    end += 1;
                }
                let suffix = &input[i + rtk_pref.len()..end];
                if suffix.len() >= 4 && suffix.bytes().any(|b| b.is_ascii_digit()) {
                    out.push_str(&input[i..i + rtk_pref.len()]);
                    out.push_str("<REDACTED>");
                    i = end;
                    continue;
                }
            }
        }
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

fn redact_emails(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0usize;
    while i < bytes.len() {
        let is_local_char = |b: u8| {
            b.is_ascii_alphanumeric() || matches!(b, b'.' | b'_' | b'-' | b'+')
        };
        if is_local_char(bytes[i]) {
            let start = i;
            while i < bytes.len() && is_local_char(bytes[i]) {
                i += 1;
            }
            if i < bytes.len() && bytes[i] == b'@' && i > start {
                let mut dom_end = i + 1;
                while dom_end < bytes.len()
                    && (bytes[dom_end].is_ascii_alphanumeric()
                        || matches!(bytes[dom_end], b'.' | b'-'))
                {
                    dom_end += 1;
                }
                let domain = &input[i + 1..dom_end];
                if domain.contains('.') && !domain.starts_with('.') && !domain.ends_with('.') {
                    out.push_str("<REDACTED-EMAIL>");
                    i = dom_end;
                    continue;
                }
            }
            out.push_str(&input[start..i]);
            continue;
        }
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

fn redact_modem_ids(input: &str) -> String {
    let bytes = input.as_bytes();
    let mut out = String::with_capacity(input.len());
    let mut i = 0usize;
    while i < bytes.len() {
        if bytes[i].is_ascii_digit() {
            let left_ok = i == 0 || !bytes[i - 1].is_ascii_alphanumeric();
            let start = i;
            while i < bytes.len() && bytes[i].is_ascii_digit() {
                i += 1;
            }
            let len = i - start;
            let right_ok = i >= bytes.len() || !bytes[i].is_ascii_alphanumeric();
            if left_ok && right_ok && matches!(len, 15 | 19 | 20) {
                out.push_str("<REDACTED-MODEM-ID>");
            } else {
                out.push_str(&input[start..i]);
            }
            continue;
        }
        let ch = input[i..].chars().next().unwrap();
        out.push(ch);
        i += ch.len_utf8();
    }
    out
}

/// Build a scrubbed, contributor-safe `ReconReport`.
pub fn build_recon_report(
    model_hint: Option<&str>,
    ota_summary: Option<Value>,
    probe_summary: Option<Value>,
    notes: Vec<String>,
) -> ReconReport {
    let matched_model = model_hint.and_then(find_mower_model);
    let scrubbed_hint = model_hint
        .map(str::trim)
        .filter(|s| !s.is_empty())
        .map(scrub_text);
    let scrubbed_notes = notes.into_iter().map(|n| scrub_text(&n)).collect();

    ReconReport {
        schema_version: SCHEMA_VERSION,
        model_hint: scrubbed_hint,
        detected_model_slug: matched_model.map(|m| m.slug.to_string()),
        detected_model_name: matched_model.map(|m| m.display_name.to_string()),
        ota_summary: ota_summary.as_ref().map(scrub_value),
        probe_summary: probe_summary.as_ref().map(scrub_value),
        notes: scrubbed_notes,
        redactions_applied: true,
        redaction_checklist: vec![
            "Sensitive JSON keys (Wi-Fi, cloud, IoT, tokens, keys, modem IDs, MACs, local_ip, email) redacted".to_string(),
            "MAC, IPv6, private/contextual IPv4, and email patterns scrubbed".to_string(),
            "Mammotion serial suffixes redacted while keeping known model prefixes".to_string(),
            "15-digit IMEI/IMSI, 19-20-digit ICCID, and labeled 24-hex chip_uid tokens redacted".to_string(),
        ],
    }
}

/// Render a contributor-ready PR Markdown report from a `ReconReport`.
pub fn render_recon_markdown(report: &ReconReport) -> String {
    let mut lines = Vec::new();
    lines.push("# libreMotion Hardware Recon Report".to_string());
    lines.push(String::new());

    lines.push("## Model Detection".to_string());
    match (&report.detected_model_slug, &report.detected_model_name) {
        (Some(slug), Some(name)) => {
            lines.push(format!("- Matched profile: `{}` ({})", slug, name));
        }
        _ => {
            lines.push("- Matched profile: none (candidate for new model profile)".to_string());
        }
    }
    if let Some(hint) = &report.model_hint {
        lines.push(format!("- Model hint: `{}`", hint));
    }
    lines.push(format!("- Schema version: `{}`", report.schema_version));
    lines.push(String::new());

    lines.push("## Firmware / SoC Summary".to_string());
    if let Some(ota) = &report.ota_summary {
        let pretty = serde_json::to_string_pretty(ota).unwrap_or_else(|_| "{}".to_string());
        lines.push("```json".to_string());
        lines.push(pretty);
        lines.push("```".to_string());
    } else {
        lines.push("No `.ota` summary supplied.".to_string());
    }
    lines.push(String::new());

    lines.push("## Probe Summary".to_string());
    if let Some(probe) = &report.probe_summary {
        let pretty = serde_json::to_string_pretty(probe).unwrap_or_else(|_| "{}".to_string());
        lines.push("```json".to_string());
        lines.push(pretty);
        lines.push("```".to_string());
    } else {
        lines.push("No probe summary supplied.".to_string());
    }
    lines.push(String::new());

    lines.push("## Sensor and UART Checklist".to_string());
    lines.push("- [ ] Identify SoC family and board ID".to_string());
    lines.push("- [ ] Confirm MCU data/log UART device paths and baud rate".to_string());
    lines.push("- [ ] Record LiDAR / stereo camera / IMU presence and calibration files".to_string());
    lines.push("- [ ] Verify RTK / LoRa link parameters if equipped".to_string());
    lines.push("- [ ] Validate read-only telemetry with offline replay before bench tests".to_string());
    lines.push(String::new());

    if !report.notes.is_empty() {
        lines.push("## Notes".to_string());
        for note in &report.notes {
            lines.push(format!("- {}", note));
        }
        lines.push(String::new());
    }

    lines.push("## OPSEC and Redaction Confirmation".to_string());
    lines.push(format!(
        "- Automated scrubber applied: `{}`",
        report.redactions_applied
    ));
    for item in &report.redaction_checklist {
        lines.push(format!("- [x] {}", item));
    }
    lines.push(
        "- [ ] Human review confirmed no real serials, credentials, or private network details remain."
            .to_string(),
    );

    lines.join("\n")
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn scrub_value_redacts_all_sensitive_json_keys_and_preserves_versions() {
        let private_ip = format!("{}.{}.1.42", 192, 168);
        let input = json!({
            "firmware_version": "2.3.35.18",
            "nav_version": "6.0.0.2252",
            "ssid": "TestWifi",
            "wifi_ssid": "TestWifi2",
            "psk": "super-secret-psk",
            "password": "pw",
            "passwd": "pw2",
            "secret": "s1",
            "device_secret": "ds",
            "deviceSecret": "ds2",
            "product_secret": "ps",
            "productSecret": "ps2",
            "iot_id": "id1",
            "iotId": "id2",
            "token": "tok",
            "access_token": "atok",
            "refresh_token": "rtok",
            "api_key": "ak",
            "apiKey": "ak2",
            "imei": "123456789012345",
            "imsi": "123456789012345",
            "iccid": "89012345678901234567",
            "chip_uid": "0123456789abcdef01234567",
            "mcu_uid": "fedcba9876543210fedcba98",
            "identity_data": [1, 2, 3, 4],
            "identityData": {"raw": "abcd"},
            "decryption_key": "deadbeef",
            "decryptionKey": "cafebabe",
            "mac": "AA:BB:CC:DD:EE:FF",
            "wifi_mac": "AA-BB-CC-DD-EE-FF",
            "wifi_sta_mac": "11:22:33:44:55:66",
            "bt_mac": "66:55:44:33:22:11",
            "local_ip": private_ip,
            "email": "user@example.com",
            "user_id": "u-42",
            "user_account": "acct-42",
            "private_key": "KEYDATA",
            "note": "device Luba-VA123456 running 2.3.35.18"
        });

        let scrubbed = scrub_value(&input);
        assert_eq!(scrubbed["firmware_version"], "2.3.35.18");
        assert_eq!(scrubbed["nav_version"], "6.0.0.2252");
        assert_eq!(scrubbed["ssid"], "<REDACTED-SSID>");
        assert_eq!(scrubbed["wifi_ssid"], "<REDACTED-SSID>");
        assert_eq!(scrubbed["psk"], "<REDACTED>");
        assert_eq!(scrubbed["deviceSecret"], "<REDACTED>");
        assert_eq!(scrubbed["productSecret"], "<REDACTED>");
        assert_eq!(scrubbed["iotId"], "<REDACTED>");
        assert_eq!(scrubbed["apiKey"], "<REDACTED>");
        assert_eq!(scrubbed["imei"], "<REDACTED-MODEM-ID>");
        assert_eq!(scrubbed["iccid"], "<REDACTED-MODEM-ID>");
        assert_eq!(scrubbed["chip_uid"], "<REDACTED-UID>");
        assert_eq!(scrubbed["identity_data"], "<REDACTED>");
        assert_eq!(scrubbed["decryptionKey"], "<REDACTED>");
        assert_eq!(scrubbed["mac"], "<REDACTED-MAC>");
        assert_eq!(scrubbed["wifi_sta_mac"], "<REDACTED-MAC>");
        assert_eq!(scrubbed["local_ip"], "<REDACTED-IP>");
        assert_eq!(scrubbed["email"], "<REDACTED-EMAIL>");
        assert_eq!(scrubbed["private_key"], "<REDACTED>");
        assert_eq!(
            scrubbed["note"],
            "device Luba-VA<REDACTED> running 2.3.35.18"
        );
    }

    #[test]
    fn scrub_text_redacts_network_serials_modem_and_uid_but_keeps_versions() {
        let lan_a = format!("{}.{}.1.10", 172, 16);
        let lan_b = format!("{}.{}.0.25", 192, 168);
        let text = format!(
            "fw=2.3.35.18 nav=6.0.0.2252 local=127.0.0.1 zero=0.0.0.0 \
             mac1=AA:BB:CC:DD:EE:FF mac2=11-22-33-44-55-66 \
             ip1=10.20.30.40 ip2={lan_a} ip3={lan_b} ip4=198.51.100.10 \
             ip6=fe80::1ff:fe23:4567:890a \
             s1=Luba-VA123456 s2=Luba-MN2AB123 s3=Yuka-MN298765 s4=RTKBEU12345 \
             imei=123456789012345 iccid=8901234567890123456 \
             chip_uid: 0123456789abcdef01234567 mail=ops@example.com"
        );

        let cleaned = scrub_text(&text);
        assert!(cleaned.contains("fw=2.3.35.18"));
        assert!(cleaned.contains("nav=6.0.0.2252"));
        assert!(cleaned.contains("local=127.0.0.1"));
        assert!(cleaned.contains("zero=0.0.0.0"));
        assert!(cleaned.contains("mac1=<REDACTED-MAC>"));
        assert!(cleaned.contains("mac2=<REDACTED-MAC>"));
        assert!(cleaned.contains("ip1=<REDACTED-IP>"));
        assert!(cleaned.contains("ip2=<REDACTED-IP>"));
        assert!(cleaned.contains("ip3=<REDACTED-IP>"));
        assert!(cleaned.contains("ip4=<REDACTED-IP>"));
        assert!(cleaned.contains("ip6=<REDACTED-IPV6>"));
        assert!(cleaned.contains("s1=Luba-VA<REDACTED>"));
        assert!(cleaned.contains("s2=Luba-MN2<REDACTED>"));
        assert!(cleaned.contains("s3=Yuka-MN2<REDACTED>"));
        assert!(cleaned.contains("s4=RTKBEU<REDACTED>"));
        assert!(cleaned.contains("imei=<REDACTED-MODEM-ID>"));
        assert!(cleaned.contains("iccid=<REDACTED-MODEM-ID>"));
        assert!(cleaned.contains("chip_uid: <REDACTED-UID>"));
        assert!(cleaned.contains("mail=<REDACTED-EMAIL>"));
        assert!(!cleaned.contains("AA:BB:CC:DD:EE:FF"));
        assert!(!cleaned.contains("123456"));
        assert!(!cleaned.contains("0123456789abcdef01234567"));
        assert_eq!(scrub_text(&cleaned), cleaned);
    }

    #[test]
    fn recon_report_and_markdown_are_scrubbed_and_structured() {
        let report = build_recon_report(
            Some("MN260"),
            Some(json!({"fw_version": "2.3.35.18", "decryption_key": "abc"})),
            Some(json!({"serial": "Yuka-MN212345", "mac": "AA:BB:CC:DD:EE:FF"})),
            vec!["Observed on 10.0.0.9".to_string()],
        );
        assert_eq!(
            report.detected_model_slug.as_deref(),
            Some("yuka-mini2-800-lidar")
        );
        assert!(report.redactions_applied);

        let md = render_recon_markdown(&report);
        assert!(md.contains("# libreMotion Hardware Recon Report"));
        assert!(md.contains("## Model Detection"));
        assert!(md.contains("## Firmware / SoC Summary"));
        assert!(md.contains("## Probe Summary"));
        assert!(md.contains("## Sensor and UART Checklist"));
        assert!(md.contains("## OPSEC and Redaction Confirmation"));
        assert!(md.contains("2.3.35.18"));
        assert!(md.contains("Yuka-MN2<REDACTED>"));
        assert!(md.contains("<REDACTED-MAC>"));
        assert!(md.contains("<REDACTED-IP>"));
        assert!(!md.contains("AA:BB:CC:DD:EE:FF"));
        assert!(!md.contains("10.0.0.9"));
        assert!(!md.contains('\u{2014}'));
    }
}
