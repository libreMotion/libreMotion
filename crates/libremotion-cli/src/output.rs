use serde::Serialize;
use serde_json::Value;

pub const SCHEMA_VERSION: &str = "1.0";

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[repr(i32)]
pub enum ExitCode {
    Ok = 0,
    UsageError = 2,
    SafetyGateBlocked = 3,
    TransportError = 4,
    ProtocolError = 5,
}

impl ExitCode {
    pub const fn as_i32(self) -> i32 {
        self as i32
    }

    pub const fn error_code_str(self) -> &'static str {
        match self {
            ExitCode::Ok => "OK",
            ExitCode::UsageError => "USAGE_ERROR",
            ExitCode::SafetyGateBlocked => "SAFETY_GATE_BLOCKED",
            ExitCode::TransportError => "TRANSPORT_ERROR",
            ExitCode::ProtocolError => "PROTOCOL_ERROR",
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct OutputOptions {
    pub json: bool,
    pub no_color: bool,
}

impl Default for OutputOptions {
    fn default() -> Self {
        Self {
            json: false,
            no_color: false,
        }
    }
}

#[derive(Debug, Clone, Serialize)]
pub struct CliErrorPayload {
    pub code: String,
    pub message: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hint: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct CliOkEnvelope {
    pub schema_version: &'static str,
    pub ok: bool,
    pub command: String,
    pub exit_code: i32,
    pub data: Value,
    pub warnings: Vec<String>,
    pub next_steps: Vec<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct CliErrEnvelope {
    pub schema_version: &'static str,
    pub ok: bool,
    pub command: String,
    pub exit_code: i32,
    pub error: CliErrorPayload,
}

#[derive(Debug, Clone)]
pub struct CliError {
    pub exit_code: ExitCode,
    pub code: String,
    pub message: String,
    pub hint: Option<String>,
}

impl CliError {
    pub fn new(exit_code: ExitCode, message: impl Into<String>) -> Self {
        Self {
            exit_code,
            code: exit_code.error_code_str().to_string(),
            message: message.into(),
            hint: None,
        }
    }

    pub fn with_code(mut self, code: impl Into<String>) -> Self {
        self.code = code.into();
        self
    }

    pub fn with_hint(mut self, hint: impl Into<String>) -> Self {
        self.hint = Some(hint.into());
        self
    }
}

fn should_use_color_with(opts: OutputOptions, no_color_env: Option<&str>, is_tty: bool) -> bool {
    if opts.no_color || opts.json || !is_tty {
        return false;
    }
    match no_color_env {
        Some(v) if !v.is_empty() => false,
        _ => true,
    }
}

/// Return true only when interactive ANSI color output is permitted on stdout.
pub fn should_use_color(opts: OutputOptions) -> bool {
    let no_color_env = std::env::var("NO_COLOR").ok();
    let is_tty = unsafe { libc::isatty(1) == 1 };
    should_use_color_with(opts, no_color_env.as_deref(), is_tty)
}

fn paint(text: &str, ansi: &str, use_color: bool) -> String {
    if use_color {
        format!("\x1b[{}m{}\x1b[0m", ansi, text)
    } else {
        text.to_string()
    }
}

/// Format a status badge such as `[OK]`, `[WARN]`, `[FAIL]`, `[BLOCKED]`,
/// `[INFO]`, `[READ-ONLY]`, or `[ACTUATOR]`.
pub fn format_badge(tag: &str, opts: OutputOptions) -> String {
    let clean = tag
        .trim()
        .trim_start_matches('[')
        .trim_end_matches(']')
        .to_ascii_uppercase();
    let (label, ansi) = match clean.as_str() {
        "OK" => ("[OK]".to_string(), "32"),
        "WARN" => ("[WARN]".to_string(), "33"),
        "FAIL" => ("[FAIL]".to_string(), "31"),
        "BLOCKED" => ("[BLOCKED]".to_string(), "1;31"),
        "INFO" => ("[INFO]".to_string(), "36"),
        "READ-ONLY" => ("[READ-ONLY]".to_string(), "34"),
        "ACTUATOR" => ("[ACTUATOR]".to_string(), "1;35"),
        other => (format!("[{}]", other), "2"),
    };
    paint(&label, ansi, should_use_color(opts))
}

/// Render a titled key-value table with aligned columns.
pub fn render_kv_table(title: &str, rows: &[(&str, String)], opts: OutputOptions) -> String {
    let use_color = should_use_color(opts);
    let mut lines = Vec::new();
    if !title.is_empty() {
        lines.push(paint(title, "1", use_color));
    }
    let key_width = rows.iter().map(|(k, _)| k.chars().count()).max().unwrap_or(0);
    for (key, value) in rows {
        let pad = key_width.saturating_sub(key.chars().count());
        let styled_key = paint(key, "36", use_color);
        lines.push(format!("  {}{}  {}", styled_key, " ".repeat(pad), value));
    }
    lines.join("\n")
}

/// Render a column-aligned text table with headers and a dashed separator line.
pub fn render_table(headers: &[&str], rows: &[Vec<String>], opts: OutputOptions) -> String {
    if headers.is_empty() && rows.is_empty() {
        return String::new();
    }
    let col_count = rows
        .iter()
        .map(Vec::len)
        .max()
        .unwrap_or(0)
        .max(headers.len());
    if col_count == 0 {
        return String::new();
    }

    let mut widths = vec![0usize; col_count];
    for (idx, h) in headers.iter().enumerate() {
        widths[idx] = widths[idx].max(h.chars().count());
    }
    for row in rows {
        for (idx, cell) in row.iter().enumerate() {
            widths[idx] = widths[idx].max(cell.chars().count());
        }
    }

    let use_color = should_use_color(opts);
    let mut out = Vec::new();

    if !headers.is_empty() {
        let mut header_parts = Vec::with_capacity(col_count);
        let mut sep_parts = Vec::with_capacity(col_count);
        for (idx, width) in widths.iter().enumerate() {
            let text = headers.get(idx).copied().unwrap_or("");
            let pad = if idx + 1 < col_count {
                width.saturating_sub(text.chars().count())
            } else {
                0
            };
            header_parts.push(format!("{}{}", text, " ".repeat(pad)));
            sep_parts.push("-".repeat((*width).max(1)));
        }
        out.push(paint(&header_parts.join("  "), "1", use_color));
        out.push(sep_parts.join("  "));
    }

    for row in rows {
        let mut parts = Vec::with_capacity(col_count);
        for (idx, width) in widths.iter().enumerate() {
            let text = row.get(idx).map(String::as_str).unwrap_or("");
            let pad = if idx + 1 < col_count {
                width.saturating_sub(text.chars().count())
            } else {
                0
            };
            parts.push(format!("{}{}", text, " ".repeat(pad)));
        }
        out.push(parts.join("  "));
    }

    out.join("\n")
}

pub fn render_ok(
    command: &str,
    data: Value,
    warnings: &[String],
    next_steps: &[String],
    opts: OutputOptions,
) -> String {
    if opts.json {
        let env = CliOkEnvelope {
            schema_version: SCHEMA_VERSION,
            ok: true,
            command: command.to_string(),
            exit_code: ExitCode::Ok.as_i32(),
            data,
            warnings: warnings.to_vec(),
            next_steps: next_steps.to_vec(),
        };
        serde_json::to_string_pretty(&env).unwrap_or_else(|_| "{}".to_string())
    } else {
        serde_json::to_string_pretty(&data).unwrap_or_else(|_| "{}".to_string())
    }
}

/// Render a successful command as `CliOkEnvelope` JSON when `opts.json` is true,
/// or as human-readable text followed by any `Warning:` and `Next:` lines.
pub fn render_ok_human(
    command: &str,
    data: Value,
    human_text: &str,
    warnings: &[String],
    next_steps: &[String],
    opts: OutputOptions,
) -> String {
    if opts.json {
        return render_ok(command, data, warnings, next_steps, opts);
    }
    let use_color = should_use_color(opts);
    let mut sections = Vec::new();
    let trimmed = human_text.trim_end();
    if !trimmed.is_empty() {
        sections.push(trimmed.to_string());
    }
    for warning in warnings {
        let label = paint("Warning:", "33", use_color);
        sections.push(format!("{} {}", label, warning));
    }
    for step in next_steps {
        let label = paint("Next:", "36", use_color);
        sections.push(format!("{} {}", label, step));
    }
    sections.join("\n")
}

pub fn render_err(command: &str, err: &CliError, opts: OutputOptions) -> String {
    if opts.json {
        let env = CliErrEnvelope {
            schema_version: SCHEMA_VERSION,
            ok: false,
            command: command.to_string(),
            exit_code: err.exit_code.as_i32(),
            error: CliErrorPayload {
                code: err.code.clone(),
                message: err.message.clone(),
                hint: err.hint.clone(),
            },
        };
        serde_json::to_string_pretty(&env).unwrap_or_else(|_| "{}".to_string())
    } else {
        let badge = format_badge("FAIL", opts);
        match &err.hint {
            Some(hint) => format!("{} {}: {}\nHint: {}", badge, err.code, err.message, hint),
            None => format!("{} {}: {}", badge, err.code, err.message),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    #[test]
    fn color_detection_respects_flags_env_and_tty() {
        let plain = OutputOptions {
            json: false,
            no_color: false,
        };
        assert!(should_use_color_with(plain, None, true));
        assert!(should_use_color_with(plain, Some(""), true));
        assert!(!should_use_color_with(plain, Some("1"), true));
        assert!(!should_use_color_with(plain, None, false));
        assert!(!should_use_color_with(
            OutputOptions {
                json: true,
                no_color: false,
            },
            None,
            true
        ));
        assert!(!should_use_color_with(
            OutputOptions {
                json: false,
                no_color: true,
            },
            None,
            true
        ));
        assert!(!should_use_color(OutputOptions {
            json: true,
            no_color: false,
        }));
    }

    #[test]
    fn badges_format_all_standard_tags() {
        let opts = OutputOptions {
            json: false,
            no_color: true,
        };
        assert_eq!(format_badge("OK", opts), "[OK]");
        assert_eq!(format_badge("warn", opts), "[WARN]");
        assert_eq!(format_badge("[FAIL]", opts), "[FAIL]");
        assert_eq!(format_badge("BLOCKED", opts), "[BLOCKED]");
        assert_eq!(format_badge("INFO", opts), "[INFO]");
        assert_eq!(format_badge("READ-ONLY", opts), "[READ-ONLY]");
        assert_eq!(format_badge("ACTUATOR", opts), "[ACTUATOR]");
        assert_eq!(format_badge("custom", opts), "[CUSTOM]");
    }

    #[test]
    fn kv_table_aligns_keys_and_values() {
        let opts = OutputOptions {
            json: false,
            no_color: true,
        };
        let rendered = render_kv_table(
            "Status",
            &[
                ("model", "yuka-mini2-800-lidar".to_string()),
                ("battery_pct", "88".to_string()),
            ],
            opts,
        );
        let lines: Vec<&str> = rendered.lines().collect();
        assert_eq!(lines.len(), 3);
        assert_eq!(lines[0], "Status");
        assert_eq!(lines[1], "  model        yuka-mini2-800-lidar");
        assert_eq!(lines[2], "  battery_pct  88");
    }

    #[test]
    fn table_renders_headers_separator_and_ragged_rows() {
        let opts = OutputOptions {
            json: false,
            no_color: true,
        };
        let rendered = render_table(
            &["Name", "Role", "Mode"],
            &[
                vec!["probe".into(), "Read bus".into()],
                vec!["api".into(), "HTTP client".into(), "gated".into()],
            ],
            opts,
        );
        let lines: Vec<&str> = rendered.lines().collect();
        assert_eq!(lines.len(), 4);
        assert_eq!(lines[0], "Name   Role         Mode");
        assert_eq!(lines[1], "-----  -----------  -----");
        assert_eq!(lines[2], "probe  Read bus     ");
        assert_eq!(lines[3], "api    HTTP client  gated");
        assert_eq!(render_table(&[], &[], opts), "");
    }

    #[test]
    fn render_ok_human_handles_json_and_text_modes() {
        let json_opts = OutputOptions {
            json: true,
            no_color: true,
        };
        let warnings = vec!["offline replay active".to_string()];
        let next_steps = vec!["Run libremotionctl recon --json".to_string()];
        let js = render_ok_human(
            "probe",
            json!({"connected": true}),
            "Connected ok",
            &warnings,
            &next_steps,
            json_opts,
        );
        let parsed: Value = serde_json::from_str(&js).expect("valid json envelope");
        assert_eq!(parsed["schema_version"], SCHEMA_VERSION);
        assert_eq!(parsed["ok"], true);
        assert_eq!(parsed["command"], "probe");
        assert_eq!(parsed["exit_code"], 0);
        assert_eq!(parsed["data"]["connected"], true);
        assert_eq!(parsed["warnings"][0], "offline replay active");
        assert_eq!(parsed["next_steps"][0], "Run libremotionctl recon --json");

        let text_opts = OutputOptions {
            json: false,
            no_color: true,
        };
        let text = render_ok_human(
            "probe",
            json!({"connected": true}),
            "Connected ok\n",
            &warnings,
            &next_steps,
            text_opts,
        );
        assert_eq!(
            text,
            "Connected ok\nWarning: offline replay active\nNext: Run libremotionctl recon --json"
        );
    }

    #[test]
    fn render_err_preserves_json_and_human_output() {
        let err = CliError::new(ExitCode::SafetyGateBlocked, "blades_armed requires confirm")
            .with_code("BLADES_ARM_GATE")
            .with_hint("Pass --confirm-arm-blades after inspecting the deck.");
        let human = render_err(
            "api settings",
            &err,
            OutputOptions {
                json: false,
                no_color: true,
            },
        );
        assert_eq!(
            human,
            "[FAIL] BLADES_ARM_GATE: blades_armed requires confirm\nHint: Pass --confirm-arm-blades after inspecting the deck."
        );
        let js = render_err(
            "api settings",
            &err,
            OutputOptions {
                json: true,
                no_color: true,
            },
        );
        let parsed: Value = serde_json::from_str(&js).expect("valid error envelope");
        assert_eq!(parsed["ok"], false);
        assert_eq!(parsed["exit_code"], 3);
        assert_eq!(parsed["error"]["code"], "BLADES_ARM_GATE");
    }
}
