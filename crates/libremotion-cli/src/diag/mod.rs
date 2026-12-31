pub mod profiles;
pub mod protocol;

use crate::diag::profiles::{
    find_profile, find_test, read_only_tests, self_check_tests, DiagCommandStep, DiagRisk,
    DiagTestDescriptor, RuleOutcome,
};
use crate::diag::protocol::{
    decode_luba_msg, encode_msgbus_request, encode_pdt_info_request, parse_bms_report,
    parse_motor_show, run_with_pdt_guard, BmsReport, DecodedLubaMsg, MotorShowKind,
    MotorShowReport, MsgbusPkt, PdtSessionGuard, DEV_MAINCTL, DEV_MOBILEAPP, MSGBUS_TYPE_PDT_CMD,
    PDT_MOD_BATTERY,
};
use crate::transport::DiagTransport;
use serde::Serialize;
use std::time::Duration;

#[derive(Debug, Clone, PartialEq, Eq, Serialize)]
pub struct DiagStepResult {
    pub key: String,
    pub group: String,
    pub risk: DiagRisk,
    pub status: String,
    pub raw_reply: String,
    pub rule_outcomes: Vec<RuleOutcome>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub error: Option<String>,
}

#[derive(Debug, Clone, Serialize)]
pub struct DiagReport {
    pub model: String,
    pub transport: String,
    pub operation: String,
    pub steps: Vec<DiagStepResult>,
}

#[derive(Debug, Clone, Copy, Default)]
pub struct BenchTestOptions {
    pub allow_actuators: bool,
    pub blades_removed: bool,
    pub use_pdt: bool,
}

fn send_step<T: DiagTransport + ?Sized>(
    transport: &mut T,
    step: DiagCommandStep,
    seq: i32,
) -> Result<String, String> {
    let pkt = MsgbusPkt::from_ascii_nul_payload(
        step.cmd,
        step.cmd_sub,
        step.target,
        DEV_MOBILEAPP as i32,
        step.data,
        seq,
    );
    let wire = encode_msgbus_request(&pkt, seq, 0, 0);
    let raw_rsp = transport.exchange(&wire, Duration::from_secs(step.timeout_secs.max(1)))?;
    match decode_luba_msg(&raw_rsp)? {
        DecodedLubaMsg::Msgbus { pkt: rsp_pkt, .. } => Ok(rsp_pkt.decode_data_text()),
        DecodedLubaMsg::PdtInfoRsp { data_lines, .. } => Ok(data_lines.join("\n")),
        _ => Ok(String::new()),
    }
}

fn exec_read_descriptor<T: DiagTransport + ?Sized>(
    transport: &mut T,
    desc: &DiagTestDescriptor,
    seq: &mut i32,
) -> DiagStepResult {
    let Some(get_step) = desc.get else {
        return DiagStepResult {
            key: desc.key.to_string(),
            group: desc.group.to_string(),
            risk: desc.risk,
            status: "skipped".to_string(),
            raw_reply: String::new(),
            rule_outcomes: Vec::new(),
            error: Some("test has no get command".to_string()),
        };
    };

    let current_seq = *seq;
    *seq = seq.wrapping_add(1);
    let res = send_step(transport, get_step, current_seq);

    // Always issue `done` cleanup when a test descriptor defines one (e.g. ppsSet 0, rainSet 0).
    let done_err = if let Some(done_step) = desc.done {
        let done_seq = *seq;
        *seq = seq.wrapping_add(1);
        send_step(transport, done_step, done_seq).err()
    } else {
        None
    };

    match (res, done_err) {
        (Ok(reply), None) => {
            let outcomes: Vec<RuleOutcome> = desc.rules.iter().map(|r| r.evaluate(&reply)).collect();
            let status = if reply.trim().is_empty() {
                "no_data"
            } else if outcomes.is_empty() || outcomes.iter().all(|o| *o == RuleOutcome::Pass) {
                "ok"
            } else if outcomes.iter().any(|o| *o == RuleOutcome::Fail) {
                "fail"
            } else {
                "partial"
            };
            DiagStepResult {
                key: desc.key.to_string(),
                group: desc.group.to_string(),
                risk: desc.risk,
                status: status.to_string(),
                raw_reply: reply,
                rule_outcomes: outcomes,
                error: None,
            }
        }
        (Ok(reply), Some(derr)) => DiagStepResult {
            key: desc.key.to_string(),
            group: desc.group.to_string(),
            risk: desc.risk,
            status: "cleanup_failed".to_string(),
            raw_reply: reply,
            rule_outcomes: Vec::new(),
            error: Some(format!("done cleanup failed: {}", derr)),
        },
        (Err(err), derr) => {
            let msg = match derr {
                Some(d) => format!("{} (done cleanup failed: {})", err, d),
                None => err,
            };
            DiagStepResult {
                key: desc.key.to_string(),
                group: desc.group.to_string(),
                risk: desc.risk,
                status: "error".to_string(),
                raw_reply: String::new(),
                rule_outcomes: Vec::new(),
                error: Some(msg),
            }
        }
    }
}

/// Read-only communication and peripheral probe scoped to `model`.
pub fn run_probe<T: DiagTransport + ?Sized>(transport: &mut T, model: &str) -> Result<DiagReport, String> {
    let profile = find_profile(model)
        .ok_or_else(|| format!("unknown diagnostic model profile '{}'", model))?;
    let mut seq = 1;
    let steps = read_only_tests(profile.code)
        .into_iter()
        .filter(|t| t.group == "communication" || t.group == "imu")
        .map(|t| exec_read_descriptor(transport, t, &mut seq))
        .collect();
    Ok(DiagReport {
        model: profile.code.to_string(),
        transport: transport.name().to_string(),
        operation: "probe".to_string(),
        steps,
    })
}

/// Read extended BMS diagnostics via `type = 252 / PDT_MOD_BATTERY (53)`.
///
/// When `use_pdt` is true, opens PDT mode (`83/1`) and always closes it (`83/3`).
/// When `use_pdt` is false, queries `pdt_type = 53` passively for field reads.
pub fn run_bms<T: DiagTransport + ?Sized>(
    transport: &mut T,
    use_pdt: bool,
    session_id: &str,
) -> Result<BmsReport, String> {
    let timeout = Duration::from_secs(5);
    let query_fn = |t: &mut T, seq: &mut i32| -> Result<BmsReport, String> {
        let req = encode_pdt_info_request(session_id, PDT_MOD_BATTERY, *seq);
        *seq = seq.wrapping_add(1);
        let raw = t.exchange(&req, timeout)?;
        match decode_luba_msg(&raw)? {
            DecodedLubaMsg::PdtInfoRsp { data_lines, .. } => Ok(parse_bms_report(&data_lines)),
            other => Err(format!("expected PdtInfoRsp for BMS query, got {:?}", other)),
        }
    };
    if use_pdt {
        run_with_pdt_guard(transport, timeout, 1, query_fn)
    } else {
        let mut seq = 1;
        query_fn(transport, &mut seq)
    }
}

/// Read-only wheel, cutter, and lift motor telemetry (`wheelShow`, `knifeShow`, `liftMotorShowEnable`).
pub fn run_motors<T: DiagTransport + ?Sized>(
    transport: &mut T,
) -> Result<Vec<MotorShowReport>, String> {
    let queries = [
        (MotorShowKind::Wheel, 24, "wheelShow"),
        (MotorShowKind::Knife, 25, "knifeShow"),
        (MotorShowKind::Lift, 43, "liftMotorShowEnable"),
    ];
    let mut reports = Vec::with_capacity(queries.len());
    for (idx, (kind, cmd_sub, cmd_text)) in queries.into_iter().enumerate() {
        let step = DiagCommandStep {
            msg_type: protocol::LUBA_MSG_TYPE_EMBED_SYS,
            cmd: MSGBUS_TYPE_PDT_CMD,
            cmd_sub,
            target: DEV_MAINCTL as i32,
            data: Some(cmd_text),
            timeout_secs: 5,
        };
        let reply = send_step(transport, step, (idx + 1) as i32)?;
        reports.push(parse_motor_show(kind, &reply));
    }
    Ok(reports)
}

/// Model-scoped read-only sensor sweep (IMU, LiDAR, temperatures, charging, ultrasonic).
pub fn run_sensors<T: DiagTransport + ?Sized>(
    transport: &mut T,
    model: &str,
) -> Result<DiagReport, String> {
    let profile = find_profile(model)
        .ok_or_else(|| format!("unknown diagnostic model profile '{}'", model))?;
    let mut seq = 1;
    let steps = read_only_tests(profile.code)
        .into_iter()
        .filter(|t| {
            matches!(
                t.group,
                "imu"
                    | "lidar"
                    | "wheel_motor"
                    | "cutting_motor"
                    | "charging"
                    | "ultrasonic"
            )
        })
        .map(|t| exec_read_descriptor(transport, t, &mut seq))
        .collect();
    Ok(DiagReport {
        model: profile.code.to_string(),
        transport: transport.name().to_string(),
        operation: "sensors".to_string(),
        steps,
    })
}

/// Model-scoped read-only RTK / GNSS / LoRa diagnostics (never sends `ppsSet`).
pub fn run_rtk_diag<T: DiagTransport + ?Sized>(
    transport: &mut T,
    model: &str,
) -> Result<DiagReport, String> {
    let profile = find_profile(model)
        .ok_or_else(|| format!("unknown diagnostic model profile '{}'", model))?;
    let mut seq = 1;
    let steps = read_only_tests(profile.code)
        .into_iter()
        .filter(|t| t.group == "gnss")
        .map(|t| exec_read_descriptor(transport, t, &mut seq))
        .collect();
    Ok(DiagReport {
        model: profile.code.to_string(),
        transport: transport.name().to_string(),
        operation: "rtk".to_string(),
        steps,
    })
}

/// Model-scoped self-check suite; never executes `ActuatorHazard` descriptors.
pub fn run_self_check<T: DiagTransport + ?Sized>(
    transport: &mut T,
    model: &str,
    include_manual: bool,
) -> Result<DiagReport, String> {
    let profile = find_profile(model)
        .ok_or_else(|| format!("unknown diagnostic model profile '{}'", model))?;
    let mut seq = 1;
    let steps = self_check_tests(profile.code, include_manual)
        .into_iter()
        .map(|t| exec_read_descriptor(transport, t, &mut seq))
        .collect();
    Ok(DiagReport {
        model: profile.code.to_string(),
        transport: transport.name().to_string(),
        operation: "self-check".to_string(),
        steps,
    })
}

/// Execute a single model-scoped bench test with strict safety gates and guaranteed teardown.
pub fn run_bench_test<T: DiagTransport + ?Sized>(
    transport: &mut T,
    model: &str,
    key: &str,
    opts: BenchTestOptions,
) -> Result<DiagStepResult, String> {
    let (profile, desc) = find_test(model, key).ok_or_else(|| {
        format!(
            "test '{}' is not registered for model profile '{}'",
            key, model
        )
    })?;

    if desc.risk == DiagRisk::ActuatorHazard && !opts.allow_actuators {
        return Err(format!(
            "refusing actuator-hazard test '{}/{}' without allow_actuators=true",
            profile.code, desc.key
        ));
    }
    let is_cutter = desc.group == "cutting_motor" && desc.risk == DiagRisk::ActuatorHazard;
    if is_cutter && !opts.blades_removed {
        return Err(format!(
            "refusing cutter test '{}/{}' without blades_removed=true",
            profile.code, desc.key
        ));
    }

    let exec_inner = |t: &mut T, seq: &mut i32| -> Result<DiagStepResult, String> {
        let mut op_res: Result<String, String> = Ok(String::new());
        if let Some(set_step) = desc.set {
            let s = *seq;
            *seq = seq.wrapping_add(1);
            if let Err(e) = send_step(t, set_step, s) {
                op_res = Err(e);
            }
        }
        if op_res.is_ok() {
            if let Some(get_step) = desc.get {
                let s = *seq;
                *seq = seq.wrapping_add(1);
                op_res = send_step(t, get_step, s);
            }
        }

        // Always execute `done` teardown even if `set` or `get` failed.
        let done_res = if let Some(done_step) = desc.done {
            let s = *seq;
            *seq = seq.wrapping_add(1);
            send_step(t, done_step, s)
        } else {
            Ok(String::new())
        };

        match (op_res, done_res) {
            (Ok(reply), Ok(_)) => {
                let outcomes: Vec<RuleOutcome> =
                    desc.rules.iter().map(|r| r.evaluate(&reply)).collect();
                let status = if reply.trim().is_empty() && desc.get.is_some() {
                    "no_data"
                } else if outcomes.is_empty() || outcomes.iter().all(|o| *o == RuleOutcome::Pass) {
                    "ok"
                } else if outcomes.iter().any(|o| *o == RuleOutcome::Fail) {
                    "fail"
                } else {
                    "partial"
                };
                Ok(DiagStepResult {
                    key: desc.key.to_string(),
                    group: desc.group.to_string(),
                    risk: desc.risk,
                    status: status.to_string(),
                    raw_reply: reply,
                    rule_outcomes: outcomes,
                    error: None,
                })
            }
            (Ok(_), Err(derr)) => Err(format!("bench test teardown failed: {}", derr)),
            (Err(err), Ok(_)) => Err(err),
            (Err(err), Err(derr)) => Err(format!("{} (teardown also failed: {})", err, derr)),
        }
    };

    if opts.use_pdt {
        let mut guard = PdtSessionGuard::open(transport, Duration::from_secs(5), 1)?;
        let mut seq = guard.next_seq();
        let outcome = exec_inner(guard.transport_mut(), &mut seq);
        let close_res = guard.close();
        match (outcome, close_res) {
            (Ok(val), Ok(_)) => Ok(val),
            (Ok(_), Err(ce)) => Err(format!("PDT close failed: {}", ce)),
            (Err(oe), Ok(_)) => Err(oe),
            (Err(oe), Err(ce)) => Err(format!("{} (PDT close also failed: {})", oe, ce)),
        }
    } else {
        let mut seq = 1;
        exec_inner(transport, &mut seq)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::diag::protocol::{PDT_CMD_CLOSE, PDT_CMD_OPEN};
    use libremotion_hw::McuFrame;

    struct RecordingTransport {
        sent: Vec<DecodedLubaMsg>,
        fail_on_cmd_sub: Option<i32>,
    }

    impl DiagTransport for RecordingTransport {
        fn name(&self) -> &str {
            "recording"
        }

        fn exchange(&mut self, request_payload: &[u8], _timeout: Duration) -> Result<Vec<u8>, String> {
            let decoded = decode_luba_msg(request_payload)?;
            self.sent.push(decoded.clone());
            if let DecodedLubaMsg::Msgbus { pkt, .. } = decoded {
                if self.fail_on_cmd_sub == Some(pkt.type_command)
                    && !pkt.decode_data_text().contains("Set 0")
                {
                    return Err("simulated actuator error".to_string());
                }
                let reply_text = match (pkt.msg_type, pkt.type_command) {
                    (83, _) => "OK",
                    (128, 4) => "status:OK",
                    (130, 5) => "mcu-log:PING_PONG_TEST OK",
                    (130, 24) => "WLine:1.0 WAng:0.0",
                    (130, 25) => "KMSpe:3000",
                    (130, 43) => "height:70,current:0.0",
                    _ => "ok",
                };
                let rsp = MsgbusPkt::from_ascii_nul_payload(
                    pkt.msg_type,
                    pkt.type_command,
                    DEV_MOBILEAPP as i32,
                    pkt.recv_device_id,
                    Some(reply_text),
                    pkt.seqs,
                );
                return Ok(encode_msgbus_request(&rsp, pkt.seqs, 0, 0));
            }
            Ok(request_payload.to_vec())
        }

        fn send_mcu_frame(&mut self, frame: &McuFrame, _timeout: Duration) -> Result<McuFrame, String> {
            Ok(frame.clone())
        }
    }

    #[test]
    fn bench_test_enforces_actuator_and_blade_gates_and_always_tears_down() {
        let mut t = RecordingTransport {
            sent: Vec::new(),
            fail_on_cmd_sub: None,
        };
        assert!(run_bench_test(&mut t, "HM430", "wheel_forward", BenchTestOptions::default()).is_err());
        assert!(t.sent.is_empty());

        let no_blades = BenchTestOptions {
            allow_actuators: true,
            blades_removed: false,
            use_pdt: false,
        };
        assert!(run_bench_test(&mut t, "HM430", "cutter_spin", no_blades).is_err());
        assert!(t.sent.is_empty());

        // Simulate failure on knifeSet 1 3000 with PDT enabled: done (`knifeSet 0`) + PDT close must still transmit.
        t.fail_on_cmd_sub = Some(25);
        let opts = BenchTestOptions {
            allow_actuators: true,
            blades_removed: true,
            use_pdt: true,
        };
        assert!(run_bench_test(&mut t, "HM430", "cutter_spin", opts).is_err());
        assert_eq!(t.sent.len(), 4);
        match &t.sent[0] {
            DecodedLubaMsg::Msgbus { pkt, .. } => assert_eq!(pkt.type_command, PDT_CMD_OPEN),
            _ => panic!("expected PDT open"),
        }
        match &t.sent[2] {
            DecodedLubaMsg::Msgbus { pkt, .. } => assert_eq!(pkt.decode_data_text(), "knifeSet 0"),
            _ => panic!("expected knifeSet 0 teardown"),
        }
        match &t.sent[3] {
            DecodedLubaMsg::Msgbus { pkt, .. } => assert_eq!(pkt.type_command, PDT_CMD_CLOSE),
            _ => panic!("expected PDT close"),
        }
    }

    #[test]
    fn run_motors_returns_structured_reports() {
        let mut t = RecordingTransport {
            sent: Vec::new(),
            fail_on_cmd_sub: None,
        };
        let reports = run_motors(&mut t).unwrap();
        assert_eq!(reports.len(), 3);
        assert_eq!(reports[0].wheel_line_mps, Some(1.0));
        assert_eq!(reports[1].knife_rpm_main, Some(3000.0));
        assert_eq!(reports[2].lift_height_mm, Some(70.0));
    }
}
