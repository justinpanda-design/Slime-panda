use serde_json::Value;
use std::{
    fs,
    path::{Path, PathBuf},
    process::Command,
};
fn cli() -> Command {
    Command::new(env!("CARGO_BIN_EXE_SlimePanda"))
}

#[test]
fn session_exports_validate_before_creation_and_never_overwrite() {
    let input = file("session-demo");
    let output = input.with_extension("jsonl");
    assert!(
        cli()
            .arg("session-demo")
            .arg(&input)
            .output()
            .unwrap()
            .status
            .success()
    );
    let check = || {
        cli()
            .arg("session-check")
            .arg(&input)
            .arg("--output")
            .arg(&output)
            .output()
            .unwrap()
    };
    let original = fs::read_to_string(&input).unwrap();
    fs::write(&input, original.trim_end_matches("END 0\n")).unwrap();
    let bad = check();
    assert!(!bad.status.success() && bad.stdout.is_empty() && !output.exists());
    fs::write(&input, original).unwrap();
    let good = check();
    assert!(
        good.status.success(),
        "{}",
        String::from_utf8_lossy(&good.stderr)
    );
    let report: Value = serde_json::from_slice(&good.stdout).unwrap();
    assert_eq!(report["positions"], serde_json::json!([140, 0, 0]));
    let frames = fs::read_to_string(&output).unwrap();
    assert_eq!(frames.lines().count(), 172);
    assert!(!check().status.success());
    assert_eq!(frames, fs::read_to_string(&output).unwrap());
    fs::remove_file(input).unwrap();
    fs::remove_file(output).unwrap();
}
#[test]
fn baseline_identifies_short_capture_and_recorder_drops() {
    let path = file("baseline");
    let data = concat!(
        "SVN2 sine\n",
        r#"{"us":20000000,"board":1,"seq":1,"kind":17,"rotations":[[0,[0,0,0,1]]],"rssi":null}"#,
        "\nEND 2\n"
    );
    fs::write(&path, data).unwrap();
    let result = cli().arg("baseline").arg(&path).output();
    fs::remove_file(path).unwrap();
    let out = result.unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let r: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(r["synthetic"], true);
    assert_eq!(r["recorder_drops"], 2);
    assert_eq!(r["six_board_coverage"], false);
    let sensor = &r["sensors"]["1:0"];
    assert_eq!(sensor["phases"]["initial_still"]["samples"], 1);
    assert_eq!(
        sensor["phases"]["final_still"]["max_silence_us"],
        20_000_000
    );
    assert!(sensor["return_angle_deg"].is_null());
}

#[test]
fn network_profiles_include_clean_and_combined_controls() {
    let out = cli()
        .args(["network-check", "--cycles", "1", "--seed", "7"])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let v: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(v["seed"], 7);
    let profiles = v["profiles"].as_array().unwrap();
    assert_eq!(profiles.len(), 9);
    assert_eq!(profiles[0]["available_fraction"], 1.);
    assert_eq!(profiles[8]["blackout_drops"], 180);
    assert_eq!(profiles[8]["loss_percent"], 30);
    assert_eq!(profiles[8]["scored_ankles"], 8300);
}

#[test]
fn soak_reports_repeated_fault_recovery() {
    let out = cli()
        .args(["soak-check", "--cycles", "2"])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let r: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(r["ticks"], 10_000);
    assert_eq!(r["invalidations"], 6);
    assert_eq!(r["duplicates"], 2);
    assert_eq!(r["expired"], 4);
    assert!(r["tick_max_ns"].is_number());
}

#[test]
fn stance_modes_report_distinct_motion() {
    for stress in [false, true] {
        let mut cmd = cli();
        cmd.arg("stance-check");
        if stress {
            cmd.arg("--stress");
        }
        let out = cmd.output().unwrap();
        assert!(
            out.status.success(),
            "{}",
            String::from_utf8_lossy(&out.stderr)
        );
        let r: Value = serde_json::from_slice(&out.stdout).unwrap();
        if stress {
            assert_eq!(r["floor_motion"]["slow_slide"]["adaptive_rms_mm"], 0.0);
            for name in ["clean", "noise", "drift", "combined"] {
                assert!(r[name]["adaptive_peak_correction_mm"].is_number());
                assert_eq!(r[name]["ticks"], 10_000);
                assert!(r[name]["lifted_ankle_3d_rms_mm"].is_number());
            }
        } else {
            assert_eq!(r["squat_ticks"], 1000);
            assert_eq!(r["left_recovery_ms"], 10);
        }
    }
}
#[test]
fn offline_driver_round_trip() {
    let out = cli().arg("bridge-check").output().unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let r: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(r["sessions"], 2);
    assert_eq!(r["registrations"], 6);
    assert_eq!(r["invalidations"], 12);
    assert_eq!(r["disconnects"], 6);
    assert_eq!(r["positions"], 276);
    assert_eq!(r["busy_retries"], 30);
    assert_eq!(r["origin_exposure_ms"], 0);
}
#[test]
fn bridge_under_backpressure() {
    let out = cli()
        .args(["bridge-check", "--pipes", "--stress", "--runs", "2"])
        .output()
        .unwrap();
    assert!(
        out.status.success(),
        "{}",
        String::from_utf8_lossy(&out.stderr)
    );
    let r: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(r["sessions"], 2);
    assert_eq!(r["registrations"], 6);
    assert_eq!(r["pipes"], true);
    assert!(r["input_bytes"].as_u64().unwrap() > 0);
    assert!(r["output_bytes"].as_u64().unwrap() > 0);
    assert_eq!(r["scenario_timing"]["runs"], 2);
    assert_eq!(r["blocked_ticks"], 78);
    assert_eq!(r["coalesced_poses"], 42);
    assert_eq!(r["positions"], 234);
    assert_eq!(r["origin_exposure_ms"], 10);
    assert_eq!(r["abrupt_disconnects"], 1);
    assert_eq!(r["disconnects"], 3);
}
fn file(name: &str) -> PathBuf {
    std::env::temp_dir().join(format!("slime-next-{}-{name}.svr", std::process::id()))
}
fn replay(path: &Path) -> Value {
    let out = cli().arg("replay").arg(path).output().unwrap();
    assert!(out.status.success(), "{:?}", out.stderr);
    serde_json::from_slice(&out.stdout).unwrap()
}
#[test]
fn deterministic_loss_noise_and_compare() {
    let a = file("clean");
    let b = file("loss");
    for p in [&a, &b] {
        let mut c = cli();
        c.arg("simulate").arg(p).args(["--seconds", "3"]);
        if p == &b {
            c.args(["--drop-every", "10", "--noise-deg", "2"]);
        }
        assert!(c.status().unwrap().success());
        assert!(!c.output().unwrap().status.success());
    }
    let x = replay(&a);
    assert_eq!(x, replay(&a));
    assert_eq!(x["sensors"]["1:0"]["samples"], 300);
    assert_eq!(x["sensors"]["1:0"]["rate_hz"], 100.);
    let y = replay(&b);
    assert_eq!(y["boards"]["1"]["skipped_seq"], 30);
    assert_eq!(y["sensors"]["1:0"]["max_gap_us"], 20_000);
    assert!(y["sensors"]["1:0"]["reference_rmse_deg"].as_f64().unwrap() > 1.);
    let out = cli().arg("compare").arg(&a).arg(&b).output().unwrap();
    let diff: Value = serde_json::from_slice(&out.stdout).unwrap();
    assert_eq!(diff["candidate_minus_baseline"]["1:0"]["max_gap_us"], 10000);
    fs::remove_file(a).unwrap();
    fs::remove_file(b).unwrap();
}

#[test]
fn burst_without_loss() {
    let path = file("burst");
    assert!(
        cli()
            .arg("simulate")
            .arg(&path)
            .args(["--seconds", "3", "--stall-ms", "200"])
            .status()
            .unwrap()
            .success()
    );
    let r = replay(&path);
    assert_eq!(r["boards"]["1"]["skipped_seq"], 0);
    let s = &r["sensors"]["1:0"];
    assert_eq!(s["max_gap_us"], 210000);
    assert_eq!(s["gaps_followed_by_sub_ms"], 1);
    assert_eq!(s["sub_ms_intervals"], 20);
    assert!(s["reference_rmse_deg"].as_f64().unwrap() > 0.);
    fs::remove_file(path).unwrap();
}

#[test]
fn malformed_tail_rejected_before_output() {
    let input = file("truncated-tail");
    let output = file("truncated-output").with_extension("jsonl");
    let packet =
        r#"{"us":120000001,"board":1,"seq":1,"kind":17,"rotations":[[0,[0,0,0,1]]],"rssi":null}"#;
    // Even baseline must validate beyond its 120-second scoring window.
    fs::write(&input, format!("SVN2 sine\n{packet}\nEND 0\nextra\n")).unwrap();
    for name in ["play", "solve", "replay", "baseline", "evaluate", "compare"] {
        let mut command = cli();
        command.arg(name).arg(&input);
        if name == "solve" {
            command.arg(&output);
        }
        if name == "compare" {
            command.arg(&input);
        }
        let result = command.output().unwrap();
        assert!(!result.status.success(), "{name}");
        assert!(result.stdout.is_empty(), "{name}");
        assert!(
            String::from_utf8_lossy(&result.stderr).contains("invalid END marker"),
            "{name}"
        );
        assert!(!output.exists());
    }
    fs::remove_file(input).unwrap();
}

#[test]
fn playback_warns_once_and_retains_equal_timestamp_order() {
    let input = file("stream-order");
    let mut text = String::from("SVN2 sine\n");
    for board in [6, 2, 5, 3, 4, 1] {
        text.push_str(&format!("{{\"us\":3000,\"board\":{board},\"seq\":1,\"kind\":17,\"rotations\":[[0,[0,0,0,1]]],\"rssi\":null}}\n"));
    }
    text.push_str("END 3\n");
    fs::write(&input, text).unwrap();
    let out = cli().arg("play").arg(&input).output().unwrap();
    fs::remove_file(input).unwrap();
    assert!(out.status.success());
    assert_eq!(
        String::from_utf8_lossy(&out.stderr)
            .matches("dropped 3 packets")
            .count(),
        1
    );
    let boards: Vec<_> = std::str::from_utf8(&out.stdout)
        .unwrap()
        .lines()
        .map(|line| {
            serde_json::from_str::<Value>(line).unwrap()["board"]
                .as_u64()
                .unwrap()
        })
        .collect();
    assert_eq!(boards, [6, 2, 5, 3, 4, 1]);
}

#[test]
fn broken_input_fails() {
    let path = file("broken");
    fs::write(&path, "SVN1 live\n{").unwrap();
    assert!(
        !cli()
            .arg("replay")
            .arg(&path)
            .output()
            .unwrap()
            .status
            .success()
    );
    fs::remove_file(path).unwrap();
}

#[test]
fn standalone_demo_is_branded_and_contains_solved_motion() {
    let path = file("demo").with_extension("html");
    assert!(
        cli()
            .arg("demo")
            .arg(&path)
            .output()
            .unwrap()
            .status
            .success()
    );
    let page = fs::read_to_string(&path).unwrap();
    assert!(page.contains("Motion Lab · Slime Panda"));
    assert!(!page.contains("/*SOURCE*/"));
    assert!(page.contains("const mode='Synthetic'"));
    assert!(page.contains("\"status\":\"tracking\""));
    fs::remove_file(path).unwrap();
}
