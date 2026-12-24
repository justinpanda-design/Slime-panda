//! Offline validation for Bruce Hahne's CMU MotionBuilder conversion only.
//! Retarget the two limb directions to 44 cm each. Strip translation so
//! hip placement, actor scale and the floor cannot affect the comparison.
use crate::body::{self, Anchors, Dimensions, Frame};
use anyhow::{Context, Result, ensure};
use glam::{DQuat as Q, DVec3 as V, EulerRot};
use serde::Serialize;
use std::{io::Read, path::Path};
mod continuity;
mod extension;
mod replay;
use continuity::Continuity;

#[derive(Default, Serialize)]
pub(crate) struct Scores {
    frames: usize,
    ideal: Errors,
    shin_yaw_5deg: Errors,
    shin_pitch_5deg: Errors,
    six_board: replay::Report,
}

#[derive(Default, Serialize)]
struct Errors {
    signed_clamp_rms_mm: f64,
    endpoint_changes: usize,
    current_rms_mm: f64,
    current_peak_mm: f64,
    limited_swing_rms_mm: f64,
    wider_hinge_rms_mm: f64,
    direct_rms_mm: f64,
    continuity_rms_mm: f64,
    continuity_peak_mm: f64,
    adaptive_rms_mm: f64,
    adaptive_peak_mm: f64,
    axis_switches: usize,
    discontinuities: usize,
    reversed_samples: usize,
    extended_samples: usize,
    extension: extension::Comparison,
    #[serde(skip)]
    history: [Continuity; 2],
}

impl Errors {
    fn add(&mut self, side: usize, thigh: Q, shin: Q, expected: V) {
        let mut rot = [None; 13];
        // Co-rotate the pelvis with the thigh to isolate the knee constraint.
        rot[0] = Some(thigh);
        rot[2] = Some(thigh);
        rot[4] = Some(shin);
        let mut f = Frame::new(0);
        body::solve(&mut f, &rot, Dimensions::default(), Anchors::default());
        let joint = |key: &str| V::from_array(f.joints[key]);
        let actual = joint("left_ankle") - joint("left_hip");
        let local = thigh.conjugate() * (shin * V::NEG_Y);
        self.extension.add(thigh, local, actual, expected);
        let old = local.z.atan2(-local.y).clamp(0., 155_f64.to_radians());
        self.endpoint_changes += usize::from((old.to_degrees() - f.knee_deg[0]).abs() > 1.);
        let previous = thigh * (V::NEG_Y + Q::from_rotation_x(-old) * V::NEG_Y) * 0.44;
        self.signed_clamp_rms_mm += (previous.distance(expected) * 1000.).powi(2);
        let error = actual.distance(expected) * 1000.;
        self.current_rms_mm += error * error;
        self.current_peak_mm = self.current_peak_mm.max(error);
        // Allow up to 5 degrees of residual swing away from the hinge.
        let constrained = (joint("left_ankle") - joint("left_knee")).normalize();
        let raw = shin * V::NEG_Y;
        let arc = Q::from_rotation_arc(constrained, raw);
        let weight = (5_f64.to_radians() / arc.to_scaled_axis().length().max(1e-9)).min(1.);
        let limited = Q::IDENTITY.slerp(arc, weight) * constrained;
        let score = |v: V| (((thigh * V::NEG_Y + v) * 0.44).distance(expected) * 1000.).powi(2);
        self.limited_swing_rms_mm += score(limited);
        self.direct_rms_mm += score(raw);
        // Compare extra sagittal travel without admitting lateral yaw.
        let angle = local.z.atan2(-local.y);
        let widened = if angle < (-100_f64).to_radians() {
            165_f64.to_radians()
        } else {
            angle.clamp((-5_f64).to_radians(), 165_f64.to_radians())
        };
        self.wider_hinge_rms_mm += score(thigh * Q::from_rotation_x(-widened) * V::NEG_Y);
        let preview = self.history[side].step(thigh, shin);
        self.axis_switches += usize::from(preview.switched);
        self.discontinuities += usize::from(preview.discontinuity);
        self.reversed_samples += usize::from(preview.reversed);
        self.extended_samples += usize::from(preview.extended);
        let squared = score(preview.constrained);
        self.continuity_rms_mm += squared;
        self.continuity_peak_mm = self.continuity_peak_mm.max(squared.sqrt());
        let squared = score(preview.adaptive);
        self.adaptive_rms_mm += squared;
        self.adaptive_peak_mm = self.adaptive_peak_mm.max(squared.sqrt());
    }
    fn finish(&mut self, count: usize) {
        self.extension.finish(count);
        for sum in [
            &mut self.signed_clamp_rms_mm,
            &mut self.current_rms_mm,
            &mut self.limited_swing_rms_mm,
            &mut self.wider_hinge_rms_mm,
            &mut self.direct_rms_mm,
            &mut self.continuity_rms_mm,
            &mut self.adaptive_rms_mm,
        ] {
            *sum = (*sum / count as f64).sqrt();
        }
    }
}

pub(crate) fn check(path: &Path) -> Result<Scores> {
    let mut text = String::new();
    const LIMIT: u64 = 32 * 1024 * 1024;
    std::fs::File::open(path)?
        .take(LIMIT + 1)
        .read_to_string(&mut text)?;
    ensure!(text.len() as u64 <= LIMIT, "BVH exceeds 32 MiB");
    parse(&text)
}

fn parse(text: &str) -> Result<Scores> {
    parse_with_phase(text, 0)
}

fn parse_with_phase(text: &str, gap_phase_ms: u64) -> Result<Scores> {
    let mut result = Scores::default();
    let mut replay = replay::Trial::new()?;
    replay.gap_phase_ms = gap_phase_ms;
    let frames = walk(text, |n, sample, expected| {
        for (side, expected) in expected.into_iter().enumerate() {
            let (thigh, shin) = (sample[2 + side], sample[4 + side]);
            result.ideal.add(side, thigh, shin, expected);
            result.shin_yaw_5deg.add(
                side,
                thigh,
                Q::from_rotation_y(5_f64.to_radians()) * shin,
                expected,
            );
            result.shin_pitch_5deg.add(
                side,
                thigh,
                shin * Q::from_rotation_x(5_f64.to_radians()),
                expected,
            );
        }
        replay.push(n, *sample, &mut result.six_board)
    })?;
    result.frames = frames - 1;
    result.six_board.finish();
    result.ideal.finish(2 * result.frames);
    result.shin_yaw_5deg.finish(2 * result.frames);
    result.shin_pitch_5deg.finish(2 * result.frames);
    Ok(result)
}

/// Read a local converted clip into per-frame `[hip, chest, left thigh, right
/// thigh, left shin, right shin]` orientations at 120 Hz (T-pose skipped).
pub(crate) fn load(path: &Path) -> Result<Vec<[Q; 6]>> {
    let mut text = String::new();
    const LIMIT: u64 = 32 * 1024 * 1024;
    std::fs::File::open(path)?
        .take(LIMIT + 1)
        .read_to_string(&mut text)?;
    ensure!(text.len() as u64 <= LIMIT, "BVH exceeds 32 MiB");
    let mut out = Vec::new();
    walk(&text, |_, sample, _| {
        out.push(*sample);
        Ok(())
    })?;
    Ok(out)
}

/// Validate the supported hierarchy and call `visit(scored index, segment
/// orientations, hip-relative knee-to-ankle reference per side)` per frame.
/// Returns the frame count including the converter's T-pose.
fn walk(text: &str, mut visit: impl FnMut(usize, &[Q; 6], [V; 2]) -> Result<()>) -> Result<usize> {
    let (header, data) = text.split_once("MOTION").context("missing MOTION")?;
    ensure!(header.len() < 65536, "oversized hierarchy");
    let mut tokens = header.split_whitespace();
    ensure!(tokens.next() == Some("HIERARCHY"), "missing HIERARCHY");
    let mut offsets = [V::ZERO; 11];
    let names = [
        "Hips",
        "LHipJoint",
        "LeftUpLeg",
        "LeftLeg",
        "LeftFoot",
        "LeftToeBase",
        "RHipJoint",
        "RightUpLeg",
        "RightLeg",
        "RightFoot",
        "RightToeBase",
    ];
    for (i, name) in names.iter().enumerate() {
        if i == 6 {
            ensure!(
                tokens.by_ref().take(4).eq(["End", "Site", "{", "OFFSET"]),
                "missing toe site"
            );
            tokens.by_ref().take(3).for_each(drop);
            ensure!(
                tokens.by_ref().take(6).all(|t| t == "}"),
                "unexpected left hierarchy"
            );
        }
        let kind = if i == 0 { "ROOT" } else { "JOINT" };
        ensure!(
            tokens.by_ref().take(4).eq([kind, *name, "{", "OFFSET"]),
            "expected CMU joint {name}"
        );
        for v in offsets[i].as_mut() {
            *v = tokens.next().context("missing offset")?.parse()?;
        }
        ensure!(tokens.next() == Some("CHANNELS"), "missing channels");
        if i == 0 {
            ensure!(
                tokens
                    .by_ref()
                    .take(4)
                    .eq(["6", "Xposition", "Yposition", "Zposition"]),
                "unexpected root"
            );
        } else {
            ensure!(tokens.next() == Some("3"), "unexpected joint channels");
        }
        ensure!(
            tokens
                .by_ref()
                .take(3)
                .eq(["Zrotation", "Yrotation", "Xrotation"]),
            "expected ZYX"
        );
    }
    let mut lines = data.trim().lines();
    let frames: usize = lines
        .next()
        .and_then(|s| s.strip_prefix("Frames:"))
        .context("missing count")?
        .trim()
        .parse()?;
    ensure!((2..=100_000).contains(&frames), "invalid frame count");
    let period: f64 = lines
        .next()
        .and_then(|s| s.strip_prefix("Frame Time:"))
        .context("missing frame time")?
        .trim()
        .parse()?;
    ensure!(
        (period - 1. / 120.).abs() < 0.00001,
        "expected 120 Hz CMU conversion"
    );
    let mut row = [0_f64; 96];
    for n in 0..frames {
        let mut values = lines
            .next()
            .context("missing motion frame")?
            .split_whitespace();
        for v in &mut row {
            *v = values.next().context("short frame")?.parse()?;
            ensure!(v.is_finite() && v.abs() < 1e6, "invalid value");
        }
        ensure!(values.next().is_none(), "unexpected extra channels");
        if n == 0 {
            continue;
        } // T-pose inserted by the converter
        let rotation = |i: usize| {
            let j = 3 + i * 3;
            Q::from_euler(
                EulerRot::ZYX,
                row[j].to_radians(),
                row[j + 1].to_radians(),
                row[j + 2].to_radians(),
            )
        };
        let basis = Q::from_rotation_y(std::f64::consts::PI);
        let root = basis * rotation(0) * basis.conjugate();
        let mut sample = [root; 6];
        let mut reference = [V::ZERO; 2];
        for (side, i) in [1, 6].into_iter().enumerate() {
            let upper = basis * rotation(0) * rotation(i) * rotation(i + 1);
            let lower = upper * rotation(i + 2);
            let direction = |v: V| -> Result<V> {
                ensure!(
                    v.is_finite() && (0.1..100.).contains(&v.length()) && v.y < 0.,
                    "bad leg offset"
                );
                Ok(v.normalize())
            };
            let a = direction(offsets[i + 2])?;
            let b = direction(offsets[i + 3])?;
            let expected = (upper * a + lower * b) * 0.44;
            // CMU faces +Z; convert the local lateral hinge axis as well
            // as the world frame. Otherwise flexion reads as extension.
            let thigh = upper * Q::from_rotation_arc(V::NEG_Y, a) * basis.conjugate();
            let shin = lower * Q::from_rotation_arc(V::NEG_Y, b) * basis.conjugate();
            sample[2 + side] = thigh;
            sample[4 + side] = shin;
            reference[side] = expected;
        }
        visit(n - 1, &sample, reference)?;
    }
    ensure!(lines.next().is_none(), "extra frames");
    Ok(frames)
}

#[test]
fn reference_clip_checks_are_local() {
    // The corpus is optional; ordinary builds must not require user data.
    assert!(parse("MOTION").is_err());
    assert!(parse(&format!("{}MOTION", " ".repeat(65537))).is_err());
}

#[cfg(test)]
fn verify_reference(id: &str, report: &Scores) {
    // Independent matrix calculations: two leg frames in the original
    // +Z-forward BVH basis, with no quaternion or solver calls.
    let (switches, reversed, jumps, base, continuous, adaptive, biased) = match id {
        "111_03" => (4, 180, 0, 112.090, 5.594, 0., 10.046),
        "111_12" => (4, 96, 2, 87.614, 0.009, 0., 11.845),
        "133_01" => (0, 0, 0, 0.028, 0.028, 0.028, 7.287),
        "133_02" => (0, 0, 0, 0.028, 0.028, 0.028, 6.896),
        "69_71" => (0, 0, 0, 13.394, 13.394, 1.194, 3.411),
        "22_14" => (0, 0, 0, 10.214, 10.214, 0., 2.174),
        "114_16" => (0, 0, 0, 1.099, 1.099, 0., 10.905),
        "75_16" => (0, 0, 3, 0.225, 0.225, 0.225, 6.084),
        _ => return,
    };
    let x = &report.ideal;
    assert_eq!(
        (x.axis_switches, x.reversed_samples, x.discontinuities),
        (switches, reversed, jumps),
        "{id}"
    );
    for (actual, expected) in [
        (x.current_rms_mm, base),
        (x.continuity_rms_mm, continuous),
        (x.adaptive_rms_mm, adaptive),
        (report.shin_yaw_5deg.adaptive_rms_mm, biased),
    ] {
        assert!(
            (actual - expected).abs() < 0.002,
            "{id}: {actual} vs {expected}"
        );
    }
}

#[test]
#[ignore = "requires lateral movement clips; see docs/pose-validation.md"]
fn lateral_motion_corpus() -> Result<()> {
    for id in [
        "141_32", "75_05", "127_13", "127_14", "141_30", "141_31", "141_33", "141_34", "05_11",
        "69_42",
    ] {
        let file = format!("target/cmu-validation/{id}.bvh");
        let report = check(Path::new(&file)).with_context(|| file)?;
        verify_replay(id, &report);
        for (trial, x) in [
            ("ideal", &report.ideal),
            ("yaw", &report.shin_yaw_5deg),
            ("pitch", &report.shin_pitch_5deg),
        ] {
            let e = &x.extension;
            println!(
                "{id} {trial} {} {} {:.3} {:.3} {:.3} {:.3} {:.3} {:.3} {:.3}",
                report.frames,
                e.adjusted,
                x.current_rms_mm,
                e.shared.ankle_rms_mm,
                e.shared.knee_rms_mm,
                e.bounded.ankle_rms_mm,
                e.bounded.knee_rms_mm,
                e.balanced.ankle_rms_mm,
                e.balanced.knee_rms_mm
            );
            assert!(e.bounded.knee_peak_mm < 19.2);
            assert!(e.shared.ankle_rms_mm.is_finite());
        }
        if id == "141_32" {
            let x = &report.ideal;
            assert!(x.extension.shared.ankle_rms_mm < x.current_rms_mm);
            assert!(x.extension.shared.knee_rms_mm > x.extension.bounded.knee_rms_mm);
        }
    }
    Ok(())
}

#[cfg(test)]
fn verify_replay(id: &str, report: &Scores) {
    let r = &report.six_board;
    println!("pipeline {id} {}", serde_json::to_string(r).unwrap());
    assert_eq!(r.ticks, 1 + (report.frames - 1) * 500 / 120);
    assert_eq!(r.ticks, r.stress.scored_ticks + r.stress.withheld_ticks);
    assert_eq!(r.stress.withheld_ticks > 0, r.ticks > 345);
    assert!(r.stress.scored_ticks > 0);
    if id == "141_32" {
        assert!(r.balanced.ankle_rms_mm < 10. && r.filtered.ankle_rms_mm > 24.);
        assert_eq!(r.stress.withheld_ticks, 240);
        assert!(r.stress.balanced.ankle_rms_mm < 34. && r.stress.baseline.ankle_rms_mm > 40.);
    }
    if id == "49_06" {
        assert!(r.stress.balanced.ankle_rms_mm > r.stress.baseline.ankle_rms_mm);
    }
    if id == "111_03" || id == "111_12" {
        assert!(r.continuous.ankle_rms_mm < 0.2 * r.filtered.ankle_rms_mm);
    }
    assert!(r.filtered.ankle_rms_mm.is_finite());
    if report.ideal.axis_switches == 0 && report.ideal.discontinuities == 0 {
        assert_eq!(r.filtered, r.continuous);
    }
}

/// Subjects first scored after parameters were chosen; never tune on them.
pub(crate) const HOLDOUT: [&str; 10] = [
    "06_08", "09_12", "82_01", "85_02", "90_01", "91_01", "104_01", "115_01", "118_01", "125_01",
];

#[test]
#[ignore = "requires ten held-out subjects; see docs/pose-validation.md"]
fn gap_phase_sweep() -> Result<()> {
    for phase in [0, 400, 800, 1200, 1600] {
        let mut ticks = 0;
        let mut worse = 0;
        let mut sums = [0.; 4];
        for id in HOLDOUT {
            let file = format!("target/cmu-validation/{id}.bvh");
            let text = std::fs::read_to_string(&file)?;
            let report = parse_with_phase(&text, phase)?;
            let r = &report.six_board;
            let s = &r.stress;
            assert_eq!(s.scored_ticks + s.withheld_ticks, r.ticks);
            ticks += s.scored_ticks;
            worse += usize::from(s.hybrid.ankle_rms_mm > s.baseline.ankle_rms_mm);
            for (j, x) in [&s.baseline, &s.hybrid].into_iter().enumerate() {
                sums[2 * j] += s.scored_ticks as f64 * x.ankle_rms_mm.powi(2);
                sums[2 * j + 1] += s.scored_ticks as f64 * x.knee_rms_mm.powi(2);
            }
        }
        let rms = sums.map(|x| (x / ticks as f64).sqrt());
        println!("gap phase {phase}: {ticks} ticks, {worse} regressions, {rms:?}");
        assert!(rms.iter().all(|x| x.is_finite()));
    }
    Ok(())
}

#[test]
#[ignore = "requires ten held-out subjects; see docs/pose-validation.md"]
fn held_out_motion_corpus() -> Result<()> {
    let mut ticks = [0usize; 2];
    let mut sums = [[0.; 8]; 2];
    for id in HOLDOUT {
        let file = format!("target/cmu-validation/{id}.bvh");
        let report = check(Path::new(&file)).with_context(|| file)?;
        verify_replay(id, &report);
        let r = &report.six_board;
        let s = &r.stress;
        for (i, (n, paths)) in [
            (r.ticks, [&r.filtered, &r.linear, &r.adaptive, &r.hybrid]),
            (
                s.scored_ticks,
                [&s.baseline, &s.linear, &s.adaptive, &s.hybrid],
            ),
        ]
        .into_iter()
        .enumerate()
        {
            ticks[i] += n;
            for (j, score) in paths.into_iter().enumerate() {
                sums[i][2 * j] += n as f64 * score.ankle_rms_mm.powi(2);
                sums[i][2 * j + 1] += n as f64 * score.knee_rms_mm.powi(2);
            }
        }
    }
    for (i, n) in ticks.into_iter().enumerate() {
        let rms = sums[i].map(|sum| (sum / n as f64).sqrt());
        println!("held-out {i} {n} {rms:?}");
        assert!(rms.iter().all(|x| x.is_finite()));
        assert!(rms[6] < rms[0] && rms[7] < rms[1]);
    }
    Ok(())
}

#[test]
#[ignore = "requires twelve additional movement clips; see docs/pose-validation.md"]
fn varied_motion_corpus() -> Result<()> {
    for id in [
        "01_07", "05_06", "11_01", "74_03", "77_19", "77_33", "83_01", "83_02", "83_05", "83_06",
        "49_08", "56_07",
    ] {
        let file = format!("target/cmu-validation/{id}.bvh");
        let report = check(Path::new(&file)).with_context(|| file)?;
        verify_replay(id, &report);
        assert!(report.ideal.direct_rms_mm < 1e-6);
    }
    Ok(())
}

#[test]
#[ignore = "requires the ten additional CMU clips; see docs/pose-validation.md"]
fn additional_motion_corpus() -> Result<()> {
    for id in [
        "133_01", "133_02", "111_12", "114_16", "143_18", "10_01", "49_06", "75_16", "22_14",
        "69_71",
    ] {
        let file = format!("target/cmu-validation/{id}.bvh");
        let report = check(Path::new(&file)).with_context(|| file)?;
        println!("{id} {}", serde_json::to_string(&report)?);
        verify_replay(id, &report);
        assert!(report.ideal.direct_rms_mm < 1e-6);
        assert!(report.ideal.adaptive_rms_mm.is_finite());
        verify_reference(id, &report);
    }
    Ok(())
}

#[test]
#[ignore = "requires the eight local CMU validation clips; see docs/pose-validation.md"]
fn public_motion_corpus() -> Result<()> {
    for id in [
        "02_01", "36_02", "23_03", "22_03", "69_70", "111_03", "113_08", "141_32",
    ] {
        let file = format!("target/cmu-validation/{id}.bvh");
        let report = check(Path::new(&file)).with_context(|| file)?;
        println!("{id} {}", serde_json::to_string(&report)?);
        verify_replay(id, &report);
        assert!(report.frames > 100);
        assert!(report.ideal.current_rms_mm <= report.ideal.signed_clamp_rms_mm + 1e-6);
        assert!(report.ideal.direct_rms_mm < 1e-6);
        assert!(report.ideal.limited_swing_rms_mm <= report.ideal.current_rms_mm + 1e-6);
        assert!(report.shin_yaw_5deg.direct_rms_mm < 39.);
        verify_reference(id, &report);
    }
    Ok(())
}

#[test]
fn converted_clip_omits_t_pose_and_checks_both_sides() {
    let mut clip = String::from(
        "HIERARCHY ROOT Hips { OFFSET 0 0 0 CHANNELS 6 Xposition Yposition Zposition Zrotation Yrotation Xrotation\n",
    );
    for side in ["Left", "Right"] {
        for name in [
            format!("{}HipJoint", &side[..1]),
            format!("{side}UpLeg"),
            format!("{side}Leg"),
            format!("{side}Foot"),
            format!("{side}ToeBase"),
        ] {
            clip.push_str(&format!(
                "JOINT {name} {{ OFFSET 0 -1 0 CHANNELS 3 Zrotation Yrotation Xrotation\n"
            ));
        }
        clip.push_str("End Site { OFFSET 0 0 0 } } } } } }\n");
    }
    clip.push_str("}\nMOTION\nFrames: 2\nFrame Time: .0083333\n");
    clip.push_str(&"0 ".repeat(96));
    clip.push('\n');
    let mut row = ["0"; 96];
    row[14] = "60";
    row[29] = "60";
    clip.push_str(&row.join(" "));
    let report = parse(&clip).unwrap();
    assert_eq!(report.frames, 1);
    assert!(report.ideal.current_peak_mm < 1e-6);
    assert!(
        (report.shin_yaw_5deg.direct_rms_mm
            - 2. * 440. * 60_f64.to_radians().sin() * 2.5_f64.to_radians().sin())
        .abs()
            < 1e-6
    );
    assert!(parse(&clip.replace("Zrotation", "Xrotation")).is_err());
    assert!(parse(&clip.replace("Frames: 2", "Frames: 3")).is_err());
}

#[test]
fn flexion_axis_and_residual_swing() {
    let thigh = Q::from_rotation_x(0.6);
    let shin = Q::from_rotation_x(-0.4);
    let expected = (thigh * V::NEG_Y + shin * V::NEG_Y) * 0.44;
    let mut score = Errors::default();
    score.add(0, thigh, shin, expected);
    assert!(score.current_peak_mm < 1e-6);
    score.add(0, thigh, Q::from_rotation_z(0.1) * shin, expected);
    assert!(score.current_peak_mm < 2.);
    assert!(score.limited_swing_rms_mm > score.current_rms_mm);
    assert!(parse("HIERARCHY\nMOTION\nFrames: 2").is_err());
}
