//! Public CMU motion capture as board rotations for SVN3 fault sessions.
//! The clips are optional local data (`target/cmu-validation/`, see
//! docs/pose-validation.md). Nothing is tuned here: the clip drives the same
//! packet faults as the synthetic motion, and the player is compared with a
//! direct drive of the identical records.
//!
//! The BVH reader repeats the header checks and the leg-board conversion of
//! `cmu::parse_with_phase` (private there); keep the two in step.
use super::equivalence::{direct, replayed};
use super::faults::{self, Schedule};
use super::*;
use crate::bridge::soak::network::{Gap, silence::Policy};
use glam::EulerRot;
use std::{path::PathBuf, time::Instant};

const NAMES: [&str; 11] = [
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

/// Six board rotations (hip, chest, thighs, shins) per 120 Hz frame, without
/// the converter's inserted T-pose.
fn load(path: &Path) -> Result<Vec<[Q; 6]>> {
    let mut text = String::new();
    std::fs::File::open(path)?
        .take(32 << 20)
        .read_to_string(&mut text)?;
    let (header, data) = text.split_once("MOTION").context("missing MOTION")?;
    ensure!(header.len() < 65536, "oversized hierarchy");
    let mut tokens = header.split_whitespace();
    ensure!(tokens.next() == Some("HIERARCHY"), "missing HIERARCHY");
    let mut offsets = [V::ZERO; 11];
    for (i, name) in NAMES.iter().enumerate() {
        if i == 6 {
            ensure!(
                tokens.by_ref().take(4).eq(["End", "Site", "{", "OFFSET"]),
                "missing toe site"
            );
            tokens.by_ref().take(3).for_each(drop);
            ensure!(tokens.by_ref().take(6).all(|t| t == "}"), "bad hierarchy");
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
    ensure!((period - 1. / 120.).abs() < 0.00001, "expected 120 Hz");
    let basis = Q::from_rotation_y(std::f64::consts::PI);
    let mut out = Vec::with_capacity(frames);
    for n in 0..frames {
        let mut values = lines
            .next()
            .context("missing motion frame")?
            .split_whitespace();
        let mut row = [0_f64; 96];
        for v in &mut row {
            *v = values.next().context("short frame")?.parse()?;
            ensure!(v.is_finite() && v.abs() < 1e6, "invalid value");
        }
        if n == 0 {
            continue;
        }
        let rotation = |i: usize| {
            let j = 3 + i * 3;
            Q::from_euler(
                EulerRot::ZYX,
                row[j].to_radians(),
                row[j + 1].to_radians(),
                row[j + 2].to_radians(),
            )
        };
        let root = basis * rotation(0) * basis.conjugate();
        let mut sample = [root; 6];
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
            let (a, b) = (direction(offsets[i + 2])?, direction(offsets[i + 3])?);
            sample[2 + side] = upper * Q::from_rotation_arc(V::NEG_Y, a) * basis.conjugate();
            sample[4 + side] = lower * Q::from_rotation_arc(V::NEG_Y, b) * basis.conjugate();
        }
        out.push(sample);
    }
    ensure!(lines.next().is_none(), "extra frames");
    Ok(out)
}

/// One second of neutral approach (as the cmu replay), then the clip at 120 Hz
/// interpolated onto 2 ms ticks; the last frame holds.
fn rotations(clip: &[[Q; 6]], tick: u64) -> [[f64; 4]; 6] {
    let q: [Q; 6] = if tick < 500 {
        let w = (tick as f64 / 250. - 1.).max(0.);
        clip[0].map(|v| Q::IDENTITY.slerp(v, w).normalize())
    } else {
        let at = (tick - 500) as f64 * 0.24;
        let n = (at as usize).min(clip.len() - 1);
        let next = (n + 1).min(clip.len() - 1);
        let w = at - n as f64;
        std::array::from_fn(|i| clip[n][i].slerp(clip[next][i], w).normalize())
    };
    q.map(|v| v.to_array())
}

fn corpus(id: &str) -> Option<PathBuf> {
    let path = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("target/cmu-validation")
        .join(format!("{id}.bvh"));
    path.exists().then_some(path)
}

#[test]
fn cmu_clips_under_packet_faults_match_a_direct_drive() -> Result<()> {
    let at = |begin, policy| Some(Gap { begin, policy });
    let mut ran = 0;
    for id in ["02_01", "01_07"] {
        let Some(path) = corpus(id) else {
            println!("{id}: corpus clip not present, skipped");
            continue;
        };
        let clip = load(&path)?;
        // At most 30 virtual seconds, approach included.
        let ticks = (500 + clip.len() as u64 * 500 / 120).min(15_000);
        for (loss, delay, gap) in [
            (0, 0, None),
            (15, 40, at(2000, Policy::All)),
            (15, 40, at(2200, Policy::MovingThigh)),
            (5, 20, at(2200, Policy::StaggeredThighs)),
        ] {
            let s = Schedule {
                loss,
                delay,
                gap,
                ticks,
                ..Schedule::new(42, 1)
            };
            let source = |_, _, tick| (V::new(0., 1.7, 0.), [f64::NAN; 6], rotations(&clip, tick));
            let (records, truth) = faults::generate(&s, source);
            let (again, _) = faults::generate(&s, source);
            let data = faults::encode(&records);
            let begun = Instant::now();
            let mut eligible = Vec::new();
            let (summary, player) = replay(
                &data[..],
                |_| Ok(()),
                |us, p, solved| {
                    let legs = [1, 2].map(|i| p.session.joint(us, solved, i).is_some());
                    // A leg is eligible exactly when its four boards are fresh.
                    for (side, &up) in legs.iter().enumerate() {
                        let chain = [0, 1, 2 + side, 4 + side];
                        let ready = chain
                            .iter()
                            .all(|&i| p.snapshots[i].poses[0].confidence > 0.);
                        assert!(!up || ready, "eligible without fresh boards at {us}");
                    }
                    eligible.push(legs);
                },
            )?;
            let wall = begun.elapsed();
            assert_eq!(summary.ticks, ticks);
            let accepted: Vec<_> = player.boards.values().map(|b| b.stats.accepted).collect();
            assert_eq!(accepted, truth.expected_accepted, "{id}: source order");
            let (svn3, drive) = (replayed(&records)?, direct(&again, ticks)?);
            for (i, (x, y)) in svn3.iter().zip(&drive).enumerate() {
                assert_eq!(x.rows, y.rows, "{id}: board outcomes at tick {i}");
                for (p, q) in x.joints.iter().zip(&y.joints) {
                    assert_eq!(p.is_some(), q.is_some(), "{id}: eligibility at tick {i}");
                    if let (Some(p), Some(q)) = (p, q) {
                        assert!(p.distance(*q) < 1e-6);
                    }
                }
            }
            let up = eligible.iter().flatten().filter(|&&e| e).count();
            let virtual_s = ticks as f64 * 0.002;
            println!(
                "{id} loss {loss}% delay {delay} ms {gap:?}: {ticks} ticks ({virtual_s:.1} s virtual) in {:.3} s wall, {:.0}x real time; legs eligible {up}/{}; dropped {} + {}",
                wall.as_secs_f64(),
                virtual_s / wall.as_secs_f64(),
                2 * ticks,
                truth.random_drops,
                truth.blackout_drops
            );
            if gap.is_some() {
                assert!(truth.blackout_drops > 0);
            }
        }
        ran += 1;
    }
    println!("{ran} corpus clips replayed");
    // Absent corpus: explicit skip. A partial corpus is a setup error, never a pass.
    assert!(
        ran == 0 || ran == 2,
        "partial CMU corpus: {ran}/2 clips present"
    );
    Ok(())
}
