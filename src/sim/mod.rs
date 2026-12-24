//! Simulated space: CMU mocap -> virtual IMUs -> SlimeVR UDP datagrams ->
//! virtual network -> production tracking, calibration and body solver, all in
//! deterministic virtual time faster than real time. See docs/simulation.md.
use crate::{calibration::Calibration, cmu};
use anyhow::{Context, Result, bail, ensure};
use clap::Args;
use imu::ImuParams;
use serde::Serialize;
use std::{
    path::{Path, PathBuf},
    time::Instant,
};

mod clip;
mod firmware;
mod gaps;
mod imu;
mod net;
mod posture;
mod profile;
mod rng;
mod run;
mod score;
mod still;
mod study;
mod wire;

use clip::Clip;
pub use profile::Profile;
use run::Run;
use score::{Acc, Stats};

#[derive(Args)]
pub struct Options {
    /// Converted CMU BVH clip (see docs/pose-validation.md)
    #[arg(required_unless_present = "all")]
    input: Option<PathBuf>,
    /// Every .bvh in --dir, in name order
    #[arg(long, conflicts_with = "input")]
    all: bool,
    #[arg(long, default_value = "target/cmu-validation")]
    dir: PathBuf,
    #[arg(long, default_value_t = 1)]
    seed: u64,
    /// Imperfection set; omit for clean. `all` runs every profile.
    #[arg(long, value_enum, default_value = "clean")]
    profile: ProfileChoice,
    /// Add wall-clock speedup (virtual seconds per wall second). Not deterministic.
    #[arg(long)]
    speed: bool,
    /// Stillness heartbeat study (docs/stillness.md): still against dead trackers.
    /// Ignores --profile; always runs the clean and lossy networks.
    #[arg(long)]
    stillness: bool,
    /// Calibration method (docs/calibration.md). oracle is a bound, not a method.
    #[arg(long, value_enum, default_value = "neutral")]
    calibration: CalChoice,
    /// Human standing posture during calibration instead of the 1 to 2 degree profile error
    #[arg(long)]
    posture: bool,
}

#[derive(Clone, Copy, clap::ValueEnum)]
enum CalChoice {
    Neutral,
    Swing,
    SwingYaw,
    /// Swing timeline without any correction: the control for swing and swing-yaw.
    Control,
    Axis,
    AxisGated,
    Knee,
    Online,
    /// Perfect calibration pose and heading: the most any calibration could gain.
    Oracle,
}

#[derive(Clone, Copy, clap::ValueEnum)]
enum ProfileChoice {
    Clean,
    Noisy,
    Drift,
    Lossy,
    Combined,
    All,
}

impl ProfileChoice {
    fn profiles(self) -> Vec<Profile> {
        match self {
            Self::Clean => vec![Profile::Clean],
            Self::Noisy => vec![Profile::Noisy],
            Self::Drift => vec![Profile::Drift],
            Self::Lossy => vec![Profile::Lossy],
            Self::Combined => vec![Profile::Combined],
            Self::All => profile::ALL.to_vec(),
        }
    }
}

#[derive(Serialize)]
pub struct Output {
    schema: &'static str,
    seed: u64,
    runs: Vec<run::Report>,
    aggregate: Vec<Aggregate>,
    #[serde(skip_serializing_if = "Option::is_none")]
    speed: Option<Speed>,
    #[serde(skip_serializing_if = "Option::is_none")]
    stillness: Option<study::Sweep>,
}

/// Pooled over clips; held-out and development subjects are never mixed.
#[derive(Serialize)]
struct Aggregate {
    profile: &'static str,
    split: &'static str,
    clips: usize,
    scored_ticks: usize,
    availability: f64,
    ankle_mm: Option<Stats>,
    knee_mm: Option<Stats>,
    knee_angle_deg: Option<Stats>,
    max_recovery_ms: Option<f64>,
    unrecovered_clips: usize,
}

#[derive(Serialize)]
struct Speed {
    virtual_seconds: f64,
    wall_seconds: f64,
    speedup: f64,
    load_wall_seconds: f64,
}

fn clip_files(dir: &Path) -> Result<Vec<PathBuf>> {
    let mut files: Vec<PathBuf> = std::fs::read_dir(dir)
        .with_context(|| format!("cannot read {}", dir.display()))?
        .filter_map(|e| e.ok().map(|e| e.path()))
        .filter(|p| p.extension().is_some_and(|x| x == "bvh"))
        .collect();
    files.sort();
    ensure!(!files.is_empty(), "no .bvh files in {}", dir.display());
    Ok(files)
}

pub fn run(o: Options) -> Result<Output> {
    let files = match (&o.input, o.all) {
        (Some(p), false) => vec![p.clone()],
        (None, true) => clip_files(&o.dir)?,
        _ => bail!("give a clip path or --all"),
    };
    if o.stillness {
        let mut clips = Vec::new();
        for file in &files {
            let name = file
                .file_stem()
                .and_then(|s| s.to_str())
                .context("clip name is not UTF-8")?;
            let clip = Clip::new(cmu::load(file).with_context(|| file.display().to_string())?)
                .context("clip has fewer than two frames")?;
            clips.push((name.to_string(), clip));
        }
        return Ok(Output {
            schema: "slime-panda/stillness/1",
            seed: o.seed,
            runs: Vec::new(),
            aggregate: Vec::new(),
            speed: None,
            stillness: Some(study::sweep(&clips, o.seed)?),
        });
    }
    let profiles = o.profile.profiles();
    let (mut load, mut wall, mut virtual_us) = (0., 0., 0u64);
    let mut done: Vec<Run> = Vec::new();
    for file in &files {
        let name = file
            .file_stem()
            .and_then(|s| s.to_str())
            .context("clip name is not UTF-8")?;
        let start = Instant::now();
        let clip = Clip::new(cmu::load(file).with_context(|| file.display().to_string())?)
            .context("clip has fewer than two frames")?;
        load += start.elapsed().as_secs_f64();
        for &profile in &profiles {
            let start = Instant::now();
            let r = match o.calibration {
                CalChoice::Oracle => {
                    let (imu, net) = profile.params();
                    let imu = ImuParams {
                        neutral_deg: 0.,
                        heading_deg: 0.,
                        posture: false,
                        ..imu
                    };
                    run::run_with(name, &clip, profile, (imu, net), o.seed)?
                }
                other => {
                    let (imu, net) = profile.params();
                    let imu = ImuParams {
                        posture: o.posture,
                        ..imu
                    };
                    let mode = match other {
                        CalChoice::Swing => Calibration::Swing,
                        CalChoice::SwingYaw => Calibration::SwingYaw,
                        CalChoice::Control => Calibration::Control,
                        CalChoice::Axis => Calibration::Axis,
                        CalChoice::AxisGated => Calibration::AxisGated,
                        CalChoice::Knee => Calibration::Knee,
                        CalChoice::Online => Calibration::Online,
                        _ => Calibration::Neutral,
                    };
                    let clip = clip.clone().with_calibration(mode);
                    run::run_with(name, &clip, profile, (imu, net), o.seed)?
                }
            };
            wall += start.elapsed().as_secs_f64();
            virtual_us += r.virtual_us;
            done.push(r);
        }
    }
    let mut aggregate = Vec::new();
    for &profile in &profiles {
        for split in ["development", "held_out"] {
            let rows: Vec<&Run> = done
                .iter()
                .filter(|r| r.report.profile == profile.name() && r.report.split == split)
                .collect();
            if rows.is_empty() {
                continue;
            }
            let mut acc = [Acc::default(), Acc::default(), Acc::default()];
            let (mut ticks, mut ok) = (0, 0);
            for r in &rows {
                acc[0].merge(&r.ankle);
                acc[1].merge(&r.knee);
                acc[2].merge(&r.angle);
                ticks += r.report.scored_ticks;
                ok += r.report.available_ticks;
            }
            aggregate.push(Aggregate {
                profile: profile.name(),
                split,
                clips: rows.len(),
                scored_ticks: ticks,
                availability: ok as f64 / ticks as f64,
                ankle_mm: acc[0].stats(),
                knee_mm: acc[1].stats(),
                knee_angle_deg: acc[2].stats(),
                max_recovery_ms: rows
                    .iter()
                    .flat_map(|r| r.recoveries_ms.iter().copied())
                    .reduce(f64::max),
                unrecovered_clips: rows.iter().filter(|r| r.report.outages.unrecovered).count(),
            });
        }
    }
    let speed = o.speed.then(|| Speed {
        virtual_seconds: virtual_us as f64 * 1e-6,
        wall_seconds: wall,
        speedup: virtual_us as f64 * 1e-6 / wall,
        load_wall_seconds: load,
    });
    Ok(Output {
        schema: "slime-panda/mocap-sim/1",
        seed: o.seed,
        runs: done.into_iter().map(|r| r.report).collect(),
        aggregate,
        speed,
        stillness: None,
    })
}

#[cfg(test)]
mod tests {
    use super::{imu::ImuParams, net::NetParams, run::run_with, *};
    use glam::{DQuat as Q, DVec3 as V};

    /// Six seconds of alternating knee bends in the sagittal plane.
    fn walk() -> Clip {
        let frames = (0..720)
            .map(|n| {
                let t = n as f64 / 120.;
                let mut s = [Q::IDENTITY; 6];
                for side in 0..2 {
                    let w = std::f64::consts::TAU * (t + 0.5 * side as f64);
                    let thigh = 0.4 * w.sin();
                    let bend = 0.3 * (1. - w.cos());
                    s[2 + side] = Q::from_rotation_x(thigh);
                    s[4 + side] = Q::from_rotation_x(thigh - bend);
                }
                s
            })
            .collect();
        Clip::new(frames).unwrap()
    }

    fn json(profile: Profile, seed: u64) -> String {
        let r = run::run("walk", &walk(), profile, seed).unwrap();
        serde_json::to_string(&r.report).unwrap()
    }

    #[test]
    fn datagram_round_trips_through_the_protocol_decoder() {
        let q = Q::from_rotation_y(0.3) * Q::from_rotation_x(-0.2);
        let bytes = wire::encode(77, 0, q);
        let p = crate::protocol::decode(&bytes, 5, 3).unwrap();
        assert_eq!((p.kind, p.seq, p.board, p.us), (100, 77, 3, 5));
        let got = Q::from_array(p.rotations[0].1);
        assert_eq!(p.rotations[0].0, 0);
        assert!(got.angle_between(q) < 1e-6);
    }

    #[test]
    fn clean_profile_tracks_every_scored_tick() {
        let r = run::run("walk", &walk(), Profile::Clean, 1).unwrap().report;
        assert_eq!(r.availability, 1.);
        assert_eq!(r.network.lost, 0);
        assert_eq!(r.network.decode_errors, 0);
        assert!(r.calibrated_at_ms.unwrap() < 700.);
        assert!(r.ankle_mm.unwrap().rms < 8., "{}", json(Profile::Clean, 1));
        assert!(r.reference_floor_ankle_rms_mm.unwrap() < 1e-6);
    }

    #[test]
    fn same_seed_is_byte_identical_and_other_seed_differs() {
        for p in profile::ALL {
            assert_eq!(json(p, 7), json(p, 7), "{p:?}");
        }
        assert_ne!(json(Profile::Combined, 7), json(Profile::Combined, 8));
    }

    #[test]
    fn guided_swing_removes_a_heading_offset_and_the_control_does_not() {
        let imu = ImuParams {
            heading_deg: 4.,
            ..Default::default()
        };
        let net = NetParams::default();
        let rms = |mode| {
            let clip = walk().with_calibration(mode);
            let r = run_with("walk", &clip, Profile::Clean, (imu, net), 3).unwrap();
            r.report.ankle_mm.unwrap().rms
        };
        let (control, swing) = (rms(Calibration::Control), rms(Calibration::SwingYaw));
        assert!(swing < control * 0.7, "{swing} vs {control}");
    }

    #[test]
    fn mount_offset_cancels_but_heading_offset_does_not() {
        let net = NetParams {
            latency_us: 2_000,
            ..Default::default()
        };
        let rms = |imu: ImuParams| {
            let r = run_with("walk", &walk(), Profile::Clean, (imu, net), 3).unwrap();
            r.report.ankle_mm.unwrap().rms
        };
        let base = rms(ImuParams::default());
        let mount = rms(ImuParams {
            mount_deg: 20.,
            ..Default::default()
        });
        assert!((base - mount).abs() < 0.01, "{base} {mount}");
        let heading = rms(ImuParams {
            heading_deg: 5.,
            ..Default::default()
        });
        assert!(heading > base + 1., "{base} {heading}");
    }

    #[test]
    fn imperfections_cost_accuracy_or_availability() {
        let clean = run::run("walk", &walk(), Profile::Clean, 1).unwrap().report;
        for p in [Profile::Noisy, Profile::Drift, Profile::Combined] {
            let r = run::run("walk", &walk(), p, 1).unwrap().report;
            assert!(
                r.ankle_mm.unwrap().rms > clean.ankle_mm.as_ref().unwrap().rms,
                "{p:?}"
            );
        }
        let lossy = run::run("walk", &walk(), Profile::Lossy, 1).unwrap().report;
        assert!(lossy.network.lost > 0 && lossy.network.reordered > 0);
        assert!(lossy.network.late + lossy.network.duplicate > 0);
    }

    #[test]
    fn link_never_delivers_before_sending() {
        let (_, p) = Profile::Combined.params();
        let mut link = net::Link::new(p, rng::Rng::new(9));
        let mut lost = 0;
        for k in 0..20_000u64 {
            match link.route(k * 10_000) {
                Some(a) => assert!(a >= k * 10_000 + p.latency_us),
                None => lost += 1,
            }
        }
        assert!(lost > 200 && lost < 2_000, "{lost}");
    }

    #[test]
    fn bad_input_is_rejected() {
        assert!(Clip::new(vec![[Q::IDENTITY; 6]]).is_none());
        assert!(super::clip_files(Path::new("target/does-not-exist")).is_err());
        let _ = V::ZERO;
    }

    #[test]
    #[ignore = "requires all 49 pinned CMU clips in target/cmu-validation; see docs/simulation.md"]
    fn corpus_baseline_is_complete_deterministic_and_faster_than_real_time() {
        let o = |profile| Options {
            input: None,
            all: true,
            dir: "target/cmu-validation".into(),
            seed: 1,
            profile,
            speed: true,
            stillness: false,
            calibration: CalChoice::Neutral,
            posture: false,
        };
        let out = run(o(ProfileChoice::Combined)).unwrap();
        // Partial data must fail, not pass quietly.
        assert_eq!(out.runs.len(), 49, "expected the 49 pinned clips");
        for id in cmu::HOLDOUT {
            assert!(
                out.runs.iter().any(|r| r.clip == id),
                "missing held-out {id}"
            );
        }
        assert!(out.runs.iter().all(|r| r.available_ticks > 0));
        assert!(out.speed.as_ref().unwrap().speedup > 1.);
        let again = run(o(ProfileChoice::Combined)).unwrap();
        assert_eq!(
            serde_json::to_string(&out.runs).unwrap(),
            serde_json::to_string(&again.runs).unwrap()
        );
    }
}
