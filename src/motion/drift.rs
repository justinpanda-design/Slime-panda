//! Offline, seeded, virtual-time comparison of magnetometer-free yaw-drift
//! handling. Test-only: nothing here runs in live tracking. See docs/drift.md.
use super::{Q, V, nearest};

mod methods;
mod world;

use methods::{Method, NAMES, make};
use world::{Body, Rng, Run, Traces};

pub(super) const N: usize = 5; // pelvis, thighs L/R, shins L/R
pub(super) type Pose = [Q; N];

const SECONDS: f64 = 180.;
const DT: f64 = 0.01;
const SEEDS: [u64; 5] = [1, 2, 3, 4, 5];
/// Tibial rotation per unit knee flexion while walking (screw-home, ~9 deg per 60 deg).
const SCREW: f64 = 0.15;

pub(super) fn wrap(a: f64) -> f64 {
    a.sin().atan2(a.cos())
}

/// Heading of a vector's horizontal projection; `Q::from_rotation_y(d)` adds `d`.
pub(super) fn yaw(v: V) -> f64 {
    (-v.z).atan2(v.x)
}

/// Yaw error per tracker over time (radians): injected drift plus correction.
struct Series {
    e: Vec<[f64; N]>,
    dt: f64,
}

fn evaluate(run: &Run, method: &str, zero_drift: bool, noise: u64) -> Series {
    let mut m: Box<dyn Method> = make(method, run.dt);
    let mut rng = Rng::new(noise);
    let mut e = Vec::with_capacity(run.truth.len());
    let none = [0.; N];
    let mut head_rng = Rng::new(noise ^ 0x4EAD);
    for k in 0..run.truth.len() {
        let drift = if zero_drift { none } else { run.drift[k] };
        let measured = world::measure(&run.truth[k], &drift, &mut rng);
        // Simulated HMD yaw: pelvis heading plus its own drift and 0.02 deg noise.
        let head_drift = if zero_drift { 0. } else { run.head[k] };
        let head =
            yaw(run.truth[k][0] * V::NEG_Z) + head_drift + head_rng.gauss() * 0.02_f64.to_radians();
        let c = m.step(&measured, wrap(head));
        e.push(std::array::from_fn(|i| wrap(drift[i] + c[i])));
    }
    Series { e, dt: run.dt }
}

impl Series {
    /// Per tick: absolute (RMS over trackers), pelvis-relative (RMS over the
    /// four leg trackers of error minus pelvis error) and knee (shin minus
    /// thigh, RMS over legs).
    fn ticks(&self) -> [Vec<f64>; 3] {
        let abs = self
            .e
            .iter()
            .map(|e| (e.iter().map(|x| x * x).sum::<f64>() / N as f64).sqrt())
            .collect();
        let rel = self
            .e
            .iter()
            .map(|e| ((1..N).map(|i| wrap(e[i] - e[0]).powi(2)).sum::<f64>() / 4.).sqrt())
            .collect();
        let knee = self
            .e
            .iter()
            .map(|e| {
                ((0..2)
                    .map(|s| wrap(e[3 + s] - e[1 + s]).powi(2))
                    .sum::<f64>()
                    / 2.)
                    .sqrt()
            })
            .collect();
        [abs, rel, knee]
    }
    fn max(&self) -> f64 {
        self.e
            .iter()
            .flatten()
            .fold(0., |m, x| f64::max(m, x.abs()))
    }
    fn false_rate(&self) -> f64 {
        let n = self
            .e
            .iter()
            .flatten()
            .filter(|x| x.abs() > 1_f64.to_radians())
            .count();
        n as f64 / (self.e.len() * N) as f64
    }
}

fn p95(v: &[f64]) -> f64 {
    let mut s = v.to_vec();
    s.sort_unstable_by(f64::total_cmp);
    s[(95 * s.len()).div_ceil(100) - 1]
}

fn rms(v: &[f64]) -> f64 {
    (v.iter().map(|x| x * x).sum::<f64>() / v.len() as f64).sqrt()
}

fn peak(v: &[f64]) -> f64 {
    v.iter().fold(0., |m, &x| f64::max(m, x))
}

/// From the first tick the baseline exceeds 2 degrees, the time until the
/// method stays within half the baseline or 1 degree, whichever is larger.
/// `Err` = never settles, `Ok(None)` = the baseline never reaches 2 degrees.
fn converge(base: &[f64], m: &[f64], dt: f64) -> Result<Option<f64>, ()> {
    let Some(start) = base.iter().position(|&b| b > 2_f64.to_radians()) else {
        return Ok(None);
    };
    let bad = (start..base.len())
        .rev()
        .find(|&k| m[k] > (0.5 * base[k]).max(1_f64.to_radians()));
    match bad {
        None => Ok(Some(0.)),
        Some(k) if k + 1 == base.len() => Err(()),
        Some(k) => Ok(Some((k + 1 - start) as f64 * dt)),
    }
}

#[derive(Clone, Debug, PartialEq)]
struct Row {
    pub scenario: String,
    pub method: &'static str,
    pub abs_rms: f64,
    pub abs_p95: f64,
    pub abs_max: f64,
    pub rel_rms: f64,
    pub rel_p95: f64,
    pub rel_max: f64,
    pub knee_rms: f64,
    pub ttc: Result<Option<f64>, ()>,
    pub harm_rms: f64,
    pub harm_max: f64,
    pub false_rate: f64,
}

/// Aggregate over samples (seeds or clips): RMS, p95, harm RMS and false
/// rate are means; max, harm max and convergence time are worst cases.
/// Degrees, except the false rate in percent of tracker-ticks.
fn rows(name: &str, samples: &[Run], base_noise: u64) -> Vec<Row> {
    let deg = f64::to_degrees;
    let bases: Vec<Vec<f64>> = samples
        .iter()
        .enumerate()
        .map(|(n, r)| {
            let [_, rel, _] = evaluate(r, "none", false, base_noise + n as u64).ticks();
            rel
        })
        .collect();
    NAMES
        .iter()
        .map(|&method| {
            let mut row = Row {
                scenario: name.to_string(),
                method,
                abs_rms: 0.,
                abs_p95: 0.,
                abs_max: 0.,
                rel_rms: 0.,
                rel_p95: 0.,
                rel_max: 0.,
                knee_rms: 0.,
                ttc: Ok(None),
                harm_rms: 0.,
                harm_max: 0.,
                false_rate: 0.,
            };
            for (n, run) in samples.iter().enumerate() {
                let noise = base_noise + n as u64;
                let s = evaluate(run, method, false, noise);
                let twin = evaluate(run, method, true, noise);
                let [abs, rel, knee] = s.ticks();
                row.abs_rms += rms(&abs);
                row.abs_p95 += p95(&abs);
                row.abs_max = row.abs_max.max(s.max());
                row.rel_rms += rms(&rel);
                row.rel_p95 += p95(&rel);
                row.rel_max = row.rel_max.max(peak(&rel));
                row.knee_rms += rms(&knee);
                row.ttc = match (row.ttc, converge(&bases[n], &rel, s.dt)) {
                    (Err(()), _) | (_, Err(())) => Err(()),
                    (Ok(a), Ok(b)) => Ok(match (a, b) {
                        (Some(a), Some(b)) => Some(a.max(b)),
                        (a, b) => a.or(b),
                    }),
                };
                let [harm, _, _] = twin.ticks();
                row.harm_rms += rms(&harm);
                row.harm_max = row.harm_max.max(twin.max());
                row.false_rate += twin.false_rate();
            }
            let n = samples.len() as f64;
            for v in [
                &mut row.abs_rms,
                &mut row.abs_p95,
                &mut row.rel_rms,
                &mut row.rel_p95,
                &mut row.knee_rms,
                &mut row.harm_rms,
            ] {
                *v = deg(*v / n);
            }
            for v in [&mut row.abs_max, &mut row.rel_max, &mut row.harm_max] {
                *v = deg(*v);
            }
            row.false_rate = 100. * row.false_rate / n;
            row
        })
        .collect()
}

fn headline() -> String {
    "| Scenario | Method | abs RMS | abs p95 | abs max | rel RMS | rel p95 | rel max | knee RMS | converge s | harm RMS | harm max | false % |\n\
     |---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"
        .to_string()
}

fn line(r: &Row) -> String {
    let ttc = match r.ttc {
        Ok(None) => "n/a".to_string(),
        Ok(Some(t)) => format!("{t:.1}"),
        Err(()) => "never".to_string(),
    };
    format!(
        "| {} | {} | {:.2} | {:.2} | {:.2} | {:.2} | {:.2} | {:.2} | {:.2} | {} | {:.2} | {:.2} | {:.1} |\n",
        r.scenario,
        r.method,
        r.abs_rms,
        r.abs_p95,
        r.abs_max,
        r.rel_rms,
        r.rel_p95,
        r.rel_max,
        r.knee_rms,
        ttc,
        r.harm_rms,
        r.harm_max,
        r.false_rate
    )
}

const SYNTHETIC: [&str; 11] = [
    "stand",
    "walk",
    "walk_reconnect",
    "walk_turns",
    "pivot",
    "seated",
    "slow_twist",
    "biased_ref",
    "walk_all_drift_x3",
    "walk_torso_turned",
    "walk_toe_out",
];

/// Build a synthetic scenario for one seed. Truth is shared with the
/// zero-drift twin that `rows` derives from the same `Run`.
fn synthetic(name: &str, seed: u64) -> Run {
    let mut rng = Rng::new(seed);
    let walking = |t: f64| world::walk(t, 0., SCREW);
    let truth = match name {
        "stand" => world::series(DT, SECONDS, |_| world::stand()),
        "walk" | "walk_reconnect" | "walk_all_drift_x3" => world::series(DT, SECONDS, walking),
        "walk_turns" => world::series(DT, SECONDS, |t| {
            let psi = world::turns(
                t,
                &[
                    (30., 90., 3.),
                    (60., 90., 3.),
                    (90., -90., 3.),
                    (120., 90., 3.),
                    (150., -90., 3.),
                ],
            );
            world::walk(t, psi, SCREW)
        }),
        "pivot" => world::series(DT, SECONDS, world::pivot),
        "seated" => world::series(DT, SECONDS, world::seated),
        "slow_twist" => world::series(DT, SECONDS, |t| Body {
            sway: 0.15_f64.to_radians() * (t - 20.).clamp(0., 120.),
            ..world::stand()
        }),
        // Gait traps: true, sustained offsets between the pelvis and the legs.
        "walk_torso_turned" => world::series(DT, SECONDS, |t| Body {
            sway: world::walk(t, 0., SCREW).sway
                + 20_f64.to_radians()
                    * world::smooth((t - 40.) / 20.)
                    * (1. - world::smooth((t - 140.) / 20.)),
            ..world::walk(t, 0., SCREW)
        }),
        "walk_toe_out" => world::series(DT, SECONDS, |t| {
            let mut b = world::walk(t, 0., SCREW);
            b.leg_yaw[0] = 12_f64.to_radians() * world::smooth((t - 40.) / 20.);
            b
        }),
        "biased_ref" => world::series(DT, SECONDS, |t| {
            world::walk(t, world::turns(t, &[(120., 60., 3.)]), SCREW)
        }),
        _ => panic!("unknown scenario {name}"),
    };
    let ticks = truth.len();
    let scale = if name == "walk_all_drift_x3" { 3. } else { 1. };
    let mut drift = world::synthetic_drift(&mut rng, ticks, DT, scale);
    match name {
        "walk_reconnect" => {
            let start: [f64; N] = std::array::from_fn(|_| rng.range(-8., 8.).to_radians());
            drift
                .iter_mut()
                .for_each(|d| (0..N).for_each(|i| d[i] += start[i]));
        }
        // The pelvis is the only drifting tracker: a gradually biased reference.
        "biased_ref" => {
            for (k, d) in drift.iter_mut().enumerate() {
                *d = [
                    10_f64.to_radians() * world::smooth((k as f64 * DT - 20.) / 90.),
                    0.,
                    0.,
                    0.,
                    0.,
                ];
            }
        }
        _ => {}
    }
    Run {
        dt: DT,
        truth,
        drift,
        head: world::head_drift(seed, ticks, DT),
    }
}

fn broad(name: &str, seed: u64, traces: &Traces) -> Run {
    let (walking, scale) = match name {
        "broad_walk_x0.3" => (true, 0.3),
        "broad_walk_x1" => (true, 1.),
        "broad_stand_x0.3" => (false, 0.3),
        _ => panic!("unknown scenario {name}"),
    };
    let truth = world::series(DT, SECONDS, |t| {
        if walking {
            world::walk(t, 0., SCREW)
        } else {
            world::stand()
        }
    });
    let drift = traces.drift(seed, truth.len(), DT, scale);
    let head = world::head_drift(seed, truth.len(), DT);
    Run {
        dt: DT,
        truth,
        drift,
        head,
    }
}

const BROAD: [&str; 3] = ["broad_walk_x0.3", "broad_walk_x1", "broad_stand_x0.3"];

/// A method is promotable only if it never regresses a scenario beyond small
/// tolerances and still helps in at least half of the drifting scenarios.
fn dominates(rows: &[Row], method: &str) -> bool {
    let mut helped = 0;
    let mut drifting = 0;
    let mut names: Vec<&str> = rows.iter().map(|r| r.scenario.as_str()).collect();
    names.dedup();
    for name in names {
        let get = |m: &str| {
            rows.iter()
                .find(|r| r.scenario == name && r.method == m)
                .unwrap()
        };
        let (b, r) = (get("none"), get(method));
        // No tail or mean regression on any scenario, and no more than one
        // degree of self-inflicted error on the drift-free twin.
        if r.rel_rms > b.rel_rms + 0.25
            || r.rel_p95 > b.rel_p95 + 0.5
            || r.rel_max > b.rel_max + 1.
            || r.abs_max > b.abs_max + 1.
            || r.harm_max > 1.
        {
            return false;
        }
        if b.rel_rms > 2. {
            drifting += 1;
            helped += usize::from(r.rel_rms < 0.8 * b.rel_rms);
        }
    }
    helped * 2 >= drifting
}
fn report(rows: &[Row]) {
    let mut out = headline();
    rows.iter().for_each(|r| out += &line(r));
    println!("{out}");
    for m in &NAMES[1..] {
        println!("dominates {m}: {}", dominates(rows, m));
    }
}

fn synthetic_rows() -> Vec<Row> {
    let mut all = Vec::new();
    for name in SYNTHETIC {
        let samples: Vec<Run> = SEEDS.iter().map(|&s| synthetic(name, s)).collect();
        all.extend(rows(name, &samples, 1000));
    }
    all
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::path::Path;

    fn find<'a>(rows: &'a [Row], scenario: &str, method: &str) -> &'a Row {
        rows.iter()
            .find(|r| r.scenario == scenario && r.method == method)
            .unwrap()
    }

    #[test]
    fn yaw_convention_matches_rotation_y() {
        let d = 0.3;
        let rotated = Q::from_rotation_y(d) * V::X;
        assert!((yaw(rotated) - yaw(V::X) - d).abs() < 1e-12);
        assert!((wrap(3. * std::f64::consts::PI) - std::f64::consts::PI).abs() < 1e-12);
    }

    #[test]
    fn drift_is_exactly_what_the_run_injects() {
        // Zero correction leaves the injected angle; a perfect oracle cancels it.
        let run = synthetic("stand", 1);
        let s = evaluate(&run, "none", false, 5);
        assert!((s.e[1000][2] - wrap(run.drift[1000][2])).abs() < 1e-12);
        assert_eq!(evaluate(&run, "none", true, 5).max(), 0.);
    }

    #[test]
    fn kalman_follows_constant_rate_without_lag_growth() {
        let mut kf = methods::Kf::new();
        let rate = 0.05_f64.to_radians();
        for k in 0..600 {
            kf.predict(0.2);
            kf.update(
                rate * k as f64 * 0.2 + 0.001 * ((k * 7) % 5) as f64 / 5.,
                5_f64.to_radians().powi(2),
            );
        }
        let t = 599. * 0.2;
        assert!((kf.b - rate * t).abs() < 0.5_f64.to_radians());
    }

    #[test]
    fn zupt_recovers_rate_when_still_and_ignores_motion() {
        let rate = 0.08_f64.to_radians();
        let mut m = methods::StillBias::new(DT);
        let mut c = [0.; N];
        for k in 0..12_000 {
            let q = Q::from_rotation_y(rate * k as f64 * DT);
            c = m.step(&[q; N], 0.);
        }
        // After 120 s the accumulated correction cancels almost all drift.
        let drift = rate * 120.;
        assert!(
            (drift + c[1]).abs() < 0.5_f64.to_radians(),
            "{}",
            (drift + c[1]).to_degrees()
        );
        let mut moving = methods::StillBias::new(DT);
        let mut c = [0.; N];
        for k in 0..6_000 {
            c = moving.step(
                &[Q::from_rotation_y(2_f64.to_radians() * k as f64 * DT); N],
                0.,
            );
        }
        assert!(
            c.iter().all(|x| x.abs() < 1e-9),
            "a 2 deg/s turn is not still"
        );
    }

    #[test]
    fn knee_correction_is_slew_limited_and_capped() {
        let mut a = 0.;
        for _ in 0..100 {
            a = methods::limit(a, 1., DT); // 1 s at 2 deg/s
        }
        assert!((a - 2_f64.to_radians()).abs() < 1e-9);
        for _ in 0..100_000 {
            a = methods::limit(a, -1., DT);
        }
        assert!((a + 10_f64.to_radians()).abs() < 1e-9);
    }

    #[test]
    fn whole_body_zupt_rejects_slow_twist_the_head_sees() {
        let run = |head_rate: f64| {
            let mut m = methods::StillBias::whole_body(DT);
            let mut c = [0.; N];
            for k in 0..6_000 {
                let t = k as f64 * DT;
                // Tracker drift 0.08 deg/s; the head turns at `head_rate` deg/s.
                let q = Q::from_rotation_y((0.08_f64 + head_rate).to_radians() * t);
                c = m.step(&[q; N], head_rate.to_radians() * t);
            }
            c
        };
        // Head still: the drift is removed relative to the head.
        assert!(run(0.)[1].abs() > 1_f64.to_radians());
        // Head turning at 0.15 deg/s: no window counts, nothing is corrected.
        assert!(run(0.15).iter().all(|x| x.abs() < 1e-12));
    }

    #[test]
    fn synthetic_scenarios_and_verdict() {
        let all = synthetic_rows();
        report(&all);
        assert_eq!(all.len(), SYNTHETIC.len() * NAMES.len());
        for name in SYNTHETIC {
            let none = find(&all, name, "none");
            assert_eq!(
                (none.harm_rms, none.harm_max, none.false_rate),
                (0., 0., 0.)
            );
        }
        // Seeded and deterministic.
        let again = rows("stand", &SEEDS.map(|s| synthetic("stand", s)), 1000);
        assert_eq!(
            again,
            all.iter()
                .filter(|r| r.scenario == "stand")
                .cloned()
                .collect::<Vec<_>>()
        );
        // Findings recorded in docs/drift.md. Each method fails a trap.
        let get = |s, m| find(&all, s, m);
        assert!(get("stand", "zupt").rel_rms < 0.1 * get("stand", "none").rel_rms);
        assert!(get("slow_twist", "zupt").harm_max > 10.);
        assert!(get("walk", "hinge").knee_rms < 0.5 * get("walk", "none").knee_rms);
        assert!(get("walk", "hinge").harm_max > 2.);
        assert!(get("seated", "hinge").harm_max > 10.);
        assert!(get("walk", "rate").knee_rms < 0.2 * get("walk", "none").knee_rms);
        assert!(get("walk", "rate").harm_max > 1.);
        assert!(get("walk", "gait").rel_rms < 0.3 * get("walk", "none").rel_rms);
        assert!(get("biased_ref", "gait").rel_rms < get("biased_ref", "none").rel_rms);
        for trap in ["walk_torso_turned", "walk_toe_out"] {
            assert!(get(trap, "gait").harm_max > 10.);
        }
        assert!(
            NAMES[1..5].iter().all(|m| !dominates(&all, m)),
            "a method now dominates: re-evaluate the promotion decision in docs/drift.md"
        );
    }

    const TRACES: &str = "target/drift/broad_yaw.txt";
    const CLIPS: &str = "target/cmu-validation";

    #[test]
    #[ignore = "requires target/drift/broad_yaw.txt derived from the cached BROAD MAT files (docs/drift.md)"]
    fn broad_trace_drift() {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(TRACES);
        if !path.try_exists().unwrap() {
            eprintln!("Skipping BROAD drift: {TRACES} not generated");
            return;
        }
        let traces = Traces::load(&path).unwrap();
        let mut all = Vec::new();
        for name in BROAD {
            let samples: Vec<Run> = SEEDS.iter().map(|&s| broad(name, s, &traces)).collect();
            all.extend(rows(name, &samples, 2000));
        }
        report(&all);
        assert_eq!(all.len(), BROAD.len() * NAMES.len());
    }

    #[test]
    #[ignore = "requires the 49 cached CMU BVH clips in target/cmu-validation"]
    fn cmu_drift() {
        let dir = Path::new(env!("CARGO_MANIFEST_DIR")).join(CLIPS);
        let mut files: Vec<_> = match std::fs::read_dir(&dir) {
            Ok(d) => d
                .map(|e| e.unwrap().path())
                .filter(|p| p.extension().is_some_and(|x| x == "bvh"))
                .collect(),
            Err(_) => Vec::new(),
        };
        if files.is_empty() {
            eprintln!("Skipping CMU drift: no clips in {CLIPS}");
            return;
        }
        files.sort();
        assert_eq!(files.len(), 49, "partial CMU corpus");
        let clips: Vec<_> = files.iter().map(|f| world::bvh(f).unwrap()).collect();
        let dt = 1. / 120.;
        let frames: usize = clips.iter().map(Vec::len).sum();
        assert_eq!(frames, 66_225, "CMU corpus changed");
        let run = |truth: Vec<Pose>, seed: u64, scale: f64| {
            let drift = world::synthetic_drift(&mut Rng::new(seed), truth.len(), dt, scale);
            let head = world::head_drift(seed, truth.len(), dt);
            Run {
                dt,
                truth,
                drift,
                head,
            }
        };
        let session = world::join(&clips);
        println!(
            "session {} frames ({:.0} s)",
            session.len(),
            session.len() as f64 * dt
        );
        let mut all = rows(
            "cmu_session",
            &[1, 2, 3].map(|s| run(session.clone(), s, 1.)),
            3000,
        );
        let single: Vec<Run> = clips
            .into_iter()
            .enumerate()
            .map(|(i, c)| run(c, 100 + i as u64, 3.))
            .collect();
        all.extend(rows("cmu_clips_x3", &single, 4000));
        report(&all);
        assert!(NAMES[1..5].iter().all(|m| !dominates(&all, m)));
        assert!(find(&all, "cmu_session", "gait").harm_max > 10.);
    }
}
