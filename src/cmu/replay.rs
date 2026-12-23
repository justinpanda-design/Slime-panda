//! Retarget the BVH leg rotations as synchronized virtual IMUs. Generate
//! intermediate motion at 500 Hz, then withhold four of every five frames
//! from tracking. Only the scorer sees the intervening reference poses.
use super::*;
mod forecast;
use crate::{
    Packet,
    skeleton::{Config, Solver, synthetic_roles},
    tracking::{Board, Snapshot, TICK},
};

#[derive(Default, Serialize)]
pub(super) struct Report {
    pub ticks: usize,
    pub filtered: Score,
    pub continuous: Score,
    pub balanced: Score,
    pub linear: Score,
    pub adaptive: Score,
    pub hybrid: Score,
    pub stress: Stress,
    instant: Score,
}

#[derive(Default, Serialize)]
pub(super) struct Stress {
    pub scored_ticks: usize,
    pub withheld_ticks: usize,
    pub baseline: Score,
    pub linear: Score,
    pub adaptive: Score,
    pub hybrid: Score,
    pub balanced: Score,
    clean_matched: Score,
}

#[derive(Default, Debug, PartialEq, Serialize)]
pub(super) struct Score {
    pub ankle_rms_mm: f64,
    pub knee_rms_mm: f64,
    ankle_peak_mm: f64,
    ankle_over_50mm: usize,
}

impl Score {
    fn finish(&mut self, ticks: usize) {
        assert!(ticks > 0);
        let count = (2 * ticks) as f64;
        self.ankle_rms_mm = (self.ankle_rms_mm / count).sqrt();
        self.knee_rms_mm = (self.knee_rms_mm / count).sqrt();
    }
    fn add(&mut self, f: &Frame, reference: &[Q; 6]) {
        let p = |name: &str| V::from_array(f.joints[name]);
        for (side, [hip, knee, ankle]) in [
            ["left_hip", "left_knee", "left_ankle"],
            ["right_hip", "right_knee", "right_ankle"],
        ]
        .into_iter()
        .enumerate()
        {
            let upper = reference[2 + side] * V::NEG_Y * 0.44;
            let lower = reference[4 + side] * V::NEG_Y * 0.44;
            let k = (p(knee) - p(hip)).distance(upper) * 1000.;
            let a = (p(ankle) - p(hip)).distance(upper + lower) * 1000.;
            self.knee_rms_mm += k * k;
            self.ankle_rms_mm += a * a;
            self.ankle_peak_mm = self.ankle_peak_mm.max(a);
            self.ankle_over_50mm += usize::from(a > 50.);
        }
    }
}
impl Report {
    pub fn finish(&mut self) {
        for score in [
            &mut self.filtered,
            &mut self.continuous,
            &mut self.instant,
            &mut self.balanced,
            &mut self.linear,
            &mut self.adaptive,
            &mut self.hybrid,
        ] {
            score.finish(self.ticks);
        }
        let s = &mut self.stress;
        for score in [
            &mut s.baseline,
            &mut s.balanced,
            &mut s.clean_matched,
            &mut s.linear,
            &mut s.adaptive,
            &mut s.hybrid,
        ] {
            score.finish(s.scored_ticks);
        }
    }
}

struct Path {
    solver: Solver,
    boards: [Board; 6],
    snapshots: Vec<Snapshot>,
}

impl Path {
    fn new() -> Result<Self> {
        Ok(Self {
            solver: Solver::build(&Config::default(), &synthetic_roles(6), true)?,
            boards: std::array::from_fn(|_| Board::default()),
            snapshots: Vec::with_capacity(6),
        })
    }
    fn step(&mut self, us: u64, q: [Q; 6]) -> Frame {
        self.deliver(us, q, false)
    }
    fn deliver(&mut self, us: u64, q: [Q; 6], skip_left_shin: bool) -> Frame {
        for (i, board) in self.boards.iter_mut().enumerate() {
            let id = i as u16 + 1;
            if us.is_multiple_of(10_000) && !(skip_left_shin && i == 4) {
                let p = Packet {
                    us,
                    seq: us / 10_000 + 1,
                    board: id,
                    kind: 17,
                    rssi: None,
                    metadata: Default::default(),
                    rotations: vec![(0, q[i].to_array())],
                };
                board.ingest(&p, &p.metadata);
            }
            board.snapshot_at(id, us, &mut self.snapshots, i);
        }
        self.solver.step(us, &self.snapshots, Anchors::default())
    }
}

fn balance(q: &mut [Q; 6], i: usize) {
    let local = q[2 + i].conjugate() * (q[4 + i] * V::NEG_Y);
    let (_, angle) = extension::corrections(local);
    q[2 + i] *= Q::from_rotation_x(angle);
}

fn disturbed(us: u64, mut q: [Q; 6], phase_ms: u64) -> ([Q; 6], bool) {
    let ms = (us - 1_000_000) / 1000;
    for (i, v) in q.iter_mut().enumerate() {
        let phase = (ms as f64 * 0.001 * (7. + i as f64) + i as f64) * std::f64::consts::TAU;
        *v *= Q::from_rotation_z(0.6_f64.to_radians() * phase.sin());
    }
    let slip = ((ms as f64 - 200.) / 300.).clamp(0., 1.) * 5_f64.to_radians();
    let drift = (ms as f64 / 2000.).min(1.) * 4_f64.to_radians();
    q[4] = Q::from_rotation_y(drift) * q[4] * Q::from_rotation_x(slip);
    (q, (600..800).contains(&((ms + phase_ms) % 2000)))
}

pub(super) struct Trial {
    pub gap_phase_ms: u64,
    standard: Path,
    corrected: Path,
    balanced: Path,
    stress: [Path; 2],
    predictors: [forecast::Bank; 2],
    last: [Q; 6],
    axes: [Continuity; 2],
}

impl Trial {
    pub fn new() -> Result<Self> {
        Ok(Self {
            gap_phase_ms: 0,
            standard: Path::new()?,
            corrected: Path::new()?,
            balanced: Path::new()?,
            stress: [Path::new()?, Path::new()?],
            predictors: Default::default(),
            last: [Q::IDENTITY; 6],
            axes: Default::default(),
        })
    }
    pub fn push(&mut self, n: usize, sample: [Q; 6], out: &mut Report) -> Result<()> {
        // Half a second for neutral, then a separate half-second approach
        // to frame one. Neither contributes to reported errors.
        if n == 0 {
            for tick in 0..500 {
                let w = (tick as f64 / 250. - 1.).max(0.);
                let q = sample.map(|v| Q::IDENTITY.slerp(v, w).normalize());
                self.standard.step(tick * TICK, q);
                self.corrected.step(tick * TICK, q);
                self.balanced.step(tick * TICK, q);
                for path in &mut self.stress {
                    path.step(tick * TICK, q);
                }
                self.predictors[0].observe(tick * TICK, &self.standard.snapshots);
                self.predictors[1].observe(tick * TICK, &self.stress[0].snapshots);
            }
            self.last = sample;
        }
        while out.ticks * 120 <= n * 500 {
            let us = 1_000_000 + out.ticks as u64 * TICK;
            let w = 1. - (n * 500 - out.ticks * 120) as f64 / 500.;
            let q = std::array::from_fn(|i| self.last[i].slerp(sample[i], w).normalize());
            let mut corrected = q;
            let mut balanced = q;
            if us.is_multiple_of(10_000) {
                for (i, history) in self.axes.iter_mut().enumerate() {
                    // Independent competitor: feed the adjusted thigh to the
                    // same filters. Leave the shin and axis convention alone.
                    balance(&mut balanced, i);
                    if history.step(q[2 + i], q[4 + i]).reversed {
                        for j in [2 + i, 4 + i] {
                            corrected[j] *= Q::from_rotation_y(std::f64::consts::PI);
                        }
                    }
                }
            }
            let baseline = self.standard.step(us, q);
            let alternate = self.corrected.step(us, corrected);
            let shared = self.balanced.step(us, balanced);
            ensure!(
                [&baseline, &alternate, &shared]
                    .iter()
                    .all(|f| f.status == "tracking"),
                "lost replay at {us}"
            );
            let mut instant = Frame::new(us);
            let mut rot = [None; 13];
            rot[..6].copy_from_slice(&q.map(Some));
            body::solve(
                &mut instant,
                &rot,
                Dimensions::default(),
                Anchors::default(),
            );
            out.instant.add(&instant, &q);
            out.filtered.add(&baseline, &q);
            out.continuous.add(&alternate, &q);
            out.balanced.add(&shared, &q);
            self.predictors[0].observe(us, &self.standard.snapshots);
            self.predictors[0].score(us, &q, &mut out.linear, &mut out.adaptive, &mut out.hybrid);
            let (mut noisy, gap) = disturbed(us, q, self.gap_phase_ms);
            let raw = self.stress[0].deliver(us, noisy, gap);
            // Never use a withheld reading to adjust its paired thigh.
            if !gap {
                balance(&mut noisy, 0);
            }
            balance(&mut noisy, 1);
            let adjusted = self.stress[1].deliver(us, noisy, gap);
            let ready = |f: &Frame| f.status == "tracking" && f.input_issues.is_empty();
            ensure!(
                ready(&raw) == ready(&adjusted),
                "mismatched input availability"
            );
            let s = &mut out.stress;
            self.predictors[1].observe(us, &self.stress[0].snapshots);
            if ready(&raw) {
                self.predictors[1].score(us, &q, &mut s.linear, &mut s.adaptive, &mut s.hybrid);
                s.scored_ticks += 1;
                s.baseline.add(&raw, &q);
                s.balanced.add(&adjusted, &q);
                s.clean_matched.add(&baseline, &q);
            } else {
                s.withheld_ticks += 1;
            }
            out.ticks += 1;
        }
        self.last = sample;
        Ok(())
    }
}

#[test]
fn steady_motion_has_exact_clock_and_no_false_changes() -> Result<()> {
    let mut replay = Trial::new()?;
    let mut out = Report::default();
    for n in 0..=120 {
        // A single plane keeps even the interpolated samples on the
        // hinge. Independent yaw and pitch SLERPs do not preserve it.
        let mut q = [Q::from_rotation_y(0.7); 6];
        q[2] *= Q::from_rotation_x(n as f64 / 240.);
        replay.push(n, q, &mut out)?;
    }
    out.finish();
    assert_eq!(out.ticks, 501);
    assert!(out.stress.withheld_ticks > 0);
    assert_eq!(out.stress.scored_ticks + out.stress.withheld_ticks, 501);
    assert_eq!(out.filtered, out.continuous);
    assert_eq!(out.filtered, out.balanced);
    assert!(out.instant.ankle_rms_mm < 1e-6);
    assert!(out.filtered.ankle_rms_mm < 6.);
    Ok(())
}

#[test]
fn held_shin_and_hidden_motion_are_scored_separately() -> Result<()> {
    let mut trial = Trial::new()?;
    let mut out = Report::default();
    for n in 0..=120 {
        let mut pose = [Q::IDENTITY; 6];
        // Bend and return entirely inside the missing interval. No received
        // sample can tell either stress solver about the bend.
        if (76..92).contains(&n) {
            pose[4] = Q::from_rotation_x(-1.);
        }
        trial.push(n, pose, &mut out)?;
    }
    out.finish();
    let s = &out.stress;
    assert_eq!((s.scored_ticks, s.withheld_ticks), (441, 60));
    assert!(s.baseline.ankle_peak_mm > 400. && s.balanced.ankle_peak_mm > 400.);
    assert!(s.clean_matched.ankle_rms_mm < s.baseline.ankle_rms_mm);
    Ok(())
}
