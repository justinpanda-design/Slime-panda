//! Offline comparison of four policies for a sensor that has gone quiet.
//!
//! Single-axis model: one thigh pitch angle, scored at the 0.44 m ankle lever
//! used elsewhere in this matrix. Truth, source time, delay, silence schedule
//! and motion labels stay in the generator. A policy sees only the host
//! receipt log (host time, angle, epoch) and the current host time. Hard
//! limits belong to the receiver, not the policy: 100 ms sensor expiry and
//! one second of board liveness. `guard` enforces both and counts any policy
//! output it had to remove, so an override attempt cannot pass silently.
//!
//! shortcut: scalar angles, no Rust quaternion path, no recovery barrier and
//! no jitter term in confidence. Upgrade if a policy is ever promoted.
use super::draw;

const TICK_US: u64 = 2_000;
const RATE_US: u64 = 10_000;
const STALE_US: u64 = 100_000;
const TIMEOUT_US: u64 = 1_000_000;
const LEVER_MM: f64 = 440.;
const MAX_ADVANCE_DEG: f64 = 8.;
const SALT: u64 = 0x554e_4345_5254;

#[derive(Clone, Copy, Debug, PartialEq)]
struct Receipt {
    host_us: u64,
    deg: f64,
    epoch: u32,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum Output {
    /// Hard expiry, no data or board offline: decided by the receiver.
    Absent,
    /// The policy withdrew the pose before hard expiry.
    Abstain,
    Value {
        deg: f64,
        confidence: f64,
    },
}

impl Output {
    fn deg(self) -> Option<f64> {
        match self {
            Self::Value { deg, .. } => Some(deg),
            _ => None,
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Policy {
    /// Production-like: extrapolate from the last two receipts, confidence
    /// falls linearly to zero at expiry.
    NoChange,
    /// Same value path but prediction weight reaches zero at 60 ms of
    /// silence; the last receipt stays available until hard expiry.
    ConfidenceDecay,
    /// Prediction horizon capped at 10 ms and never retracted; withdrawn at
    /// 60 ms of silence.
    BoundedHold,
    /// NoChange value until `(|rate| + 90 deg/s) * age` exceeds 4 degrees,
    /// then an explicit withdrawal.
    Abstain,
}

const POLICIES: [Policy; 4] = [
    Policy::NoChange,
    Policy::ConfidenceDecay,
    Policy::BoundedHold,
    Policy::Abstain,
];

impl Policy {
    fn name(self) -> &'static str {
        match self {
            Self::NoChange => "no-change",
            Self::ConfidenceDecay => "decay",
            Self::BoundedHold => "bounded-hold",
            Self::Abstain => "abstain",
        }
    }

    fn output(self, h: &History, now: u64) -> Output {
        let Some(last) = h.last else {
            return Output::Absent;
        };
        let age = now - last.host_us;
        if age >= STALE_US {
            return Output::Absent;
        }
        let rate = h.rate();
        let advance = |horizon_us: u64, weight: f64| {
            (rate * horizon_us as f64 * 1e-6 * weight).clamp(-MAX_ADVANCE_DEG, MAX_ADVANCE_DEG)
        };
        // 4 ms presentation lead, 20 ms cap.
        let horizon = (age + 4_000).min(20_000);
        let production = ((STALE_US - age) as f64 / 85_000.).min(1.);
        let value = |weight: f64, confidence: f64| Output::Value {
            deg: last.deg + advance(horizon, weight),
            confidence,
        };
        match self {
            Self::NoChange => value(production, production),
            Self::ConfidenceDecay => {
                let w = (60_000_u64.saturating_sub(age) as f64 / 45_000.).min(1.);
                value(w, w)
            }
            Self::BoundedHold if age >= 60_000 => Output::Abstain,
            Self::BoundedHold => Output::Value {
                deg: last.deg + advance(horizon.min(10_000), 1.),
                confidence: 1.,
            },
            Self::Abstain => {
                if (rate.abs() + 90.) * age as f64 * 1e-6 > 4. {
                    Output::Abstain
                } else {
                    value(production, production)
                }
            }
        }
    }
}

/// Last two receipts of the current epoch.
#[derive(Default)]
struct History {
    last: Option<Receipt>,
    prev: Option<Receipt>,
}

impl History {
    fn ingest(&mut self, r: Receipt) {
        if self.last.is_some_and(|l| l.epoch != r.epoch) {
            *self = Self::default();
        }
        if self.last.is_none_or(|l| l.host_us != r.host_us) {
            self.prev = self.last;
            self.last = Some(r);
        }
    }

    /// Degrees per second between the last two receipts, zero across a gap.
    fn rate(&self) -> f64 {
        match (self.prev, self.last) {
            (Some(p), Some(l)) if l.host_us - p.host_us <= 50_000 => {
                (l.deg - p.deg) / ((l.host_us - p.host_us) as f64 * 1e-6)
            }
            _ => 0.,
        }
    }
}

/// Apply the receiver's hard limits. Returns the output and whether the
/// policy tried to publish through a hard limit.
fn guard(raw: Output, sensor_age: Option<u64>, board_age: Option<u64>) -> (Output, bool) {
    let live =
        sensor_age.is_some_and(|a| a < STALE_US) && board_age.is_some_and(|a| a < TIMEOUT_US);
    if live {
        (raw, false)
    } else {
        (Output::Absent, matches!(raw, Output::Value { .. }))
    }
}

fn error_mm(estimate: f64, truth: f64) -> f64 {
    2. * LEVER_MM * ((estimate - truth).abs().to_radians() / 2.).sin()
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Kind {
    StationarySilent,
    DisconnectedSilent,
    HiddenReversal,
    Slide,
    SeatedQuiet,
    Pivot,
    Turn,
    StateChange,
    Heartbeat50,
    Heartbeat150,
}

const KINDS: [Kind; 10] = [
    Kind::StationarySilent,
    Kind::DisconnectedSilent,
    Kind::HiddenReversal,
    Kind::Slide,
    Kind::SeatedQuiet,
    Kind::Pivot,
    Kind::Turn,
    Kind::StateChange,
    Kind::Heartbeat50,
    Kind::Heartbeat150,
];

impl Kind {
    fn name(self) -> &'static str {
        match self {
            Self::StationarySilent => "stationary_silent",
            Self::DisconnectedSilent => "disconnected_silent",
            Self::HiddenReversal => "hidden_reversal",
            Self::Slide => "slide",
            Self::SeatedQuiet => "seated_quiet",
            Self::Pivot => "pivot",
            Self::Turn => "turn",
            Self::StateChange => "state_change",
            Self::Heartbeat50 => "stationary_hb50",
            Self::Heartbeat150 => "stationary_hb150",
        }
    }
}

struct Trial {
    receipts: Vec<Receipt>,
    truth: Box<dyn Fn(u64) -> f64>,
    window: (u64, u64),
}

fn stream(seed: u64, index: u64, salt: u64) -> u64 {
    let mut s = (seed ^ salt).wrapping_add(index.wrapping_mul(0xd134_2543_de82_ef95));
    draw(&mut s)
}

fn unit(state: &mut u64) -> f64 {
    (draw(state) >> 11) as f64 / (1_u64 << 53) as f64
}

fn secs(from: u64, to: u64) -> f64 {
    (to as f64 - from as f64) * 1e-6
}

fn trial(kind: Kind, seed: u64, index: u64) -> Trial {
    // `common` is identical for every scenario, so two scenarios with the
    // same pre-silence truth emit byte-identical receipts. `extra` holds
    // scenario parameters and never feeds the receipt draws.
    let mut common = stream(seed, index, SALT);
    let mut extra = stream(
        seed,
        index,
        SALT ^ (kind as u64 + 1).wrapping_mul(0x9e37_79b9),
    );
    let a0 = 10. + 30. * unit(&mut common);
    let s0 = 1_000_000 + draw(&mut common) % 10 * 1_000;
    let mut dev = |lo: f64, hi: f64| lo + (hi - lo) * unit(&mut extra);
    let sign = if dev(0., 1.) < 0.5 { -1. } else { 1. };
    let phase = dev(0., std::f64::consts::TAU);
    let truth: Box<dyn Fn(u64) -> f64> = match kind {
        Kind::StationarySilent | Kind::Heartbeat50 | Kind::Heartbeat150 => Box::new(move |_| a0),
        Kind::DisconnectedSilent => {
            let rate = sign * dev(40., 160.);
            Box::new(move |t| a0 + rate * secs(s0, t).max(0.))
        }
        Kind::HiddenReversal => {
            let up = s0 - 300_000;
            let turn = s0 + (dev(0., 20.) as u64) * 1_000;
            Box::new(move |t| {
                a0 + 150. * secs(up, t.min(turn)).max(0.) - 150. * secs(turn, t).max(0.)
            })
        }
        Kind::Slide => {
            let rate = sign * dev(8., 16.);
            Box::new(move |t| a0 + rate * secs(0, t))
        }
        Kind::SeatedQuiet => Box::new(move |t| {
            80. + a0 / 10. + 0.4 * (std::f64::consts::TAU * 0.3 * secs(0, t) + phase).sin()
        }),
        Kind::Pivot => {
            let start = s0 - 100_000 - (dev(0., 100.) as u64) * 1_000;
            Box::new(move |t| {
                let x = (secs(start, t) / 0.4).clamp(0., 1.);
                a0 + sign * 60. * x * x * (3. - 2. * x)
            })
        }
        Kind::Turn => {
            let start = s0 - 500_000 + (dev(0., 30.) as u64) * 1_000;
            Box::new(move |t| a0 + sign * 90. * secs(start, t).clamp(0., 0.5))
        }
        Kind::StateChange => {
            let at = s0 + (dev(0., 50.) as u64) * 1_000;
            Box::new(move |t| if t >= at { a0 + sign * 30. } else { a0 })
        }
    };
    let (resume, suppress, window) = match kind {
        Kind::StateChange => (Some(s0 + 150_000), None, (s0, s0 + 300_000)),
        Kind::Heartbeat50 => (None, Some(50_000), (s0, s0 + 1_000_000)),
        Kind::Heartbeat150 | Kind::SeatedQuiet => (None, Some(150_000), (s0, s0 + 1_000_000)),
        _ if matches!(kind, Kind::Slide) => (None, None, (s0, s0 + 200_000)),
        _ => (None, None, (s0, s0 + 200_000)),
    };
    // Quiet scenarios keep sending (suppressed) for the whole run; the
    // others go silent at `s0`. Slide still goes silent.
    let silent = suppress.is_none();
    let end = window.1 + 100_000;
    let mut receipts = Vec::new();
    let mut sent: Option<(f64, u64)> = None;
    for k in 0..end / RATE_US {
        let ts = k * RATE_US;
        let delay = draw(&mut common) % 3 * 2_000;
        let measured = truth(ts) + (unit(&mut common) - 0.5) * 0.1;
        let epoch = u32::from(resume.is_some_and(|r| ts >= r));
        if silent && ts >= s0 && resume.is_none_or(|r| ts < r) {
            continue;
        }
        if let Some(hb) = suppress {
            let quiet = sent.is_some_and(|(m, at)| (measured - m).abs() < 0.15 && ts - at < hb);
            if quiet {
                continue;
            }
            sent = Some((measured, ts));
        }
        receipts.push(Receipt {
            host_us: ts + delay,
            deg: measured,
            epoch,
        });
    }
    Trial {
        receipts,
        truth,
        window,
    }
}

#[derive(Default, Clone)]
struct Samples {
    available: u64,
    own: Vec<f64>,
    matched: Vec<f64>,
}

#[derive(Debug, Default, Clone, PartialEq)]
struct Dist {
    n: usize,
    mean: f64,
    p95: f64,
    max: f64,
}

fn dist(v: &[f64]) -> Dist {
    if v.is_empty() {
        return Dist::default();
    }
    let mut s = v.to_vec();
    s.sort_by(f64::total_cmp);
    Dist {
        n: s.len(),
        mean: s.iter().sum::<f64>() / s.len() as f64,
        p95: s[(s.len() * 95).div_ceil(100) - 1],
        max: s[s.len() - 1],
    }
}

#[derive(Default)]
struct Scored {
    ticks: u64,
    matched_ticks: u64,
    violations: u64,
    per_policy: [Samples; 4],
    /// Per tick, per policy: raw output kinds for equivalence checks.
    outputs: Vec<[Output; 4]>,
}

fn score(kind: Kind, seed: u64, trials: u64) -> Scored {
    let mut out = Scored::default();
    for index in 0..trials {
        let t = trial(kind, seed, index);
        let (from, to) = t.window;
        let mut h = History::default();
        let mut next = 0;
        let first = (from - 300_000) / TICK_US * TICK_US;
        let mut now = first;
        while now < to {
            while next < t.receipts.len() && t.receipts[next].host_us <= now {
                h.ingest(t.receipts[next]);
                next += 1;
            }
            let age = h.last.map(|l| now - l.host_us);
            let mut outs = [Output::Absent; 4];
            for (slot, p) in outs.iter_mut().zip(POLICIES) {
                let (o, violated) = guard(p.output(&h, now), age, age);
                out.violations += u64::from(violated);
                *slot = o;
            }
            if now >= from {
                out.ticks += 1;
                let truth = (t.truth)(now);
                let matched = outs.iter().all(|o| o.deg().is_some());
                out.matched_ticks += u64::from(matched);
                for (s, o) in out.per_policy.iter_mut().zip(outs) {
                    if let Some(d) = o.deg() {
                        let e = error_mm(d, truth);
                        s.available += 1;
                        s.own.push(e);
                        if matched {
                            s.matched.push(e);
                        }
                    }
                }
                out.outputs.push(outs);
            }
            now += TICK_US;
        }
    }
    out
}

fn report(seed: u64, trials: u64) -> Vec<(Kind, Scored)> {
    KINDS.iter().map(|&k| (k, score(k, seed, trials))).collect()
}

/// A policy dominates only if, in every scenario, availability is no lower
/// and matched mean, p95 and max are no higher than no-change.
fn dominates(results: &[(Kind, Scored)], p: usize) -> bool {
    results.iter().all(|(_, s)| {
        let (a, b) = (
            dist(&s.per_policy[0].matched),
            dist(&s.per_policy[p].matched),
        );
        s.per_policy[p].available >= s.per_policy[0].available
            && b.mean <= a.mean + 1e-9
            && b.p95 <= a.p95 + 1e-9
            && b.max <= a.max + 1e-9
    })
}

fn print(seed: u64, trials: u64, results: &[(Kind, Scored)]) {
    println!("seed {seed}, {trials} trials per scenario; matched error in mm at 0.44 m lever");
    println!(
        "scenario | policy | avail % | lost vs no-change pp | matched n | mean | p95 | max | own max"
    );
    for (kind, s) in results {
        for (i, p) in POLICIES.iter().enumerate() {
            let m = dist(&s.per_policy[i].matched);
            let own = dist(&s.per_policy[i].own);
            let avail = 100. * s.per_policy[i].available as f64 / s.ticks as f64;
            let base = 100. * s.per_policy[0].available as f64 / s.ticks as f64;
            println!(
                "{} | {} | {:.2} | {:.2} | {} | {:.2} | {:.2} | {:.2} | {:.2}",
                kind.name(),
                p.name(),
                avail,
                (base - avail).max(0.),
                m.n,
                m.mean,
                m.p95,
                m.max,
                own.max
            );
        }
        println!(
            "  ticks {} matched ticks {} violations {}",
            s.ticks, s.matched_ticks, s.violations
        );
    }
    for (p, policy) in POLICIES.iter().enumerate().skip(1) {
        println!(
            "seed {seed}: {} dominates no-change in every scenario: {}",
            policy.name(),
            dominates(results, p)
        );
    }
}

#[test]
fn uncertainty_comparison() {
    for seed in [20261223, 42] {
        let results = report(seed, 200);
        print(seed, 200, &results);
        for (kind, s) in &results {
            assert_eq!(s.violations, 0, "{} overrode a hard limit", kind.name());
            assert!(s.matched_ticks > 0, "{} has no matched ticks", kind.name());
        }
        // Counterexamples are part of the record: nothing dominates.
        for (p, policy) in POLICIES.iter().enumerate().skip(1) {
            assert!(!dominates(&results, p), "{}", policy.name());
        }
        let find = |k: Kind| &results.iter().find(|(n, _)| *n == k).unwrap().1;
        // Abstention removes the unseen tail, at a large availability cost.
        let d = find(Kind::DisconnectedSilent);
        assert!(dist(&d.per_policy[3].own).max < dist(&d.per_policy[0].own).max);
        assert!(d.per_policy[3].available < d.per_policy[0].available);
        // Bounded hold regresses the pivot and decay regresses the slide.
        let pivot = &find(Kind::Pivot).per_policy;
        assert!(dist(&pivot[2].matched).p95 > dist(&pivot[0].matched).p95);
        let slide = &find(Kind::Slide).per_policy;
        assert!(dist(&slide[1].matched).mean > dist(&slide[0].matched).mean);
    }
    // Other seeds, fewer trials: scenarios where a policy is worse than
    // no-change on a matched mean, p95 or max (0.005 mm tolerance), and
    // scenarios where it lost availability.
    for seed in [7, 77, 2026, 65535, 4294967295] {
        let results = report(seed, 100);
        for (p, policy) in POLICIES.iter().enumerate().skip(1) {
            let (mut worse, mut lost) = (Vec::new(), Vec::new());
            for (kind, s) in &results {
                assert_eq!(s.violations, 0);
                let (a, b) = (
                    dist(&s.per_policy[0].matched),
                    dist(&s.per_policy[p].matched),
                );
                if b.mean > a.mean + 0.005 || b.p95 > a.p95 + 0.005 || b.max > a.max + 0.005 {
                    worse.push(kind.name());
                }
                if s.per_policy[p].available < s.per_policy[0].available {
                    lost.push(kind.name());
                }
            }
            println!(
                "seed {seed}: {} dominates {} worse in {} lost availability in {}",
                policy.name(),
                dominates(&results, p),
                worse.join(","),
                lost.len()
            );
            assert!(!dominates(&results, p));
        }
    }
}
#[test]
fn uncertainty_is_repeatable_and_seeded() {
    let a = score(Kind::Turn, 7, 20);
    let b = score(Kind::Turn, 7, 20);
    let c = score(Kind::Turn, 8, 20);
    assert_eq!(a.outputs, b.outputs);
    assert_ne!(a.outputs, c.outputs);
}

#[test]
fn stationary_and_disconnected_trackers_give_identical_inputs_and_outputs() {
    for index in 0..50 {
        let a = trial(Kind::StationarySilent, 20261223, index);
        let b = trial(Kind::DisconnectedSilent, 20261223, index);
        assert_eq!(a.receipts, b.receipts);
        // The truths differ after the last receipt: that is the whole point.
        assert!(((a.truth)(a.window.0 + 150_000) - (b.truth)(b.window.0 + 150_000)).abs() > 1.);
    }
    let a = score(Kind::StationarySilent, 20261223, 50);
    let b = score(Kind::DisconnectedSilent, 20261223, 50);
    assert_eq!(a.outputs, b.outputs);
    // No policy can tell them apart, so the moving one is strictly worse.
    for p in 0..4 {
        assert!(dist(&b.per_policy[p].own).max > dist(&a.per_policy[p].own).max);
    }
}

#[test]
fn hard_expiry_is_never_extended() {
    // Every policy is absent from 100 ms after its last receipt.
    let mut h = History::default();
    h.ingest(Receipt {
        host_us: 0,
        deg: 10.,
        epoch: 0,
    });
    for p in POLICIES {
        assert!(matches!(
            p.output(&h, 99_000),
            Output::Value { .. } | Output::Abstain
        ));
        assert_eq!(p.output(&h, 100_000), Output::Absent);
        assert_eq!(p.output(&h, 900_000), Output::Absent);
    }
    // A policy that ignored expiry is stopped and counted by the guard.
    let rogue = Output::Value {
        deg: 1.,
        confidence: 1.,
    };
    assert_eq!(guard(rogue, Some(99_999), Some(99_999)), (rogue, false));
    assert_eq!(
        guard(rogue, Some(100_000), Some(100_000)),
        (Output::Absent, true)
    );
    assert_eq!(
        guard(rogue, Some(0), Some(1_000_000)),
        (Output::Absent, true)
    );
    assert_eq!(guard(rogue, None, None), (Output::Absent, true));
    assert_eq!(guard(Output::Abstain, None, None), (Output::Absent, false));
}

#[test]
fn no_policy_gains_availability_over_no_change() {
    for kind in KINDS {
        let s = score(kind, 42, 50);
        for p in 1..4 {
            for tick in &s.outputs {
                if tick[p].deg().is_some() {
                    assert!(
                        tick[0].deg().is_some(),
                        "{} {}",
                        kind.name(),
                        POLICIES[p].name()
                    );
                }
            }
        }
    }
}

#[test]
fn epoch_change_clears_rate() {
    let mut h = History::default();
    for (t, deg, epoch) in [(0, 0., 0), (10_000, 1., 0), (20_000, 50., 1)] {
        h.ingest(Receipt {
            host_us: t,
            deg,
            epoch,
        });
    }
    assert_eq!(h.rate(), 0.);
    assert_eq!(
        Policy::NoChange.output(&h, 20_000),
        Output::Value {
            deg: 50.,
            confidence: 1.
        }
    );
}
