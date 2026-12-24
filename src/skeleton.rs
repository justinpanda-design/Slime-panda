use crate::{
    body::{self, Anchors, Dimensions, Frame, ROLES},
    calibration::{self, Calibration, Online, Swing},
    motion::{Motion, NEUTRAL_US, stillbias::StillBias},
    protocol::Packet,
    tracking::{Board, Snapshot, TICK},
    viewer,
};
use anyhow::{Context, Result, ensure};
use clap::Args;
use glam::DQuat as Q;
use std::{
    collections::BTreeMap,
    fs::File,
    io::{BufWriter, Write},
    path::{Path, PathBuf},
};

type Roles = BTreeMap<String, String>;

#[cfg(test)]
mod mount;

#[derive(Args)]
pub struct Solve {
    input: PathBuf,
    output: PathBuf,
    /// Use the assignments in this registry directory
    #[arg(long)]
    state: Option<PathBuf>,
    #[command(flatten)]
    config: Config,
}
#[derive(Args, Default)]
pub struct Config {
    /// Optional JSON object mapping "board:sensor" to role
    #[arg(long)]
    roles: Option<PathBuf>,
    /// Optional JSON body dimensions in metres
    #[arg(long)]
    dimensions: Option<PathBuf>,
    /// Calibration after the neutral pose. `axis-gated` refines leg alignment
    /// from normal walking and falls back to neutral when the data is unclear
    /// (docs/calibration.md). Other non-neutral modes are research only.
    #[arg(long, value_enum, default_value = "neutral")]
    pub(crate) calibration: Calibration,
    /// Experimental: correct tracker yaw drift while the whole body and the
    /// headset are still. Needs `head_yaw` in the anchor input (docs/drift.md).
    #[arg(long)]
    pub(crate) still_bias: bool,
}
impl Config {
    pub(crate) fn new(calibration: Calibration) -> Self {
        Self {
            calibration,
            ..Self::default()
        }
    }
}
struct Channel {
    id: u16,
    sensor: u8,
    index: usize,
    motion: Motion,
    epoch: Option<u64>,
}
pub struct Solver {
    channels: Vec<Channel>,
    dims: Dimensions,
    started: Option<u64>,
    ready: bool,
    axes: Q,
    mode: Calibration,
    online: Option<Online>,
    guided: Option<Guided>,
    /// Heading correction per role index, set by a finished guided swing.
    heading: [Option<Q>; 13],
    /// Whole-body-stillness yaw drift correction, when `--still-bias` is set.
    still: Option<StillBias<13>>,
}

fn still_bias() -> StillBias<13> {
    StillBias::opt_in(TICK as f64 / 1e6, true)
}

/// The guided leg swing in progress: when it began and each leg's swing.
struct Guided {
    from: u64,
    legs: [Swing; 4],
}

fn role(s: &str) -> Option<usize> {
    match s.to_ascii_lowercase().as_str() {
        "hips" | "pelvis" | "waist" => Some(0),
        "left_upper_leg" => Some(2),
        "right_upper_leg" => Some(3),
        "left_lower_leg" | "left_ankle" => Some(4),
        "right_lower_leg" | "right_ankle" => Some(5),
        name => ROLES.iter().position(|&r| r == name),
    }
}

impl Solver {
    pub fn build(config: &Config, defaults: &Roles, synthetic: bool) -> Result<Self> {
        let roles: Roles = if let Some(path) = &config.roles {
            serde_json::from_reader(File::open(path)?)?
        } else {
            defaults.clone()
        };
        let dims = if let Some(path) = &config.dimensions {
            serde_json::from_reader(File::open(path)?)?
        } else {
            Dimensions::default()
        };
        let mut solver = Self::configured(&roles, dims, synthetic)?;
        solver.mode = config.calibration;
        solver.online = Online::new(solver.mode);
        solver.still = config.still_bias.then(still_bias);
        Ok(solver)
    }
    pub(crate) fn configured(roles: &Roles, dims: Dimensions, synthetic: bool) -> Result<Self> {
        dims.validate()?;
        let mut channels = Vec::<Channel>::new();
        for (key, name) in roles {
            let (board, sensor) = key
                .split_once(':')
                .context("expected board:sensor in role map")?;
            let index =
                role(name).with_context(|| format!("unknown role {name}: see docs/solver.md"))?;
            ensure!(
                !channels.iter().any(|c| c.index == index),
                "two trackers assigned to {name}"
            );
            let id = board.parse()?;
            let sensor = sensor.parse()?;
            ensure!(
                id > 0 && !channels.iter().any(|c| c.id == id && c.sensor == sensor),
                "invalid or duplicate tracker {key}"
            );
            channels.push(Channel {
                id,
                sensor,
                index,
                motion: Motion::default(),
                epoch: None,
            });
        }
        ensure!(
            !channels.is_empty(),
            "assign roles first or supply --roles mapping.json"
        );
        let axes = if synthetic {
            Q::IDENTITY
        } else {
            Q::from_rotation_x(-std::f64::consts::FRAC_PI_2)
        };
        Ok(Self {
            channels,
            dims,
            started: None,
            ready: false,
            axes,
            mode: Calibration::Neutral,
            online: None,
            guided: None,
            heading: [None; 13],
            still: None,
        })
    }
    /// Time of the last online correction change above 0.5 degree per second.
    pub(crate) fn settled_us(&self) -> Option<u64> {
        self.online.as_ref().and_then(Online::settled_us)
    }
    pub(crate) fn reset(&mut self) {
        self.ready = false;
        self.started = None;
        self.guided = None;
        self.online = Online::new(self.mode);
        self.heading = [None; 13];
        if self.still.is_some() {
            self.still = Some(still_bias());
        }
        for c in &mut self.channels {
            c.motion = Motion::default();
        }
    }
    pub fn step(&mut self, us: u64, boards: &[Snapshot], anchors: Anchors) -> Frame {
        let mut frame = Frame::new(us);
        let mut samples = [None; 13];
        let mut changed = anchors.reset;
        for c in &mut self.channels {
            let Some(b) = boards.iter().find(|b| b.board == c.id) else {
                frame.input_issues.insert(ROLES[c.index], "missing_board");
                continue;
            };
            let epoch = b.stats.reconnects;
            if c.epoch.replace(epoch).is_some_and(|e| e != epoch) {
                changed = true;
            }
            let Some(p) = b.poses.iter().find(|p| p.sensor == c.sensor) else {
                frame.input_issues.insert(
                    ROLES[c.index],
                    if b.online {
                        "missing_sensor"
                    } else {
                        "offline"
                    },
                );
                continue;
            };
            if let (Some(q), Some(age)) = (p.xyzw, p.age_us) {
                samples[c.index] = Some((
                    us.saturating_sub(age),
                    (self.axes * Q::from_array(q)).normalize(),
                    p.confidence,
                ));
                frame.inputs.insert(ROLES[c.index], p.confidence);
                frame.input_age_us.insert(ROLES[c.index], age);
                if p.confidence <= 0. {
                    frame.input_issues.insert(ROLES[c.index], "recovering");
                }
            } else {
                frame.input_issues.insert(ROLES[c.index], p.status);
            }
        }
        if changed {
            self.reset();
        }
        let all = frame.inputs.len() == self.channels.len();
        if !self.ready {
            if !all
                || self.channels.iter().any(|c| {
                    samples[c.index].is_none_or(|(at, _, confidence)| {
                        confidence <= 0. || c.motion.calibration_gap(at)
                    })
                })
            {
                self.reset();
                frame.status = "waiting";
                return frame;
            }
            let start = *self.started.get_or_insert(us);
            let mut observed = us;
            for c in &mut self.channels {
                let (at, q, _) = samples[c.index].unwrap();
                observed = observed.min(at);
                if !c.motion.calibrate(at, q, at.saturating_sub(start)) {
                    self.reset();
                    frame.status = "moving";
                    return frame;
                }
            }
            frame.progress = (observed.saturating_sub(start) as f64 / NEUTRAL_US as f64).min(1.);
            if frame.progress < 1. || !self.channels.iter().all(|c| c.motion.ready()) {
                return frame;
            }
            self.ready = true;
            if self.mode.guided() {
                self.guided = Some(Guided {
                    from: us,
                    legs: Default::default(),
                });
            }
        }
        frame.progress = 1.;
        if frame.inputs.is_empty() {
            frame.status = "lost";
            return frame;
        }
        frame.status = if all { "tracking" } else { "partial" };
        let mut rot = [None; 13];
        for c in &mut self.channels {
            if let Some((at, q, confidence)) = samples[c.index] {
                c.motion.update(at, q, confidence > 0.);
                rot[c.index] = Some(c.motion.predict(us, confidence));
            }
        }
        if let Some(o) = &mut self.online {
            for side in 0..2 {
                if let (Some(t), Some(s)) = (rot[2 + side], rot[4 + side]) {
                    let (ct, cs) = o.step(side, us, t, s);
                    rot[2 + side] = Some((t * ct).normalize());
                    rot[4 + side] = Some((s * cs).normalize());
                }
            }
        }
        if let Some(g) = &mut self.guided {
            for (leg, swing) in g.legs.iter_mut().enumerate() {
                if let Some(q) = rot[2 + leg] {
                    swing.add(us, q);
                }
            }
            if g.legs.iter().all(|s| s.finished(us)) || us - g.from > calibration::TIMEOUT_US {
                for (leg, swing) in g.legs.iter().enumerate() {
                    self.heading[2 + leg] = swing
                        .axis()
                        .map(|axis| calibration::alignment(self.mode, axis));
                }
                self.guided = None;
            } else {
                frame.status = "swing";
                return frame;
            }
        }
        for (r, h) in rot.iter_mut().zip(self.heading) {
            if let (Some(q), Some(h)) = (r.as_mut(), h) {
                *q = h.conjugate() * *q * h;
            }
        }
        // Only with every assigned tracker present and a headset heading;
        // otherwise the rotations pass through unchanged.
        if let (Some(sb), Some(yaw)) = (&mut self.still, anchors.head_yaw)
            && self.channels.iter().all(|c| rot[c.index].is_some())
        {
            let mut m = [Q::IDENTITY; 13];
            for c in &self.channels {
                m[c.index] = rot[c.index].unwrap_or(Q::IDENTITY);
            }
            let yaw_fix = sb.step(&m, yaw);
            for c in &self.channels {
                if let Some(q) = rot[c.index].as_mut() {
                    *q = (Q::from_rotation_y(yaw_fix[c.index]) * *q).normalize();
                }
            }
        }
        body::solve(&mut frame, &rot, self.dims, anchors);
        frame
    }
}

pub(crate) fn synthetic_roles(count: usize) -> Roles {
    ROLES
        .iter()
        .take(count)
        .enumerate()
        .map(|(i, role)| (format!("{}:0", i + 1), role.to_string()))
        .collect()
}

#[test]
fn staggered_boards_wait_for_the_last_fresh_sample() {
    let mut solver = Solver::build(&Config::default(), &synthetic_roles(6), true).unwrap();
    let mut boards: [Board; 6] = std::array::from_fn(|_| Board::default());
    for us in (0..=520_000).step_by(2000) {
        let mut snapshots = Vec::new();
        for (i, board) in boards.iter_mut().enumerate() {
            let id = i as u16 + 1;
            if us % 10_000 == 0 && !(i == 5 && (500_000..520_000).contains(&us)) {
                let p = Packet {
                    us,
                    board: id,
                    seq: us / 10_000,
                    kind: 17,
                    metadata: Default::default(),
                    rssi: None,
                    rotations: vec![(0, Q::IDENTITY.to_array())],
                };
                board.ingest(&p, &p.metadata);
            }
            snapshots.push(board.snapshot(id, us));
        }
        let f = solver.step(us, &snapshots, Anchors::default());
        if us < 520_000 {
            assert!(f.progress < 1. && f.joints.is_empty());
        } else {
            assert_eq!(f.status, "tracking");
        }
    }
}

#[test]
fn calibration_requires_observed_stillness_across_the_window() {
    let mut solver = Solver::build(&Config::default(), &synthetic_roles(1), true).unwrap();
    let mut board = Board::default();
    let mut step = |us: u64, angle: Option<f64>| {
        if let Some(deg) = angle {
            let p = Packet {
                us,
                board: 1,
                seq: us,
                kind: 17,
                metadata: Default::default(),
                rssi: None,
                rotations: vec![(0, Q::from_rotation_y(deg.to_radians()).to_array())],
            };
            board.ingest(&p, &p.metadata);
        }
        solver.step(us, &[board.snapshot(1, us)], Anchors::default())
    };
    // The running mean trails this slow turn by only 2.5 degrees.
    for i in 0..50 {
        assert!(step(i * 10_000, Some(i as f64 / 10.)).joints.is_empty());
    }
    assert_eq!(step(500_000, Some(5.)).status, "moving");
    for i in 51..101 {
        assert!(step(i * 10_000, Some(5.)).joints.is_empty());
    }
    let stalled = step(1_010_000, None);
    assert!(stalled.progress < 1. && stalled.joints.is_empty());
    // Quiet after a long gap: there is a raw pose but zero confidence.
    step(1_080_000, Some(5.));
    let recovering = step(1_082_000, None);
    assert_eq!(recovering.status, "waiting");
    assert_eq!(recovering.input_issues["hip"], "recovering");
    for i in 109..159 {
        assert!(step(i * 10_000, Some(5.)).joints.is_empty());
    }
    assert_eq!(step(1_590_000, Some(5.)).status, "tracking");
}

#[test]
fn stale_and_reconnect_require_fresh_data() {
    let mut solver = Solver::build(&Config::default(), &synthetic_roles(2), false).unwrap();
    let mut boards = [Board::default(), Board::default()];
    let mut snapshots = Vec::new();
    let mut packet = Packet {
        metadata: Default::default(),
        us: 0,
        seq: 0,
        kind: 17,
        board: 1,
        rotations: vec![(0, [0., 0., 0., 1.])],
        rssi: None,
    };
    for i in 0..=65 {
        snapshots.clear();
        packet.us = i * 10000;
        packet.seq = i;
        for (idx, b) in boards.iter_mut().enumerate() {
            if i <= 50 || idx == 0 {
                b.ingest(&packet, &packet.metadata);
            }
            snapshots.push(b.snapshot(idx as u16 + 1, packet.us));
        }
        let f = solver.step(packet.us, &snapshots, Anchors::default());
        if i == 50 {
            assert_eq!(f.status, "tracking");
            assert!(f.input_issues.is_empty());
        }
        if i == 65 {
            assert_eq!(f.status, "partial");
            assert!(!f.inputs.contains_key("chest"));
            assert!(!f.input_age_us.contains_key("chest"));
            assert_eq!(f.input_issues["chest"], "stale");
        }
    }
    packet.kind = 3;
    packet.rotations.clear();
    packet.us += 10000;
    boards[0].ingest(&packet, &packet.metadata);
    snapshots[0] = boards[0].snapshot(1, packet.us);
    let f = solver.step(packet.us, &snapshots, Anchors::default());
    assert_eq!(f.status, "waiting");
    assert!(f.joints.is_empty());
    assert!(f.segments.is_empty());
}
pub fn replay(args: Solve) -> Result<()> {
    let (mut packets, first, last) = crate::recording::validated(&args.input)?;
    let sim = packets.sim;
    let roles = if sim {
        synthetic_roles(6)
    } else if args.config.roles.is_some() {
        Roles::new()
    } else {
        crate::registry::Store::open(args.state)?.1.roles
    };
    let solver = Solver::build(&args.config, &roles, sim)?;
    export(
        solver,
        || packets.next_packet(),
        first,
        last,
        &args.output,
        sim,
    )
}

fn export(
    solver: Solver,
    read: impl FnMut() -> Result<Option<Packet>>,
    first: u64,
    last: u64,
    path: &Path,
    synthetic: bool,
) -> Result<()> {
    let html = path
        .extension()
        .is_some_and(|e| e.eq_ignore_ascii_case("html"));
    ensure!(last - first <= 3_600_000_000, "maximum replay is one hour");
    ensure!(
        !html || last - first <= 180_000_000,
        "HTML limited to 180 seconds; use .jsonl for longer runs"
    );
    if let Some(dir) = path.parent() {
        std::fs::create_dir_all(dir)?;
    }
    let mut w = BufWriter::new(File::create_new(path).context("choose a new output filename")?);
    if html {
        viewer::begin(&mut w, synthetic)?;
    }
    let mut written = 0;
    let mut solved = 0;
    let mut next = first;
    replay_frames(solver, read, first, last, |f| {
        if f.us < next {
            return Ok(());
        }
        if html && written > 0 {
            write!(w, ",")?;
        }
        serde_json::to_writer(&mut w, f)?;
        writeln!(w)?;
        solved += usize::from(!f.joints.is_empty());
        written += 1;
        next = first.saturating_add(written * 1_000_000 / 60);
        Ok(())
    })?;
    if html {
        viewer::end(&mut w)?;
    }
    w.flush()?;
    eprintln!("{solved}/{written} frames solved: {}", path.display());
    ensure!(
        solved > 0,
        "no calibrated pose; check assignments and hold still for half a second"
    );
    Ok(())
}

/// Keep one lookahead packet so simultaneous arrivals always precede the solve.
pub(crate) fn replay_frames(
    mut solver: Solver,
    mut read: impl FnMut() -> Result<Option<Packet>>,
    first: u64,
    last: u64,
    mut emit: impl FnMut(&Frame) -> Result<()>,
) -> Result<()> {
    let mut boards = BTreeMap::<u16, Board>::new();
    let mut snapshots = Vec::new();
    let mut pending = read()?;
    let end = last.saturating_add(TICK * 2);
    for us in (first..=end).step_by(TICK as usize) {
        while let Some(packet) = pending.as_ref().filter(|p| p.us <= us) {
            boards
                .entry(packet.board)
                .or_default()
                .ingest(packet, &packet.metadata);
            pending = read()?;
        }
        for (index, (&id, b)) in boards.iter_mut().enumerate() {
            b.snapshot_at(id, us, &mut snapshots, index);
        }
        emit(&solver.step(us, &snapshots, Anchors::default()))?;
    }
    ensure!(pending.is_none(), "unconsumed packet beyond replay clock");
    Ok(())
}

pub fn demo(path: &Path) -> Result<()> {
    let solver = Solver::build(&Config::default(), &synthetic_roles(12), true)?;
    let mut packets = Vec::new();
    for i in 0..1200 {
        let t = i as f64 / 100.;
        let cycle = (t - 1.).max(0.) * std::f64::consts::PI;
        let march = if t < 7. { cycle.sin() } else { 0. };
        let squat = if t >= 7. {
            0.5 - 0.5 * ((t - 7.) * std::f64::consts::TAU / 5.).cos()
        } else {
            0.
        };
        let yaw = Q::from_rotation_y(0.40 * (cycle / 2.).sin());
        let pitch = [
            0.,
            -0.32 * squat,
            0.82 * squat + 0.86 * march.max(0.),
            0.82 * squat + 0.86 * (-march).max(0.),
            -0.82 * squat - 0.4 * march.max(0.),
            -0.82 * squat - 0.4 * (-march).max(0.),
            0.,
            0.,
            1.3 * squat - 0.55 * march,
            1.3 * squat + 0.55 * march,
            1.45 * squat - 0.55 * march + 0.35 * march.abs(),
            1.45 * squat + 0.55 * march + 0.35 * march.abs(),
        ];
        for (j, a) in pitch.into_iter().enumerate() {
            let q = yaw * Q::from_rotation_x(a);
            packets.push(Packet {
                metadata: Default::default(),
                board: j as u16 + 1,
                seq: i + 1,
                us: i * 10_000,
                kind: 17,
                rotations: vec![(0, q.to_array())],
                rssi: None,
            });
        }
    }
    let last = packets.last().unwrap().us;
    let mut packets = packets.into_iter();
    export(solver, || Ok(packets.next()), 0, last, path, true)
}
