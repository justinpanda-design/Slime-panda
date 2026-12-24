//! Offline SVN3: a single ordered stream with configuration and timed anchors.
//! Only simulated sessions are supported. No device discovery or registry access.
use super::*;
use crate::{Packet, body::Dimensions, recording, viewer};
use anyhow::Context;
use serde::Deserialize;
use std::{
    collections::BTreeMap,
    fs::File,
    io::{BufRead, BufWriter, Read, Seek},
    path::Path,
};

mod fixture;
mod snapshots;
pub(crate) use snapshots::desktop;
#[cfg(test)]
mod equivalence;
#[cfg(test)]
mod faults;
#[cfg(test)]
mod mocap;
#[cfg(test)]
mod tests;

const HEADER: &str = "SVN3 synthetic";
const ALGORITHM: &str = "panda-0.3.5-neutral-v1";
const MAX_US: u64 = 3_600_000_000;

#[derive(Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
struct Settings {
    algorithm: String,
    tick_us: u64,
    device_axes: bool,
    roles: Vec<(u16, u8, String)>,
    dimensions: Dimensions,
}
impl Settings {
    fn solver(&self) -> Result<Solver> {
        ensure!(
            self.algorithm == ALGORITHM && self.tick_us == TICK,
            "unsupported solver or clock"
        );
        ensure!((1..=13).contains(&self.roles.len()), "invalid role count");
        let mut map = BTreeMap::new();
        for (board, sensor, role) in &self.roles {
            ensure!((1..=64).contains(board), "invalid role board");
            ensure!(
                map.insert(format!("{board}:{sensor}"), role.clone())
                    .is_none(),
                "duplicate sensor assignment"
            );
        }
        Solver::configured(&map, self.dimensions, !self.device_axes)
    }
}

#[derive(Clone, Copy, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
enum DeviceSlot {
    Head,
    Left,
    Right,
}

#[derive(Serialize, Deserialize)]
#[serde(tag = "event", rename_all = "snake_case", deny_unknown_fields)]
enum Record {
    Packet {
        packet: Packet,
    },
    Anchor {
        us: u64,
        observed_us: u64,
        device: DeviceSlot,
        position: [f64; 3],
        xyzw: [f64; 4],
    },
    Lost {
        us: u64,
        device: DeviceSlot,
    },
    Reset {
        us: u64,
    },
    // Explicit silence advances freshness deadlines after the last packet.
    Clock {
        us: u64,
    },
}
impl Record {
    fn us(&self) -> u64 {
        match self {
            Self::Packet { packet } => packet.us,
            Self::Anchor { us, .. }
            | Self::Lost { us, .. }
            | Self::Reset { us }
            | Self::Clock { us } => *us,
        }
    }
}

struct Stream<R> {
    input: R,
    line: String,
    last: u64,
    count: usize,
    drops: Option<u64>,
}
impl<R: BufRead> Stream<R> {
    fn line(&mut self) -> Result<&str> {
        self.line.clear();
        let n = self
            .input
            .by_ref()
            .take(1 << 20)
            .read_line(&mut self.line)?;
        ensure!(
            n < 1 << 20 && self.line.ends_with('\n'),
            "oversized or incomplete SVN3 line"
        );
        Ok(self.line.trim_end())
    }
    fn new(input: R) -> Result<(Self, Solver)> {
        let mut stream = Self {
            input,
            line: String::new(),
            last: 0,
            count: 0,
            drops: None,
        };
        ensure!(stream.line()? == HEADER, "expected SVN3 synthetic");
        let settings: Settings =
            serde_json::from_str(stream.line()?).context("invalid settings")?;
        Ok((stream, settings.solver()?))
    }
    fn next(&mut self) -> Result<Option<Record>> {
        if self.drops.is_some() {
            return Ok(None);
        }
        let n = self.count + 3;
        let line = self.line()?;
        if let Some(tail) = line.strip_prefix("END ") {
            let dropped = tail.parse::<u64>().context("invalid SVN3 drop count")?;
            ensure!(
                self.count > 0 && self.input.fill_buf()?.is_empty(),
                "empty capture or trailing data"
            );
            self.drops = Some(dropped);
            return Ok(None);
        }
        let record: Record = serde_json::from_str(line)
            .with_context(|| format!("invalid SVN3 record on line {n}"))?;
        ensure!(self.count < 4_000_000, "too many events");
        ensure!(
            (self.last..=MAX_US).contains(&record.us()),
            "invalid time on line {n}"
        );
        self.last = record.us();
        self.count += 1;
        Ok(Some(record))
    }
}

#[derive(Default, Serialize, Debug, PartialEq)]
pub(crate) struct Summary {
    events: usize,
    packets: u64,
    rejected_packets: u64,
    recorder_drops: u64,
    reset_events: u64,
    anchor_updates: u64,
    anchor_losses: u64,
    ticks: u64,
    anchored_ticks: u64,
    hand_ik_ticks: [u64; 2],
    partial_ticks: u64,
    calibrated_at_us: Option<u64>,
    calibration_completions: u64,
    last_calibrated_at_us: Option<u64>,
    registrations: [u64; 3],
    positions: [u64; 3],
    invalidations: [u64; 3],
    busy_retries: [u64; 3],
    disconnects: [u64; 3],
}

#[derive(Default)]
struct Player {
    session: Session,
    boards: BTreeMap<u16, Board>,
    snapshots: Vec<Snapshot>,
    // Each source must advance monotonically and respect reset/loss barriers.
    since: [u64; 3],
    bytes: Vec<u8>,
    summary: Summary,
    valid: [bool; 3],
    calibrated: bool,
}
impl Player {
    fn start(&mut self) -> Result<()> {
        send(
            &mut self.bytes,
            Event::Version(Version { protocol: VERSION }),
        )?;
        for (id, (role, serial)) in INPUTS.into_iter().enumerate() {
            send(
                &mut self.bytes,
                Event::Added(Device {
                    id: id as i32,
                    role,
                    serial: serial.into(),
                    ..Default::default()
                }),
            )?;
        }
        self.session.input(0, &self.bytes)?;
        self.bytes.clear();
        Ok(())
    }
    fn apply(&mut self, record: Record) -> Result<bool> {
        match record {
            Record::Packet { mut packet } => {
                ensure!((1..=64).contains(&packet.board), "invalid board");
                ensure!(
                    packet
                        .metadata
                        .battery_percent
                        .is_none_or(|b| (0.0..=100.).contains(&b)),
                    "invalid battery"
                );
                for (_, q) in &mut packet.rotations {
                    *q = crate::protocol::unit(*q)?;
                }
                self.summary.packets += 1;
                let accepted = self
                    .boards
                    .entry(packet.board)
                    .or_default()
                    .ingest(&packet, &packet.metadata);
                self.summary.rejected_packets += u64::from(!accepted);
            }
            Record::Reset { us } => {
                self.calibrated = false;
                self.summary.reset_events += 1;
                self.since.fill(us);
                for board in self.boards.values_mut() {
                    board.clear_observations();
                }
                for input in &mut self.session.inputs {
                    input.latest = None;
                }
                self.session.current_solve = None;
                self.session.started = false;
                self.session.alignment = None;
            }
            Record::Lost { us, device } => {
                self.summary.anchor_losses += 1;
                self.since[device as usize] = us;
                send(
                    &mut self.bytes,
                    Event::Status(Status {
                        id: device as i32,
                        state: BUSY,
                    }),
                )?;
                self.session.input(us, &self.bytes)?;
                self.bytes.clear();
            }
            Record::Anchor {
                us,
                observed_us,
                device,
                position: point,
                xyzw,
            } => {
                let id = device as i32;
                let since = &mut self.since[device as usize];
                ensure!(
                    (*since..=us).contains(&observed_us),
                    "anchor observation out of order or in future"
                );
                *since = observed_us;
                let pose = Pose::new(V::from_array(point), Q::from_array(xyzw))?;
                ensure!(
                    pose.position.abs().max_element() <= MAX_COORD_M,
                    "anchor outside supported range"
                );
                send(&mut self.bytes, Event::Status(Status { id, state: OK }))?;
                send(
                    &mut self.bytes,
                    Event::Position(position(id, pose, Some(FULL))),
                )?;
                // Never rewind the transport clock. A delayed observation
                // carries its original timestamp into the freshness check.
                let batch = self.session.input(us, &self.bytes)?;
                self.session.inputs[id as usize]
                    .latest
                    .as_mut()
                    .context("invalid decoded anchor")?
                    .0 = observed_us;
                self.bytes.clear();
                self.summary.anchor_updates += 1;
                return Ok(batch);
            }
            Record::Clock { .. } => {}
        }
        Ok(false)
    }

    fn inspect(&mut self, expected: [Option<Pose>; 3]) -> Result<()> {
        let mut bytes = self.bytes.as_slice();
        while let Some(msg) = receive(&mut bytes)? {
            let event = msg.event.context("missing mock output")?;
            let id = match &event {
                Event::Added(d) => d.id,
                Event::Position(p) => p.id,
                Event::Status(s) => s.id,
                _ => anyhow::bail!("unexpected mock output"),
            };
            ensure!((1..=3).contains(&id), "invalid tracker index");
            let i = (id - 1) as usize;
            let s = &mut self.summary;
            match event {
                Event::Added(d) => {
                    ensure!(
                        s.registrations[i] == 0 && d.role == id && expected[i].is_some(),
                        "duplicate or premature registration"
                    );
                    s.registrations[i] += 1;
                }
                Event::Position(p) => {
                    let target = expected[i].context("unexpected tracker pose")?;
                    let output = decode_pose(&p).context("invalid mock pose")?;
                    ensure!(
                        s.registrations[i] == 1
                            && output.position.distance(target.position) < 0.0001
                            && output.rotation.angle_between(target.rotation)
                                < 0.01_f64.to_radians(),
                        "mock wire mismatch"
                    );
                    s.positions[i] += 1;
                    self.valid[i] = true;
                }
                Event::Status(status) if status.state == BUSY => {
                    ensure!(s.registrations[i] == 1, "BUSY before registration");
                    if self.valid[i] {
                        s.invalidations[i] += 1;
                    } else {
                        s.busy_retries[i] += 1;
                    }
                    self.valid[i] = false;
                }
                Event::Status(status) if status.state == 0 => {
                    s.disconnects[i] += 1;
                    self.valid[i] = false;
                }
                _ => anyhow::bail!("unexpected status"),
            }
        }
        ensure!(
            self.valid
                .iter()
                .zip(expected)
                .all(|(visible, pose)| !*visible || pose.is_some()),
            "mock retained an invalid pose"
        );
        self.bytes.clear();
        Ok(())
    }
}

fn run(input: impl BufRead, emit: impl FnMut(&Frame) -> Result<()>) -> Result<Summary> {
    Ok(replay(input, emit, |_, _, _| {})?.0)
}

// `observe` sees each solved tick before the next one; the finished player
// exposes board counters. Neither hook can change what the session does.
fn replay(
    input: impl BufRead,
    mut emit: impl FnMut(&Frame) -> Result<()>,
    mut observe: impl FnMut(u64, &Player, &Solved),
) -> Result<(Summary, Player)> {
    let (mut stream, mut solver) = Stream::new(input)?;
    let mut player = Player::default();
    player.start()?;
    let mut pending = stream.next()?;
    for us in (0..=MAX_US).step_by(TICK as usize) {
        let mut batch = false;
        while pending.as_ref().is_some_and(|e| e.us() <= us) {
            let event = pending.take().unwrap();
            if matches!(event, Record::Reset { .. }) {
                solver.reset();
                batch = false;
            }
            batch |= player.apply(event)?;
            pending = stream.next()?;
        }
        for (i, (&id, board)) in player.boards.iter_mut().enumerate() {
            board.snapshot_at(id, us, &mut player.snapshots, i);
        }
        let solved = player.session.step(us, &player.snapshots, &mut solver)?;
        let frame = &solved.frame;
        let s = &mut player.summary;
        s.ticks += 1;
        s.anchored_ticks += u64::from(frame.anchored);
        s.partial_ticks += u64::from(frame.status == "partial");
        if matches!(frame.status, "waiting" | "moving" | "calibrating") {
            player.calibrated = false;
        }
        if frame.status == "tracking" && !player.calibrated {
            s.calibrated_at_us.get_or_insert(us);
            s.calibration_completions += 1;
            s.last_calibrated_at_us = Some(us);
            player.calibrated = true;
        }
        for (count, active) in s.hand_ik_ticks.iter_mut().zip(frame.hand_ik) {
            *count += u64::from(active);
        }
        let expected = std::array::from_fn(|i| player.session.candidate(us, &solved, i));
        player
            .session
            .publish(us, &solved, batch, &mut player.bytes)?;
        player.inspect(expected)?;
        observe(us, &player, &solved);
        emit(frame)?;
        if pending.is_none() {
            break;
        }
    }
    player.session.close(&mut player.bytes)?;
    player.inspect([None; 3])?;
    let mut report = std::mem::take(&mut player.summary);
    ensure!(report.packets > 0, "session has no packets");
    ensure!(
        report.registrations == report.disconnects,
        "mock shutdown incomplete"
    );
    report.events = stream.count;
    report.recorder_drops = stream.drops.context("missing SVN3 terminator")?;
    Ok((report, player))
}

fn create(path: &Path) -> Result<BufWriter<File>> {
    if let Some(parent) = path.parent() {
        std::fs::create_dir_all(parent)?;
    }
    Ok(BufWriter::new(
        File::create_new(path).context("choose a new output filename")?,
    ))
}

pub(crate) fn demo(path: &Path, feet: bool) -> Result<()> {
    fixture::write(create(path)?, feet)
}

pub(crate) fn check(path: &Path, output: Option<&Path>) -> Result<Summary> {
    let mut input = recording::source(path)?;
    let result = run(&mut input, |_| Ok(()))?;
    if let Some(path) = output {
        let html = path
            .extension()
            .is_some_and(|x| x.eq_ignore_ascii_case("html"));
        ensure!(
            html || path
                .extension()
                .is_some_and(|x| x.eq_ignore_ascii_case("jsonl")),
            "choose .html or .jsonl"
        );
        ensure!(
            !html || result.ticks <= 90_001,
            "HTML limited to 180 seconds"
        );
        input.rewind()?;
        let mut writer = create(path)?;
        if html {
            viewer::begin(&mut writer, true)?;
        }
        let mut written = 0;
        let repeated = run(input, |frame| {
            if frame.us >= written * 1_000_000 / 60 {
                if html && written > 0 {
                    write!(writer, ",")?;
                }
                serde_json::to_writer(&mut writer, frame)?;
                writeln!(writer)?;
                written += 1;
            }
            Ok(())
        })?;
        ensure!(result == repeated, "replay summary changed");
        if html {
            viewer::end(&mut writer)?;
        }
        writer.flush()?;
    }
    Ok(result)
}
