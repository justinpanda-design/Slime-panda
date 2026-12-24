//! Offline driver session. No SteamVR endpoint, persistent device creation or runtime calls.
use crate::{
    body::{Anchors, Frame},
    skeleton::{Config, Solver, synthetic_roles},
    space::{Alignment, Pose},
    tracking::{Board, Snapshot, TICK},
};
use anyhow::{Result, ensure};
use glam::{DQuat as Q, DVec3 as V};
use panda_bridge::{Device, Event, Position, Status, VERSION, Version, receive, send};
use serde::Serialize;
use std::io::Write;
use std::sync::atomic::{AtomicU64, Ordering};
#[cfg(test)]
mod lifecycle;
mod pipes;
mod safety;
pub(crate) mod soak;
pub(crate) mod stance;
pub(crate) mod timeline;
mod transport;
use transport::Writer;

const OK: i32 = 1;
const BUSY: i32 = 2;
const FULL: i32 = 3;
const EXPIRY: u64 = 100_000;
const MAX_COORD_M: f64 = 100.;
const INPUTS: [(i32, &str); 3] = [(19, "mock-head"), (11, "mock-left"), (12, "mock-right")];
const OUTPUTS: [(&str, &str); 3] = [
    ("hip", "pelvis"),
    ("left_foot", "left_ankle"),
    ("right_foot", "right_ankle"),
];

fn position(id: i32, pose: Pose, source: Option<i32>) -> Position {
    let [x, y, z] = pose.position.as_vec3().to_array();
    let [qx, qy, qz, qw] = pose.rotation.as_quat().to_array();
    Position {
        id,
        x: Some(x),
        y: Some(y),
        z: Some(z),
        qx,
        qy,
        qz,
        qw,
        source,
    }
}

fn decode_pose(p: &Position) -> Option<Pose> {
    let v = V::new(p.x? as f64, p.y? as f64, p.z? as f64);
    if v.abs().max_element() > MAX_COORD_M {
        return None;
    }
    Pose::new(v, Q::from_array([p.qx, p.qy, p.qz, p.qw].map(f64::from))).ok()
}

#[derive(Default)]
struct Input {
    id: Option<i32>,
    ok: bool,
    latest: Option<(u64, Pose)>,
}
impl Input {
    fn fresh(&self, now: u64) -> Option<Pose> {
        let (at, pose) = self.latest?;
        (self.ok && now.checked_sub(at)? < EXPIRY).then_some(pose)
    }
}

struct Solved {
    id: u64,
    frame: Frame,
    // The observation used by this solve, independent of later driver input.
    head_at: Option<u64>,
}

#[derive(Default)]
struct Session {
    decoder: panda_bridge::Decoder,
    partial_since: Option<u64>,
    negotiated: bool,
    first_tick: Option<u64>,
    inputs: [Input; 3],
    writer: Writer,
    alignment: Option<Alignment>,
    started: bool,
    current_solve: Option<u64>,
}
impl Session {
    fn check_deadlines(&mut self, us: u64) -> Result<()> {
        self.check_partial(us)?;
        let start = *self.first_tick.get_or_insert(us);
        if !self.negotiated && us.saturating_sub(start) >= 1_000_000 {
            *self = Self::default();
            anyhow::bail!("driver version announcement timed out");
        }
        Ok(())
    }

    fn check_partial(&mut self, us: u64) -> Result<()> {
        if self
            .partial_since
            .is_some_and(|at| us.saturating_sub(at) >= EXPIRY)
        {
            *self = Self::default();
            anyhow::bail!("incomplete driver frame timed out");
        }
        Ok(())
    }

    // Call only on a completed read. A zero-length read is EOF. WouldBlock
    // simply advances the solver tick without feeding a chunk.
    fn input(&mut self, us: u64, mut chunk: &[u8]) -> Result<bool> {
        self.check_deadlines(us)?;
        let result = (|| {
            ensure!(!chunk.is_empty(), "driver disconnected");
            ensure!(chunk.len() <= 4096, "driver input exceeds read budget");
            let mut positions = false;
            while !chunk.is_empty() {
                let at = *self.partial_since.get_or_insert(us);
                let Some(msg) = self.decoder.consume(&mut chunk)? else {
                    break;
                };
                self.partial_since = None;
                if let Some(event) = msg.event {
                    // Timestamp the first byte: a delayed tail must never
                    // refresh an old sample or trigger catch-up publication.
                    positions |=
                        matches!(&event,Event::Position(p) if self.inputs[0].id==Some(p.id));
                    self.ingest(at, event)?;
                }
            }
            Ok(positions)
        })();
        if result.is_err() {
            *self = Self::default();
        }
        result
    }

    // A protocol error terminates this session. A reconnect always starts empty.
    fn ingest(&mut self, us: u64, event: Event) -> Result<()> {
        match event {
            Event::Version(v) => {
                self.negotiated = v.protocol == VERSION;
                ensure!(
                    self.negotiated,
                    "incompatible driver protocol {}",
                    v.protocol
                );
            }
            Event::Added(d) => {
                ensure!((0..64).contains(&d.id), "invalid device index");
                let selected = INPUTS
                    .iter()
                    .position(|&(role, serial)| d.role == role && d.serial == serial);
                for (index, input) in self.inputs.iter_mut().enumerate() {
                    if input.id == Some(d.id) && selected != Some(index) {
                        *input = Input::default();
                        if index == 0 {
                            self.current_solve = None;
                            self.alignment = None;
                            self.started = false;
                        }
                    }
                }
                if let Some(index) = selected {
                    ensure!((index == 0) == (d.id == 0), "HMD must be device zero");
                    let input = &mut self.inputs[index];
                    ensure!(
                        input.id.is_none_or(|id| id == d.id),
                        "ambiguous selected serial"
                    );
                    input.id = Some(d.id);
                }
            }
            Event::Status(s) => {
                if s.id == 0 && s.state != OK {
                    self.current_solve = None;
                }
                if let Some(input) = self.inputs.iter_mut().find(|i| i.id == Some(s.id)) {
                    input.ok = s.state == OK;
                    if !input.ok {
                        input.latest = None;
                    }
                }
            }
            Event::Position(p) => {
                if p.id == 0 {
                    self.current_solve = None;
                }
                if let Some(input) = self.inputs.iter_mut().find(|i| i.id == Some(p.id)) {
                    input.latest = if input.ok && p.source == Some(FULL) {
                        decode_pose(&p).map(|pose| (us, pose))
                    } else {
                        None
                    };
                }
            }
        }
        Ok(())
    }

    fn step(&mut self, us: u64, boards: &[Snapshot], solver: &mut Solver) -> Result<Solved> {
        self.check_deadlines(us)?;
        let head = self.inputs[0].fresh(us).filter(|_| self.negotiated);
        let mut anchors = Anchors::default();
        if self.alignment.is_none() {
            // A validated pose can still lack a horizontal heading.
            self.alignment = head.and_then(|pose| Alignment::from_head(pose).ok());
            if self.alignment.is_none() {
                self.started = false;
            }
        }
        if let (Some(head), Some(alignment)) = (head, &self.alignment) {
            let point = |p| alignment.anchor(p, V::ZERO).to_array();
            anchors.head = Some(point(head));
            anchors.left_hand = self.inputs[1].fresh(us).map(point);
            anchors.right_hand = self.inputs[2].fresh(us).map(point);
            anchors.reset = !self.started;
            self.started = true;
        }
        let frame = solver.step(us, boards, anchors);
        // Recompute heading through neutral calibration, then freeze it even
        // during temporary tracking loss. Board epoch changes restart calibration.
        if matches!(frame.status, "waiting" | "moving" | "calibrating") {
            self.alignment = None;
        }
        // Timestamps can coincide across reads and solves. Only the latest
        // solve in this session may supply motion, including on write retry.
        static NEXT_SOLVE: AtomicU64 = AtomicU64::new(1);
        let id = NEXT_SOLVE.fetch_add(1, Ordering::Relaxed);
        self.current_solve = Some(id);
        Ok(Solved {
            id,
            frame,
            head_at: self.inputs[0].latest.map(|(at, _)| at),
        })
    }

    // An ankle position requires the leg chain. Publishing a foot tracker
    // additionally requires a measured foot orientation.
    fn joint(&self, now: u64, solved: &Solved, index: usize) -> Option<V> {
        let frame = &solved.frame;
        if !self.negotiated
            || self.current_solve != Some(solved.id)
            || !frame.anchored
            || now.checked_sub(frame.us)? >= EXPIRY
            || now.checked_sub(solved.head_at?)? >= EXPIRY
        {
            return None;
        }
        self.inputs[0].fresh(now)?;
        let usable = |key: &str| solved.usable(now, key);
        if !usable("hip") || !usable("chest") {
            return None;
        }
        if index != 0 {
            let chain = if index == 1 {
                ["left_thigh", "left_shin"]
            } else {
                ["right_thigh", "right_shin"]
            };
            if !chain.into_iter().all(usable) {
                return None;
            }
        }
        let point = V::from_array(*frame.joints.get(OUTPUTS[index].1)?);
        point.is_finite().then_some(point)
    }

    fn candidate(&self, now: u64, solved: &Solved, index: usize) -> Option<Pose> {
        let point = self.joint(now, solved, index)?;
        let role = OUTPUTS[index].0;
        if index != 0 && !solved.usable(now, role) {
            return None;
        }
        let segment = Pose::new(
            point,
            Q::from_array(solved.frame.segments.get(role)?.world_xyzw),
        )
        .ok()?;
        let pose = self
            .alignment
            .as_ref()?
            .tracker(segment, V::ZERO, Q::IDENTITY);
        (pose.position.is_finite() && pose.position.abs().max_element() <= MAX_COORD_M)
            .then_some(pose)
    }

    // Pull only the current frame. No queue of old poses to drain after a stall.
    fn publish(
        &mut self,
        now: u64,
        frame: &Solved,
        new_batch: bool,
        out: &mut impl Write,
    ) -> Result<()> {
        self.check_partial(now)?;
        let current = std::array::from_fn(|i| self.candidate(now, frame, i));
        if let Err(e) = self.writer.pump(now, current, new_batch, out) {
            *self = Self::default();
            return Err(e.into());
        }
        Ok(())
    }

    fn close(&mut self, out: &mut impl Write) -> Result<()> {
        std::mem::take(self).writer.disconnect(out)?;
        Ok(())
    }
}

impl Solved {
    fn usable(&self, now: u64, key: &str) -> bool {
        self.frame.inputs.get(key).is_some_and(|&c| c > 0.)
            && self
                .frame
                .input_age_us
                .get(key)
                .is_some_and(|age| age.saturating_add(now.saturating_sub(self.frame.us)) < EXPIRY)
    }
}

#[derive(Default, Serialize, PartialEq)]
pub struct Report {
    pipes: bool,
    input_bytes: u64,
    output_bytes: u64,
    stress: bool,
    blocked_ticks: u32,
    coalesced_poses: u32,
    abrupt_disconnects: u32,
    ignored_before_activation: u32,
    origin_exposure_ms: u64,
    protocol: i32,
    sessions: u32,
    registrations: u32,
    positions: u32,
    invalidations: u32,
    busy_retries: u32,
    disconnects: u32,
    max_position_error_m: f64,
    max_orientation_error_deg: f64,
    /// Mock fault matrix; only present with --stress. Baseline fields above are unchanged.
    #[serde(skip_serializing_if = "Option::is_none")]
    safety: Option<safety::Matrix>,
}

// Independent peer expectations: two neutral sessions with opposite facing
// directions. An intentional head turn must not rotate the waist or feet.
#[derive(Default)]
struct Peer {
    added: [bool; 3],
    valid: [bool; 3],
    unactivated_foot: bool,
    expected_shift: f64,
}
impl Peer {
    fn inspect(&mut self, mut data: &[u8], heading: Q, report: &mut Report) -> Result<()> {
        let index = |id: i32| -> Result<usize> {
            ensure!((1..=3).contains(&id), "unexpected output ID");
            Ok(id as usize - 1)
        };
        while let Some(msg) = receive(&mut data)? {
            match msg.event {
                Some(Event::Added(d)) => {
                    let i = index(d.id)?;
                    ensure!(
                        !self.added[i]
                            && d.role == d.id
                            && d.serial
                                == [
                                    "SlimePanda-hip",
                                    "SlimePanda-left_foot",
                                    "SlimePanda-right_foot"
                                ][i],
                        "duplicate or inconsistent registration"
                    );
                    self.added[i] = true;
                    report.registrations += 1;
                }
                Some(Event::Position(p)) => {
                    let i = index(p.id)?;
                    ensure!(self.added[i], "position before registration");
                    let pose =
                        decode_pose(&p).ok_or_else(|| anyhow::anyhow!("invalid position"))?;
                    // Head 1.69 m, neck + spine 0.73 m, leg 0.88 m, hips 0.26 m.
                    let offset = [
                        V::new(0., 0.96, 0.),
                        V::new(-0.13, 0.08, 0.),
                        V::new(0.13, 0.08, 0.),
                    ][i];
                    let expected = V::new(1. + self.expected_shift, 0., -2.) + heading * offset;
                    report.max_position_error_m = report
                        .max_position_error_m
                        .max(expected.distance(pose.position));
                    report.max_orientation_error_deg = report
                        .max_orientation_error_deg
                        .max(heading.angle_between(pose.rotation).to_degrees());
                    report.positions += 1;
                    if i == 2 && self.unactivated_foot {
                        report.ignored_before_activation += 1;
                        continue;
                    }
                    self.valid[i] = true;
                }
                Some(Event::Status(s)) => {
                    let i = index(s.id)?;
                    ensure!(self.added[i], "status before registration");
                    if i == 2 && self.unactivated_foot {
                        report.ignored_before_activation += 1;
                        continue;
                    }
                    match s.state {
                        BUSY => {
                            if self.valid[i] {
                                report.invalidations += 1;
                            } else {
                                report.busy_retries += 1;
                            }
                        }
                        0 => {
                            self.added[i] = false;
                            report.disconnects += 1;
                        }
                        _ => anyhow::bail!("unexpected output status"),
                    }
                    self.valid[i] = false;
                }
                _ => anyhow::bail!("unexpected output message"),
            }
        }
        Ok(())
    }
}

fn mock_input(ms: u64, heading: Q, shift: f64, data: &mut Vec<u8>) -> Result<()> {
    if ms == 0 {
        for (id, (role, serial)) in INPUTS.into_iter().enumerate() {
            send(
                data,
                Event::Added(Device {
                    id: id as i32,
                    role,
                    serial: serial.into(),
                    ..Default::default()
                }),
            )?;
            send(
                data,
                Event::Status(Status {
                    id: id as i32,
                    state: OK,
                }),
            )?;
        }
    }
    if ms == 20 {
        send(data, Event::Version(Version { protocol: VERSION }))?;
    }
    if ms == 800 || ms == 900 {
        send(
            data,
            Event::Status(Status {
                id: 0,
                state: if ms == 800 { 4 } else { OK },
            }),
        )?;
    }
    if !ms.is_multiple_of(10) || (1000..1120).contains(&ms) {
        return Ok(());
    }
    for (id, point) in [
        V::Y * 1.69,
        V::new(-0.33, 1.28, -0.25),
        V::new(0.34, 1.31, -0.28),
    ]
    .into_iter()
    .enumerate()
    {
        if id == 1 && (600..750).contains(&ms) {
            continue;
        }
        let turn = if id == 0 && ms >= 600 {
            Q::from_rotation_y(0.8)
        } else {
            Q::IDENTITY
        };
        let pose = Pose::new(
            V::new(1. + shift, 0., -2.) + heading * point,
            heading * turn,
        )?;
        let source = if id == 0 && (800..900).contains(&ms) {
            1
        } else {
            FULL
        };
        send(
            data,
            Event::Position(position(id as i32, pose, Some(source))),
        )?;
    }
    Ok(())
}

fn mock_boards(us: u64, boards: &mut [Board], snapshots: &mut Vec<Snapshot>) {
    sample_boards(us, boards, snapshots, |_| Some(Q::IDENTITY))
}

fn sample_boards(
    us: u64,
    boards: &mut [Board],
    snapshots: &mut Vec<Snapshot>,
    rotation: impl Fn(usize) -> Option<Q>,
) {
    snapshots.clear();
    for (i, b) in boards.iter_mut().enumerate() {
        let board = i as u16 + 1;
        if us.is_multiple_of(10_000)
            && let Some(q) = rotation(i)
        {
            let packet = crate::Packet {
                us,
                board,
                seq: us / 10_000,
                kind: 17,
                rotations: vec![(0, q.to_array())],
                rssi: None,
                metadata: Default::default(),
            };
            b.ingest(&packet, &packet.metadata);
        }
        snapshots.push(b.snapshot(board, us));
    }
}

struct MockWriter<'a> {
    data: &'a mut Vec<u8>,
    blocked: bool,
}
impl Write for MockWriter<'_> {
    fn write(&mut self, bytes: &[u8]) -> std::io::Result<usize> {
        if self.blocked {
            return Err(std::io::ErrorKind::WouldBlock.into());
        }
        self.data.write(bytes)
    }
    fn flush(&mut self) -> std::io::Result<()> {
        Ok(())
    }
}

struct Engine {
    session: Session,
    solver: Solver,
    boards: [Board; 8],
    snapshots: Vec<Snapshot>,
    stress: bool,
    start: u64,
}

impl Engine {
    fn new(stress: bool) -> Result<Self> {
        Ok(Self {
            session: Session::default(),
            solver: Solver::build(&Config::default(), &synthetic_roles(8), true)?,
            boards: std::array::from_fn(|_| Board::default()),
            snapshots: Vec::with_capacity(8),
            stress,
            start: 0,
        })
    }

    fn tick(&mut self, ms: u64, input: &[u8], fragment: usize, output: &mut Vec<u8>) -> Result<()> {
        let us = self.start + ms * 1000;
        let mut batch = false;
        for chunk in input.chunks(fragment) {
            batch |= self.session.input(us, chunk)?;
        }
        if self.stress && ms == 1060 {
            ensure!(
                !batch
                    && self.session.inputs[2]
                        .latest
                        .is_some_and(|(at, _)| at == us - 70_000),
                "delayed controller tail refreshed the sample or triggered publication"
            );
        }
        mock_boards(us, &mut self.boards, &mut self.snapshots);
        let solve = self.session.step(us, &self.snapshots, &mut self.solver)?;
        let valid = ms >= 520 && !(800..900).contains(&ms) && !(1090..1120).contains(&ms);
        if valid {
            ensure!(
                solve.frame.hand_ik == [!(690..750).contains(&ms), true],
                "incorrect hand validity at {ms} ms"
            );
        }
        let blocked = self.stress && ((520..550).contains(&ms) || (580..628).contains(&ms));
        output.clear();
        self.session.publish(
            us,
            &solve,
            batch,
            &mut MockWriter {
                data: output,
                blocked,
            },
        )
    }
    fn finish(&mut self, abrupt: bool, output: &mut Vec<u8>) -> Result<(u32, u32)> {
        let stats = (
            self.session.writer.blocked_ticks,
            self.session.writer.replaced,
        );
        output.clear();
        if abrupt {
            ensure!(
                self.session.input(self.start + 1_200_000, &[]).is_err()
                    && !self.session.negotiated
                    && self.session.alignment.is_none(),
                "EOF retained session state"
            );
        } else {
            self.session.close(output)?;
        }
        Ok(stats)
    }
}

const END_MS: u64 = 1200;
fn ticks() -> impl Iterator<Item = u64> {
    (0..END_MS).step_by((TICK / 1000) as usize)
}

/// Deterministic byte-stream integration exercise; never opens a runtime endpoint.
pub fn check(stress: bool, pipes: bool) -> Result<Report> {
    let mut report = Report {
        pipes,
        protocol: VERSION,
        stress,
        ..Default::default()
    };
    let mut engine = Engine::new(stress)?;
    for yaw in [std::f64::consts::FRAC_PI_2, -std::f64::consts::FRAC_PI_2] {
        let heading = Q::from_rotation_y(yaw);
        let delayed = stress && report.sessions == 0;
        let mut peer = Peer {
            unactivated_foot: delayed,
            ..Peer::default()
        };
        let mut reply = Vec::with_capacity(1024);
        let (blocked, replaced) = if pipes {
            pipes::run(&mut engine, delayed, &mut reply, |exchange| {
                peer.exercise(stress, delayed, heading, &mut report, exchange)
            })?
        } else {
            peer.exercise(
                stress,
                delayed,
                heading,
                &mut report,
                &mut |ms, input, output| engine.tick(ms, input, 4096, output),
            )?;
            engine.finish(delayed, &mut reply)?
        };
        report.blocked_ticks += blocked;
        report.coalesced_poses += replaced;
        report.output_bytes += reply.len() as u64;
        if delayed {
            ensure!(reply.is_empty(), "unexpected output after EOF");
            report.abrupt_disconnects += 1;
        } else {
            peer.inspect(&reply, heading, &mut report)?;
            ensure!(peer.added == [false; 3], "incomplete disconnect");
        }
        engine.start += END_MS * 1000;
        report.sessions += 1;
    }
    ensure!(
        report.max_position_error_m < 0.0001 && report.max_orientation_error_deg < 0.01,
        "neutral pose mismatch"
    );
    if stress {
        report.safety = Some(safety::matrix()?);
    }
    Ok(report)
}

type Exchange<'a> = dyn FnMut(u64, &[u8], &mut Vec<u8>) -> Result<()> + 'a;

impl Peer {
    fn exercise(
        &mut self,
        stress: bool,
        delayed: bool,
        heading: Q,
        report: &mut Report,
        exchange: &mut Exchange<'_>,
    ) -> Result<()> {
        let mut data = Vec::with_capacity(1024);
        let mut reply = Vec::with_capacity(1024);
        let mut tail = None;
        for ms in ticks() {
            data.clear();
            // Tag otherwise identical poses with a changing horizontal position.
            // At 628 ms the writer must send only the 620 ms sample.
            let shift = if stress {
                (ms.saturating_sub(570).min(60) as f64) * 0.001
            } else {
                0.
            };
            mock_input(ms, heading, shift, &mut data)?;
            if stress && ms == 990 {
                tail = data.pop();
            } else if stress && ms == 1060 {
                data.push(tail.take().unwrap());
            }
            if ms.is_multiple_of(10) && !(1000..1120).contains(&ms) {
                self.expected_shift = shift;
            }
            exchange(ms, &data, &mut reply)?;
            report.input_bytes += data.len() as u64;
            report.output_bytes += reply.len() as u64;
            if delayed && ms == 810 {
                // Model the driver's valid origin on activation, after it
                // discarded both initial motion and the first BUSY message.
                self.unactivated_foot = false;
                self.valid[2] = true;
            }
            self.inspect(&reply, heading, report)?;
            let registered = ms >= if stress { 550 } else { 520 };
            let valid = registered && !(800..900).contains(&ms) && !(1090..1120).contains(&ms);
            let mut expected = [valid; 3];
            if delayed && ms < 820 {
                expected[2] = ms >= 810;
                if self.valid[2] {
                    report.origin_exposure_ms += TICK / 1000;
                }
            }
            ensure!(
                self.valid == expected,
                "incorrect output validity at {ms} ms"
            );
            ensure!(
                self.added == [registered; 3],
                "premature or missing registration at {ms} ms"
            );
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn missing_version_times_out_without_registering() {
        let mut session = Session::default();
        let mut solver = Solver::build(&Config::default(), &synthetic_roles(6), true).unwrap();
        let mut data = Vec::new();
        mock_input(0, Q::IDENTITY, 0., &mut data).unwrap();
        session.input(100, &data).unwrap();
        assert!(session.inputs[0].ok);
        session.step(100, &[], &mut solver).unwrap();
        assert!(session.step(1_000_100, &[], &mut solver).is_err());
        assert!(!session.writer.has_devices());
        assert!(
            session
                .inputs
                .iter()
                .all(|input| input.id.is_none() && input.latest.is_none())
        );
        assert!(session.first_tick.is_none());
        session.step(1_000_101, &[], &mut solver).unwrap();
    }

    #[test]
    fn six_board_setup_withholds_inferred_feet_and_expires_stalled_solve() {
        let mut session = Session::default();
        let mut solver = Solver::build(&Config::default(), &synthetic_roles(6), true).unwrap();
        let mut boards: [Board; 6] = std::array::from_fn(|_| Board::default());
        let mut bytes = Vec::new();
        let mut peer = Peer::default();
        let mut report = Report::default();
        for ms in (0..=530).step_by(10) {
            let us = ms * 1000;
            bytes.clear();
            mock_input(ms, Q::IDENTITY, 0., &mut bytes).unwrap();
            let mut stream = bytes.as_slice();
            while let Some(msg) = receive(&mut stream).unwrap() {
                session.ingest(us, msg.event.unwrap()).unwrap();
            }
            let mut snapshots = Vec::new();
            mock_boards(us, &mut boards, &mut snapshots);
            let frame = session.step(us, &snapshots, &mut solver).unwrap();
            bytes.clear();
            session.publish(us, &frame, true, &mut bytes).unwrap();
            peer.inspect(&bytes, Q::IDENTITY, &mut report).unwrap();
            if ms == 530 {
                assert_eq!(peer.valid, [true, false, false]);
                let head = position(0, Pose::new(V::Y, Q::IDENTITY).unwrap(), Some(FULL));
                // Solve with a still-valid 90 ms old HMD observation and
                // fresh IMUs. A newer HMD packet cannot renew this frame.
                let at = us + 90_000;
                for t in (us + 10_000..=at).step_by(10_000) {
                    mock_boards(t, &mut boards, &mut snapshots);
                }
                let old = session.step(at, &snapshots, &mut solver).unwrap();
                assert!(session.candidate(at, &old, 0).is_some());
                session.ingest(us + EXPIRY, Event::Position(head)).unwrap();
                assert!(session.candidate(us + EXPIRY, &old, 0).is_none());
                bytes.clear();
                session
                    .publish(us + EXPIRY, &frame, true, &mut bytes)
                    .unwrap();
                peer.inspect(&bytes, Q::IDENTITY, &mut report).unwrap();
                assert_eq!(peer.valid, [false; 3]);
            }
        }
        assert_eq!(report.registrations, 1);
        assert_eq!(report.invalidations, 1);
    }
    #[test]
    fn rejects_mismatch_and_duplicate_sources() {
        let mut session = Session::default();
        assert!(
            session
                .ingest(0, Event::Version(Version { protocol: 3 }))
                .is_err()
        );
        assert!(!session.negotiated);
        let add = |id| {
            Event::Added(Device {
                id,
                role: 11,
                serial: "mock-left".into(),
                ..Default::default()
            })
        };
        session.ingest(0, add(1)).unwrap();
        session.ingest(0, add(1)).unwrap();
        assert!(session.ingest(0, add(2)).is_err());
    }
    #[test]
    fn incomplete_or_invalid_poses_clear_cached_input() {
        let mut session = Session::default();
        session
            .ingest(
                0,
                Event::Added(Device {
                    role: 19,
                    serial: "mock-head".into(),
                    ..Default::default()
                }),
            )
            .unwrap();
        let good = position(0, Pose::new(V::Y, Q::IDENTITY).unwrap(), Some(FULL));
        session.ingest(0, Event::Position(good.clone())).unwrap();
        assert!(session.inputs[0].fresh(0).is_none());
        session
            .ingest(0, Event::Status(Status { id: 0, state: OK }))
            .unwrap();
        for bad in [
            Position {
                x: None,
                ..good.clone()
            },
            Position {
                source: Some(1),
                ..good.clone()
            },
            Position {
                qw: 0.,
                ..good.clone()
            },
            Position {
                y: Some(f32::NAN),
                ..good.clone()
            },
        ] {
            session.ingest(1, Event::Position(good.clone())).unwrap();
            assert!(session.inputs[0].fresh(1).is_some());
            session.ingest(2, Event::Position(bad)).unwrap();
            assert!(session.inputs[0].fresh(2).is_none());
        }
    }
}
