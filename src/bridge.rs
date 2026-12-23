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

const OK: i32 = 1;
const BUSY: i32 = 2;
const FULL: i32 = 3;
const EXPIRY: u64 = 100_000;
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
    if v.abs().max_element() > 100. {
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

#[derive(Default)]
struct Output {
    registered: bool,
    last: Option<Q>,
}

#[derive(Default)]
struct Session {
    negotiated: bool,
    first_tick: Option<u64>,
    inputs: [Input; 3],
    outputs: [Output; 3],
    alignment: Option<Alignment>,
    started: bool,
}
impl Session {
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
                if let Some(input) = self.inputs.iter_mut().find(|i| i.id == Some(s.id)) {
                    input.ok = s.state == OK;
                    if !input.ok {
                        input.latest = None;
                    }
                }
            }
            Event::Position(p) => {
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

    fn step(&mut self, us: u64, boards: &[Snapshot], solver: &mut Solver) -> Result<Frame> {
        let start = *self.first_tick.get_or_insert(us);
        ensure!(
            self.negotiated || us.saturating_sub(start) < 1_000_000,
            "driver version announcement timed out"
        );
        let head = self.inputs[0].fresh(us).filter(|_| self.negotiated);
        let mut anchors = Anchors::default();
        if let Some(head) = head {
            if self.alignment.is_none() {
                self.alignment = Some(Alignment::from_head(head)?);
            }
            let alignment = self.alignment.as_ref().unwrap();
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
            if head.is_none() {
                self.started = false;
            }
        }
        Ok(frame)
    }

    fn candidate(&self, now: u64, frame: &Frame, index: usize) -> Option<Pose> {
        if !self.negotiated || !frame.anchored || now.checked_sub(frame.us)? >= EXPIRY {
            return None;
        }
        self.inputs[0].fresh(now)?;
        let (role, joint) = OUTPUTS[index];
        let usable = |key: &str| {
            frame.inputs.get(key).is_some_and(|&c| c > 0.)
                && frame
                    .input_age_us
                    .get(key)
                    .is_some_and(|age| age.saturating_add(now - frame.us) < EXPIRY)
        };
        if !usable("hip") || !usable("chest") || !usable(role) {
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
        let segment = Pose::new(
            V::from_array(*frame.joints.get(joint)?),
            Q::from_array(frame.segments.get(role)?.world_xyzw),
        )
        .ok()?;
        Some(
            self.alignment
                .as_ref()?
                .tracker(segment, V::ZERO, Q::IDENTITY),
        )
    }

    // Pull only the current frame. No queue of old poses to drain after a stall.
    fn publish(
        &mut self,
        now: u64,
        frame: &Frame,
        new_batch: bool,
        out: &mut Vec<u8>,
    ) -> Result<()> {
        for (index, &(role, _)) in OUTPUTS.iter().enumerate() {
            let id = index as i32 + 1;
            let candidate = self.candidate(now, frame, index);
            let output = &mut self.outputs[index];
            if let Some(mut pose) = candidate {
                if !new_batch {
                    continue;
                }
                if !output.registered {
                    send(
                        out,
                        Event::Added(Device {
                            id,
                            role: id,
                            serial: format!("SlimePanda-{role}"),
                            name: format!("Slime Panda {role}"),
                            manufacturer: "Slime Panda".into(),
                        }),
                    )?;
                    output.registered = true;
                }
                if output.last.is_some_and(|q| q.dot(pose.rotation) < 0.) {
                    pose.rotation = -pose.rotation;
                }
                send(out, Event::Position(position(id, pose, None)))?;
                output.last = Some(pose.rotation);
            } else if output.last.take().is_some() {
                send(out, Event::Status(Status { id, state: BUSY }))?;
            }
        }
        Ok(())
    }

    fn close(&mut self, out: &mut Vec<u8>) -> Result<()> {
        for (i, device) in self.outputs.iter().enumerate() {
            if device.registered {
                send(
                    out,
                    Event::Status(Status {
                        id: i as i32 + 1,
                        state: 0,
                    }),
                )?;
            }
        }
        *self = Self::default();
        Ok(())
    }
}

#[derive(Default, Serialize, PartialEq)]
pub struct Report {
    protocol: i32,
    sessions: u32,
    registrations: u32,
    positions: u32,
    invalidations: u32,
    disconnects: u32,
    max_position_error_m: f64,
    max_orientation_error_deg: f64,
}

// Independent peer expectations: two neutral sessions with opposite facing
// directions. An intentional head turn must not rotate the waist or feet.
#[derive(Default)]
struct Peer {
    added: [bool; 3],
    valid: [bool; 3],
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
                    let expected = V::new(1., 0., -2.) + heading * offset;
                    report.max_position_error_m = report
                        .max_position_error_m
                        .max(expected.distance(pose.position));
                    report.max_orientation_error_deg = report
                        .max_orientation_error_deg
                        .max(heading.angle_between(pose.rotation).to_degrees());
                    report.positions += 1;
                    self.valid[i] = true;
                }
                Some(Event::Status(s)) => {
                    let i = index(s.id)?;
                    ensure!(self.added[i], "status before registration");
                    match s.state {
                        BUSY => {
                            ensure!(self.valid[i], "duplicate invalidation");
                            report.invalidations += 1;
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

fn mock_input(ms: u64, heading: Q, data: &mut Vec<u8>) -> Result<()> {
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
        let pose = Pose::new(V::new(1., 0., -2.) + heading * point, heading * turn)?;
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
    snapshots.clear();
    for (i, b) in boards.iter_mut().enumerate() {
        let board = i as u16 + 1;
        if us.is_multiple_of(10_000) {
            let packet = crate::Packet {
                us,
                board,
                seq: us / 10_000,
                kind: 17,
                rotations: vec![(0, Q::IDENTITY.to_array())],
                rssi: None,
                metadata: Default::default(),
            };
            b.ingest(&packet, &packet.metadata);
        }
        snapshots.push(b.snapshot(board, us));
    }
}

/// Deterministic byte-stream integration exercise; never opens a runtime endpoint.
pub fn check() -> Result<Report> {
    let mut report = Report {
        protocol: VERSION,
        ..Default::default()
    };
    let mut session = Session::default();
    let mut solver = Solver::build(&Config::default(), &synthetic_roles(8), true)?;
    let mut boards: [Board; 8] = std::array::from_fn(|_| Board::default());
    let mut snapshots = Vec::with_capacity(8);
    let mut data = Vec::with_capacity(1024);
    for yaw in [std::f64::consts::FRAC_PI_2, -std::f64::consts::FRAC_PI_2] {
        let heading = Q::from_rotation_y(yaw);
        let mut peer = Peer::default();
        for ms in (0u64..1200).step_by((TICK / 1000) as usize) {
            let us = u64::from(report.sessions) * 1_200_000 + ms * 1000;
            data.clear();
            mock_input(ms, heading, &mut data)?;
            let batch = !data.is_empty();
            let mut stream = data.as_slice();
            while let Some(msg) = receive(&mut stream)? {
                if let Some(event) = msg.event {
                    session.ingest(us, event)?;
                }
            }
            mock_boards(us, &mut boards, &mut snapshots);
            let frame = session.step(us, &snapshots, &mut solver)?;
            data.clear();
            session.publish(us, &frame, batch, &mut data)?;
            peer.inspect(&data, heading, &mut report)?;
            let valid = ms >= 520 && !(800..900).contains(&ms) && !(1090..1120).contains(&ms);
            ensure!(
                peer.valid == [valid; 3],
                "incorrect output validity at {ms} ms"
            );
            ensure!(
                peer.added == [ms >= 520; 3],
                "premature or missing registration at {ms} ms"
            );
            if valid {
                ensure!(
                    frame.hand_ik == [!(690..750).contains(&ms), true],
                    "incorrect hand validity at {ms} ms"
                );
            }
        }
        data.clear();
        session.close(&mut data)?;
        peer.inspect(&data, heading, &mut report)?;
        ensure!(peer.added == [false; 3], "incomplete disconnect");
        report.sessions += 1;
    }
    ensure!(
        report.max_position_error_m < 0.0001 && report.max_orientation_error_deg < 0.01,
        "neutral pose mismatch"
    );
    Ok(report)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn missing_version_times_out_without_registering() {
        let mut session = Session::default();
        let mut solver = Solver::build(&Config::default(), &synthetic_roles(6), true).unwrap();
        session.step(100, &[], &mut solver).unwrap();
        assert!(session.step(1_000_100, &[], &mut solver).is_err());
        assert!(session.outputs.iter().all(|o| !o.registered));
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
            mock_input(ms, Q::IDENTITY, &mut bytes).unwrap();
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
                session.ingest(us + EXPIRY, Event::Position(head)).unwrap();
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
