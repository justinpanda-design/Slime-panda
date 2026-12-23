//! Offline six-board protocol. All boundaries use time since capture start.
#[cfg(test)]
use crate::recording::Capture;
use crate::{Packet, tracking::Board};
use glam::DQuat as Q;
use serde::Serialize;
use std::collections::{BTreeMap, BTreeSet};

const EDGES: [u64; 6] = [
    0,
    20_000_000,
    40_000_000,
    80_000_000,
    100_000_000,
    120_000_000,
];
const NAMES: [&str; 5] = ["warmup", "initial_still", "turns", "steps", "final_still"];

#[derive(Default)]
struct Window {
    first_us: Option<u64>,
    samples: u64,
    last: Option<(u64, Q)>,
    longest: u64,
    steps: u64,
    squares: f64,
    reference: Option<Q>,
    sum: [f64; 4],
    excursion: f64,
}

impl Window {
    fn push(&mut self, us: u64, q: Q) {
        self.first_us.get_or_insert(us);
        let gap = us - self.last.map_or(0, |(t, _)| t);
        self.longest = self.longest.max(gap);
        if let Some((_, prior)) = self.last
            && (1..=50_000).contains(&gap)
        {
            self.squares += prior.angle_between(q).to_degrees().powi(2);
            self.steps += 1;
        }
        let first = *self.reference.get_or_insert(q);
        self.excursion = self.excursion.max(first.angle_between(q).to_degrees());
        let aligned = if first.dot(q) < 0. { -q } else { q };
        for (total, value) in self.sum.iter_mut().zip(aligned.to_array()) {
            *total += value;
        }
        self.last = Some((us, q));
        self.samples += 1;
    }

    fn report(&self, duration: u64) -> Phase {
        let max_silence_us = self.longest.max(duration - self.last.map_or(0, |(t, _)| t));
        Phase {
            samples: self.samples,
            max_silence_us,
            covered: max_silence_us < 100_000,
            rms_step_deg: (self.steps > 0).then(|| (self.squares / self.steps as f64).sqrt()),
            max_from_first_deg: self.reference.map(|_| self.excursion),
        }
    }
}

#[derive(Serialize)]
struct Phase {
    samples: u64,
    max_silence_us: u64,
    covered: bool,
    rms_step_deg: Option<f64>,
    max_from_first_deg: Option<f64>,
}
#[derive(Serialize)]
struct Sensor {
    phases: BTreeMap<&'static str, Phase>,
    max_scored_silence_us: u64,
    continuous: bool,
    sensor_fault: bool,
    still_holds: bool,
    return_angle_deg: Option<f64>,
}

// Preserve gaps straddling two phases, including entirely empty phases.
fn scored_silence(windows: &[Window; 5]) -> u64 {
    let mut last = EDGES[1];
    let mut longest = 0;
    for i in 1..5 {
        if let (Some(first), Some((end, _))) = (windows[i].first_us, windows[i].last) {
            longest = longest.max(EDGES[i] + first - last).max(windows[i].longest);
            last = EDGES[i] + end;
        }
    }
    longest.max(EDGES[5] - last)
}
#[derive(Default)]
struct Stream {
    board: Board,
    seen: bool,
    interrupted: bool,
    faults: BTreeSet<u8>,
    sensors: BTreeMap<u8, [Window; 5]>,
}

#[derive(Serialize)]
pub(crate) struct Baseline {
    synthetic: bool,
    recorder_drops: Option<u64>,
    boards_seen: usize,
    boards_covered: usize,
    six_board_coverage: bool,
    interrupted_boards: Vec<u16>,
    sensors: BTreeMap<String, Sensor>,
}

#[derive(Default)]
pub(crate) struct Analysis(BTreeMap<u16, Stream>);
impl Analysis {
    pub fn push(&mut self, p: &Packet) {
        if p.us >= EDGES[5] || p.kind == 10 {
            return;
        }
        let stream = self.0.entry(p.board).or_default();
        if !stream.board.ingest(p, &p.metadata) {
            return;
        }
        if p.kind == 3 && stream.seen {
            stream.interrupted = true;
        }
        stream.seen = true;
        let index = EDGES.partition_point(|&t| t <= p.us) - 1;
        // Even a brief explicit fault invalidates a comparison across it.
        // A status-only packet may be the sole evidence of a missing sensor.
        for &(id, status) in &p.metadata.sensors {
            stream.sensors.entry(id).or_default();
            if index > 0 && status != 1 {
                stream.faults.insert(id);
            }
        }
        for &(id, q) in &p.rotations {
            let windows = stream.sensors.entry(id).or_default();
            if stream.board.sensor_enabled(id) {
                windows[index].push(p.us - EDGES[index], Q::from_array(q));
            }
        }
    }
    pub fn finish(self, synthetic: bool, recorder_drops: Option<u64>) -> Baseline {
        let streams = self.0;
        let mut sensors = BTreeMap::new();
        let mut interrupted_boards = Vec::new();
        let mut boards_covered = 0;
        let boards_seen = streams.len();
        for (board, stream) in streams {
            if stream.interrupted {
                interrupted_boards.push(board);
            }
            let mut covered = false;
            for (id, windows) in stream.sensors {
                let phases: BTreeMap<_, _> = NAMES
                    .into_iter()
                    .enumerate()
                    .map(|(i, name)| (name, windows[i].report(EDGES[i + 1] - EDGES[i])))
                    .collect();
                // Discovery can take part of warmup. Require the same sensor
                // throughout every scored interval, including both still holds.
                let max_scored_silence_us = scored_silence(&windows);
                let sensor_fault = stream.faults.contains(&id);
                let continuous =
                    !stream.interrupted && !sensor_fault && max_scored_silence_us < 100_000;
                covered |= continuous;
                let still = [1, 4]
                    .into_iter()
                    .all(|i| windows[i].samples >= 2 && windows[i].excursion <= 5.);
                let return_angle_deg =
                    (continuous && still && recorder_drops == Some(0)).then(|| {
                        let mean = |i: usize| Q::from_array(windows[i].sum).normalize();
                        mean(1).angle_between(mean(4)).to_degrees()
                    });
                sensors.insert(
                    format!("{board}:{id}"),
                    Sensor {
                        phases,
                        max_scored_silence_us,
                        continuous,
                        sensor_fault,
                        still_holds: still,
                        return_angle_deg,
                    },
                );
            }
            boards_covered += usize::from(covered);
        }
        Baseline {
            synthetic,
            recorder_drops,
            boards_seen,
            boards_covered,
            six_board_coverage: boards_covered >= 6,
            sensors,
            interrupted_boards,
        }
    }
}

#[cfg(test)]
fn analyze(capture: &Capture) -> Baseline {
    let mut a = Analysis::default();
    for p in &capture.packets {
        a.push(p);
    }
    a.finish(capture.sim, capture.recorder_drops)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Packet;

    fn fixture() -> Capture {
        let mut packets = Vec::new();
        for seq in 0..2000 {
            let us = 20_000_000 + seq * 50_000;
            let q = if us >= 100_000_000 {
                Q::from_rotation_z(0.1)
            } else {
                Q::IDENTITY
            };
            for board in 1..=6 {
                packets.push(Packet {
                    us,
                    board,
                    seq,
                    kind: 17,
                    rssi: None,
                    metadata: Default::default(),
                    rotations: vec![(0, if seq % 2 == 0 { q } else { -q }.to_array())],
                });
            }
        }
        Capture {
            sim: true,
            packets,
            recorder_drops: Some(0),
        }
    }

    #[test]
    fn time_windows_and_antipodal_return() {
        let mut capture = fixture();
        let r = analyze(&capture);
        assert!(r.six_board_coverage);
        let s = &r.sensors["1:0"];
        assert_eq!(s.phases["turns"].samples, 800);
        assert_eq!(s.phases["warmup"].max_silence_us, 20_000_000);
        assert!((s.return_angle_deg.unwrap() - 0.1_f64.to_degrees()).abs() < 1e-6);
        capture.recorder_drops = Some(1);
        assert!(analyze(&capture).sensors["1:0"].return_angle_deg.is_none());
    }

    #[test]
    fn brief_status_fault_and_absent_extension_are_visible() {
        let mut capture = fixture();
        let mut status = Packet {
            us: 20_025_000,
            board: 1,
            seq: 1,
            kind: 15,
            rssi: None,
            metadata: Default::default(),
            rotations: vec![],
        };
        status.metadata.sensors = vec![(0, 2), (1, 2)];
        for p in &mut capture.packets[6..] {
            if p.board == 1 {
                p.seq += 1;
            }
        }
        capture.packets[6].metadata.sensors.push((0, 1));
        capture.packets.insert(6, status);
        let r = analyze(&capture);
        let s = &r.sensors["1:0"];
        assert_eq!(s.max_scored_silence_us, 50_000);
        assert!(s.sensor_fault && !s.continuous);
        assert_eq!(r.sensors["1:1"].max_scored_silence_us, 100_000_000);
        assert_eq!(r.boards_covered, 5);
    }

    #[test]
    fn outage_across_phase_boundary_is_not_split_in_half() {
        let mut capture = fixture();
        capture
            .packets
            .retain(|p| p.board != 1 || p.us != 40_000_000);
        let r = analyze(&capture);
        let s = &r.sensors["1:0"];
        assert!(s.phases["initial_still"].covered && s.phases["turns"].covered);
        assert_eq!(s.max_scored_silence_us, 100_000);
        assert!(!s.continuous);
        assert_eq!(r.boards_covered, 5);
        assert!(s.return_angle_deg.is_none());
    }

    #[test]
    fn rejects_gaps_restarts_and_moving_holds() {
        let mut capture = fixture();
        capture.packets[6].metadata.sensors.push((0, 2));
        capture.packets[12].metadata.sensors.push((0, 1));
        capture.packets[7].kind = 3;
        capture.packets[8].rotations[0].1 = Q::from_rotation_x(0.2).to_array();
        capture.packets[9].seq = 0;
        capture
            .packets
            .retain(|p| p.board != 5 || p.us < 119_950_000);
        let r = analyze(&capture);
        assert_eq!(r.interrupted_boards, [2]);
        assert_eq!(r.boards_covered, 2);
        for id in 1..=5 {
            assert!(r.sensors[&format!("{id}:0")].return_angle_deg.is_none());
        }
        assert!(!r.six_board_coverage);
    }
}
