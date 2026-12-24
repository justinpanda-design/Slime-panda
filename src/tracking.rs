//! Clock-independent tracker state shared between the UDP server and replay.
use crate::protocol::{Metadata, Packet, Quat};
use serde::Serialize;
use std::collections::BTreeMap;

pub const TICK: u64 = 2_000;
pub const TIMEOUT: u64 = 1_000_000;
pub(crate) const STALE: u64 = 100_000;
const GAP: u64 = 50_000;
/// Largest forward sequence jump accepted as loss. A larger one is accepted only
/// when the next datagram continues from it, so one corrupt or foreign datagram
/// cannot lock the board out.
const JUMP: u64 = 1 << 32;
/// For the first `PROBE` datagrams after a handshake: the jump limit, and the
/// backward distance that means a previous-epoch straggler set the mark. The first
/// datagram itself is unrestricted: a re-handshake may keep the old numbering.
const PROBE: u32 = 32;
const PROBE_JUMP: u64 = 64;
const REORDER: u64 = 16;

#[derive(Default)]
struct Sensor {
    status: Option<u8>,
    latest: Option<(u64, Quat)>,
    pending: bool,
    recovery_start: Option<u64>,
    catching_up: bool,
    interval: f64,
    jitter: f64,
}

#[derive(Default, Serialize, Clone)]
pub struct Stats {
    pub accepted: u64,
    pub holes: u64,
    pub duplicate: u64,
    pub late: u64,
    pub rotations: u64,
    pub coalesced: u64,
    pub published: u64,
    pub expired: u64,
    pub gaps: u64,
    pub reconnects: u64,
}

#[derive(Default)]
pub struct Board {
    pub stats: Stats,
    pub last_us: Option<u64>,
    high: Option<u64>,
    suspect: Option<u64>,
    /// Datagrams accepted since the last handshake, or None before any handshake.
    since_hello: Option<u32>,
    battery: Option<f32>,
    signal: Option<i8>,
    pub rtt_us: Option<u64>,
    sensors: BTreeMap<u8, Sensor>,
}

#[derive(Serialize, Debug)]
pub struct Pose {
    pub sensor: u8,
    pub status: &'static str,
    pub age_us: Option<u64>,
    pub xyzw: Option<Quat>,
    pub confidence: f64,
    pub hz: f64,
    pub jitter_us: f64,
}

#[derive(Serialize)]
pub struct Snapshot {
    pub board: u16,
    pub us: u64,
    pub online: bool,
    pub battery_pct: Option<f32>,
    pub rssi_dbm: Option<i8>,
    pub rtt_us: Option<u64>,
    pub poses: Vec<Pose>,
    pub stats: Stats,
}

impl Board {
    /// A calibration boundary discards poses, not packet sequence or sensor health.
    pub(crate) fn clear_observations(&mut self) {
        for sensor in self.sensors.values_mut() {
            self.stats.expired += u64::from(sensor.pending);
            *sensor = Sensor {
                status: sensor.status,
                ..Default::default()
            };
        }
    }
    pub(crate) fn sensor_enabled(&self, id: u8) -> bool {
        self.sensors
            .get(&id)
            .is_some_and(|s| s.status.is_none_or(|status| status == 1))
    }
    pub fn online(&self, now: u64) -> bool {
        self.last_us
            .is_some_and(|t| now.saturating_sub(t) < TIMEOUT)
    }
    /// Sequence acceptance against the high-water mark. Counts duplicates, late
    /// arrivals and holes, and returns whether to accept.
    fn sequence_ok(&mut self, seq: u64, prev: u64) -> bool {
        let probe = self.since_hello.is_some_and(|n| n < PROBE);
        if seq <= prev {
            if probe && prev - seq > REORDER {
                // A straggler from the previous epoch set the mark; this is the new epoch.
                self.suspect = None;
                return true;
            }
            if seq == prev {
                self.stats.duplicate += 1;
            } else {
                self.stats.late += 1;
            }
            return false;
        }
        let jump = seq - prev - 1;
        let limit = if probe { PROBE_JUMP } else { JUMP };
        if jump > limit {
            if !self.suspect.is_some_and(|s| seq > s && seq - s <= limit) {
                self.suspect = Some(seq);
                return false;
            }
        } else {
            self.stats.holes = self.stats.holes.saturating_add(jump);
        }
        self.suspect = None;
        true
    }
    pub fn ingest(&mut self, p: &Packet, meta: &Metadata) -> bool {
        // Recorded ping echoes use the server's counter, just as in live receive.
        if p.kind == 10 {
            return false;
        }
        if self.last_us.is_some_and(|last| p.us < last) {
            self.stats.late += 1;
            return false;
        }
        if p.kind == 3 {
            if self.last_us.is_some() {
                self.stats.reconnects += 1;
            }
            self.stats.expired += self.sensors.values().filter(|s| s.pending).count() as u64;
            self.sensors.clear();
            self.rtt_us = None;
            self.signal = None;
            self.battery = None;
            self.high = None;
            self.suspect = None;
        } else if let Some(prev) = self.high
            && !self.sequence_ok(p.seq, prev)
        {
            return false;
        }
        self.since_hello = if p.kind == 3 {
            Some(0)
        } else {
            self.since_hello.map(|n| n.saturating_add(1))
        };
        // The discovery packet uses an override, not the regular counter.
        self.high = (p.kind != 3).then_some(p.seq);
        self.last_us = Some(p.us);
        self.stats.accepted += 1;
        self.signal = p.rssi.or(self.signal);
        self.battery = meta.battery_percent.or(self.battery);
        for &(id, status) in &meta.sensors {
            let sensor = self.sensors.entry(id).or_default();
            if status != 1 {
                self.stats.expired += u64::from(sensor.pending);
                *sensor = Sensor::default();
            }
            sensor.status = Some(status);
        }
        for &(id, q) in &p.rotations {
            let s = self.sensors.entry(id).or_default();
            if s.status.is_some_and(|v| v != 1) {
                continue;
            }
            self.stats.rotations += 1;
            if let Some((last, _)) = s.latest {
                let dt = p.us.saturating_sub(last);
                if dt > GAP {
                    s.recovery_start = Some(p.us);
                    s.catching_up = true;
                    self.stats.gaps += 1;
                } else if s.catching_up {
                    // A quiet interval can pass between ticks. After publication,
                    // also allow sensors faster than the publisher to resume.
                    if dt >= TICK {
                        s.recovery_start = None;
                        s.catching_up = false;
                    } else if s.recovery_start.is_none()
                        && dt as f64 >= s.interval.clamp(1_000., TICK as f64)
                    {
                        s.catching_up = false;
                    }
                }
                // Don't learn the normal rate from a stall or a batch of queued frames.
                if !s.catching_up && (1_000..=GAP).contains(&dt) {
                    if s.interval == 0. {
                        s.interval = dt as f64;
                    }
                    let change = dt as f64 - s.interval;
                    s.interval += change / 8.;
                    s.jitter += (change.abs() - s.jitter) / 16.;
                }
            }
            if s.pending {
                self.stats.coalesced += 1;
            }
            s.latest = Some((p.us, q));
            s.pending = true;
        }
        true
    }
    pub fn snapshot(&mut self, board: u16, now: u64) -> Snapshot {
        self.fill_snapshot(board, now, Vec::new())
    }

    // The same slot may hold a different board after discovery. Only reuse
    // the allocation; regenerate the full snapshot including its identity.
    pub fn snapshot_at(&mut self, board: u16, now: u64, out: &mut Vec<Snapshot>, index: usize) {
        if let Some(slot) = out.get_mut(index) {
            *slot = self.fill_snapshot(board, now, std::mem::take(&mut slot.poses));
        } else {
            assert_eq!(index, out.len());
            out.push(self.snapshot(board, now));
        }
    }
    fn fill_snapshot(&mut self, board: u16, now: u64, mut poses: Vec<Pose>) -> Snapshot {
        let online = self.online(now);
        poses.clear();
        poses.reserve(self.sensors.len());
        for (&sensor, s) in &mut self.sensors {
            let age = s.latest.map(|(t, _)| now.saturating_sub(t));
            let elapsed = age.unwrap_or(u64::MAX);
            // Wait for a short quiet interval after a stall so a burst can collapse.
            let status = if !online {
                "offline"
            } else if s.status.is_some_and(|v| v != 1) {
                "sensor_error"
            } else if age.is_none() {
                "waiting"
            } else if elapsed >= STALE {
                "stale"
            } else if s
                .recovery_start
                .is_some_and(|t| now.saturating_sub(t) < 3 * TICK)
                && elapsed < TICK
            {
                "recovering"
            } else {
                "live"
            };
            let valid = status == "live";
            if s.pending && status != "recovering" {
                if valid {
                    self.stats.published += 1;
                } else {
                    self.stats.expired += 1;
                }
                s.pending = false;
                s.recovery_start = None;
            }
            let hz = if valid && s.interval > 0. {
                1e6 / s.interval
            } else {
                0.
            };
            // The deadline permits raw publication even during a sustained burst.
            // Suppress extrapolation until a new, separately timed sample arrives.
            let confidence = if valid && !s.catching_up {
                let grace = (s.interval * 1.5).clamp(15_000., 75_000.);
                ((STALE - elapsed) as f64 / (STALE as f64 - grace)).min(1.)
                    / (1. + s.jitter / 10_000.)
            } else {
                0.
            };
            poses.push(Pose {
                sensor,
                status,
                age_us: age,
                xyzw: s.latest.filter(|_| valid).map(|(_, q)| q),
                confidence,
                hz,
                jitter_us: s.jitter,
            });
        }
        Snapshot {
            board,
            us: now,
            online,
            battery_pct: self.battery,
            rssi_dbm: self.signal,
            rtt_us: self.rtt_us,
            poses,
            stats: self.stats.clone(),
        }
    }
}

#[derive(Default)]
pub struct Evaluation {
    boards: BTreeMap<u16, Board>,
    origin: Option<u64>,
    next: u64,
}
impl Evaluation {
    pub fn push(&mut self, p: &Packet) {
        if self.origin.is_none() {
            self.next = p.us;
        }
        let origin = *self.origin.get_or_insert(p.us);
        let next = self.next;
        // As in skeleton replay, ingest all arrivals at a tick before sampling it.
        if p.us > next {
            // No need to iterate ticks in empty stretches of the file.
            for (&id, b) in &mut self.boards {
                b.snapshot(id, next);
                if p.us > next.saturating_add(TICK) {
                    b.snapshot(id, next.saturating_add(TICK));
                }
            }
            self.next = origin.saturating_add((p.us - origin).div_ceil(TICK).saturating_mul(TICK));
        }
        self.boards
            .entry(p.board)
            .or_default()
            .ingest(p, &p.metadata);
    }
    pub fn finish(self) -> BTreeMap<u16, Stats> {
        let next = self.next;
        self.boards
            .into_iter()
            .map(|(id, mut b)| {
                b.snapshot(id, next);
                b.snapshot(id, next.saturating_add(TICK));
                (id, b.stats)
            })
            .collect()
    }
}

#[cfg(test)]
pub fn evaluate(packets: &[Packet]) -> BTreeMap<u16, Stats> {
    let mut evaluation = Evaluation::default();
    for p in packets {
        evaluation.push(p);
    }
    evaluation.finish()
}

pub fn wire_bench() -> anyhow::Result<()> {
    use std::{hint::black_box, time::Instant};
    let mut frame = [0; 31];
    frame[3] = 17;
    frame[13] = 1;
    frame[26..30].copy_from_slice(&1f32.to_be_bytes());
    let mut board = Board::default();
    let mut ns = vec![];
    let mut seq = 0u64;
    for run in 0..61 {
        let start = Instant::now();
        for _ in 0..36_000 {
            seq += 1;
            frame[4..12].copy_from_slice(&seq.to_be_bytes());
            let p = crate::protocol::decode(black_box(&frame), seq * 10000, 1)?;
            anyhow::ensure!(
                board.ingest(&p, &p.metadata) && p.rotations.len() == 1,
                "fixture rejected"
            );
        }
        if run >= 10 {
            ns.push(start.elapsed().as_nanos());
        }
        black_box(&board);
    }
    ns.sort_unstable();
    let mut check = Board::default();
    for id in [1u64, 3, 2, 3, 4] {
        frame[4..12].copy_from_slice(&id.to_be_bytes());
        let p = crate::protocol::decode(&frame, 0, 1)?;
        check.ingest(&p, &p.metadata);
    }
    println!(
        "{}",
        serde_json::json!({"frames":36000,"median_ns":ns[25],"p95_ns":ns[48],"sequence_fixture":check.stats})
    );
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    fn packet(us: u64, seq: u64) -> Packet {
        Packet {
            metadata: Default::default(),
            us,
            board: 1,
            seq,
            kind: 17,
            rotations: vec![(0, [0., 0., 0., 1.])],
            rssi: None,
        }
    }
    #[test]
    fn snapshot_reuse_retains_storage_and_replaces_identity() {
        let mut slots = Vec::new();
        let mut board = Board::default();
        board.ingest(&packet(0, 1), &Metadata::default());
        board.snapshot_at(1, 0, &mut slots, 0);
        let ptr = slots[0].poses.as_ptr();
        for tick in 1..=500 {
            board.snapshot_at(1, tick * TICK, &mut slots, 0);
            assert_eq!(ptr, slots[0].poses.as_ptr());
        }
        assert_eq!(slots[0].poses[0].status, "offline");
        Board::default().snapshot_at(2, TIMEOUT, &mut slots, 0);
        assert!(slots[0].poses.is_empty());
        assert_eq!(slots[0].board, 2);
        assert_eq!(slots[0].stats.published, 0);
    }

    fn hello(us: u64) -> Packet {
        let mut p = packet(us, 0);
        p.kind = 3;
        p.rotations.clear();
        p
    }
    #[test]
    fn corrupt_far_forward_sequence_cannot_lock_out_the_board() {
        let mut b = Board::default();
        let m = Metadata::default();
        for i in 1..=5 {
            assert!(b.ingest(&packet(i * 10_000, i), &m));
        }
        assert!(!b.ingest(&packet(60_000, 1 << 40), &m));
        assert!(b.ingest(&packet(70_000, 6), &m));
        assert!(b.ingest(&packet(80_000, 7), &m));
        assert_eq!((b.stats.accepted, b.stats.late), (7, 0));
        assert_eq!(b.stats.holes, 0);
    }
    #[test]
    fn confirmed_far_jump_resynchronizes_without_counting_holes() {
        let mut b = Board::default();
        let m = Metadata::default();
        assert!(b.ingest(&packet(0, 1), &m));
        assert!(!b.ingest(&packet(10_000, 1 << 40), &m));
        assert!(b.ingest(&packet(20_000, (1 << 40) + 1), &m));
        assert!(b.ingest(&packet(30_000, (1 << 40) + 2), &m));
        assert_eq!(b.stats.holes, 0);
    }
    #[test]
    fn old_epoch_straggler_cannot_poison_the_new_epoch() {
        let m = Metadata::default();
        // Straggler arrives first after the handshake.
        let mut b = Board::default();
        b.ingest(&packet(0, 9_000), &m);
        b.ingest(&hello(10_000), &m);
        b.ingest(&packet(10_100, 9_001), &m);
        assert!(b.ingest(&packet(10_200, 0), &m));
        assert!(b.ingest(&packet(10_300, 1), &m));
        // Straggler arrives after genuine packets.
        let mut b = Board::default();
        b.ingest(&hello(0), &m);
        assert!(b.ingest(&packet(100, 0), &m));
        assert!(!b.ingest(&packet(200, 9_001), &m));
        assert!(b.ingest(&packet(300, 1), &m));
        assert_eq!(b.stats.late, 0);
    }
    #[test]
    fn stall_and_ordering() {
        let mut b = Board::default();
        let m = Metadata::default();
        b.ingest(&packet(0, 1), &m);
        assert_eq!(b.snapshot(1, 2000).poses[0].status, "live");
        assert_eq!(b.snapshot(1, 110000).poses[0].status, "stale");
        assert!(b.ingest(&packet(200000, 3), &m));
        assert!(!b.ingest(&packet(200001, 3), &m));
        assert!(!b.ingest(&packet(200002, 2), &m));
        assert_eq!(b.snapshot(1, 200003).poses[0].status, "recovering");
        let mut newest = packet(200100, 4);
        newest.rotations[0].1 = [1., 0., 0., 0.];
        b.ingest(&newest, &m);
        assert_eq!(b.snapshot(1, 204000).poses[0].xyzw, Some([1., 0., 0., 0.]));
        assert_eq!(
            (b.stats.holes, b.stats.coalesced, b.stats.published),
            (1, 1, 2)
        );
        assert_eq!(b.snapshot(1, 1_300_000).poses[0].status, "offline");
    }
    #[test]
    fn reset_and_sensor_failure() {
        let mut b = Board::default();
        let m = Metadata::default();
        b.ingest(&packet(0, 42), &m);
        let mut p = packet(10, 0);
        p.kind = 3;
        p.rotations.clear();
        b.ingest(&p, &m);
        assert!(b.snapshot(1, 11).poses.is_empty());
        assert!(b.ingest(&packet(12, 0), &m));
        assert!(!b.ingest(&packet(13, 0), &m));
        let failed = Metadata {
            sensors: vec![(0, 2)],
            ..Default::default()
        };
        b.ingest(&packet(20, 2), &failed);
        assert_eq!(b.snapshot(1, 22).poses[0].xyzw, None);
    }
    #[test]
    fn echoes_and_regressing_timestamps_cannot_refresh_or_reset_a_board() {
        let mut b = Board::default();
        let m = Metadata::default();
        let mut echo = packet(0, 0);
        echo.kind = 10;
        echo.rotations.clear();
        assert!(!b.ingest(&echo, &m));
        assert!(b.ingest(&packet(10, 0), &m));
        assert!(!b.ingest(&packet(9, 5), &m));
        let mut old_reset = packet(9, 0);
        old_reset.kind = 3;
        old_reset.rotations.clear();
        assert!(!b.ingest(&old_reset, &m));
        assert!(b.ingest(&packet(10, 1), &m));
        echo.us = TIMEOUT + 10;
        assert!(!b.ingest(&echo, &m));
        assert!(!b.ingest(&packet(echo.us, 1), &m));
        assert!(!b.ingest(&packet(echo.us, 0), &m));
        assert!(!b.online(echo.us));
        assert_eq!(b.stats.accepted, 2);
        assert_eq!(b.stats.reconnects, 0);
        assert_eq!(b.stats.holes, 0);
    }
    #[test]
    fn evaluation_coalesces_arrivals_on_the_tick() {
        let stats = evaluate(&[
            packet(1, 1),
            packet(2, 2),
            packet(TICK + 1, 3),
            packet(TICK + 1, 4),
        ]);
        assert_eq!(stats[&1].published, 2);
        assert_eq!(stats[&1].coalesced, 2);
    }
    #[test]
    fn burst_deadline_does_not_restore_prediction_or_train_on_backlog() {
        let mut b = Board::default();
        let m = Metadata::default();
        b.ingest(&packet(0, 1), &m);
        b.ingest(&packet(10_000, 2), &m);
        b.snapshot(1, 10_000);
        for i in 0..=8 {
            let us = 200_000 + i * 1_000;
            b.ingest(&packet(us, i + 3), &m);
            let snap = b.snapshot(1, us);
            let pose = &snap.poses[0];
            assert_eq!(pose.xyzw.is_some(), i >= 6);
            assert_eq!(pose.confidence, 0.);
        }
        assert_eq!(b.snapshot(1, 210_000).poses[0].confidence, 0.);
        b.ingest(&packet(218_000, 12), &m);
        let snap = b.snapshot(1, 218_000);
        assert_eq!(snap.poses[0].confidence, 1.);
        assert_eq!(snap.poses[0].hz, 100.);
        assert_eq!(snap.poses[0].jitter_us, 0.);
    }
    #[test]
    fn fast_sensor_resumes_prediction_after_publication() {
        let mut b = Board::default();
        let m = Metadata::default();
        b.ingest(&packet(0, 1), &m);
        b.ingest(&packet(1_000, 2), &m);
        for i in 0..=6 {
            b.ingest(&packet(100_000 + i * 1_000, i + 3), &m);
        }
        assert_eq!(b.snapshot(1, 106_000).poses[0].confidence, 0.);
        b.ingest(&packet(107_000, 10), &m);
        assert!(b.snapshot(1, 107_000).poses[0].confidence > 0.);
    }
    #[test]
    fn continuous_burst_has_a_deadline() {
        let mut board = Board::default();
        let m = Metadata::default();
        board.ingest(&packet(0, 1), &m);
        for i in 0..=6 {
            let us = 200_000 + i * 1_000;
            board.ingest(&packet(us, i + 2), &m);
            let s = board.snapshot(1, us);
            assert_eq!(s.poses[0].status, if i < 6 { "recovering" } else { "live" });
        }
    }
}
