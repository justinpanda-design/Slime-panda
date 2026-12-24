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
/// For `PROBE_US` after a handshake (arrival clock): the jump limit, and the
/// backward distance that means a previous-epoch straggler set the mark. The first
/// datagram itself is unrestricted: a re-handshake may keep the old numbering.
/// A far-behind sequence is taken as the new epoch only when a second datagram
/// follows it within `REORDER`, with none accepted in between (docs/connectivity.md).
const PROBE_US: u64 = 250_000;
const PROBE_JUMP: u64 = 64;
const REORDER: u64 = 16;
/// The pre-change window, kept for the connectivity study's before/after table.
#[cfg(test)]
const LEGACY_PROBE: u32 = 32;

/// Liveness rule: a quiet sensor is held while replies prove its board alive.
///
/// Firmware 0.7.4 sends no rotation while a tracker is still, so the 100 ms
/// `STALE` expiry withdraws a still tracker. With this option, an accepted type 0,
/// 12 or 19 datagram (a heartbeat reply, battery or signal report) holds every
/// sensor of the board that has a rotation: it stays `live`, at its last
/// quaternion, until `hold_us()` after the newest proof. Any new rotation, a
/// handshake, a status change, a sequence hole bigger than `hole_tolerance`
/// (until the next rotation) or a lapse of proofs ends the hold at once.
/// The server must poll at about `cadence_us` (see docs/stillness.md).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Liveness {
    /// Expected spacing of proofs, the server's heartbeat period.
    pub cadence_us: u64,
    /// Proofs a hold survives losing: hold = `k * cadence + margin`.
    pub k: u64,
    pub margin_us: u64,
    /// Longest hold one proof can give, whatever `k` and `margin` say.
    pub cap_us: u64,
    /// Largest sequence gap (datagrams) tolerated between rotation and proof.
    /// 0 releases on any loss; `u64::MAX` ignores holes.
    pub hole_tolerance: u64,
    /// Hard limit on a hold counted from the newest rotation. `None`: held for
    /// as long as proofs keep arriving. A dead IMU on a live board is held
    /// until its type 15 status change (about 2 s) unless this is set.
    pub max_still_us: Option<u64>,
}

impl Liveness {
    /// 100 ms polling, one proof of slack, release on any sequence hole.
    /// Not wired yet: the server option lands with the poll change in docs/server.md.
    #[allow(dead_code)]
    pub const RECOMMENDED: Self = Self {
        cadence_us: 100_000,
        k: 1,
        margin_us: 30_000,
        cap_us: 500_000,
        hole_tolerance: 0,
        max_still_us: None,
    };
    pub fn hold_us(&self) -> u64 {
        self.k
            .saturating_mul(self.cadence_us)
            .saturating_add(self.margin_us)
            .min(self.cap_us)
    }
}

#[derive(Default)]
struct Sensor {
    /// Held (shown live without new rotations) while `now < still_until`.
    still_until: u64,
    /// Arrival of the proof that last extended the hold.
    proof_us: u64,
    /// A sequence hole since the last rotation: no proof counts until the next one.
    voided: bool,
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
    /// A far-behind sequence waiting for a second datagram to confirm a new epoch.
    behind: Option<u64>,
    /// Arrival time of the last handshake, or None before any handshake.
    hello_us: Option<u64>,
    /// Test only: the old rule (32 datagrams, a lone far-behind datagram resets).
    #[cfg(test)]
    pub(crate) legacy_probe: bool,
    #[cfg(test)]
    since_hello: Option<u32>,
    battery: Option<f32>,
    signal: Option<i8>,
    pub rtt_us: Option<u64>,
    sensors: BTreeMap<u8, Sensor>,
    /// `None` (the default): the 100 ms expiry applies to every sensor.
    pub liveness: Option<Liveness>,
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
    fn probing(&self, now: u64) -> bool {
        #[cfg(test)]
        if self.legacy_probe {
            return self.since_hello.is_some_and(|n| n < LEGACY_PROBE);
        }
        self.hello_us
            .is_some_and(|h| now.saturating_sub(h) < PROBE_US)
    }
    fn sequence_ok(&mut self, seq: u64, prev: u64, now: u64) -> bool {
        let probe = self.probing(now);
        if seq <= prev {
            if probe && prev - seq > REORDER {
                // A straggler from the previous epoch may have set the mark. Take this
                // as the new epoch only when a second datagram follows it closely.
                #[cfg(test)]
                let lone_ok = self.legacy_probe;
                #[cfg(not(test))]
                let lone_ok = false;
                if lone_ok || self.behind.is_some_and(|s| seq > s && seq - s <= REORDER) {
                    self.suspect = None;
                    self.behind = None;
                    return true;
                }
                self.behind = Some(seq);
                self.stats.late += 1;
                return false;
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
        self.behind = None;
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
            self.behind = None;
        }
        let holes_before = self.stats.holes;
        if p.kind != 3
            && let Some(prev) = self.high
            && !self.sequence_ok(p.seq, prev, p.us)
        {
            return false;
        }
        let hole = self.stats.holes.saturating_sub(holes_before);
        if p.kind == 3 {
            self.hello_us = Some(p.us);
        }
        #[cfg(test)]
        {
            self.since_hello = if p.kind == 3 {
                Some(0)
            } else {
                self.since_hello.map(|n| n.saturating_add(1))
            };
        }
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
                // A gap inside a proven-still hold is stillness, not a stall.
                if dt > GAP && p.us < s.still_until {
                    s.catching_up = false;
                } else if dt > GAP {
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
            s.still_until = 0;
            s.voided = false;
        }
        if let Some(l) = self.liveness {
            self.prove_alive(&l, p, hole);
        }
        true
    }
    /// Apply the liveness rule to one accepted datagram.
    fn prove_alive(&mut self, l: &Liveness, p: &Packet, hole: u64) {
        let lost = hole > l.hole_tolerance;
        let proof = matches!(p.kind, 0 | 12 | 19);
        for (id, s) in &mut self.sensors {
            if p.rotations.iter().any(|r| r.0 == *id) {
                continue;
            }
            if lost {
                s.still_until = 0;
                s.voided = true;
            }
            let Some((last, _)) = s.latest else { continue };
            if !proof || s.voided || s.status.is_some_and(|v| v != 1) {
                continue;
            }
            let mut until = p.us.saturating_add(l.hold_us());
            if let Some(max) = l.max_still_us {
                until = until.min(last.saturating_add(max));
            }
            if until > s.still_until {
                s.still_until = until;
                s.proof_us = p.us;
            }
        }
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
            // Proven still: past the expiry but inside the hold. Not extrapolated.
            let held = elapsed >= STALE && now < s.still_until && now >= s.proof_us;
            // Wait for a short quiet interval after a stall so a burst can collapse.
            let status = if !online {
                "offline"
            } else if s.status.is_some_and(|v| v != 1) {
                "sensor_error"
            } else if age.is_none() {
                "waiting"
            } else if elapsed >= STALE && !held {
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
            let hz = if valid && !held && s.interval > 0. {
                1e6 / s.interval
            } else {
                0.
            };
            // The deadline permits raw publication even during a sustained burst.
            // Suppress extrapolation until a new, separately timed sample arrives.
            let confidence = if held && valid {
                // Falls from 1 to 0 over the hold, measured from the newest proof.
                (s.still_until - now) as f64 / (s.still_until - s.proof_us).max(1) as f64
            } else if valid && !s.catching_up {
                let grace = (s.interval * 1.5).clamp(15_000., 75_000.);
                ((STALE - elapsed) as f64 / (STALE as f64 - grace)).min(1.)
                    / (1. + s.jitter / 10_000.)
            } else {
                0.
            };
            poses.push(Pose {
                sensor,
                status,
                age_us: if held { Some(now - s.proof_us) } else { age },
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
        // A lone far-behind datagram is held back; the next one confirms the new epoch.
        assert!(!b.ingest(&packet(10_200, 0), &m));
        assert!(b.ingest(&packet(10_300, 1), &m));
        assert!(b.ingest(&packet(10_400, 2), &m));
        // Straggler arrives after genuine packets.
        let mut b = Board::default();
        b.ingest(&hello(0), &m);
        assert!(b.ingest(&packet(100, 0), &m));
        assert!(!b.ingest(&packet(200, 9_001), &m));
        assert!(b.ingest(&packet(300, 1), &m));
        assert_eq!(b.stats.late, 0);
    }
    /// A handshake and 40 datagrams (seq 0 to 39) over 40 ms.
    fn after_hello(legacy: bool) -> Board {
        let m = Metadata::default();
        let mut b = Board {
            legacy_probe: legacy,
            ..Default::default()
        };
        assert!(b.ingest(&hello(0), &m));
        for i in 0..40 {
            assert!(b.ingest(&packet(1_000 + i * 1_000, i), &m));
        }
        b
    }
    #[test]
    fn lone_late_datagram_in_the_window_is_not_a_new_epoch() {
        let m = Metadata::default();
        // Old rule, inside its 32-datagram window: the late datagram resets the
        // mark backwards (stale acceptance).
        let mut old = Board {
            legacy_probe: true,
            ..Default::default()
        };
        assert!(old.ingest(&hello(0), &m));
        for i in 0..20 {
            assert!(old.ingest(&packet(1_000 + i * 1_000, i), &m));
        }
        assert!(old.ingest(&packet(21_000, 2), &m));
        // New rule: refused and counted late; the stream goes on without a hole.
        let mut b = after_hello(false);
        assert!(!b.ingest(&packet(45_000, 4), &m));
        assert!(b.ingest(&packet(46_000, 40), &m));
        assert_eq!((b.stats.late, b.stats.holes), (1, 0));
        // A datagram was accepted in between, so a second straggler is not confirmed.
        assert!(!b.ingest(&packet(47_000, 5), &m));
    }
    #[test]
    fn two_close_far_behind_datagrams_are_a_new_epoch() {
        let m = Metadata::default();
        let mut b = after_hello(false);
        // The board restarted its numbering without a new handshake.
        assert!(!b.ingest(&packet(45_000, 0), &m));
        assert!(b.ingest(&packet(46_000, 2), &m)); // one lost, still confirmed
        assert!(b.ingest(&packet(47_000, 3), &m));
        assert_eq!(b.stats.holes, 0);
        // Too far apart is not confirmation.
        let mut b = after_hello(false);
        assert!(!b.ingest(&packet(45_000, 2), &m));
        assert!(!b.ingest(&packet(46_000, 2 + REORDER + 1), &m));
    }
    #[test]
    fn probe_window_is_time_bounded() {
        let m = Metadata::default();
        // Three datagrams after the handshake, then a forward jump of 100. Inside
        // 250 ms it is held back. After, the ordinary limit applies. The old rule
        // held it back at any time while fewer than 32 datagrams had arrived.
        for (at, accepted, legacy) in [
            (200_000, false, false),
            (300_000, true, false),
            (300_000, false, true),
        ] {
            let mut b = Board {
                legacy_probe: legacy,
                ..Default::default()
            };
            b.ingest(&hello(0), &m);
            for i in 0..3 {
                assert!(b.ingest(&packet(10_000 * (i + 1), i), &m));
            }
            assert_eq!(b.ingest(&packet(at, 103), &m), accepted, "{at} {legacy}");
        }
        // After 250 ms a stale datagram is just late, never a new epoch.
        let mut b = after_hello(false);
        assert!(b.ingest(&packet(400_000, 41), &m));
        assert!(!b.ingest(&packet(401_000, 3), &m));
        assert!(!b.ingest(&packet(402_000, 4), &m));
        assert_eq!(b.stats.late, 2);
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

    fn reply(us: u64, seq: u64) -> Packet {
        Packet {
            rotations: vec![],
            kind: 0,
            ..packet(us, seq)
        }
    }
    fn state(b: &mut Board, us: u64) -> (&'static str, f64) {
        let p = &b.snapshot(1, us).poses[0];
        (p.status, p.confidence)
    }
    fn live_board() -> Board {
        let mut b = Board {
            liveness: Some(Liveness::RECOMMENDED),
            ..Default::default()
        };
        b.ingest(&packet(0, 1), &Default::default());
        b
    }
    #[test]
    fn liveness_off_expires_a_quiet_sensor() {
        let mut b = Board::default();
        b.ingest(&packet(0, 1), &Default::default());
        b.ingest(&reply(100_000, 2), &Default::default());
        assert_eq!(state(&mut b, 100_000).0, "stale");
    }
    #[test]
    fn liveness_holds_while_replies_arrive_then_releases() {
        let mut b = live_board();
        let m = Default::default();
        for i in 1..=5u64 {
            assert!(b.ingest(&reply(i * 100_000, i + 1), &m));
            assert_eq!(state(&mut b, i * 100_000 + 50_000).0, "live");
        }
        // Hold is 130 ms from the last proof at 500 ms; the reply at 600 ms is missing.
        assert_eq!(state(&mut b, 629_000).0, "live");
        let (status, conf) = state(&mut b, 630_000);
        assert_eq!((status, conf), ("stale", 0.));
    }
    #[test]
    fn liveness_cap_limits_one_proof_and_total_hold() {
        let mut b = Board {
            liveness: Some(Liveness {
                k: 100,
                cap_us: 200_000,
                max_still_us: Some(350_000),
                ..Liveness::RECOMMENDED
            }),
            ..Default::default()
        };
        let m = Default::default();
        b.ingest(&packet(0, 1), &m);
        b.ingest(&reply(100_000, 2), &m);
        assert_eq!(state(&mut b, 299_000).0, "live");
        assert_eq!(state(&mut b, 300_000).0, "stale");
        b.ingest(&reply(200_000, 3), &m);
        b.ingest(&reply(300_000, 4), &m);
        assert_eq!(state(&mut b, 349_000).0, "live");
        assert_eq!(state(&mut b, 350_000).0, "stale");
    }
    #[test]
    fn liveness_releases_on_hole_rotation_and_handshake() {
        let m = Default::default();
        // A hole (seq 3 missing) releases at once and voids later proofs.
        let mut b = live_board();
        b.ingest(&reply(100_000, 2), &m);
        assert_eq!(state(&mut b, 150_000).0, "live");
        b.ingest(&reply(150_000, 4), &m);
        assert_eq!(state(&mut b, 150_000).0, "stale");
        b.ingest(&reply(200_000, 5), &m);
        assert_eq!(state(&mut b, 210_000).0, "stale");
        // The next rotation clears the void; a tolerated hole does not release.
        b.ingest(&packet(300_000, 6), &m);
        b.ingest(&reply(400_000, 7), &m);
        assert_eq!(state(&mut b, 410_000).0, "live");
        b.liveness = Some(Liveness {
            hole_tolerance: 1,
            ..Liveness::RECOMMENDED
        });
        b.ingest(&reply(450_000, 9), &m);
        assert_eq!(state(&mut b, 460_000).0, "live");
        b.ingest(&reply(500_000, 12), &m);
        assert_eq!(state(&mut b, 510_000).0, "stale");
        // A rotation ends the hold: the next gap is judged afresh.
        let mut b = live_board();
        b.ingest(&reply(100_000, 2), &m);
        b.ingest(&packet(150_000, 3), &m);
        assert_eq!(state(&mut b, 260_000).0, "stale");
        // A handshake clears every sensor.
        let mut b = live_board();
        b.ingest(&reply(100_000, 2), &m);
        b.ingest(
            &Packet {
                kind: 3,
                rotations: vec![],
                ..packet(150_000, 0)
            },
            &m,
        );
        assert!(b.snapshot(1, 160_000).poses.is_empty());
    }
    #[test]
    fn liveness_ignores_failed_sensors_and_never_extrapolates() {
        let mut b = live_board();
        let m = Default::default();
        b.ingest(&reply(100_000, 2), &m);
        let s = b.snapshot(1, 150_000);
        assert_eq!((s.poses[0].hz, s.poses[0].age_us), (0., Some(50_000)));
        assert!(s.poses[0].xyzw.is_some() && s.poses[0].confidence > 0.);
        let m = Metadata {
            sensors: vec![(0, 3)],
            ..Default::default()
        };
        b.ingest(&reply(200_000, 3), &m);
        assert_eq!(state(&mut b, 210_000).0, "sensor_error");
    }
}
