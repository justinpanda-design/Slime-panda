//! Virtual-time driver: boards send 100 Hz rotation datagrams over a lossy link
//! and the production `tracking::Board` receives them, ticked every `TICK` us.
//!
//! Truth stays outside the board. A datagram is *genuine* when it starts a newer
//! reboot epoch or carries a higher sequence than every accepted one in its
//! epoch. The board should accept exactly the genuine ones.
use super::channel::{Link, Profile, Schedule};
use super::timing::Transit;
use crate::protocol::{Metadata, Packet, timestamp};
use crate::tracking::{Board, Snapshot, TICK, TIMEOUT};
use std::{cmp::Reverse, collections::BinaryHeap, time::Instant};

const SEND_US: f64 = 10_000.;
const HELLO_RETRY_US: u64 = 500_000;
/// Silence that counts as an outage for the detection and recovery columns.
const OUTAGE_US: u64 = 300_000;
/// A `live` pose whose sample left the board longer ago than this is a stale pose served as live.
const OLD_US: u64 = 150_000;

/// (arrival, order, board, kind, seq, epoch, send time, sender clock stamp)
type Ev = (u64, u64, usize, u32, u64, u32, u64, u32);

enum Mode {
    Stream,
    Down,
    Hello,
}
struct Sender {
    link: Link,
    reboot: Schedule,
    mode: Mode,
    next: u64,
    seq: u64,
    epoch: u32,
    ppm: f64,
    /// The board's own microsecond counter: it advances one send period per datagram, so
    /// the sender skew makes it drift against server time, and it restarts at a reboot.
    /// Odd boards start 60 s before the 32-bit wrap.
    clock: u32,
}

#[derive(Default)]
struct Track {
    last_arr: Option<u64>,
    detect_stale: Option<u64>,
    detect_off: Option<u64>,
    prev_live: bool,
    prev_bad: bool,
    recover_from: Option<u64>,
    accepted: Option<(u32, Option<u64>)>,
    latest_send: Option<u64>,
    /// What the server learns from the sender stamps (docs/timestamp.md).
    transit: Transit,
    /// Arrival of the newest accepted rotation and its estimated extra delay (us).
    latest_est: Option<(u64, f64)>,
}

#[derive(Default)]
pub struct Report {
    pub profile: &'static str,
    pub boards: usize,
    pub sent: u64,
    pub lost: u64,
    pub reboots: u64,
    pub arrivals: u64,
    pub false_reject: u64,
    pub false_accept: u64,
    pub false_disc_events: u64,
    pub false_disc_ticks: u64,
    pub live_ticks: u64,
    pub old_live_ticks: u64,
    pub detect_stale_ms: Vec<f64>,
    pub detect_off_ms: Vec<f64>,
    pub recover_ms: Vec<f64>,
    pub unrecovered: u64,
    pub ns_per_board_tick: f64,
    pub board_ticks: u64,
    /// Final RFC 3550 transit jitter per board, and the board's own arrival-interval
    /// jitter (`Pose::jitter_us`), both in microseconds.
    pub jitter_transit_us: Vec<f64>,
    pub jitter_arrival_us: Vec<f64>,
    /// |estimated - true| extra delay of every accepted rotation, ms.
    pub age_err_ms: Vec<f64>,
    /// With the sample age known: `live` ticks the server would withhold, of which
    /// the sample was in fact young (`false_withheld`), and `live` ticks still serving
    /// a sample over `OLD_US` old (`old_live_aware`, compare `old_live_ticks`).
    pub withheld_ticks: u64,
    pub false_withheld_ticks: u64,
    pub old_live_aware_ticks: u64,
}

fn pct(v: &[f64], q: f64) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    let mut s = v.to_vec();
    s.sort_by(f64::total_cmp);
    s[((s.len() - 1) as f64 * q).round() as usize]
}

impl Report {
    pub fn header() -> &'static str {
        "profile       boards  loss%  rebt | stale-det ms p50/p99  n | off-det ms p50/p99 n | falseDisc ev/ticks | badRej badAcc | oldLive% | recov ms p50/p99/max  n unrec | ns/bt"
    }
    pub fn timing_header() -> &'static str {
        "profile       boards | jitter us arrival(board) / transit(RFC3550) p50 p99 | age err ms p50/p99 | oldLive% -> aware | withheld% falseWithheld%"
    }
    /// What sender stamps add: see docs/timestamp.md.
    pub fn timing_row(&self) -> String {
        let f = |v: f64| format!("{v:.0}");
        let (a, t, e) = (
            &self.jitter_arrival_us,
            &self.jitter_transit_us,
            &self.age_err_ms,
        );
        let live = self.live_ticks.max(1) as f64;
        format!(
            "{:<13} {:>5} | {:>9}/{:<6} {:>9}/{:<6} | {:>8.1}/{:<6.1} | {:>8.3} -> {:<6.3} | {:>8.3} {:>8.3}",
            self.profile,
            self.boards,
            f(pct(a, 0.5)),
            f(pct(a, 0.99)),
            f(pct(t, 0.5)),
            f(pct(t, 0.99)),
            pct(e, 0.5),
            pct(e, 0.99),
            100. * self.old_live_ticks as f64 / live,
            100. * self.old_live_aware_ticks as f64 / live,
            100. * self.withheld_ticks as f64 / live,
            100. * self.false_withheld_ticks as f64 / live,
        )
    }
    pub fn row(&self) -> String {
        let f = |v: f64| {
            if v.is_nan() {
                "-".into()
            } else {
                format!("{v:.0}")
            }
        };
        let (s, o, r) = (&self.detect_stale_ms, &self.detect_off_ms, &self.recover_ms);
        format!(
            "{:<13} {:>5} {:>6.2} {:>5} | {:>9}/{:<7} {:>4} | {:>8}/{:<6} {:>4} | {:>8}/{:<8} | {:>6} {:>6} | {:>8.3} | {:>8}/{}/{} {:>5} {:>4} | {:>5.0}",
            self.profile,
            self.boards,
            100. * self.lost as f64 / self.sent.max(1) as f64,
            self.reboots,
            f(pct(s, 0.5)),
            f(pct(s, 0.99)),
            s.len(),
            f(pct(o, 0.5)),
            f(pct(o, 0.99)),
            o.len(),
            self.false_disc_events,
            self.false_disc_ticks,
            self.false_reject,
            self.false_accept,
            100. * self.old_live_ticks as f64 / self.live_ticks.max(1) as f64,
            f(pct(r, 0.5)),
            f(pct(r, 0.99)),
            f(pct(r, 1.)),
            r.len(),
            self.unrecovered,
            self.ns_per_board_tick,
        )
    }
}

/// A type-17 rotation with the sender-time tail, as firmware would send it, read back by the parser.
fn wire_stamp(seq: u64, stamp: u32) -> Option<u32> {
    let mut w = Vec::with_capacity(37);
    w.extend(17u32.to_be_bytes());
    w.extend(seq.to_be_bytes());
    w.extend([0, 1]);
    w.extend([0; 12]);
    w.extend(1f32.to_be_bytes());
    w.push(0);
    timestamp::append_rotation_tail(&mut w, stamp);
    timestamp::rotation_sample_us(&w).ok().flatten()
}

fn advance(s: &mut Sender, id: usize, t: u64, heap: &mut BinaryHeap<Reverse<Ev>>, n: &mut u64) {
    let mut push = |at: u64, kind, seq, epoch, send, stamp| {
        *n += 1;
        heap.push(Reverse((at, *n, id, kind, seq, epoch, send, stamp)));
    };
    while s.next <= t {
        let now = s.next;
        match s.mode {
            Mode::Stream if s.reboot.at(now, &mut s.link.rng).is_some() => {
                // Reboots only happen while streaming; intervals that elapsed meanwhile are skipped.
                let up = s.reboot.end as u64;
                s.reboot.at(up + 1, &mut s.link.rng);
                (s.mode, s.next, s.epoch, s.seq) = (Mode::Down, up, s.epoch + 1, 0);
                s.clock = 0;
            }
            Mode::Stream => {
                for a in s.link.route(now).into_iter().flatten() {
                    push(a, 17, s.seq, s.epoch, now, s.clock);
                }
                s.seq += 1;
                s.clock = s.clock.wrapping_add(SEND_US as u32);
                s.ppm = s.link.skew(s.ppm);
                s.next = now + (SEND_US * (1. + s.ppm * 1e-6)) as u64;
            }
            Mode::Down => s.mode = Mode::Hello,
            Mode::Hello => {
                let arr = s.link.route(now);
                for a in arr.into_iter().flatten() {
                    push(a, 3, 0, s.epoch, now, 0);
                }
                // The acknowledgement takes as long as the hello did; if none arrived, retry.
                match arr.into_iter().flatten().min() {
                    Some(a) => (s.mode, s.next) = (Mode::Stream, a + (a - now)),
                    None => s.next = now + HELLO_RETRY_US,
                }
            }
        }
    }
}

pub fn run(p: Profile, boards: usize, secs: u64, seed: u64, mk: impl Fn() -> Board) -> Report {
    let mut rep = Report {
        profile: p.name,
        boards,
        ..Default::default()
    };
    let mut senders: Vec<Sender> = (0..boards)
        .map(|i| {
            let mut link = Link::new(p, seed, i as u64);
            let reboot = link.reboot_schedule();
            let next = (link.rng.unit() * 100_000.) as u64;
            Sender {
                link,
                reboot,
                mode: Mode::Hello,
                next,
                seq: 0,
                epoch: 0,
                ppm: 0.,
                clock: if i % 2 == 1 { u32::MAX - 60_000_000 } else { 0 },
            }
        })
        .collect();
    let mut states: Vec<Board> = (0..boards).map(|_| mk()).collect();
    let mut tracks: Vec<Track> = (0..boards).map(|_| Track::default()).collect();
    let mut snaps: Vec<Snapshot> = Vec::new();
    let mut heap = BinaryHeap::new();
    let (mut n, mut ns) = (0u64, 0u128);
    let meta = Metadata::default();
    for k in 1..=secs * 1_000_000 / TICK {
        let now = k * TICK;
        for (i, s) in senders.iter_mut().enumerate() {
            advance(s, i, now, &mut heap, &mut n);
        }
        while let Some(&Reverse((at, _, i, kind, seq, epoch, send, stamp))) = heap.peek() {
            if at > now {
                break;
            }
            heap.pop();
            let t = &mut tracks[i];
            rep.arrivals += 1;
            let genuine = match (t.accepted, kind) {
                (None, _) => true,
                (Some((e, _)), 3) => epoch > e,
                (Some((e, s)), _) => epoch > e || (epoch == e && s.is_none_or(|s| seq > s)),
            };
            if genuine {
                if let Some(last) = t.last_arr {
                    let gap = at.saturating_sub(last);
                    if gap >= OUTAGE_US {
                        rep.detect_stale_ms
                            .extend(t.detect_stale.map(|v| v as f64 / 1e3));
                        if gap >= TIMEOUT {
                            rep.detect_off_ms
                                .extend(t.detect_off.map(|v| v as f64 / 1e3));
                        }
                        rep.unrecovered += u64::from(t.recover_from.is_some());
                        t.recover_from = Some(at);
                    }
                }
                (t.last_arr, t.detect_stale, t.detect_off) = (Some(at), None, None);
            }
            let packet = Packet {
                metadata: Default::default(),
                us: at,
                board: i as u16,
                seq,
                kind,
                rotations: if kind == 17 {
                    vec![(0, [0., 0., 0., 1.])]
                } else {
                    vec![]
                },
                rssi: None,
            };
            let ok = states[i].ingest(&packet, &meta);
            rep.false_reject += u64::from(genuine && !ok);
            rep.false_accept += u64::from(ok && !genuine);
            if ok {
                let keep = t.accepted.filter(|&(e, _)| e == epoch).and_then(|a| a.1);
                if t.accepted.is_none_or(|(e, _)| epoch >= e) {
                    t.accepted =
                        Some((epoch, (kind != 3).then(|| keep.map_or(seq, |k| k.max(seq)))));
                }
                if kind == 3 {
                    t.transit.reset();
                }
                if kind == 17 {
                    t.latest_send = Some(send);
                    // The stamp goes through the wire format, as the server would read it.
                    if let Some(us) = wire_stamp(seq, stamp) {
                        let est = t.transit.observe(at, us);
                        t.latest_est = Some((at, est));
                        // True extra delay: age on arrival above the 3 ms base latency.
                        let truth = (at - send).saturating_sub(3_000) as f64;
                        rep.age_err_ms.push((est - truth).abs() / 1e3);
                    }
                }
            }
        }
        let clock = Instant::now();
        for (i, b) in states.iter_mut().enumerate() {
            b.snapshot_at(i as u16, now, &mut snaps, i);
        }
        ns += clock.elapsed().as_nanos();
        for (i, snap) in snaps.iter().enumerate() {
            let t = &mut tracks[i];
            let pose = snap.poses.first();
            let status = pose.map_or("none", |p| p.status);
            let live = status == "live";
            if let Some(last) = t.last_arr {
                let since = now - last;
                if t.prev_live && matches!(status, "stale" | "offline") {
                    t.detect_stale.get_or_insert(since);
                }
                if !snap.online {
                    t.detect_off.get_or_insert(since);
                }
                let bad = !snap.online && since < TIMEOUT;
                rep.false_disc_ticks += u64::from(bad);
                rep.false_disc_events += u64::from(bad && !t.prev_bad);
                t.prev_bad = bad;
                if live
                    && pose.is_some_and(|p| p.confidence > 0.)
                    && let Some(from) = t.recover_from.take()
                {
                    rep.recover_ms.push((now - from) as f64 / 1e3);
                }
            }
            rep.live_ticks += u64::from(live);
            let old = t
                .latest_send
                .is_some_and(|s| now.saturating_sub(s) > OLD_US);
            rep.old_live_ticks += u64::from(live && old);
            // A server that knows the sample age withholds a `live` pose older than OLD_US.
            let withheld = live
                && t.latest_est
                    .is_some_and(|(a, e)| now.saturating_sub(a) as f64 + e > OLD_US as f64);
            rep.withheld_ticks += u64::from(withheld);
            rep.false_withheld_ticks += u64::from(withheld && !old);
            rep.old_live_aware_ticks += u64::from(live && old && !withheld);
            t.prev_live = live;
        }
    }
    rep.unrecovered += tracks.iter().filter(|t| t.recover_from.is_some()).count() as u64;
    rep.jitter_transit_us = tracks.iter().map(|t| t.transit.jitter).collect();
    rep.jitter_arrival_us = snaps
        .iter()
        .filter_map(|s| s.poses.first().map(|p| p.jitter_us))
        .collect();
    rep.board_ticks = boards as u64 * (secs * 1_000_000 / TICK);
    rep.ns_per_board_tick = ns as f64 / rep.board_ticks as f64;
    rep.sent = senders.iter().map(|s| s.link.sent).sum();
    rep.lost = rep.sent - senders.iter().map(|s| s.link.delivered).sum::<u64>();
    rep.reboots = senders.iter().map(|s| u64::from(s.epoch)).sum();
    rep
}
