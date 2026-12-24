//! Test-only SVN3 generators for the fault schedules that began in `soak`.
//! The simulator keeps true source times here (`Truth`); a session file holds
//! only arrival times, exactly what a receiver would see.
use super::*;
use crate::body::ROLES;
use crate::bridge::soak::{
    self,
    network::{self, Gap},
};

#[derive(Clone, Copy)]
pub(super) struct Schedule {
    pub seed: u64,
    pub ticks: u64,
    pub loss: u64,
    pub delay: u64,
    pub gap: Option<Gap>,
    pub sharp: bool,
    // Transmissions at or after this time are never sent (end-of-stream silence).
    pub cut_us: Option<u64>,
}

impl Schedule {
    pub(super) fn new(seed: u64, cycles: u64) -> Self {
        Self {
            seed,
            ticks: cycles * 5000,
            loss: 0,
            delay: 0,
            gap: None,
            sharp: false,
            cut_us: None,
        }
    }
    fn window(&self) -> (u64, u64) {
        let Gap { begin, policy } = self.gap.unwrap_or(Gap::all(0));
        (begin, begin + 300 + policy.offset(1))
    }
}

// Board, source us, sequence, pitch, duplicated.
type Arrival = (usize, u64, u64, [f64; 4], bool);

/// What only the simulator knows.
#[derive(Default, Debug)]
pub(super) struct Truth {
    pub random_drops: u64,
    pub blackout_drops: u64,
    pub suppressed: u64,
    pub expected_accepted: [u64; 6],
    pub in_flight_at_end: u64,
}

fn packet(board: usize, us: u64, seq: u64, q: [f64; 4]) -> Packet {
    Packet {
        board: board as u16 + 1,
        us,
        seq,
        kind: 17,
        rssi: None,
        rotations: vec![(0, q)],
        metadata: Default::default(),
    }
}

fn head(us: u64, at: V) -> Record {
    Record::Anchor {
        us,
        observed_us: us,
        device: DeviceSlot::Head,
        position: at.to_array(),
        xyzw: Q::IDENTITY.to_array(),
    }
}

/// The partial/staggered loss, stationary heartbeat, delay, duplication and
/// reversal schedules of `soak::network::trial_at`, draw for draw.
pub(super) fn network(s: &Schedule) -> (Vec<Record>, Truth) {
    generate(s, |ms, moving, _| {
        let motion = if s.sharp && (4800..6800).contains(&ms) {
            network::sharp_step(ms, moving)
        } else {
            soak::reference(ms, moving)
        };
        let q = motion.pitch.map(|p| Q::from_rotation_x(p).to_array());
        (motion.head, motion.pitch, q)
    })
}

/// Per-tick source for `generate`: head position, per-board scalar used only
/// by stationary suppression (NaN never suppresses), and board rotations.
pub(super) type Source = (V, [f64; 6], [[f64; 4]; 6]);

/// Apply a fault schedule to any motion source (`ms` of cycle, moving side).
pub(super) fn generate(
    s: &Schedule,
    mut motion: impl FnMut(u64, usize, u64) -> Source,
) -> (Vec<Record>, Truth) {
    let (begin, end) = s.window();
    let scheduled = s.gap.is_some();
    let policy = s.gap.unwrap_or(Gap::all(0)).policy;
    let mut state = s.seed;
    let mut truth = Truth::default();
    let mut last_sent = [(0, 0.); 6];
    let mut sequences = [0u64; 6];
    let mut heads: Vec<Option<Record>> = (0..s.ticks).map(|_| None).collect();
    // Arrival tick -> (board, source us, seq, pitch, duplicated), in send order.
    let mut arrivals: Vec<Vec<Arrival>> = vec![vec![]; s.ticks as usize];
    for tick in 0..s.ticks {
        let us = tick * TICK;
        let ms = us / 1000 % 10_000;
        let moving = (tick / 5000 % 2) as usize;
        if tick % 5 != 0 {
            continue;
        }
        let (head_at, pitches, rotations) = motion(ms, moving, tick);
        heads[tick as usize] = Some(head(us, head_at));
        for (i, pitch) in pitches.into_iter().enumerate() {
            let drop = network::draw(&mut state) % 100;
            let lag = network::draw(&mut state) % (1 + s.delay / 2);
            let duplicate = network::draw(&mut state).is_multiple_of(100)
                && scheduled
                && !policy.stationary()
                && s.delay > 0;
            let stress = (700..9000).contains(&ms);
            let in_gap = scheduled && (begin..end).contains(&ms);
            if in_gap && policy.suppress(us, pitch, last_sent[i]) {
                truth.suppressed += 1;
                continue;
            }
            last_sent[i] = (us, pitch);
            sequences[i] += 1;
            if s.cut_us.is_some_and(|cut| us >= cut)
                || (in_gap && policy.drops(i, moving, ms - begin))
            {
                truth.blackout_drops += 1;
            } else if stress && drop < s.loss {
                truth.random_drops += 1;
            } else {
                let at = if stress { tick + lag } else { tick } as usize;
                let entry = (i, us, sequences[i], rotations[i], stress && duplicate);
                match arrivals.get_mut(at) {
                    Some(slot) => slot.push(entry),
                    None => truth.in_flight_at_end += 1,
                }
            }
        }
    }
    let mut records = Vec::new();
    let mut sources = [0u64; 6];
    for (tick, slot) in arrivals.into_iter().enumerate() {
        let us = tick as u64 * TICK;
        records.extend(heads[tick].take());
        for (i, sent, seq, rotation, duplicate) in slot {
            // Source order is simulator knowledge; the board must agree with it.
            if sent == 0 || sent > sources[i] {
                sources[i] = sent;
                truth.expected_accepted[i] += 1;
            }
            let packet = packet(i, us, seq, rotation);
            if duplicate {
                records.push(Record::Packet {
                    packet: copy(&packet),
                });
            }
            records.push(Record::Packet { packet });
        }
    }
    records.push(Record::Clock {
        us: (s.ticks - 1) * TICK,
    });
    (records, truth)
}

// Packet is not Clone; a duplicate or queued arrival carries the same fields.
fn copy(p: &Packet) -> Packet {
    Packet {
        rotations: p.rotations.clone(),
        metadata: crate::protocol::Metadata {
            battery_percent: p.metadata.battery_percent,
            sensors: p.metadata.sensors.clone(),
            ..Default::default()
        },
        ..*p
    }
}

/// `soak::run`'s fixed fault script (queued equal timestamps, sequence holes,
/// restarts, sensor errors, head silence) as SVN3 records.
pub(super) fn soak_script(cycles: u64) -> Vec<Record> {
    let mut records = Vec::new();
    for tick in 0..cycles * 5000 {
        let us = tick * TICK;
        let ms = us / 1000 % 10_000;
        if !ms.is_multiple_of(10) {
            continue;
        }
        let m = soak::reference(ms, ((us / 10_000_000) % 2) as usize);
        if !(8000..8200).contains(&ms) {
            records.push(head(us, m.head));
        }
        for (i, &pitch) in m.pitch.iter().enumerate() {
            let id = i as u16 + 1;
            if (id == 5 && (7000..7200).contains(&ms)) || (id == 1 && (7500..7700).contains(&ms)) {
                continue;
            }
            let mut p = Packet {
                board: id,
                us,
                seq: us / 10_000
                    + 1
                    + if id == 4 {
                        us / 10_000_000 + u64::from(ms > 8500)
                    } else {
                        0
                    },
                kind: 17,
                rssi: None,
                rotations: vec![(0, Q::from_rotation_x(pitch).to_array())],
                metadata: Default::default(),
            };
            let mut push = |p: &Packet| records.push(Record::Packet { packet: copy(p) });
            if id == 2 && ms == 9000 {
                push(&p);
                p.kind = 3;
                p.rotations.clear();
            }
            if id == 5 && ms == 7200 {
                p.seq -= 20;
                for _ in 0..20 {
                    push(&p);
                    p.seq += 1;
                }
            }
            if id == 4 && ms == 8500 {
                push(&p);
                p.rotations.clear();
                p.kind = 15;
                p.metadata.sensors.push((0, 2));
                p.seq += 1;
            }
            if id == 4 && ms == 8520 {
                p.metadata.sensors.push((0, 1));
            }
            push(&p);
            if id == 3 && ms == 7300 {
                p.rotations[0].1 = Q::from_rotation_x(1.).to_array();
                push(&p);
                p.seq -= 1;
                push(&p);
            }
        }
    }
    records.push(Record::Clock {
        us: (cycles * 5000 - 1) * TICK,
    });
    records
}

/// Insert extra records (hand anchors, losses, resets) into a stream. At equal
/// times the extras follow what is already there.
pub(super) fn splice(mut records: Vec<Record>, extra: Vec<Record>) -> Vec<Record> {
    records.extend(extra);
    records.sort_by_key(Record::us);
    records
}

pub(super) fn encode(records: &[Record]) -> Vec<u8> {
    let mut out = Vec::new();
    writeln!(out, "{HEADER}").unwrap();
    let settings = Settings {
        algorithm: ALGORITHM.into(),
        tick_us: TICK,
        // Soak boards report solver-space rotations directly.
        device_axes: false,
        roles: ROLES[..6]
            .iter()
            .enumerate()
            .map(|(i, r)| (i as u16 + 1, 0, r.to_string()))
            .collect(),
        dimensions: Dimensions::default(),
    };
    serde_json::to_writer(&mut out, &settings).unwrap();
    writeln!(out).unwrap();
    for record in records {
        serde_json::to_writer(&mut out, record).unwrap();
        writeln!(out).unwrap();
    }
    recording::finish(&mut out, 0).unwrap();
    out
}
