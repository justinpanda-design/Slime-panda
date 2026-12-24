//! One clip, one profile, one seed, in virtual 500 Hz time. No sockets, no
//! sleeping: datagrams are encoded, routed through the virtual network,
//! decoded with `panda_protocol` and ingested by the production `Board`,
//! `Solver` and `body::solve`.
use super::{
    clip::{Clip, START_US},
    imu::{Imu, ImuParams},
    net::{Link, NetParams},
    profile::Profile,
    rng::{self, Rng},
    score::{Acc, Stats},
    wire,
};
use crate::{
    body::{self, Anchors, Dimensions, Frame},
    protocol,
    skeleton::{Config, Solver, synthetic_roles},
    tracking::{Board, Snapshot, TICK},
};
use anyhow::{Result, ensure};
use glam::{DQuat as Q, DVec3 as V};
use serde::Serialize;
use std::{cmp::Reverse, collections::BinaryHeap};

const SEND_US: u64 = 10_000; // 100 Hz per board, as the existing fixtures

#[derive(Serialize, Default)]
pub(super) struct Outages {
    pub count: usize,
    pub max_recovery_ms: Option<f64>,
    pub mean_recovery_ms: Option<f64>,
    /// Still unavailable when the clip ended.
    pub unrecovered: bool,
}

#[derive(Serialize, Default)]
pub(super) struct Network {
    pub sent: u64,
    pub lost: u64,
    pub reordered: u64,
    pub accepted: u64,
    pub late: u64,
    pub duplicate: u64,
    pub sequence_holes: u64,
    pub gaps: u64,
    pub decode_errors: u64,
}

#[derive(Serialize)]
pub(super) struct Report {
    pub clip: String,
    pub split: &'static str,
    pub profile: &'static str,
    pub clip_frames: usize,
    pub virtual_s: f64,
    pub scored_ticks: usize,
    pub available_ticks: usize,
    pub availability: f64,
    /// Virtual time of the first fully tracking frame.
    pub calibrated_at_ms: Option<f64>,
    pub ankle_mm: Option<Stats>,
    pub knee_mm: Option<Stats>,
    pub knee_angle_deg: Option<Stats>,
    /// Ankle RMS of the solver fed the exact mocap rotations: the cost of
    /// the body model alone, before any sensor or network effect.
    pub reference_floor_ankle_rms_mm: Option<f64>,
    pub outages: Outages,
    pub network: Network,
}

pub(super) struct Run {
    pub report: Report,
    pub ankle: Acc,
    pub knee: Acc,
    pub angle: Acc,
    pub virtual_us: u64,
    pub recoveries_ms: Vec<f64>,
}

pub(super) fn run(name: &str, clip: &Clip, profile: Profile, seed: u64) -> Result<Run> {
    run_with(name, clip, profile, profile.params(), seed)
}

pub(super) fn run_with(
    name: &str,
    clip: &Clip,
    profile: Profile,
    (imu, net): (ImuParams, NetParams),
    seed: u64,
) -> Result<Run> {
    let stream = |kind: u64, i: u64| Rng::derive(seed, &[rng::tag(name), profile.index(), kind, i]);
    let mut imus: Vec<Imu> = (0..6).map(|i| Imu::new(imu, stream(1, i))).collect();
    let mut links: Vec<Link> = (0..6).map(|i| Link::new(net, stream(2, i))).collect();
    let mut boards: [Board; 6] = std::array::from_fn(|_| Board::default());
    let mut snapshots: Vec<Snapshot> = Vec::with_capacity(6);
    let mut solver = Solver::build(&Config::default(), &synthetic_roles(6), true)?;
    let mut next_send: Vec<u64> = imus.iter().map(|m| m.phase_us).collect();
    let mut seq = [0u64; 6];
    // Ordered by (arrival, board, sequence); the datagram rides along.
    type InFlight = Reverse<(u64, usize, u64, Vec<u8>)>;
    let mut wire_queue: BinaryHeap<InFlight> = BinaryHeap::new();

    let mut net_stats = Network::default();
    let (mut ankle, mut knee, mut angle, mut floor) = (
        Acc::default(),
        Acc::default(),
        Acc::default(),
        Acc::default(),
    );
    let (mut scored, mut available) = (0usize, 0usize);
    let mut calibrated_at = None;
    let mut down_since: Option<u64> = None;
    let mut recoveries_ms = Vec::new();

    let end = clip.end_us();
    let mut us = 0u64;
    while us <= end {
        for i in 0..6 {
            while next_send[i] <= us {
                let at = next_send[i];
                next_send[i] += SEND_US;
                seq[i] += 1;
                let q = imus[i].sample(clip, i, at);
                if let Some(arrival) = links[i].route(at) {
                    wire_queue.push(Reverse((arrival, i, seq[i], wire::encode(seq[i], 0, q))));
                }
            }
        }
        while wire_queue.peek().is_some_and(|Reverse((a, ..))| *a <= us) {
            let Reverse((arrival, i, _, bytes)) = wire_queue.pop().unwrap();
            match protocol::decode(&bytes, arrival, i as u16 + 1) {
                Ok(p) => {
                    boards[i].ingest(&p, &p.metadata);
                }
                Err(_) => net_stats.decode_errors += 1,
            }
        }
        for (i, b) in boards.iter_mut().enumerate() {
            b.snapshot_at(i as u16 + 1, us, &mut snapshots, i);
        }
        let f = solver.step(us, &snapshots, Anchors::default());
        let tracking = f.status == "tracking";
        if tracking && calibrated_at.is_none() {
            calibrated_at = Some(us);
        }
        if us >= START_US {
            scored += 1;
            let ready = tracking && f.input_issues.is_empty();
            if ready {
                available += 1;
                if let Some(t) = down_since.take() {
                    recoveries_ms.push((us - t) as f64 / 1000.);
                }
                score(
                    &f,
                    &clip.truth(us),
                    &mut ankle,
                    &mut knee,
                    &mut angle,
                    &mut floor,
                );
            } else {
                down_since.get_or_insert(us);
            }
        }
        us += TICK;
    }
    for (i, l) in links.iter().enumerate() {
        net_stats.sent += l.sent;
        net_stats.lost += l.lost;
        net_stats.reordered += l.reordered;
        let s = &boards[i].stats;
        net_stats.accepted += s.accepted;
        net_stats.late += s.late;
        net_stats.duplicate += s.duplicate;
        net_stats.sequence_holes += s.holes;
        net_stats.gaps += s.gaps;
    }
    ensure!(scored > 0, "clip too short to score");
    let outages = Outages {
        count: recoveries_ms.len() + usize::from(down_since.is_some()),
        max_recovery_ms: recoveries_ms.iter().copied().reduce(f64::max),
        mean_recovery_ms: (!recoveries_ms.is_empty())
            .then(|| recoveries_ms.iter().sum::<f64>() / recoveries_ms.len() as f64),
        unrecovered: down_since.is_some(),
    };
    let report = Report {
        clip: name.to_string(),
        split: if crate::cmu::HOLDOUT.contains(&name) {
            "held_out"
        } else {
            "development"
        },
        profile: profile.name(),
        clip_frames: clip.len(),
        virtual_s: us as f64 * 1e-6,
        scored_ticks: scored,
        available_ticks: available,
        availability: available as f64 / scored as f64,
        calibrated_at_ms: calibrated_at.map(|t| t as f64 / 1000.),
        ankle_mm: ankle.stats(),
        knee_mm: knee.stats(),
        knee_angle_deg: angle.stats(),
        reference_floor_ankle_rms_mm: floor.stats().map(|s| s.rms),
        outages,
        network: net_stats,
    };
    Ok(Run {
        report,
        ankle,
        knee,
        angle,
        virtual_us: us,
        recoveries_ms,
    })
}

/// Hip-relative knee and ankle positions against the unconstrained mocap
/// legs (the convention of `cmu-check`), and knee flexion against the
/// solver's own projection of the true bone directions.
fn score(
    f: &Frame,
    truth: &[Q; 6],
    ankle: &mut Acc,
    knee: &mut Acc,
    angle: &mut Acc,
    floor: &mut Acc,
) {
    let mut instant = Frame::new(f.us);
    let mut rot = [None; 13];
    for (r, q) in rot.iter_mut().zip(truth) {
        *r = Some(*q);
    }
    body::solve(
        &mut instant,
        &rot,
        Dimensions::default(),
        Anchors::default(),
    );
    for side in 0..2 {
        let p = |f: &Frame, joint: &str| {
            let s = if side == 0 { "left" } else { "right" };
            V::from_array(f.joints[format!("{s}_{joint}").as_str()])
        };
        let upper = truth[2 + side] * V::NEG_Y * 0.44;
        let lower = truth[4 + side] * V::NEG_Y * 0.44;
        knee.add((p(f, "knee") - p(f, "hip")).distance(upper) * 1000.);
        ankle.add((p(f, "ankle") - p(f, "hip")).distance(upper + lower) * 1000.);
        floor.add((p(&instant, "ankle") - p(&instant, "hip")).distance(upper + lower) * 1000.);
        let bend = body::knee_bend(truth[2 + side].conjugate() * (truth[4 + side] * V::NEG_Y));
        angle.add((f.knee_deg[side] - bend.to_degrees()).abs());
    }
}
