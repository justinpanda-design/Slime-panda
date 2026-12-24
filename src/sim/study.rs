//! Stillness study: a still tracker against a dead one, on real mocap motion.
//!
//! Three scenarios per clip, all with the 0.7.4 quiet-update suppression on
//! from the start of scoring:
//!
//! - `still`: at 30% of the clip the wearer freezes for 3 s. Every board falls
//!   quiet. The scored window is the 2 s from 1 s after the freeze.
//! - `dead`: the wearer freezes for 1 s, then moves on. At the end of that
//!   second the left shin board loses its link (both directions) for 2 s. The
//!   wire of that board is identical to `still` up to that instant and silent
//!   afterwards; the truth moves. The scored window is the same 2 s.
//! - `normal`: the clip unmodified, scored whole. Shows what a rule costs when
//!   nothing is wrong.
//!
//! Configurations are fixed before the run. Nothing is tuned on any clip.
use super::{
    clip::{Clip, START_US},
    firmware::{FwParams, Traffic},
    profile::Profile,
    run::{self, Run},
    score::{Acc, Stats},
    still::{Mode, StillParams},
};
use serde::Serialize;
use std::collections::BTreeMap;

/// The wearer is still for at least this long before the scored window. A
/// per-clip offset of 0 to 490 ms moves the window against the proof grid.
const LEAD_US: u64 = 1_000_000;
const WINDOW_US: u64 = 2_000_000;
/// Left shin: the board whose loss moves an ankle the most.
const DEAD_BOARD: usize = 4;

#[derive(Clone, Copy, Debug)]
pub(super) struct Outage {
    pub board: usize,
    pub from: u64,
    pub to: u64,
}

impl Outage {
    pub fn covers(&self, board: usize, at: u64) -> bool {
        board == self.board && (self.from..self.to).contains(&at)
    }
}

impl Study {
    pub fn drops(&self, board: usize, at: u64) -> bool {
        self.outage.is_some_and(|o| o.covers(board, at))
            || self.gaps.is_some_and(|g| g.covers(board, at))
    }
}

#[derive(Clone, Copy, Default, Debug)]
pub(super) struct Study {
    pub fw: FwParams,
    /// Server heartbeat period (type 1 towards the board, type 0 reply).
    pub poll_us: Option<u64>,
    pub still: StillParams,
    pub outage: Option<Outage>,
    /// Opt-in leg gap schedule for the pose-prior study.
    pub gaps: Option<super::gaps::Gaps>,
    /// Scored window `[from, to)`; `None` for a plain run.
    pub window: Option<(u64, u64)>,
    pub min_end_us: u64,
}

#[derive(Default)]
pub(super) struct StudyWindow {
    ticks: usize,
    available: usize,
    withdraw_us: Option<u64>,
    back_us: Option<u64>,
    pub ankle: Acc,
}

impl StudyWindow {
    pub fn observe(&mut self, window: Option<(u64, u64)>, us: u64, ready: bool) {
        let Some((a, z)) = window else { return };
        if (a..z).contains(&us) {
            self.ticks += 1;
            if ready {
                self.available += 1;
            } else {
                self.withdraw_us.get_or_insert(us - a);
            }
        } else if us >= z && self.back_us.is_none() && ready {
            self.back_us = Some(us - z);
        }
    }
}

#[derive(Serialize, Default)]
pub(super) struct StudyReport {
    pub window_ticks: usize,
    pub window_available: usize,
    pub window_ankle: Option<Stats>,
    /// First unavailable tick in the window, from its start. `None`: never.
    pub withdraw_ms: Option<f64>,
    /// First available tick at or after the window end, from that end.
    pub back_ms: Option<f64>,
    pub proofs: u64,
    pub refused: u64,
    pub up_packets: u64,
    pub up_bytes: u64,
    pub window_up_packets: u64,
    pub window_up_bytes: u64,
    pub down_packets: u64,
    pub down_bytes: u64,
    pub window_down_packets: u64,
    pub window_down_bytes: u64,
}

impl StudyReport {
    pub fn new(
        w: &StudyWindow,
        fw: impl Iterator<Item = (Traffic, Traffic)>,
        down: (Traffic, Traffic),
        stills: impl Iterator<Item = (u64, u64)>,
    ) -> Self {
        let mut r = Self {
            window_ticks: w.ticks,
            window_available: w.available,
            window_ankle: w.ankle.stats(),
            withdraw_ms: w.withdraw_us.map(|u| u as f64 / 1000.),
            back_ms: w.back_us.map(|u| u as f64 / 1000.),
            down_packets: down.0.packets,
            down_bytes: down.0.bytes,
            window_down_packets: down.1.packets,
            window_down_bytes: down.1.bytes,
            ..Default::default()
        };
        for (total, window) in fw {
            r.up_packets += total.packets;
            r.up_bytes += total.bytes;
            r.window_up_packets += window.packets;
            r.window_up_bytes += window.bytes;
        }
        for (p, f) in stills {
            r.proofs += p;
            r.refused += f;
        }
        r
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize)]
#[serde(rename_all = "snake_case")]
pub(super) enum Scenario {
    Still,
    Dead,
    Normal,
}

struct Config {
    name: String,
    mode: Mode,
    /// Proof period in milliseconds.
    period_ms: u64,
    hold: u64,
    /// Server heartbeats polled at `period_ms` (mode `Liveness`/`Contiguous`).
    polled: bool,
    max_still_us: Option<u64>,
}

fn configs() -> Vec<Config> {
    let mut v = vec![Config {
        name: "current".into(),
        mode: Mode::Off,
        period_ms: 0,
        hold: 1,
        polled: false,
        max_still_us: None,
    }];
    let c = |name: String, mode, period_ms, hold, polled| Config {
        name,
        mode,
        period_ms,
        hold,
        polled,
        max_still_us: None,
    };
    for ms in [50, 100, 250, 500] {
        v.push(c(
            format!("liveness-poll-{ms}"),
            Mode::Liveness,
            ms,
            1,
            true,
        ));
    }
    for ms in [50, 100, 250, 500] {
        v.push(c(
            format!("contiguous-poll-{ms}"),
            Mode::Contiguous,
            ms,
            1,
            true,
        ));
    }
    // No traffic added: the 2 s signal-strength packet is the only proof.
    v.push(c(
        "liveness-rssi-2000".into(),
        Mode::Liveness,
        2000,
        1,
        false,
    ));
    v.push(c(
        "contiguous-rssi-2000".into(),
        Mode::Contiguous,
        2000,
        1,
        false,
    ));
    for ms in [50, 100, 250, 500] {
        v.push(c(format!("quiet-{ms}"), Mode::Quiet, ms, 1, false));
    }
    for ms in [100, 250] {
        v.push(c(format!("quiet-{ms}-hold2"), Mode::Quiet, ms, 2, false));
    }
    // Production-path variants: burst-aware hole tolerance, slack of two proofs,
    // and a hard 500 ms limit past the last rotation.
    for n in [1, 2, 4] {
        v.push(c(
            format!("tolerant{n}-poll-100"),
            Mode::Tolerant(n),
            100,
            1,
            true,
        ));
    }
    v.push(c(
        "tolerant2-hold2-poll-100".into(),
        Mode::Tolerant(2),
        100,
        2,
        true,
    ));
    v.push(c(
        "liveness-hold2-poll-100".into(),
        Mode::Liveness,
        100,
        2,
        true,
    ));
    let mut capped = c(
        "liveness-poll-100-max500".into(),
        Mode::Liveness,
        100,
        1,
        true,
    );
    capped.max_still_us = Some(500_000);
    v.push(capped);
    v
}

fn study_for(cfg: &Config, window: Option<(u64, u64)>, outage: Option<Outage>) -> Study {
    let marker = (cfg.mode == Mode::Quiet).then_some(cfg.period_ms * 1000);
    Study {
        fw: FwParams {
            suppress_from_us: Some(START_US),
            marker_us: marker,
            periodic: true,
        },
        poll_us: (cfg.polled).then_some(cfg.period_ms * 1000),
        still: StillParams {
            mode: cfg.mode,
            period_us: cfg.period_ms * 1000,
            hold_periods: cfg.hold,
            cap_us: 500_000,
            max_still_us: cfg.max_still_us,
        },
        outage,
        gaps: None,
        window,
        min_end_us: window.map_or(0, |w| w.1),
    }
}

#[derive(Serialize)]
pub struct Stat3 {
    mean: f64,
    p95: f64,
    max: f64,
}

fn stat3(mut v: Vec<f64>) -> Option<Stat3> {
    if v.is_empty() {
        return None;
    }
    v.sort_by(f64::total_cmp);
    let n = v.len();
    Some(Stat3 {
        mean: v.iter().sum::<f64>() / n as f64,
        p95: v[(95 * n).div_ceil(100) - 1],
        max: v[n - 1],
    })
}

#[derive(Default)]
struct Cell {
    runs: usize,
    ticks: usize,
    available: usize,
    ankle: Acc,
    withdraw: Vec<f64>,
    never_withdrawn: usize,
    back: Vec<f64>,
    unrecovered: usize,
    up_bytes: u64,
    down_bytes: u64,
    proofs: u64,
    refused: u64,
    clip_ticks: usize,
    clip_available: usize,
    clip_ankle: Acc,
    max_recovery: f64,
    tracker_s: f64,
}

#[derive(Serialize)]
pub struct Row {
    scenario: Scenario,
    net: &'static str,
    split: &'static str,
    config: String,
    runs: usize,
    /// Share of window ticks (or of all scored ticks in `normal`) published.
    availability: f64,
    /// Ankle error over published ticks of the window (`normal`: whole clip).
    ankle_mm: Option<Stats>,
    /// Window ticks published while the board was dead (`dead` only) / total.
    #[serde(skip_serializing_if = "Option::is_none")]
    withdraw_ms: Option<Stat3>,
    runs_never_withdrawn: usize,
    #[serde(skip_serializing_if = "Option::is_none")]
    back_ms: Option<Stat3>,
    runs_not_back: usize,
    /// Bytes on the air (payload + 28) per tracker per second, in the window
    /// (`normal`: whole run). Uplink counts every datagram a board sends.
    uplink_bytes_per_s: f64,
    downlink_bytes_per_s: f64,
    proofs_accepted: u64,
    proofs_refused: u64,
    max_recovery_ms: f64,
}

#[derive(Serialize)]
pub struct Sweep {
    schema: &'static str,
    clips: usize,
    window_s: f64,
    rows: Vec<Row>,
}

pub(super) fn sweep(clips: &[(String, Clip)], seed: u64) -> anyhow::Result<Sweep> {
    let cfgs = configs();
    let nets: [(&'static str, Profile); 2] = [("clean", Profile::Clean), ("lossy", Profile::Lossy)];
    let mut cells: BTreeMap<(Scenario, &'static str, &'static str, usize), Cell> = BTreeMap::new();
    for (name, clip) in clips {
        let split = if crate::cmu::HOLDOUT.contains(&name.as_str()) {
            "held_out"
        } else {
            "development"
        };
        let span = clip.end_us() - START_US;
        let fs = START_US + (span * 3 / 10) / 10_000 * 10_000;
        let lead = LEAD_US + super::rng::tag(name) % 50 * 10_000;
        let window = (fs + lead, fs + lead + WINDOW_US);
        for (ci, cfg) in cfgs.iter().enumerate() {
            for &(net_name, profile) in &nets {
                for scenario in [Scenario::Still, Scenario::Dead, Scenario::Normal] {
                    let (c, study) = match scenario {
                        Scenario::Still => (
                            clip.frozen(fs, lead + WINDOW_US),
                            study_for(cfg, Some(window), None),
                        ),
                        Scenario::Dead => (
                            clip.frozen(fs, lead),
                            study_for(
                                cfg,
                                Some(window),
                                Some(Outage {
                                    board: DEAD_BOARD,
                                    from: window.0,
                                    to: window.1,
                                }),
                            ),
                        ),
                        Scenario::Normal => (clip.clone(), study_for(cfg, None, None)),
                    };
                    let r = run::run_study(name, &c, profile, profile.params(), seed, &study)?;
                    let cell = cells.entry((scenario, net_name, split, ci)).or_default();
                    add(cell, scenario, &r);
                }
            }
        }
    }
    let mut rows = Vec::new();
    for ((scenario, net, split, ci), c) in cells {
        let (up, down, per) = (c.up_bytes as f64, c.down_bytes as f64, c.tracker_s);
        let (a, t) = if scenario == Scenario::Normal {
            (c.clip_available, c.clip_ticks)
        } else {
            (c.available, c.ticks)
        };
        rows.push(Row {
            scenario,
            net,
            split,
            config: cfgs[ci].name.clone(),
            runs: c.runs,
            availability: a as f64 / t.max(1) as f64,
            ankle_mm: if scenario == Scenario::Normal {
                c.clip_ankle.stats()
            } else {
                c.ankle.stats()
            },
            withdraw_ms: stat3(c.withdraw),
            runs_never_withdrawn: c.never_withdrawn,
            back_ms: stat3(c.back),
            runs_not_back: c.unrecovered,
            uplink_bytes_per_s: up / per,
            downlink_bytes_per_s: down / per,
            proofs_accepted: c.proofs,
            proofs_refused: c.refused,
            max_recovery_ms: c.max_recovery,
        });
    }
    Ok(Sweep {
        schema: "slime-panda/stillness/1",
        clips: clips.len(),
        window_s: WINDOW_US as f64 * 1e-6,
        rows,
    })
}

fn add(cell: &mut Cell, scenario: Scenario, r: &Run) {
    cell.runs += 1;
    cell.max_recovery = r
        .recoveries_ms
        .iter()
        .copied()
        .fold(cell.max_recovery, f64::max);
    cell.clip_ticks += r.report.scored_ticks;
    cell.clip_available += r.report.available_ticks;
    cell.clip_ankle.merge(&r.ankle);
    let Some(s) = r.report.study.as_ref() else {
        return;
    };
    if scenario == Scenario::Normal {
        // No window: whole-run traffic, per tracker-second of the run.
        cell.up_bytes += s.up_bytes;
        cell.down_bytes += s.down_bytes;
        cell.tracker_s += 6. * r.report.virtual_s;
        return;
    }
    cell.tracker_s += 6. * WINDOW_US as f64 * 1e-6;
    cell.ticks += s.window_ticks;
    cell.available += s.window_available;
    cell.ankle.merge(&r.window_ankle);
    match s.withdraw_ms {
        Some(ms) => cell.withdraw.push(ms),
        None => cell.never_withdrawn += 1,
    }
    match s.back_ms {
        Some(ms) => cell.back.push(ms),
        None => cell.unrecovered += 1,
    }
    cell.up_bytes += s.window_up_bytes;
    cell.down_bytes += s.window_down_bytes;
    cell.proofs += s.proofs;
    cell.refused += s.refused;
}
