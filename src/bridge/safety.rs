//! Independent fault matrix for the mock driver. Each fault is injected alone
//! into the production `Writer` and the exposure is measured by a separate
//! driver model (`driver.rs`). Exposure is the time a valid pose is visible in
//! the driver while the client intends none (stale pose) or while only the
//! default origin pose has been shown. Virtual time, no endpoint, no threads.
//!
//! Counting matches the baseline fixture: the state is sampled at the end of
//! every 2 ms tick, after the client write and driver events of that tick, and
//! each visible sample counts one tick. Unless noted, the worst case over all
//! fault phases at tick resolution is reported.
mod driver;

use super::{
    Pose, Q, position,
    transport::{Policy, Writer},
};
use crate::tracking::TICK;
use anyhow::Result;
use driver::{Activation, Driver, DriverModel, N, OnEof};
use glam::DVec3 as V;
use panda_bridge::{Device, Event, Status, send};
use serde::Serialize;
use std::{
    io::{self, Write},
    ops::Range,
    sync::OnceLock,
};

const TICK_MS: u64 = TICK / 1000;
/// Every scenario runs this long; "unbounded" means still exposed at the end.
const WINDOW_MS: u64 = 1500;
/// Assumed pipe buffer once a driver stops reading. Unverified for a real pipe.
const PIPE_BUFFER: usize = 4096;
/// Sidecar watchdog silence limit.
const SIDECAR_US: u64 = 10_000;

#[derive(Serialize, Clone, PartialEq)]
pub struct Row {
    fault: &'static str,
    mitigation: &'static str,
    /// Who must act: `client`, `driver change (proposal)` or `unverified driver behaviour`.
    needs: &'static str,
    metric: &'static str,
    /// Worst case in ms; null means still exposed (or undetected) at the end of the window.
    worst_ms: Option<u64>,
    /// Time a valid tracker was wrongly shown invalid (availability cost).
    false_invalid_ms: u64,
    /// Client bytes written in the window (cost of the mitigation).
    bytes: u64,
}

#[derive(Serialize, Clone, PartialEq)]
pub struct Matrix {
    tick_ms: u64,
    window_ms: u64,
    pipe_buffer_bytes: usize,
    rows: Vec<Row>,
}

#[derive(Clone)]
struct Scenario {
    policy: Policy,
    driver: DriverModel,
    activation: Activation,
    /// Exposure is counted from here; the first poses race activation at start-up.
    measure_from: u64,
    /// Intended valid interval (ms). Outside it the client wants no valid pose.
    valid: Range<u64>,
    /// Writer refused in this interval; the first blocked tick still accepts `allow` frames.
    block: Range<u64>,
    allow: usize,
    /// Frames accepted by the pipe but dropped by the driver in this interval.
    lose: Range<u64>,
    client_dies: Option<u64>,
    /// The client dies halfway through writing a position frame.
    mid_frame: bool,
    sidecar: bool,
    /// A new client connects and invalidates every role it knows about.
    restart_at: Option<u64>,
    driver_dies: Option<u64>,
    /// The driver stops reading but keeps the pipe open.
    hung: bool,
}

impl Default for Scenario {
    fn default() -> Self {
        Self {
            policy: Policy::default(),
            driver: DriverModel::default(),
            activation: Activation::AfterAdd(0),
            measure_from: 200,
            valid: 100..WINDOW_MS,
            block: 0..0,
            allow: 0,
            lose: 0..0,
            client_dies: None,
            mid_frame: false,
            sidecar: false,
            restart_at: None,
            driver_dies: None,
            hung: false,
        }
    }
}

#[derive(Clone, Copy, Default)]
struct Outcome {
    exposure_ms: u64,
    unbounded: bool,
    false_invalid_ms: u64,
    bytes: u64,
    /// Client noticed a dead or hung driver after this long.
    detect_ms: Option<u64>,
}
impl Outcome {
    fn rank(&self) -> (bool, u64, u64) {
        (self.unbounded, self.exposure_ms, self.false_invalid_ms)
    }
}

fn frame(event: Event) -> Vec<u8> {
    let mut bytes = Vec::new();
    send(&mut bytes, event).expect("frame fits");
    bytes
}

struct Sink<'a> {
    data: &'a mut Vec<u8>,
    allow: usize,
    cap: &'a mut usize,
}
impl Write for Sink<'_> {
    fn write(&mut self, bytes: &[u8]) -> io::Result<usize> {
        if self.allow == 0 || bytes.len() > *self.cap {
            return Err(io::ErrorKind::WouldBlock.into());
        }
        self.allow -= 1;
        *self.cap -= bytes.len();
        self.data.extend_from_slice(bytes);
        Ok(bytes.len())
    }
    fn flush(&mut self) -> io::Result<()> {
        Ok(())
    }
}

fn run(s: &Scenario) -> Result<Outcome> {
    let pose = Pose::new(V::Y, Q::IDENTITY)?;
    let mut writer = Writer::with_policy(s.policy);
    let mut driver = Driver::new(s.driver);
    let mut out = Outcome::default();
    let mut bytes = Vec::with_capacity(1024);
    let (mut alive, mut dead_client, mut fired, mut restarted) = (true, false, false, false);
    let (mut last_heard, mut fired_at) = (0, 0);
    let mut seen = [false; N];
    let mut exposed = [0u64; N];
    let mut false_invalid = [0u64; N];
    let mut hang_left = usize::MAX;
    let mut bad_at_end = false;
    for ms in (0..WINDOW_MS).step_by(TICK_MS as usize) {
        let now = ms * 1000;
        let truth = s.valid.contains(&ms);
        if s.driver_dies == Some(ms) {
            driver.dead = true;
            if s.hung {
                hang_left = PIPE_BUFFER;
            }
        }
        if alive && !dead_client && s.client_dies.is_some_and(|d| ms >= d) {
            alive = false;
            dead_client = true;
            if s.mid_frame {
                let partial = frame(Event::Position(position(1, pose, None)));
                driver.feed(now, &partial[..5]);
            }
            if !s.sidecar {
                driver.lost(); // the OS closed our handle
            }
        }
        if alive {
            if s.driver_dies.is_some_and(|d| ms >= d) && !s.hung {
                // Closed pipe: the reader sees EOF on this tick.
                out.detect_ms = s.driver_dies.map(|d| ms - d + TICK_MS);
                alive = false;
            } else {
                bytes.clear();
                let allow = match (s.block.contains(&ms), ms == s.block.start) {
                    (true, true) => s.allow,
                    (true, false) => 0,
                    _ => usize::MAX,
                };
                let result = writer.pump(
                    now,
                    [truth.then_some(pose); N],
                    truth && ms.is_multiple_of(10),
                    &mut Sink {
                        data: &mut bytes,
                        allow,
                        cap: &mut hang_left,
                    },
                );
                match result {
                    Ok(()) => {
                        out.bytes += bytes.len() as u64;
                        last_heard = now;
                        if !s.lose.contains(&ms) {
                            driver.feed(now, &bytes);
                        }
                    }
                    Err(_) => {
                        // Session discarded: handles close, the driver sees EOF.
                        alive = false;
                        out.detect_ms = s.driver_dies.map(|d| ms - d);
                        driver.lost();
                    }
                }
            }
        }
        if dead_client && s.sidecar {
            if !fired && now - last_heard >= SIDECAR_US {
                fired = true;
                fired_at = ms;
                for id in 1..=N as i32 {
                    driver.feed(now, &frame(Event::Status(Status { id, state: 2 })));
                }
            } else if fired && ms > fired_at {
                driver.lost(); // watchdog exits and drops the last handle
            }
        }
        if s.restart_at.is_some_and(|r| ms >= r) && !restarted {
            restarted = true;
            driver.reconnect();
            for id in 1..=N as i32 {
                // Recovery sweep: adopt the known device, then invalidate it.
                // The wire messages are the existing Added and BUSY frames.
                driver.feed(
                    now,
                    &frame(Event::Added(Device {
                        id,
                        role: id,
                        ..Default::default()
                    })),
                );
                driver.feed(now, &frame(Event::Status(Status { id, state: 2 })));
            }
        }
        driver.advance(now, s.activation);
        for i in 0..N {
            if ms < s.measure_from {
                break;
            }
            let shown = driver.valid[i];
            let bad = shown && (!truth || driver.origin[i]);
            exposed[i] += if bad { TICK_MS } else { 0 };
            false_invalid[i] += if truth && seen[i] && !shown {
                TICK_MS
            } else {
                0
            };
            seen[i] |= shown && !driver.origin[i];
            if ms + TICK_MS >= WINDOW_MS {
                bad_at_end |= bad;
            }
        }
    }
    out.exposure_ms = exposed.into_iter().max().unwrap_or(0);
    out.false_invalid_ms = false_invalid.into_iter().max().unwrap_or(0);
    out.unbounded = bad_at_end;
    Ok(out)
}

/// Worst case over fault phases.
fn worst(phases: impl IntoIterator<Item = u64>, make: impl Fn(u64) -> Scenario) -> Result<Outcome> {
    let mut worst: Option<Outcome> = None;
    for phase in phases {
        let o = run(&make(phase))?;
        let mut next = worst.map_or(o, |w| if o.rank() > w.rank() { o } else { w });
        next.detect_ms = match (worst.and_then(|w| w.detect_ms), o.detect_ms) {
            (Some(a), Some(b)) => Some(a.max(b)),
            (a, b) => a.or(b),
        };
        worst = Some(next);
    }
    Ok(worst.unwrap_or_default())
}

fn phases(range: Range<u64>) -> impl Iterator<Item = u64> {
    range.step_by(TICK_MS as usize)
}

const CLIENT: &str = "client";
const DRIVER: &str = "driver change (proposal)";
const EOF_ASSUMED: &str = "unverified driver behaviour";

fn build() -> Result<Matrix> {
    let mut rows = Vec::new();
    let mut add = |fault, mitigation, needs, metric, o: Outcome| {
        let value = match metric {
            "client_detect_ms" => o.detect_ms,
            "false_invalid_ms" => Some(o.false_invalid_ms),
            _ => (!o.unbounded).then_some(o.exposure_ms),
        };
        rows.push(Row {
            fault,
            mitigation,
            needs,
            metric,
            worst_ms: value,
            false_invalid_ms: o.false_invalid_ms,
            bytes: o.bytes,
        });
    };
    let base = Policy::default();
    let fast = Policy {
        retry_us: TICK,
        ..base
    };
    let beat = Policy {
        repeat_us: Some(TICK),
        ..fast
    };
    let before = Policy {
        busy_before_pose: true,
        ..base
    };
    let stall20 = Policy {
        stall_us: 20_000,
        ..base
    };
    let clear = DriverModel {
        on_eof: OnEof::Clear,
        ..Default::default()
    };
    let ttl = |ms: u64| DriverModel {
        ttl_us: Some(ms * 1000),
        ..Default::default()
    };
    const E: &str = "exposure_ms";

    // 1. Activation loss: every frame before activation is dropped, then the
    // driver shows a valid origin pose. Client wants "invalid" from 800 ms.
    let act = |policy, driver| {
        move |d| Scenario {
            policy,
            driver,
            valid: 100..800,
            activation: Activation::At(800 + d),
            ..Default::default()
        }
    };
    let none = DriverModel::default();
    let fixture = |policy, driver| worst([10], act(policy, driver));
    let sweep = |policy, driver| worst(phases(0..42), act(policy, driver));
    let f = "activation loss, client invalid (fixture phase +10 ms)";
    add(
        f,
        "baseline: BUSY every 20 ms",
        CLIENT,
        E,
        fixture(base, none)?,
    );
    add(f, "BUSY every tick", CLIENT, E, fixture(fast, none)?);
    let f = "activation loss, client invalid (worst phase)";
    add(
        f,
        "baseline: BUSY every 20 ms",
        CLIENT,
        E,
        sweep(base, none)?,
    );
    add(f, "BUSY every tick", CLIENT, E, sweep(fast, none)?);
    let invalid_start = DriverModel {
        invalid_on_activate: true,
        ..none
    };
    add(
        f,
        "driver starts activated trackers invalid",
        DRIVER,
        E,
        sweep(base, invalid_start)?,
    );

    // 2. Activation while the client is valid: the driver shows the origin
    // until the next position arrives.
    let valid_act = |policy| {
        move |d| Scenario {
            policy,
            activation: Activation::At(300 + d),
            valid: 100..WINDOW_MS,
            ..Default::default()
        }
    };
    let f = "activation loss, client valid (origin shown)";
    add(
        f,
        "baseline: pose per 10 ms batch",
        CLIENT,
        E,
        worst(phases(0..22), valid_act(base))?,
    );
    add(
        f,
        "pose repeated every tick",
        CLIENT,
        E,
        worst(phases(0..22), valid_act(beat))?,
    );

    // 3. Activation between registration and first pose: the pipe takes the\n    // registration, then refuses everything for 40 ms.
    let gap = |policy| {
        move |d| Scenario {
            policy,
            activation: Activation::AfterAdd(d * 1000),
            measure_from: 0,
            block: 100..140,
            allow: 1,
            ..Default::default()
        }
    };
    let f = "activation between registration and first pose";
    add(f, "baseline", CLIENT, E, worst(phases(0..42), gap(base))?);
    add(
        f,
        "ordering: BUSY before first pose",
        CLIENT,
        E,
        worst(phases(0..42), gap(before))?,
    );
    add(
        f,
        "ordering + BUSY every tick",
        CLIENT,
        E,
        worst(
            phases(0..42),
            gap(Policy {
                retry_us: TICK,
                ..before
            }),
        )?,
    );

    // 4. Blocked invalidation: the pipe refuses every frame from 800 ms.
    let blocked = |policy, driver, len: u64| {
        move |_| Scenario {
            policy,
            driver,
            activation: Activation::At(0),
            valid: 100..800,
            block: 800..800 + len,
            ..Default::default()
        }
    };
    let f = "blocked invalidation 30 ms (soak fixture)";
    add(
        f,
        "baseline",
        CLIENT,
        E,
        worst([0], blocked(base, none, 30))?,
    );
    add(
        f,
        "stall deadline 20 ms, driver holds on EOF",
        CLIENT,
        E,
        worst([0], blocked(stall20, none, 30))?,
    );
    add(
        f,
        "stall deadline 20 ms, driver clears on EOF",
        EOF_ASSUMED,
        E,
        worst([0], blocked(stall20, clear, 30))?,
    );
    let f = "blocked invalidation 300 ms";
    add(
        f,
        "baseline: 100 ms stall deadline, driver holds on EOF",
        CLIENT,
        E,
        worst([0], blocked(base, none, 300))?,
    );
    add(
        f,
        "baseline, driver clears on EOF",
        EOF_ASSUMED,
        E,
        worst([0], blocked(base, clear, 300))?,
    );
    add(
        f,
        "stall deadline 20 ms, driver clears on EOF",
        EOF_ASSUMED,
        E,
        worst([0], blocked(stall20, clear, 300))?,
    );
    add(
        f,
        "driver TTL 20 ms + pose every tick",
        DRIVER,
        E,
        worst([0], blocked(beat, ttl(20), 300))?,
    );

    // 5. Missing acknowledgement: frames accepted by the pipe and dropped by the driver.
    let lossy = |policy| {
        move |d| Scenario {
            policy,
            activation: Activation::At(0),
            valid: 100..800 + d,
            lose: 780..830,
            ..Default::default()
        }
    };
    let f = "frames accepted but dropped by driver until 830 ms";
    add(
        f,
        "baseline: BUSY every 20 ms",
        CLIENT,
        E,
        worst(phases(0..22), lossy(base))?,
    );
    add(
        f,
        "BUSY every tick",
        CLIENT,
        E,
        worst(phases(0..22), lossy(fast))?,
    );

    // 6. Driver-owned expiry and its availability cost.
    let expiry = |policy, driver| {
        move |_| Scenario {
            policy,
            driver,
            ..Default::default()
        }
    };
    let f = "driver TTL 8 ms on a valid tracker";
    add(
        f,
        "baseline: pose per 10 ms batch",
        DRIVER,
        "false_invalid_ms",
        worst([0], expiry(base, ttl(8)))?,
    );
    add(
        f,
        "pose repeated every tick",
        DRIVER,
        "false_invalid_ms",
        worst([0], expiry(beat, ttl(8)))?,
    );

    // 7. Abrupt client death at 800 ms (the pose is stale from then on).
    let death = |policy, driver, sidecar, mid_frame| {
        move |d| Scenario {
            policy,
            driver,
            sidecar,
            mid_frame,
            activation: Activation::At(0),
            valid: 100..800 + d,
            client_dies: Some(800 + d),
            ..Default::default()
        }
    };
    let f = "abrupt client death";
    add(
        f,
        "baseline, driver holds last pose on EOF",
        CLIENT,
        E,
        worst(phases(0..12), death(base, none, false, false))?,
    );
    add(
        f,
        "baseline, driver clears on EOF",
        EOF_ASSUMED,
        E,
        worst(phases(0..12), death(base, clear, false, false))?,
    );
    add(
        f,
        "driver TTL 50 ms, pose per batch",
        DRIVER,
        E,
        worst(phases(0..12), death(base, ttl(50), false, false))?,
    );
    add(
        f,
        "driver TTL 10 ms + pose every tick",
        DRIVER,
        E,
        worst(phases(0..12), death(beat, ttl(10), false, false))?,
    );
    add(
        f,
        "sidecar watchdog 10 ms, death between frames",
        CLIENT,
        E,
        worst(phases(0..12), death(base, none, true, false))?,
    );
    add(
        f,
        "sidecar watchdog 10 ms, death mid-frame",
        CLIENT,
        E,
        worst(phases(0..12), death(base, none, true, true))?,
    );
    let restart = |d| Scenario {
        restart_at: Some(800 + 500),
        ..death(base, none, false, false)(d)
    };
    add(
        f,
        "restart sweep (new client after 500 ms)",
        CLIENT,
        E,
        worst(phases(0..12), restart)?,
    );

    // 8. Abrupt driver death: how long the client keeps writing.
    let gone = |policy, hung| {
        move |_| Scenario {
            policy,
            hung,
            driver_dies: Some(500),
            ..Default::default()
        }
    };
    let f = "abrupt driver death, pipe closed";
    add(
        f,
        "baseline: reader sees EOF",
        CLIENT,
        "client_detect_ms",
        worst([0], gone(base, false))?,
    );
    let f = "driver hung, pipe open (pose left in driver)";
    add(
        f,
        "baseline: 100 ms stall deadline",
        CLIENT,
        "client_detect_ms",
        worst([0], gone(base, true))?,
    );
    add(
        f,
        "stall deadline 20 ms",
        CLIENT,
        "client_detect_ms",
        worst([0], gone(stall20, true))?,
    );
    add(
        f,
        "stall deadline 20 ms + pose every tick",
        CLIENT,
        "client_detect_ms",
        worst(
            [0],
            gone(
                Policy {
                    retry_us: TICK,
                    repeat_us: Some(TICK),
                    ..stall20
                },
                true,
            ),
        )?,
    );

    Ok(Matrix {
        tick_ms: TICK_MS,
        window_ms: WINDOW_MS,
        pipe_buffer_bytes: PIPE_BUFFER,
        rows,
    })
}

impl Matrix {
    /// Worst case for the single row whose fault and mitigation contain the given text.
    fn get(&self, fault: &str, mitigation: &str) -> Result<Option<u64>> {
        let mut hits = self
            .rows
            .iter()
            .filter(|r| r.fault.contains(fault) && r.mitigation.contains(mitigation));
        let row = hits.next();
        anyhow::ensure!(
            row.is_some() && hits.next().is_none(),
            "no unique safety row for {fault} / {mitigation}"
        );
        Ok(row.and_then(|r| r.worst_ms))
    }

    /// Relations the documentation relies on. Runs with every stress report, so
    /// the CLI enforces them even where a test executable cannot start.
    fn verify(&self) -> Result<()> {
        let g = |f, m| self.get(f, m);
        // Baseline fixtures: the existing report fields.
        anyhow::ensure!(
            g("fixture phase", "baseline")? == Some(10),
            "origin exposure baseline"
        );
        anyhow::ensure!(
            g("30 ms (soak", "baseline")? == Some(30),
            "blocked invalidation baseline"
        );
        // Client-side mitigations never exceed the baseline they replace.
        for (fault, better, base) in [
            ("fixture phase", "every tick", "baseline"),
            ("worst phase", "every tick", "baseline"),
            ("client valid", "every tick", "baseline"),
            ("dropped by driver", "every tick", "baseline"),
        ] {
            anyhow::ensure!(
                g(fault, better)? <= g(fault, base)?,
                "{fault}: {better} worse than {base}"
            );
        }
        // What the client cannot fix.
        anyhow::ensure!(
            g("client death", "holds last pose")?.is_none(),
            "silent death must be unbounded"
        );
        anyhow::ensure!(
            g("client death", "mid-frame")?.is_none(),
            "mid-frame death must be unbounded"
        );
        anyhow::ensure!(
            g("30 ms (soak", "holds on EOF")?.is_none(),
            "closing alone cannot clear a holding driver"
        );
        anyhow::ensure!(
            g("first pose", "baseline")? == g("first pose", "ordering: BUSY")?,
            "ordering needs an acknowledgement"
        );
        anyhow::ensure!(
            g("TTL 8 ms", "batch")? > Some(0) && g("TTL 8 ms", "every tick")? == Some(0),
            "heartbeat avoids TTL flicker"
        );
        Ok(())
    }
}

/// The matrix is deterministic; compute it once per process.
pub(super) fn matrix() -> Result<Matrix> {
    static CACHE: OnceLock<Matrix> = OnceLock::new();
    if let Some(m) = CACHE.get() {
        return Ok(m.clone());
    }
    let m = build()?;
    m.verify()?;
    Ok(CACHE.get_or_init(|| m).clone())
}

#[cfg(test)]
mod tests;
