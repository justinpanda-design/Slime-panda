//! Stillness rules for the study.
//!
//! `Liveness`, `Contiguous` and `Tolerant` run in production: this module only
//! sets `Board::liveness` from the study parameters and passes every datagram
//! through unchanged (`src/tracking.rs`, `Liveness`).
//!
//! `Quiet` needs a firmware heartbeat that the server does not parse yet, so it
//! keeps the earlier wrapper: it decides per datagram whether a quiet sensor is
//! provably still and, while that proof is fresh, re-presents the held
//! quaternion to the `Board` at 100 Hz. Its datagrams reach the `Board`
//! renumbered, because the synthetic refreshes share the sequence space, and
//! late and duplicate datagrams are rejected here by the real sequence number.
use super::run::Network;
use crate::{
    protocol,
    tracking::{Board, Liveness},
};
use panda_protocol::{Packet, stillness};

const SLOT_US: u64 = 10_000;

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default)]
pub(super) enum Mode {
    /// The current policy: nothing here changes any packet.
    #[default]
    Off,
    /// Any type 0, 12 or 19 datagram proves the board alive, so its sensor is
    /// held. Needs no firmware change. Cannot tell a still sensor from a lost
    /// rotation burst that preceded the proof.
    Liveness,
    /// As `Liveness`, but only if no sequence number is missing between the last
    /// rotation and the proof. Needs no firmware change. One loss voids it.
    Contiguous,
    /// As Contiguous, but a gap of up to this many datagrams is tolerated.
    Tolerant(u64),
    /// Stillness heartbeat: the tracker states how long it has been quiet and
    /// the server checks that against its own last rotation. Firmware change.
    Quiet,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct StillParams {
    pub mode: Mode,
    /// Expected spacing of proofs.
    pub period_us: u64,
    /// A proof holds the sensor for `hold_periods` periods plus `GRACE_US`.
    pub hold_periods: u64,
    /// Longest hold one proof can give.
    pub cap_us: u64,
    /// Hard limit on a hold counted from the last rotation.
    pub max_still_us: Option<u64>,
}

impl Default for StillParams {
    fn default() -> Self {
        Self {
            mode: Mode::Off,
            period_us: 100_000,
            hold_periods: 1,
            cap_us: 500_000,
            max_still_us: None,
        }
    }
}

/// Network jitter allowance on the hold and on the quiet-time comparison.
const GRACE_US: u64 = 30_000;
/// `Quiet` mode: the tracker's quiet time may fall short of the server's own
/// last-rotation age by this much (arrival jitter of two datagrams).
const TOLERANCE_US: u64 = 10_000;

pub(super) struct Still {
    p: StillParams,
    board: u16,
    high: Option<u64>,
    out_seq: u64,
    held: Option<[f64; 4]>,
    last_rotation_us: u64,
    hold_until: u64,
    next_refresh: u64,
    pub proofs: u64,
    pub refused: u64,
}

impl Still {
    pub fn new(p: StillParams, board: u16) -> Self {
        Self {
            p,
            board,
            high: None,
            out_seq: 0,
            held: None,
            last_rotation_us: 0,
            hold_until: 0,
            next_refresh: 0,
            proofs: 0,
            refused: 0,
        }
    }

    pub fn ingest(&mut self, bytes: &[u8], arrival: u64, board: &mut Board, net: &mut Network) {
        let mut p = match protocol::decode(bytes, arrival, self.board) {
            Ok(p) => p,
            Err(_) => {
                net.decode_errors += 1;
                return;
            }
        };
        board.liveness = self.production();
        if self.p.mode != Mode::Quiet {
            // Production path: Board applies the rule itself.
            board.ingest(&p, &p.metadata);
            return;
        }
        let real = p.seq;
        if p.kind != 3 {
            if let Some(high) = self.high
                && real <= high
            {
                // Same accounting as `Board::ingest`.
                if real == high {
                    net.duplicate += 1;
                } else {
                    net.late += 1;
                }
                return;
            }
            self.high = Some(real);
        }
        let rotation = p.rotations.iter().find(|r| r.0 == 0).map(|r| r.1);
        if let Some(q) = rotation {
            // New motion data supersedes any held value.
            self.held = Some(q);
            self.last_rotation_us = arrival;
            self.hold_until = 0;
            self.next_refresh = arrival + SLOT_US;
        } else if self.proves_still(bytes, arrival) {
            self.proofs += 1;
            let hold = self.p.hold_periods * self.p.period_us + GRACE_US;
            self.hold_until = self.hold_until.max(arrival + hold);
        } else if matches!(p.kind, 0 | 12 | 19) {
            self.refused += 1;
        }
        self.out_seq += 1;
        p.seq = self.out_seq;
        board.ingest(&p, &p.metadata);
    }

    /// The production option for the modes that need no firmware change.
    fn production(&self) -> Option<Liveness> {
        let hole_tolerance = match self.p.mode {
            Mode::Off | Mode::Quiet => return None,
            Mode::Liveness => u64::MAX,
            Mode::Contiguous => 0,
            Mode::Tolerant(n) => n,
        };
        Some(Liveness {
            cadence_us: self.p.period_us,
            k: self.p.hold_periods,
            margin_us: GRACE_US,
            cap_us: self.p.cap_us,
            hole_tolerance,
            max_still_us: self.p.max_still_us,
        })
    }

    /// `Quiet` only: the other modes run in `Board`.
    fn proves_still(&self, bytes: &[u8], arrival: u64) -> bool {
        if self.held.is_none() {
            return false;
        }
        match stillness::parse(bytes) {
            Ok(Some(stillness::Heartbeat::Still { sensors, .. })) => {
                sensors.iter().find(|s| s.sensor == 0).is_some_and(|s| {
                    u64::from(s.quiet_ms) * 1000 + TOLERANCE_US
                        >= arrival.saturating_sub(self.last_rotation_us)
                })
            }
            _ => false,
        }
    }

    /// Call once per solver tick before the snapshot: keep a proven-still sensor
    /// fresh at the nominal rate.
    pub fn tick(&mut self, us: u64, board: &mut Board) {
        let Some(q) = self.held else { return };
        if us >= self.hold_until || us < self.next_refresh {
            return;
        }
        self.next_refresh = us + SLOT_US;
        self.out_seq += 1;
        let p = Packet {
            metadata: Default::default(),
            us,
            board: self.board,
            seq: self.out_seq,
            kind: 17,
            rotations: vec![(0, q)],
            rssi: None,
        };
        board.ingest(&p, &p.metadata);
    }
}
