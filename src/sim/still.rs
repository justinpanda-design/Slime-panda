//! Server-side stillness rules as a wrapper around the production `Board`.
//!
//! `src/tracking.rs` is not changed. The wrapper decides, per datagram, whether
//! a quiet sensor is provably still. While that proof is fresh it re-presents
//! the held quaternion to the `Board` at the nominal 100 Hz, so the unmodified
//! 100 ms sensor expiry never fires. Once the proof lapses it stops, and the
//! production expiry withdraws the sensor as it does today. The exact change
//! inside `tracking.rs` is written down in docs/stillness.md.
//!
//! Every datagram reaches the `Board` renumbered, because the synthetic
//! refreshes share its sequence space. Late and duplicate datagrams are rejected
//! here, by the real sequence number, before anything else happens.
use super::run::Network;
use crate::{protocol, tracking::Board};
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
}

impl Default for StillParams {
    fn default() -> Self {
        Self {
            mode: Mode::Off,
            period_us: 100_000,
            hold_periods: 1,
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
    hole: bool,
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
            hole: false,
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
        if self.p.mode == Mode::Off {
            board.ingest(&p, &p.metadata);
            return;
        }
        let real = p.seq;
        if p.kind != 3 {
            if let Some(high) = self.high {
                if real <= high {
                    // Same accounting as `Board::ingest`.
                    if real == high {
                        net.duplicate += 1;
                    } else {
                        net.late += 1;
                    }
                    return;
                }
                self.hole |= real > high + 1;
            }
            self.high = Some(real);
        }
        let rotation = p.rotations.iter().find(|r| r.0 == 0).map(|r| r.1);
        if let Some(q) = rotation {
            // New motion data supersedes any held value.
            self.held = Some(q);
            self.last_rotation_us = arrival;
            self.hold_until = 0;
            self.hole = false;
            self.next_refresh = arrival + SLOT_US;
        } else if self.proves_still(bytes, &p, arrival) {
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

    fn proves_still(&self, bytes: &[u8], p: &Packet, arrival: u64) -> bool {
        if self.held.is_none() {
            return false;
        }
        match self.p.mode {
            Mode::Off => false,
            Mode::Liveness => matches!(p.kind, 0 | 12 | 19),
            Mode::Contiguous => matches!(p.kind, 0 | 12 | 19) && !self.hole,
            Mode::Quiet => match stillness::parse(bytes) {
                Ok(Some(stillness::Heartbeat::Still { sensors, .. })) => {
                    sensors.iter().find(|s| s.sensor == 0).is_some_and(|s| {
                        u64::from(s.quiet_ms) * 1000 + TOLERANCE_US
                            >= arrival.saturating_sub(self.last_rotation_us)
                    })
                }
                _ => false,
            },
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
