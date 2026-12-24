//! Virtual firmware 0.7.4 send path for one board with one sensor.
//!
//! Mirrors `Sensor::setFusedRotation`/`sendData` (a rotation is sent only if
//! some quaternion component moved by 1e-4 or more since the last one sent),
//! the 2 s signal-strength packet and the 10 s battery packet. Every datagram
//! takes the next number of one per-board sequence, as in `Connection`.
//! Two optional behaviours are studied: a reply to the server's type-1 heartbeat
//! (already in 0.7.4) and the proposed unsolicited stillness heartbeat
//! (`panda_protocol::stillness`, docs/stillness.md).
use super::wire;
use panda_protocol::stillness::{self, Quiet};

/// `equalsWithEpsilon` in lib/math/quat.cpp.
const EPSILON: f32 = 1e-4;
const RSSI_US: u64 = 2_000_000;
const BATTERY_US: u64 = 10_000_000;
/// UDP header plus IPv4 header: bytes on the air above the payload.
pub(super) const IP_UDP: u64 = 28;

#[derive(Clone, Copy, Default, Debug)]
pub(super) struct FwParams {
    /// Quiet-update suppression starts at this time (`None`: every sample is sent).
    pub suppress_from_us: Option<u64>,
    /// Proposed firmware: send a stillness heartbeat first when suppression
    /// starts and then every this many microseconds while quiet.
    pub marker_us: Option<u64>,
    /// Send the periodic signal-strength and battery packets.
    pub periodic: bool,
}

#[derive(Default, Clone, Copy)]
pub(super) struct Traffic {
    pub packets: u64,
    pub bytes: u64,
}

impl Traffic {
    fn add(&mut self, len: usize) {
        self.packets += 1;
        self.bytes += len as u64 + IP_UDP;
    }
}

pub(super) struct Firmware {
    p: FwParams,
    seq: u64,
    last_sent: Option<[f32; 4]>,
    last_rotation_us: u64,
    last_marker_us: u64,
    next_rssi: u64,
    next_battery: u64,
    pub total: Traffic,
    pub window: Traffic,
    window_us: Option<(u64, u64)>,
}

impl Firmware {
    pub fn new(p: FwParams, board: usize, window_us: Option<(u64, u64)>) -> Self {
        Self {
            p,
            seq: 0,
            last_sent: None,
            last_rotation_us: 0,
            last_marker_us: 0,
            next_rssi: RSSI_US + 170_000 * board as u64,
            next_battery: BATTERY_US + 910_000 * board as u64,
            total: Traffic::default(),
            window: Traffic::default(),
            window_us,
        }
    }
    fn emit(&mut self, at: u64, out: &mut Vec<Vec<u8>>, b: Vec<u8>) {
        self.total.add(b.len());
        if self.window_us.is_some_and(|(a, z)| (a..z).contains(&at)) {
            self.window.add(b.len());
        }
        out.push(b);
    }
    /// One pass of the 100 Hz sensor loop at `at` with the fused quaternion `q`
    /// (xyzw). Returns the datagrams sent, in order.
    pub fn step(&mut self, at: u64, q: [f64; 4]) -> Vec<Vec<u8>> {
        let mut out = Vec::new();
        if self.p.periodic {
            if at >= self.next_rssi {
                self.next_rssi += RSSI_US;
                self.seq += 1;
                let b = wire::encode_rssi(self.seq, -55);
                self.emit(at, &mut out, b);
            }
            if at >= self.next_battery {
                self.next_battery += BATTERY_US;
                self.seq += 1;
                let b = wire::encode_battery(self.seq, 0.8);
                self.emit(at, &mut out, b);
            }
        }
        let q32 = q.map(|v| v as f32);
        let quiet = self.p.suppress_from_us.is_some_and(|t| at >= t)
            && self
                .last_sent
                .is_some_and(|s| s.iter().zip(&q32).all(|(a, b)| (a - b).abs() < EPSILON));
        if !quiet {
            self.seq += 1;
            self.last_sent = Some(q32);
            self.last_rotation_us = at;
            self.last_marker_us = at;
            let b = wire::encode(self.seq, 0, glam::DQuat::from_array(q));
            self.emit(at, &mut out, b);
        } else if let Some(period) = self.p.marker_us {
            // First marker one slot after the last rotation, then every `period`.
            let first = self.last_marker_us == self.last_rotation_us;
            if first || at - self.last_marker_us >= period {
                self.seq += 1;
                self.last_marker_us = at;
                let quiet_ms = ((at - self.last_rotation_us) / 1000).min(u64::from(u16::MAX));
                let b = stillness::encode(
                    self.seq,
                    &[Quiet {
                        sensor: 0,
                        quiet_ms: quiet_ms as u16,
                    }],
                );
                self.emit(at, &mut out, b);
            }
        }
        out
    }
    /// Reply to a server type-1 heartbeat: a plain type-0 datagram, as
    /// `Connection::sendHeartbeat` does in 0.7.4.
    pub fn reply(&mut self, at: u64) -> Vec<u8> {
        self.seq += 1;
        let b = stillness::encode(self.seq, &[]);
        let mut out = Vec::new();
        self.emit(at, &mut out, b);
        out.pop().unwrap()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn q(x: f64) -> [f64; 4] {
        let h = x / 2.;
        [h.sin(), 0., 0., h.cos()]
    }

    #[test]
    fn suppresses_below_epsilon_and_sends_above() {
        let mut f = Firmware::new(
            FwParams {
                suppress_from_us: Some(0),
                ..Default::default()
            },
            0,
            None,
        );
        assert_eq!(f.step(0, q(0.)).len(), 1);
        // 4e-5 per component: quiet. 4e-4 per component: sent.
        assert!(f.step(10_000, q(8e-5)).is_empty());
        assert_eq!(f.step(20_000, q(8e-4)).len(), 1);
        // Drift is measured against the last quaternion sent, not the last seen.
        assert!(f.step(30_000, q(8e-4 + 8e-5)).is_empty());
        assert_eq!(f.total.packets, 2);
    }

    #[test]
    fn without_suppression_every_slot_is_sent() {
        let mut f = Firmware::new(FwParams::default(), 0, None);
        for k in 0..5 {
            assert_eq!(f.step(k * 10_000, q(0.)).len(), 1);
        }
    }

    #[test]
    fn marker_follows_the_stop_then_repeats_each_period() {
        let mut f = Firmware::new(
            FwParams {
                suppress_from_us: Some(0),
                marker_us: Some(100_000),
                periodic: false,
            },
            0,
            None,
        );
        f.step(0, q(0.));
        let mut at = Vec::new();
        for k in 1..=30u64 {
            for b in f.step(k * 10_000, q(0.)) {
                let h = stillness::parse(&b).unwrap().unwrap();
                assert!(matches!(h, stillness::Heartbeat::Still { .. }));
                at.push(k * 10);
            }
        }
        assert_eq!(at, vec![10, 110, 210]);
    }

    #[test]
    fn periodic_packets_use_the_shared_sequence() {
        let mut f = Firmware::new(
            FwParams {
                periodic: true,
                ..Default::default()
            },
            0,
            None,
        );
        let mut seqs = Vec::new();
        for k in 0..=250u64 {
            for b in f.step(k * 10_000, q(0.)) {
                seqs.push(u64::from_be_bytes(b[4..12].try_into().unwrap()));
            }
        }
        // 251 rotations, one RSSI at 2 s: strictly consecutive numbers.
        assert_eq!(seqs.len(), 252);
        assert!(seqs.windows(2).all(|w| w[1] == w[0] + 1));
    }
}
