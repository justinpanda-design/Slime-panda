//! Virtual UDP path, one independent seeded link per board: base latency,
//! exponential jitter, i.i.d. loss, Gilbert burst loss and late reordering.
//! Packets are never duplicated here (a documented limitation).
use super::rng::Rng;

#[derive(Clone, Copy, Default, Debug)]
pub(super) struct NetParams {
    pub latency_us: u64,
    /// Mean of the exponential jitter added to every packet.
    pub jitter_us: f64,
    pub loss: f64,
    /// Probability per packet of entering a burst, and of leaving it.
    pub burst_enter: f64,
    pub burst_exit: f64,
    /// Probability that a packet takes an extra delay of up to `reorder_max_us`.
    pub reorder: f64,
    pub reorder_max_us: u64,
}

pub(super) struct Link {
    p: NetParams,
    rng: Rng,
    burst: bool,
    pub sent: u64,
    pub lost: u64,
    pub reordered: u64,
}

impl Link {
    pub fn new(p: NetParams, rng: Rng) -> Self {
        Self {
            p,
            rng,
            burst: false,
            sent: 0,
            lost: 0,
            reordered: 0,
        }
    }
    /// Arrival time of a datagram sent now, or `None` if it is lost.
    pub fn route(&mut self, send_us: u64) -> Option<u64> {
        let p = self.p;
        self.sent += 1;
        self.burst = if self.burst {
            self.rng.unit() >= p.burst_exit
        } else {
            self.rng.unit() < p.burst_enter
        };
        if self.burst || self.rng.unit() < p.loss {
            self.lost += 1;
            return None;
        }
        let mut delay = p.latency_us as f64;
        if p.jitter_us > 0. {
            delay += self.rng.exp(p.jitter_us).min(p.jitter_us * 8.);
        }
        if p.reorder > 0. && self.rng.unit() < p.reorder {
            self.reordered += 1;
            delay += self.rng.unit() * p.reorder_max_us as f64;
        }
        Some(send_us + delay as u64)
    }
}
