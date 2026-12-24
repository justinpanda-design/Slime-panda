//! One seeded one-way Wi-Fi link per board. Everything is a function of the seed
//! and virtual microseconds.

pub struct Rng(u64);
impl Rng {
    pub fn new(seed: u64, stream: u64) -> Self {
        let mut r = Self(seed ^ stream.wrapping_mul(0x9E37_79B9_7F4A_7C15));
        r.next();
        r
    }
    pub fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        z ^ (z >> 31)
    }
    /// Uniform in [0, 1).
    pub fn unit(&mut self) -> f64 {
        (self.next() >> 11) as f64 / (1u64 << 53) as f64
    }
    pub fn range(&mut self, lo: f64, hi: f64) -> f64 {
        lo + (hi - lo) * self.unit()
    }
    pub fn exp(&mut self, mean: f64) -> f64 {
        -mean * (1. - self.unit()).ln()
    }
    pub fn normal(&mut self) -> f64 {
        let (a, b) = (1. - self.unit(), self.unit());
        (-2. * a.ln()).sqrt() * (std::f64::consts::TAU * b).cos()
    }
}

/// Recurring interval `[start, end)`: exponential gaps, uniform durations.
/// A zero mean gap disables it.
#[derive(Clone, Copy, Default)]
pub struct Recurring {
    pub mean_gap_s: f64,
    pub dur_s: (f64, f64),
}
pub struct Schedule {
    p: Recurring,
    pub start: f64,
    pub end: f64,
    pub count: u64,
}
impl Schedule {
    pub fn new(p: Recurring, rng: &mut Rng) -> Self {
        let mut s = Self {
            p,
            start: f64::INFINITY,
            end: f64::INFINITY,
            count: 0,
        };
        if p.mean_gap_s > 0. {
            s.start = rng.exp(p.mean_gap_s * 1e6);
            s.end = s.start + rng.range(p.dur_s.0, p.dur_s.1) * 1e6;
        }
        s
    }
    /// End of the interval holding `t`, if any. `t` may go backwards a little.
    pub fn at(&mut self, t: u64, rng: &mut Rng) -> Option<u64> {
        let t = t as f64;
        while t >= self.end {
            self.start = self.end + rng.exp(self.p.mean_gap_s * 1e6);
            self.end = self.start + rng.range(self.p.dur_s.0, self.p.dur_s.1) * 1e6;
            self.count += 1;
        }
        (t >= self.start).then_some(self.end as u64)
    }
}

#[derive(Clone, Copy)]
pub struct Profile {
    pub name: &'static str,
    pub latency_us: f64,
    /// Median of the log-normal jitter and its sigma.
    pub jitter_us: f64,
    pub jitter_sigma: f64,
    /// Probability of a Pareto(alpha) heavy-tail delay on top, minimum 5 ms, capped at 1.5 s.
    pub tail_p: f64,
    pub tail_alpha: f64,
    /// Gilbert-Elliott: good->bad, bad->good per packet, loss in each state.
    pub ge: (f64, f64, f64, f64),
    pub reorder: f64,
    pub reorder_max_us: f64,
    pub dup: f64,
    /// Buffer bloat: packets arriving inside a stall are held and released together.
    pub stall: Recurring,
    /// Roaming: every packet in the interval is lost.
    pub blackout: Recurring,
    /// Sender rate error, random walk limit in ppm.
    pub skew_ppm: f64,
    /// Board reboots (down time is the duration).
    pub reboot: Recurring,
}

pub const CLEAN: Profile = Profile {
    name: "clean",
    latency_us: 3_000.,
    jitter_us: 300.,
    jitter_sigma: 0.5,
    tail_p: 0.,
    tail_alpha: 2.,
    ge: (0., 1., 0., 0.),
    reorder: 0.,
    reorder_max_us: 0.,
    dup: 0.,
    stall: Recurring {
        mean_gap_s: 0.,
        dur_s: (0., 0.),
    },
    blackout: Recurring {
        mean_gap_s: 0.,
        dur_s: (0., 0.),
    },
    skew_ppm: 0.,
    reboot: Recurring {
        mean_gap_s: 0.,
        dur_s: (0., 0.),
    },
};

pub fn profiles() -> Vec<Profile> {
    let busy = Profile {
        name: "busy-2.4GHz",
        jitter_us: 1_500.,
        jitter_sigma: 0.9,
        tail_p: 0.01,
        tail_alpha: 1.6,
        ge: (0.01, 0.2, 0.01, 0.6),
        reorder: 0.01,
        reorder_max_us: 15_000.,
        ..CLEAN
    };
    let bloat = Profile {
        name: "buffer-bloat",
        jitter_us: 800.,
        jitter_sigma: 0.7,
        ge: (0.002, 0.3, 0.005, 0.4),
        stall: Recurring {
            mean_gap_s: 5.,
            dur_s: (0.1, 0.6),
        },
        ..CLEAN
    };
    let reorder = Profile {
        name: "reorder+dup",
        jitter_us: 1_000.,
        jitter_sigma: 0.8,
        ge: (0.002, 0.3, 0.005, 0.3),
        reorder: 0.05,
        reorder_max_us: 40_000.,
        dup: 0.03,
        ..CLEAN
    };
    let skew = Profile {
        name: "clock-skew",
        ge: (0.002, 0.3, 0.002, 0.3),
        skew_ppm: 20_000.,
        ..CLEAN
    };
    let roam = Profile {
        name: "roaming",
        jitter_us: 800.,
        jitter_sigma: 0.7,
        ge: (0.002, 0.3, 0.005, 0.4),
        blackout: Recurring {
            mean_gap_s: 30.,
            dur_s: (0.3, 2.5),
        },
        ..CLEAN
    };
    let reboot = Profile {
        name: "reboots",
        ge: (0.005, 0.3, 0.01, 0.4),
        reorder: 0.01,
        reorder_max_us: 20_000.,
        reboot: Recurring {
            mean_gap_s: 20.,
            dur_s: (0.5, 3.),
        },
        ..CLEAN
    };
    let hostile = Profile {
        name: "hostile",
        jitter_us: 1_500.,
        jitter_sigma: 1.0,
        tail_p: 0.02,
        tail_alpha: 1.4,
        ge: (0.02, 0.15, 0.02, 0.7),
        reorder: 0.05,
        reorder_max_us: 40_000.,
        dup: 0.03,
        stall: Recurring {
            mean_gap_s: 8.,
            dur_s: (0.1, 0.8),
        },
        blackout: Recurring {
            mean_gap_s: 40.,
            dur_s: (0.3, 2.5),
        },
        skew_ppm: 20_000.,
        reboot: Recurring {
            mean_gap_s: 30.,
            dur_s: (0.5, 3.),
        },
        ..CLEAN
    };
    vec![CLEAN, busy, bloat, reorder, skew, roam, reboot, hostile]
}

pub struct Link {
    p: Profile,
    pub rng: Rng,
    bad: bool,
    stall: Schedule,
    blackout: Schedule,
    stall_end: u64,
    released: u64,
    pub sent: u64,
    pub delivered: u64,
}

impl Link {
    pub fn new(p: Profile, seed: u64, board: u64) -> Self {
        let mut rng = Rng::new(seed, 0x100 + board);
        let stall = Schedule::new(p.stall, &mut rng);
        let blackout = Schedule::new(p.blackout, &mut rng);
        Self {
            p,
            rng,
            bad: false,
            stall,
            blackout,
            stall_end: 0,
            released: 0,
            sent: 0,
            delivered: 0,
        }
    }
    fn hold(&mut self, at: u64) -> u64 {
        match self.stall.at(at, &mut self.rng) {
            Some(end) => {
                if end != self.stall_end {
                    self.stall_end = end;
                    self.released = 0;
                }
                self.released += 1;
                end + self.released * 100 // the burst leaves the queue back to back
            }
            None => at,
        }
    }
    /// Arrival times (original and duplicate) of a datagram sent at `send_us`.
    pub fn route(&mut self, send_us: u64) -> [Option<u64>; 2] {
        let p = self.p;
        self.sent += 1;
        let u = self.rng.unit();
        self.bad = if self.bad { u >= p.ge.1 } else { u < p.ge.0 };
        let loss = if self.bad { p.ge.3 } else { p.ge.2 };
        let dark = self.blackout.at(send_us, &mut self.rng).is_some();
        if dark || self.rng.unit() < loss {
            return [None, None];
        }
        let mut d = p.latency_us;
        if p.jitter_us > 0. {
            d += p.jitter_us * (p.jitter_sigma * self.rng.normal()).exp();
        }
        if self.rng.unit() < p.tail_p {
            d += (5_000. * (1. - self.rng.unit()).powf(-1. / p.tail_alpha)).min(1_500_000.);
        }
        if self.rng.unit() < p.reorder {
            d += self.rng.unit() * p.reorder_max_us;
        }
        let first = self.hold(send_us + d as u64);
        let second = (self.rng.unit() < p.dup).then(|| {
            let extra = (self.rng.unit() * 20_000.) as u64;
            self.hold(first + extra)
        });
        self.delivered += 1;
        [Some(first), second]
    }
    pub fn skew(&mut self, ppm: f64) -> f64 {
        let lim = self.p.skew_ppm;
        (ppm + self.rng.normal() * lim / 50.).clamp(-lim, lim)
    }
    pub fn reboot_schedule(&mut self) -> Schedule {
        Schedule::new(self.p.reboot, &mut self.rng)
    }
}
