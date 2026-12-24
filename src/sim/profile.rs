//! Named imperfection sets. The magnitudes are assumptions chosen to be
//! plausible, not measurements; they were not tuned on any held-out clip.
use super::{imu::ImuParams, net::NetParams};
use clap::ValueEnum;

#[derive(Clone, Copy, Debug, PartialEq, Eq, ValueEnum)]
pub enum Profile {
    Clean,
    Noisy,
    Drift,
    Lossy,
    Combined,
}

pub(super) const ALL: [Profile; 5] = [
    Profile::Clean,
    Profile::Noisy,
    Profile::Drift,
    Profile::Lossy,
    Profile::Combined,
];

impl Profile {
    pub fn name(self) -> &'static str {
        match self {
            Self::Clean => "clean",
            Self::Noisy => "noisy",
            Self::Drift => "drift",
            Self::Lossy => "lossy",
            Self::Combined => "combined",
        }
    }
    pub fn index(self) -> u64 {
        ALL.iter().position(|&p| p == self).unwrap() as u64
    }
    pub(super) fn params(self) -> (ImuParams, NetParams) {
        let quiet = NetParams {
            latency_us: 2_000,
            ..Default::default()
        };
        let wifi = NetParams {
            latency_us: 3_000,
            jitter_us: 1_000.,
            ..Default::default()
        };
        let bad = NetParams {
            latency_us: 5_000,
            jitter_us: 4_000.,
            loss: 0.03,
            burst_enter: 0.002,
            burst_exit: 0.1,
            reorder: 0.02,
            reorder_max_us: 30_000,
        };
        let noisy = ImuParams {
            white_deg: 0.15,
            wobble_deg: 0.6,
            wobble_tau_s: 0.04,
            quant_bits: 15,
            mount_deg: 5.,
            neutral_deg: 2.,
            stagger_us: 10_000,
            ..Default::default()
        };
        let drift = ImuParams {
            bias_dps: 0.04,
            bias_walk: 0.004,
            heading_deg: 3.,
            neutral_deg: 1.,
            stagger_us: 10_000,
            ..Default::default()
        };
        match self {
            Self::Clean => (ImuParams::default(), quiet),
            Self::Noisy => (noisy, wifi),
            Self::Drift => (drift, wifi),
            Self::Lossy => (
                ImuParams {
                    stagger_us: 10_000,
                    ..Default::default()
                },
                bad,
            ),
            Self::Combined => (
                ImuParams {
                    bias_dps: drift.bias_dps,
                    bias_walk: drift.bias_walk,
                    heading_deg: drift.heading_deg,
                    lag_us: 15_000,
                    ..noisy
                },
                bad,
            ),
        }
    }
}
