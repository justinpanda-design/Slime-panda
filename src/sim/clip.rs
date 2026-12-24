//! Truth timeline: a 2 s neutral hold (calibration), a 0.5 s approach to the
//! first mocap frame, then the clip at 120 Hz with spherical interpolation.
//! Segment order: hip, chest, left thigh, right thigh, left shin, right shin.
use crate::calibration::Calibration;
use glam::DQuat as Q;
use std::sync::Arc;

pub(super) const HOLD_US: u64 = 2_000_000;
pub(super) const START_US: u64 = 2_500_000;

#[derive(Clone)]
pub(super) struct Clip {
    frames: Arc<Vec<[Q; 6]>>,
    /// Stillness study: the wearer holds the pose at `.0` for `.1` microseconds.
    freeze: Option<(u64, u64)>,
    /// Guided calibration (docs/calibration.md): `Neutral` adds nothing.
    calibration: Calibration,
}

/// Guided leg swing: four 1 s cycles of +-30 degrees about the lateral axis,
/// then 1 s still, inserted between the neutral hold and the approach.
const SWING_US: u64 = 4_000_000;
const SETTLE_US: u64 = 1_000_000;
const SWING_RAD: f64 = std::f64::consts::FRAC_PI_6;

impl Clip {
    pub fn new(frames: Vec<[Q; 6]>) -> Option<Self> {
        (frames.len() >= 2).then(|| Self {
            frames: Arc::new(frames),
            freeze: None,
            calibration: Calibration::Neutral,
        })
    }
    pub fn with_calibration(self, calibration: Calibration) -> Self {
        Self {
            calibration,
            ..self
        }
    }
    pub fn calibration(&self) -> Calibration {
        self.calibration
    }
    fn guided_us(&self) -> u64 {
        if self.calibration == Calibration::Neutral {
            0
        } else {
            SWING_US + SETTLE_US
        }
    }
    /// First scored microsecond.
    pub fn start_us(&self) -> u64 {
        START_US + self.guided_us()
    }
    pub fn len(&self) -> usize {
        self.frames.len()
    }
    pub fn end_us(&self) -> u64 {
        self.start_us()
            + (self.frames.len() as u64 - 1) * 1_000_000 / 120
            + self.freeze.map_or(0, |f| f.1)
    }
    /// The same clip with the wearer frozen at `start_us` for `dur_us`; the clip
    /// resumes afterwards and so ends `dur_us` later.
    pub fn frozen(&self, start_us: u64, dur_us: u64) -> Self {
        assert!(start_us >= START_US);
        Self {
            freeze: Some((start_us, dur_us)),
            ..self.clone()
        }
    }
    fn warp(&self, us: u64) -> u64 {
        match self.freeze {
            Some((s, d)) if us >= s + d => us - d,
            Some((s, _)) if us >= s => s,
            _ => us,
        }
    }
    fn at(&self, i: usize, us: u64) -> Q {
        let f = (us - self.start_us()) as f64 * 120e-6;
        let k = f as usize;
        match (self.frames.get(k), self.frames.get(k + 1)) {
            (Some(a), Some(b)) => a[i].slerp(b[i], f - k as f64).normalize(),
            _ => self.frames[self.frames.len() - 1][i],
        }
    }
    /// Mocap truth for scoring; valid from `START_US`.
    pub fn truth(&self, us: u64) -> [Q; 6] {
        let us = self.warp(us);
        std::array::from_fn(|i| self.at(i, us))
    }
    /// Actual segment orientation. The wearer holds `neutral` (a slightly
    /// imperfect calibration pose) before approaching the first frame.
    pub fn physical(&self, i: usize, neutral: Q, us: u64) -> Q {
        let us = self.warp(us);
        let start = self.start_us();
        let approach = start - (START_US - HOLD_US);
        if us < HOLD_US {
            neutral
        } else if us < approach {
            if i >= 2 && us < HOLD_US + SWING_US && self.guided_us() > 0 {
                let t = (us - HOLD_US) as f64 * 1e-6;
                Q::from_rotation_x(SWING_RAD * (t * std::f64::consts::TAU).sin()) * neutral
            } else {
                neutral
            }
        } else if us < start {
            let w = (us - approach) as f64 / (START_US - HOLD_US) as f64;
            neutral.slerp(self.frames[0][i], w).normalize()
        } else {
            self.at(i, us)
        }
    }
}
